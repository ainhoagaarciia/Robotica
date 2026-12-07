"""Nodo que corrige la distorsión de las imágenes de la cámara USB."""

import os

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image

from vision_camara.cargador_calibracion import CargadorCalibracion

NOMBRE_NODO = 'corrector_imagenes'
TOPIC_IMAGEN_POR_DEFECTO = '/image_raw'
TOPIC_SALIDA_POR_DEFECTO = '/image_rectificada'
RUTA_CALIBRACION_POR_DEFECTO = os.path.join(
    get_package_share_directory('vision_camara'), 'config', 'calibracion.yaml'
)
# alpha de getOptimalNewCameraMatrix: 0 recorta los bordes negros que deja
# la corrección (solo píxeles válidos) y 1 conserva toda la imagen original.
# Con la poca distorsión de esta webcam se prefiere no perder campo de visión.
ALPHA_POR_DEFECTO = 1.0
# Cada cuántas imágenes corregidas se informa por el log (la cámara va a
# 30 fps, así que se informa aproximadamente una vez por segundo).
INTERVALO_LOG_IMAGENES = 30


class CorrectorImagenes(Node):
    """Aplica la calibración de la cámara a cada imagen con OpenCV."""

    def __init__(self) -> None:
        """Carga la calibración y crea la suscripción y el publicador."""
        super().__init__(NOMBRE_NODO)
        self.declare_parameter('topic_imagen', TOPIC_IMAGEN_POR_DEFECTO)
        self.declare_parameter('topic_salida', TOPIC_SALIDA_POR_DEFECTO)
        self.declare_parameter(
            'ruta_calibracion', RUTA_CALIBRACION_POR_DEFECTO
        )
        self.declare_parameter('alpha', ALPHA_POR_DEFECTO)
        topic_imagen: str = self.get_parameter('topic_imagen').value
        topic_salida: str = self.get_parameter('topic_salida').value
        ruta_calibracion: str = self.get_parameter('ruta_calibracion').value
        self._alpha: float = self.get_parameter('alpha').value

        self._calibracion = CargadorCalibracion(ruta_calibracion)
        self._bridge = CvBridge()
        self._imagenes_corregidas: int = 0
        # Mapas de corrección de OpenCV. Se calculan con la primera imagen,
        # cuando ya se conoce su tamaño, y se reutilizan en las siguientes:
        # así cada imagen solo requiere un remap en vez de rehacer el cálculo.
        self._mapa_x: np.ndarray | None = None
        self._mapa_y: np.ndarray | None = None
        self._tamano_mapas: tuple[int, int] | None = None

        self._publicador = self.create_publisher(
            Image, topic_salida, qos_profile_sensor_data
        )
        self.create_subscription(
            Image,
            topic_imagen,
            self._al_recibir_imagen,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            f'Calibración cargada de {ruta_calibracion}. '
            f'Corrigiendo {topic_imagen} -> {topic_salida}.'
        )

    def _al_recibir_imagen(self, msg: Image) -> None:
        """Corrige la imagen recibida y la publica en el topic de salida."""
        # cv_bridge convierte el mensaje Image de ROS 2 a una matriz de
        # OpenCV (BGR, el orden de canales que espera OpenCV).
        imagen = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        imagen_corregida = self._corregir(imagen)

        msg_salida = self._bridge.cv2_to_imgmsg(
            imagen_corregida, encoding='bgr8'
        )
        # Se conserva la cabecera original (marca de tiempo y frame) para
        # que la imagen corregida siga asociada al instante de captura.
        msg_salida.header = msg.header
        self._publicador.publish(msg_salida)

        self._imagenes_corregidas += 1
        if self._imagenes_corregidas % INTERVALO_LOG_IMAGENES == 0:
            self.get_logger().info(
                f'Imágenes corregidas: {self._imagenes_corregidas}'
            )

    def _corregir(self, imagen: np.ndarray) -> np.ndarray:
        """Elimina la distorsión de la lente usando los mapas precalculados."""
        alto, ancho = imagen.shape[:2]
        if self._tamano_mapas != (ancho, alto):
            self._calcular_mapas(ancho, alto)
        return cv2.remap(
            imagen, self._mapa_x, self._mapa_y, cv2.INTER_LINEAR
        )

    def _calcular_mapas(self, ancho: int, alto: int) -> None:
        """
        Calcula los mapas de corrección para un tamaño de imagen.

        getOptimalNewCameraMatrix ajusta la matriz intrínseca para que la
        imagen corregida aproveche el área indicada por alpha, e
        initUndistortRectifyMap obtiene, para cada píxel de salida, la
        posición de la imagen distorsionada de la que tomar su valor.
        """
        tamano = (ancho, alto)
        nueva_matriz, _ = cv2.getOptimalNewCameraMatrix(
            self._calibracion.matriz_camara,
            self._calibracion.coeficientes_distorsion,
            tamano,
            self._alpha,
            tamano,
        )
        self._mapa_x, self._mapa_y = cv2.initUndistortRectifyMap(
            self._calibracion.matriz_camara,
            self._calibracion.coeficientes_distorsion,
            None,
            nueva_matriz,
            tamano,
            cv2.CV_32FC1,
        )
        self._tamano_mapas = tamano
        self.get_logger().info(
            f'Mapas de corrección calculados ({ancho}x{alto}).'
        )


def main(args: list[str] | None = None) -> None:
    """Inicializa ROS 2 y mantiene activo el nodo hasta Ctrl+C."""
    rclpy.init(args=args)
    nodo = CorrectorImagenes()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl+C o parada externa (p. ej. desde ros2 launch): salida normal.
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
