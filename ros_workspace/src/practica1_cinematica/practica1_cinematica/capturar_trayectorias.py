#!/usr/bin/env python3

"""Nodo ROS 2 para ejecutar trayectorias y registrar estados articulares."""
import copy
import math
import threading
import time
from typing import Any

from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, RobotTrajectory
from moveit_msgs.srv import GetCartesianPath
from practica1_cinematica.almacenamiento import guardar_csv, MuestraArticular
from practica1_cinematica.cinematica import EstadoArticular, EstimadorCinematico, hay_movimiento
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from robotica_msgs.msg import JointMotion
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformListener

JOINTS = [
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_joint',
    'wrist_1_joint',
    'wrist_2_joint',
    'wrist_3_joint',
]
REFERENCE_FRAME = 'world'
END_EFFECTOR_LINK = 'wrist_3_link'
JOINT_STATES_TOPIC = '/joint_states'
JOINT_MOTION_TOPIC = '/joint_motion'
MOVE_GROUP_ACTION = 'move_action'
EXECUTE_TRAJECTORY_ACTION = 'execute_trajectory'
CARTESIAN_PATH_SERVICE = 'compute_cartesian_path'
PLANNING_GROUP = 'robot'
MESSAGE_QUEUE_SIZE = 10
NANOSECONDS_PER_SECOND = 1_000_000_000
ACTION_SERVER_TIMEOUT_SEC = 30.0
SHUTDOWN_TIMEOUT_SEC = 5.0
PLANNING_ATTEMPTS = 10
PLANNING_TIME_SEC = 5.0
GOAL_CONSTRAINT_WEIGHT = 1.0
CARTESIAN_JUMP_THRESHOLD = 0.0  # 0.0 desactiva la comprobación de saltos articulares.
STATE_WAIT_TIMEOUT_SEC = 20.0
STATE_POLL_INTERVAL_SEC = 0.05
TRANSFORM_TIMEOUT_SEC = 5.0
FUTURE_POLL_INTERVAL_SEC = 0.01
CAPTURE_SETTLE_TIME_SEC = 0.2
TRAJECTORY_SETTLE_TIME_SEC = 0.1
VELOCITY_SCALE = 0.1
ACCELERATION_SCALE = 0.1
JOINT_GOAL_TOLERANCE_RAD = 0.01
CARTESIAN_MAX_STEP_M = 0.001
CARTESIAN_MIN_FRACTION = 0.999
# Tamaños de los recorridos cartesianos, de mayor a menor. Se prueba primero el
# más grande (datos más representativos) y, si MoveIt no lo completa por
# alcance o colisión, el siguiente; 1 cm es el valor ya validado en simulación.
LINEAR_OFFSETS_M = (0.10, 0.05, 0.01)
CIRCLE_RADII_M = (0.05, 0.03, 0.01)
# La circunferencia se envía como un polígono de waypoints. MoveIt frena en
# cada vértice, así que con pocos puntos (p. ej. 32) la velocidad oscila una
# vez por lado. Con 360 puntos (1° por lado) el giro en cada vértice es mínimo
# y el movimiento es continuo.
CIRCLE_POINT_COUNT = 360
MOVEMENT_VELOCITY_THRESHOLD_RAD_S = 0.001
# Ventana del ajuste cuadrático que estima velocidad y aceleración. Con 0,1 s
# (unas 50 muestras a 500 Hz) el ruido de la velocidad baja unas 15 veces
# respecto a la publicada en /joint_states, a cambio de suavizar los cambios
# de aceleración más rápidos que ese intervalo.
KINEMATIC_WINDOW_SEC = 0.1
# Posturas de referencia para el movimiento articular, con la herramienta hacia
# abajo: la de trabajo (brazo plegado) y otra girada 45° en la base y con el
# brazo más elevado. Se elige la más alejada del estado actual.
INITIAL_JOINT_TARGET_RAD = [0.0, -math.pi / 2, -math.pi / 2, -math.pi / 2, math.pi / 2, 0.0]
ALTERNATIVE_JOINT_TARGET_RAD = [
    math.pi / 4, -math.pi / 3, -2 * math.pi / 3, -math.pi / 2, math.pi / 2, 0.0,
]
JOINT_TARGETS_RAD = (INITIAL_JOINT_TARGET_RAD, ALTERNATIVE_JOINT_TARGET_RAD)
CARTESIAN_AXES = ('x', 'y', 'z')
CIRCLE_PLANES = (('x', 'y'), ('x', 'z'), ('y', 'z'))

# Descripción legible de una ruta cartesiana y sus poses objetivo.
RutaCartesiana = tuple[str, list[Pose]]


class CapturadorTrayectorias(Node):
    """
    Nodo que mueve el UR3e con MoveIt y registra su cinemática articular.

    Ejecuta tres trayectorias (articular, lineal y circular). Mientras cada una
    se ejecuta, el suscriptor de ``/joint_states`` calcula velocidad y
    aceleración, guarda solo las muestras en movimiento en un CSV por
    trayectoria y las publica como ``JointMotion``.
    """

    def __init__(self) -> None:
        """Prepara la captura articular y las acciones de MoveIt."""
        super().__init__('capturador_trayectorias')
        # El callback del suscriptor corre en el hilo del executor y el resto
        # del nodo en el hilo principal: el lock protege el estado compartido.
        self._lock = threading.Lock()
        self._posiciones: dict[str, float] = {}
        self._capturando = False
        self._trayectoria = ''
        self._muestras: list[MuestraArticular] = []
        # Un estimador por articulación. Su historial no se reinicia entre
        # trayectorias: el robot queda parado más tiempo que la ventana de
        # ajuste, así que nunca se mezclan muestras de dos movimientos.
        self._estimadores = {
            nombre: EstimadorCinematico(KINEMATIC_WINDOW_SEC) for nombre in JOINTS
        }
        self.create_subscription(
            JointState, JOINT_STATES_TOPIC, self._al_recibir_estado, MESSAGE_QUEUE_SIZE)
        # Publica cada instante capturado durante el movimiento como JointMotion.
        self._publicador_movimiento = self.create_publisher(
            JointMotion, JOINT_MOTION_TOPIC, MESSAGE_QUEUE_SIZE)
        self._move_group = ActionClient(self, MoveGroup, MOVE_GROUP_ACTION)
        self._execute = ActionClient(self, ExecuteTrajectory, EXECUTE_TRAJECTORY_ACTION)
        self._cartesian = self.create_client(GetCartesianPath, CARTESIAN_PATH_SERVICE)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self.get_logger().info('Esperando los servicios y acciones de MoveIt...')
        if not self._move_group.wait_for_server(timeout_sec=ACTION_SERVER_TIMEOUT_SEC):
            raise RuntimeError('No se encontró la acción move_action. ¿Está activa la simulación?')
        if not self._execute.wait_for_server(timeout_sec=ACTION_SERVER_TIMEOUT_SEC):
            raise RuntimeError('No se encontró la acción execute_trajectory.')
        if not self._cartesian.wait_for_service(timeout_sec=ACTION_SERVER_TIMEOUT_SEC):
            raise RuntimeError('No se encontró el servicio compute_cartesian_path.')

    def esperar_estado_inicial(self) -> None:
        """Espera hasta recibir el estado de las articulaciones del brazo."""
        limite = time.monotonic() + STATE_WAIT_TIMEOUT_SEC
        while time.monotonic() < limite:
            with self._lock:
                if all(nombre in self._posiciones for nombre in JOINTS):
                    return
            time.sleep(STATE_POLL_INTERVAL_SEC)
        raise RuntimeError('No llegaron todas las articulaciones por /joint_states.')

    # ------------------------------------------------------------------
    # Suscriptor: cálculo cinemático, ingesta inteligente y publicación
    # ------------------------------------------------------------------

    def _al_recibir_estado(self, msg: JointState) -> None:
        """Actualiza la cinemática y, si el robot se mueve, guarda y publica la muestra."""
        cabecera, tiempo_s, fuente_tiempo = self._marca_temporal(msg)
        with self._lock:
            estados = self._actualizar_cinematica(msg, tiempo_s)
            # Ingesta inteligente: los instantes con el robot parado se descartan.
            if not self._capturando or not hay_movimiento(
                    estados, MOVEMENT_VELOCITY_THRESHOLD_RAD_S):
                return
            self._guardar_muestras(estados, tiempo_s, fuente_tiempo)
            trayectoria = self._trayectoria
        # Se publica fuera del lock para no bloquear la recepción de estados.
        self._publicar_movimiento(cabecera, trayectoria, estados)

    def _marca_temporal(self, msg: JointState) -> tuple[Header, float, str]:
        """
        Devuelve la cabecera, el tiempo en segundos y su origen para una muestra.

        Se usa el sello del propio ``JointState``; si llega a cero (algunos
        publicadores no lo rellenan) se recurre al reloj del nodo.
        """
        cabecera = copy.deepcopy(msg.header)
        fuente_tiempo = 'joint_states.header.stamp'
        if cabecera.stamp.sec == 0 and cabecera.stamp.nanosec == 0:
            cabecera.stamp = self.get_clock().now().to_msg()
            fuente_tiempo = 'reloj_ros'
        tiempo_ns = cabecera.stamp.sec * NANOSECONDS_PER_SECOND + cabecera.stamp.nanosec
        return cabecera, tiempo_ns / NANOSECONDS_PER_SECOND, fuente_tiempo

    def _actualizar_cinematica(self, msg: JointState, tiempo_s: float) -> list[EstadoArticular]:
        """Calcula velocidad y aceleración de cada articulación del brazo en el mensaje."""
        estados: list[EstadoArticular] = []
        for indice, nombre in enumerate(msg.name):
            # /joint_states también incluye la pinza: solo interesan las 6 del brazo.
            if nombre not in self._estimadores or indice >= len(msg.position):
                continue
            posicion = msg.position[indice]
            velocidad_medida = msg.velocity[indice] if indice < len(msg.velocity) else None
            velocidad, aceleracion = self._estimadores[nombre].actualizar(
                tiempo_s, posicion, velocidad_medida)
            self._posiciones[nombre] = posicion
            estados.append(EstadoArticular(nombre, posicion, velocidad, aceleracion))
        return estados

    def _guardar_muestras(
        self,
        estados: list[EstadoArticular],
        tiempo_s: float,
        fuente_tiempo: str,
    ) -> None:
        """Añade al buffer de la trayectoria actual una fila por articulación."""
        for estado in estados:
            self._muestras.append({
                'trayectoria': self._trayectoria,
                'tiempo_s': tiempo_s,
                'fuente_tiempo': fuente_tiempo,
                'articulacion': estado.nombre,
                'posicion_rad': estado.posicion_rad,
                'velocidad_rad_s': estado.velocidad_rad_s,
                'aceleracion_rad_s2': estado.aceleracion_rad_s2,
            })

    def _publicar_movimiento(
        self,
        cabecera: Header,
        trayectoria: str,
        estados: list[EstadoArticular],
    ) -> None:
        """Publica en un único JointMotion la cinemática de todas las articulaciones."""
        mensaje = JointMotion()
        mensaje.header = cabecera
        mensaje.trajectory = trayectoria
        mensaje.joint_names = [estado.nombre for estado in estados]
        mensaje.positions_rad = [estado.posicion_rad for estado in estados]
        mensaje.velocities_rad_s = [_valor_o_cero(e.velocidad_rad_s) for e in estados]
        mensaje.accelerations_rad_s2 = [_valor_o_cero(e.aceleracion_rad_s2) for e in estados]
        mensaje.velocity_valid = [e.velocidad_rad_s is not None for e in estados]
        mensaje.acceleration_valid = [e.aceleracion_rad_s2 is not None for e in estados]
        self._publicador_movimiento.publish(mensaje)

    def _iniciar_captura(self, nombre: str) -> None:
        """Vacía el buffer de muestras y activa la captura de una trayectoria."""
        with self._lock:
            self._trayectoria = nombre
            self._muestras = []
            self._capturando = True

    def _terminar_captura(self) -> list[MuestraArticular]:
        """Desactiva la captura y devuelve una copia del buffer recopilado."""
        with self._lock:
            self._capturando = False
            return list(self._muestras)

    # ------------------------------------------------------------------
    # Planificación y ejecución con MoveIt
    # ------------------------------------------------------------------

    @staticmethod
    def _esperar(future: Any) -> Any:
        """
        Espera una operacion ROS sin bloquear el executor de callbacks.

        El executor gira en otro hilo, así que basta con sondear el future;
        usar ``spin_until_future_complete`` aquí competiría con ese hilo.
        """
        while not future.done():
            time.sleep(FUTURE_POLL_INTERVAL_SEC)
        return future.result()

    def _planificar_articulaciones(self, objetivo: list[float]) -> RobotTrajectory:
        """Planifica un objetivo articular sin ejecutarlo."""
        if len(objetivo) != len(JOINTS):
            raise ValueError(
                f'Se esperaban {len(JOINTS)} valores articulares; '
                f'se recibieron {len(objetivo)}.')
        restricciones = Constraints()
        for nombre, valor in zip(JOINTS, objetivo):
            restricciones.joint_constraints.append(JointConstraint(
                joint_name=nombre,
                position=float(valor),
                tolerance_above=JOINT_GOAL_TOLERANCE_RAD,
                tolerance_below=JOINT_GOAL_TOLERANCE_RAD,
                weight=GOAL_CONSTRAINT_WEIGHT,
            ))
        goal = MoveGroup.Goal()
        goal.request.group_name = PLANNING_GROUP
        goal.request.num_planning_attempts = PLANNING_ATTEMPTS
        goal.request.allowed_planning_time = PLANNING_TIME_SEC
        goal.request.max_velocity_scaling_factor = VELOCITY_SCALE
        goal.request.max_acceleration_scaling_factor = ACCELERATION_SCALE
        goal.request.goal_constraints.append(restricciones)
        goal.request.start_state.is_diff = True
        goal.planning_options.plan_only = True
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        handle = self._esperar(self._move_group.send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError('MoveIt rechazó la planificación articular.')
        resultado = self._esperar(handle.get_result_async()).result
        if resultado.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(
                f'Falló la planificación articular (código {resultado.error_code.val}).')
        return resultado.planned_trajectory

    def _pose_actual(self) -> Pose:
        """Obtiene en el frame de referencia la pose actual del efector."""
        transformacion = self._tf_buffer.lookup_transform(
            REFERENCE_FRAME,
            END_EFFECTOR_LINK,
            Time(),
            timeout=Duration(seconds=TRANSFORM_TIMEOUT_SEC),
        )
        pose = Pose()
        pose.position.x = transformacion.transform.translation.x
        pose.position.y = transformacion.transform.translation.y
        pose.position.z = transformacion.transform.translation.z
        pose.orientation = transformacion.transform.rotation
        return pose

    def _solicitar_cartesiana(self, poses: list[Pose]) -> GetCartesianPath.Response:
        """Solicita una ruta cartesiana desde el estado actual del robot."""
        peticion = GetCartesianPath.Request()
        peticion.header.frame_id = REFERENCE_FRAME
        peticion.start_state.joint_state.header.stamp = self.get_clock().now().to_msg()
        with self._lock:
            peticion.start_state.joint_state.name = list(JOINTS)
            peticion.start_state.joint_state.position = [
                self._posiciones[nombre] for nombre in JOINTS]
        peticion.start_state.is_diff = True
        peticion.group_name = PLANNING_GROUP
        peticion.link_name = END_EFFECTOR_LINK
        peticion.waypoints = [self._pose_actual(), *poses]
        peticion.max_step = CARTESIAN_MAX_STEP_M
        peticion.jump_threshold = CARTESIAN_JUMP_THRESHOLD
        peticion.avoid_collisions = True
        peticion.max_velocity_scaling_factor = VELOCITY_SCALE
        peticion.max_acceleration_scaling_factor = ACCELERATION_SCALE
        respuesta = self._esperar(self._cartesian.call_async(peticion))
        return respuesta

    def _planificar_cartesiana(self, candidatas: list[RutaCartesiana]) -> RobotTrajectory:
        """Selecciona la primera ruta cartesiana que MoveIt completa."""
        resultados: list[str] = []
        for descripcion, poses in candidatas:
            respuesta = self._solicitar_cartesiana(poses)
            if respuesta.fraction >= CARTESIAN_MIN_FRACTION:
                self.get_logger().info(f'Recorrido cartesiano planificado: {descripcion}.')
                return respuesta.solution
            resultados.append(
                f'{descripcion}: {respuesta.fraction:.1%} '
                f'(código {respuesta.error_code.val})')
        detalle = '; '.join(resultados)
        raise RuntimeError(
            'MoveIt no pudo planificar ninguno de los recorridos cartesianos '
            f'probados: {detalle}.')

    def _ejecutar_y_guardar(self, nombre: str, trayectoria: RobotTrajectory) -> None:
        """Ejecuta una trayectoria y guarda las muestras en un CSV."""
        self._iniciar_captura(nombre)
        try:
            goal = ExecuteTrajectory.Goal()
            goal.trajectory = trayectoria
            handle = self._esperar(self._execute.send_goal_async(goal))
            if not handle.accepted:
                raise RuntimeError(f'MoveIt rechazó la trayectoria «{nombre}».')
            resultado = self._esperar(handle.get_result_async()).result
            if resultado.error_code.val != MoveItErrorCodes.SUCCESS:
                raise RuntimeError(
                    f'Falló la ejecución de la trayectoria «{nombre}»: '
                    f'código MoveIt {resultado.error_code.val}.')
            time.sleep(TRAJECTORY_SETTLE_TIME_SEC)
        finally:
            # Margen para recibir los últimos /joint_states antes de cerrar el CSV.
            time.sleep(CAPTURE_SETTLE_TIME_SEC)
            muestras = self._terminar_captura()
            ruta = guardar_csv(nombre, muestras)
            self.get_logger().info(f'Datos guardados: {ruta} ({len(muestras)} filas)')
        self.get_logger().info(f'Trayectoria «{nombre}» completada.')

    # ------------------------------------------------------------------
    # Definición de las tres trayectorias
    # ------------------------------------------------------------------

    def _elegir_objetivo_articular(self) -> list[float]:
        """
        Elige, entre las dos posturas de referencia, la más alejada del robot.

        Al repetir la práctica sin reiniciar la simulación el brazo suele estar
        cerca de la postura inicial; moverlo hacia ella daría un movimiento
        de pocos centésimos de radián. Con la más lejana el movimiento
        articular siempre es amplio. La distancia es el mayor giro que tendría
        que hacer cualquiera de las articulaciones.
        """
        with self._lock:
            actual = [self._posiciones[nombre] for nombre in JOINTS]

        def distancia(objetivo: list[float]) -> float:
            return max(abs(valor - meta) for valor, meta in zip(actual, objetivo))

        return list(max(JOINT_TARGETS_RAD, key=distancia))

    @staticmethod
    def _rutas_lineales(pose: Pose) -> list[RutaCartesiana]:
        """Genera desplazamientos rectos por cada eje y sentido, de mayor a menor."""
        rutas: list[RutaCartesiana] = []
        for desplazamiento in LINEAR_OFFSETS_M:
            for eje in CARTESIAN_AXES:
                for sentido in (-1.0, 1.0):
                    destino = copy.deepcopy(pose)
                    valor = getattr(pose.position, eje) + sentido * desplazamiento
                    setattr(destino.position, eje, valor)
                    rutas.append((f'lineal {eje} {sentido * desplazamiento:+.3f} m', [destino]))
        return rutas

    @staticmethod
    def _rutas_circulares(pose: Pose) -> list[RutaCartesiana]:
        """
        Genera circunferencias que empiezan y acaban en la pose actual.

        El centro se desplaza un radio en el primer eje del plano, de modo que
        el ángulo ``pi`` corresponde al punto de partida y el recorrido es una
        vuelta completa sin saltos.
        """
        rutas: list[RutaCartesiana] = []
        for radio in CIRCLE_RADII_M:
            for eje_a, eje_b in CIRCLE_PLANES:
                centro_a = getattr(pose.position, eje_a) + radio
                centro_b = getattr(pose.position, eje_b)
                puntos: list[Pose] = []
                for indice in range(1, CIRCLE_POINT_COUNT + 1):
                    angulo = math.pi + 2.0 * math.pi * indice / CIRCLE_POINT_COUNT
                    punto = copy.deepcopy(pose)
                    setattr(punto.position, eje_a, centro_a + radio * math.cos(angulo))
                    setattr(punto.position, eje_b, centro_b + radio * math.sin(angulo))
                    puntos.append(punto)
                plano = f'{eje_a.upper()}{eje_b.upper()}'
                rutas.append((f'circular plano {plano} r={radio:.3f} m', puntos))
        return rutas

    def ejecutar_practica(self) -> None:
        """Ejecuta y captura, en este orden, las trayectorias Joint, Lineal y Circular."""
        self.get_logger().info('Planificando movimiento articular...')
        plan_articular = self._planificar_articulaciones(self._elegir_objetivo_articular())
        self._ejecutar_y_guardar('joint', plan_articular)

        self.get_logger().info('Planificando movimiento lineal...')
        plan_lineal = self._planificar_cartesiana(self._rutas_lineales(self._pose_actual()))
        self._ejecutar_y_guardar('lineal', plan_lineal)

        self.get_logger().info('Planificando movimiento circular...')
        plan_circular = self._planificar_cartesiana(self._rutas_circulares(self._pose_actual()))
        self._ejecutar_y_guardar('circular', plan_circular)


def _valor_o_cero(valor: float | None) -> float:
    """Convierte ``None`` en 0.0 para los campos float64 del mensaje."""
    return 0.0 if valor is None else valor


def main(args: list[str] | None = None) -> None:
    """Inicializa ROS 2, ejecuta la practica y libera sus recursos."""
    rclpy.init(args=args)
    node: CapturadorTrayectorias | None = None
    executor = SingleThreadedExecutor()
    hilo: threading.Thread | None = None
    try:
        node = CapturadorTrayectorias()
        executor.add_node(node)
        # El executor procesa los callbacks en segundo plano mientras el hilo
        # principal espera a MoveIt de forma secuencial.
        hilo = threading.Thread(target=executor.spin, daemon=True)
        hilo.start()
        node.esperar_estado_inicial()
        node.ejecutar_practica()
    except Exception as error:
        if node is not None:
            node.get_logger().error(str(error))
        else:
            print(f'Error al iniciar el capturador: {error}')
        raise
    finally:
        executor.shutdown(timeout_sec=SHUTDOWN_TIMEOUT_SEC)
        if hilo is not None:
            hilo.join(timeout=SHUTDOWN_TIMEOUT_SEC)
        if node is not None:
            executor.remove_node(node)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
