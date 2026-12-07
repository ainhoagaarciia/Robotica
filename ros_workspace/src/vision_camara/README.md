# vision_camara

Paquete de ROS 2 Jazzy de la **Práctica 2: ingesta, calibración y procesamiento
de imágenes**. Publica las imágenes de una cámara USB, guarda 10 imágenes
distintas, usa la calibración obtenida con `camera_calibration` y corrige la
distorsión de cada imagen con OpenCV.

## Estructura

```
vision_camara/
├── config/
│   ├── usb_cam.yaml            # parámetros del publicador usb_cam
│   └── calibracion.yaml        # resultado de camera_calibration
├── launch/
│   ├── usb_cam.launch.py       # solo la cámara
│   └── camara_corregida.launch.py  # cámara + corrector de imágenes
├── datos/imagenes/             # imágenes guardadas por el ingestor (no se suben a Git)
└── vision_camara/
    ├── ingestor_imagenes.py    # nodo IngestorImagenes (requisito 2)
    ├── cargador_calibracion.py # clase CargadorCalibracion (lee calibracion.yaml)
    └── corrector_imagenes.py   # nodo CorrectorImagenes (requisito 4)
```

## Compilar

Dentro del contenedor:

```bash
cd ~/ros_workspace
colcon build --packages-select vision_camara
source install/setup.bash
```

## 1. Publicador de imágenes (`usb_cam`)

```bash
ros2 launch vision_camara usb_cam.launch.py
```

Publica `/image_raw` y `/camera_info` (esta última con los parámetros de
`calibracion.yaml`, indicados en `camera_info_url`). Para ver las imágenes:

```bash
ros2 run rqt_image_view rqt_image_view /image_raw
```

## 2. Ingesta de 10 imágenes distintas

Con la cámara publicando, en otra terminal:

```bash
ros2 run vision_camara ingestor_imagenes
```

El nodo guarda `imagen_01.png` … `imagen_10.png` en `datos/imagenes/` y se
detiene solo. Una imagen solo se guarda si:

- han pasado al menos 0,5 s desde la anterior guardada, y
- su diferencia media con la última guardada (en una miniatura en gris de
  64x64) supera el umbral, para descartar imágenes repetidas en las que solo
  cambia el ruido del sensor.

Parámetros: `topic_imagen` (por defecto `/image_raw`), `umbral_diferencia`
(por defecto 8.0) y `carpeta_salida`.

## 3. Calibración de la cámara (`camera_calibration`)

Se usó un tablero de ajedrez de 8x8 casillas de 3 cm, es decir, **7x7
esquinas interiores** (`--size`) y **0,030 m** de lado (`--square`). Con la
cámara publicando en `/image_raw`:

```bash
ros2 run camera_calibration cameracalibrator \
  --size 7x7 --square 0.030 --no-service-check \
  --ros-args -r image:=/image_raw
```

(`--no-service-check` evita esperar al servicio `set_camera_info`: el
resultado se guarda con **SAVE** en vez de enviarlo a la cámara con COMMIT.)

Se mueve el tablero por toda la imagen (centro, bordes y esquinas, cerca y
lejos, inclinado) hasta que se activa **CALIBRATE**, y después **SAVE**, que
deja las imágenes y el resultado en `/tmp/calibrationdata.tar.gz`.

### Ajuste final con `tarfile_calibration`

La cámara usada tiene un campo de visión estrecho (focal de unos 1290 px,
unos 27° en horizontal) y muy poca distorsión. Con tan poco ángulo, las
imágenes apenas permiten estimar el centro óptico: la calibración libre lo
situaba en (398, 416), lejos del centro de la imagen, y fijarlo en el centro
apenas cambiaba el error de reproyección (1,32 px frente a 1,35 px). Por eso
se recalculó con las mismas 28 imágenes, usando la herramienta del mismo
paquete, fijando el centro óptico y anulando la distorsión tangencial:

```bash
ros2 run camera_calibration tarfile_calibration /tmp/calibrationdata.tar.gz \
  --mono --size 7x7 --square 0.030 --fix-principal-point --zero-tangent-dist
```

Los valores que imprime se copiaron en `config/calibracion.yaml`:

| Parámetro | Valor |
| --- | --- |
| fx, fy | 1286,3 px, 1298,5 px |
| cx, cy | 319,5 px, 239,5 px (centro de la imagen) |
| k1, k2 | −0,374, 0,019 |
| p1, p2, k3 | 0 |

## 4. Aplicación de la calibración (OpenCV + `cv_bridge`)

```bash
ros2 launch vision_camara camara_corregida.launch.py
ros2 run rqt_image_view rqt_image_view /image_rectificada
```

El nodo `corrector_imagenes`:

1. Convierte cada `sensor_msgs/Image` a una imagen de OpenCV con
   `cv_bridge` (`imgmsg_to_cv2`).
2. Con la primera imagen calcula los mapas de corrección
   (`getOptimalNewCameraMatrix` + `initUndistortRectifyMap`) a partir de la
   matriz intrínseca y los coeficientes de distorsión de `calibracion.yaml`.
3. Corrige cada imagen con `cv2.remap` y la publica en `/image_rectificada`
   (de nuevo con `cv_bridge`, conservando la cabecera original).

Parámetros: `topic_imagen`, `topic_salida`, `ruta_calibracion` y `alpha`
(0 recorta los bordes negros de la corrección; 1, por defecto, conserva toda
la imagen).

## Comprobaciones

```bash
colcon test --packages-select vision_camara && colcon test-result --verbose
rqt_graph   # usb_cam -> /image_raw -> ingestor_imagenes / corrector_imagenes
```
