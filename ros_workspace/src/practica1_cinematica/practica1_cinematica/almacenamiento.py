"""Lectura y escritura de los CSV de muestras articulares (sin dependencias de ROS)."""

import csv
from datetime import datetime
from pathlib import Path
from typing import TypedDict

# Carpeta del espacio de trabajo dentro del contenedor (/home/laboratorio/...).
CARPETA_DATOS = Path.home() / 'ros_workspace' / 'datos_trayectorias'
FORMATO_MARCA_TIEMPO = '%Y%m%d_%H%M%S_%f'
COLUMNAS_CSV = [
    'trayectoria',
    'tiempo_s',
    'fuente_tiempo',
    'articulacion',
    'posicion_rad',
    'velocidad_rad_s',
    'aceleracion_rad_s2',
]


class MuestraArticular(TypedDict):
    """Fila de datos capturada para una articulacion y una marca temporal."""

    trayectoria: str
    tiempo_s: float
    fuente_tiempo: str
    articulacion: str
    posicion_rad: float
    velocidad_rad_s: float | None
    aceleracion_rad_s2: float | None


def guardar_csv(
    nombre_trayectoria: str,
    muestras: list[MuestraArticular],
    carpeta: Path = CARPETA_DATOS,
) -> Path:
    """Escribe las muestras de una trayectoria en un CSV propio y devuelve su ruta."""
    carpeta.mkdir(parents=True, exist_ok=True)
    marca_tiempo = datetime.now().strftime(FORMATO_MARCA_TIEMPO)
    ruta = carpeta / f'{marca_tiempo}_{nombre_trayectoria}.csv'
    with ruta.open('w', newline='', encoding='utf-8') as archivo:
        escritor = csv.DictWriter(archivo, fieldnames=COLUMNAS_CSV)
        escritor.writeheader()
        escritor.writerows(muestras)
    return ruta


def _a_float_opcional(valor: str) -> float | None:
    """Convierte una celda del CSV en float; las celdas vacías son ``None``."""
    return float(valor) if valor != '' else None


def leer_csv(ruta: Path) -> list[MuestraArticular]:
    """Lee un CSV generado por :func:`guardar_csv`."""
    with ruta.open(newline='', encoding='utf-8') as archivo:
        return [
            {
                'trayectoria': fila['trayectoria'],
                'tiempo_s': float(fila['tiempo_s']),
                'fuente_tiempo': fila['fuente_tiempo'],
                'articulacion': fila['articulacion'],
                'posicion_rad': float(fila['posicion_rad']),
                'velocidad_rad_s': _a_float_opcional(fila['velocidad_rad_s']),
                'aceleracion_rad_s2': _a_float_opcional(fila['aceleracion_rad_s2']),
            }
            for fila in csv.DictReader(archivo)
        ]


def ultimos_csv_por_trayectoria(carpeta: Path = CARPETA_DATOS) -> dict[str, Path]:
    """
    Devuelve el CSV más reciente de cada trayectoria de la carpeta.

    El nombre de cada fichero empieza por la marca de tiempo, así que el orden
    alfabético coincide con el cronológico.
    """
    ultimos: dict[str, Path] = {}
    for ruta in sorted(carpeta.glob('*.csv')):
        nombre_trayectoria = ruta.stem.rsplit('_', 1)[-1]
        ultimos[nombre_trayectoria] = ruta
    return ultimos
