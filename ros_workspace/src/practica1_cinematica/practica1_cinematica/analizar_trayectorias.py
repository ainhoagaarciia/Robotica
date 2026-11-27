#!/usr/bin/env python3

"""
Análisis de los CSV generados por ``capturar_trayectorias``.

Para la última captura de cada trayectoria imprime un resumen por articulación
(duración, recorrido, velocidad y aceleración máximas) y guarda una gráfica
con la evolución temporal de posición, velocidad y aceleración.

No necesita ROS en marcha: solo lee los ficheros de ``datos_trayectorias``.
"""

import argparse
from dataclasses import dataclass
from pathlib import Path

from practica1_cinematica.almacenamiento import (
    CARPETA_DATOS,
    leer_csv,
    MuestraArticular,
    ultimos_csv_por_trayectoria,
)

NOMBRE_CARPETA_GRAFICAS = 'graficas'
# La aceleración por diferencias finitas amplifica el ruido de la velocidad;
# una media móvil de pocas muestras deja ver la tendencia sin desfasarla mucho.
VENTANA_SUAVIZADO = 9
RESOLUCION_GRAFICA_DPI = 120
TAMANO_FIGURA_PULGADAS = (10.0, 8.0)


@dataclass(frozen=True)
class SerieArticular:
    """Evolución temporal de una articulación, con el tiempo relativo al inicio."""

    tiempos_s: list[float]
    posiciones_rad: list[float]
    velocidades_rad_s: list[float | None]
    aceleraciones_rad_s2: list[float | None]


@dataclass(frozen=True)
class ResumenArticular:
    """Indicadores principales de una articulación durante una trayectoria."""

    numero_muestras: int
    duracion_s: float
    recorrido_rad: float
    velocidad_max_rad_s: float
    aceleracion_max_rad_s2: float


def agrupar_por_articulacion(muestras: list[MuestraArticular]) -> dict[str, SerieArticular]:
    """Separa las filas del CSV en una serie temporal por articulación."""
    if not muestras:
        return {}
    tiempo_inicial = min(muestra['tiempo_s'] for muestra in muestras)
    columnas: dict[str, tuple[list, list, list, list]] = {}
    for muestra in sorted(muestras, key=lambda fila: fila['tiempo_s']):
        tiempos, posiciones, velocidades, aceleraciones = columnas.setdefault(
            muestra['articulacion'], ([], [], [], []))
        tiempos.append(muestra['tiempo_s'] - tiempo_inicial)
        posiciones.append(muestra['posicion_rad'])
        velocidades.append(muestra['velocidad_rad_s'])
        aceleraciones.append(muestra['aceleracion_rad_s2'])
    return {nombre: SerieArticular(*valores) for nombre, valores in columnas.items()}


def _maximo_absoluto(valores: list[float | None]) -> float:
    """Máximo en valor absoluto ignorando los huecos (``None``)."""
    conocidos = [abs(valor) for valor in valores if valor is not None]
    return max(conocidos, default=0.0)


def resumir(serie: SerieArticular) -> ResumenArticular:
    """Calcula los indicadores de una serie articular."""
    return ResumenArticular(
        numero_muestras=len(serie.tiempos_s),
        duracion_s=serie.tiempos_s[-1] - serie.tiempos_s[0] if serie.tiempos_s else 0.0,
        recorrido_rad=(
            max(serie.posiciones_rad) - min(serie.posiciones_rad)
            if serie.posiciones_rad else 0.0
        ),
        velocidad_max_rad_s=_maximo_absoluto(serie.velocidades_rad_s),
        aceleracion_max_rad_s2=_maximo_absoluto(serie.aceleraciones_rad_s2),
    )


def media_movil(valores: list[float | None], ventana: int) -> list[float | None]:
    """
    Suaviza una serie con una media móvil centrada.

    Los ``None`` se ignoran dentro de cada ventana; si una ventana no tiene
    ningún valor conocido, el resultado en ese punto también es ``None``.
    """
    if ventana < 1:
        raise ValueError('La ventana de la media móvil debe ser al menos 1.')
    radio = ventana // 2
    suavizados: list[float | None] = []
    for indice in range(len(valores)):
        vecinos = [
            valor
            for valor in valores[max(0, indice - radio):indice + radio + 1]
            if valor is not None
        ]
        suavizados.append(sum(vecinos) / len(vecinos) if vecinos else None)
    return suavizados


def imprimir_resumen(nombre_trayectoria: str, series: dict[str, SerieArticular]) -> None:
    """Muestra por consola una tabla con el resumen de cada articulación."""
    print(f'\nTrayectoria «{nombre_trayectoria}»')
    print(f'{"articulacion":<22}{"muestras":>9}{"duracion_s":>12}'
          f'{"recorrido_rad":>15}{"|v|max_rad_s":>14}{"|a|max_rad_s2":>15}')
    for nombre, serie in series.items():
        resumen = resumir(serie)
        print(f'{nombre:<22}{resumen.numero_muestras:>9}{resumen.duracion_s:>12.3f}'
              f'{resumen.recorrido_rad:>15.4f}{resumen.velocidad_max_rad_s:>14.4f}'
              f'{resumen.aceleracion_max_rad_s2:>15.4f}')


def guardar_grafica(
    nombre_trayectoria: str,
    series: dict[str, SerieArticular],
    ruta_png: Path,
) -> None:
    """Dibuja posición, velocidad y aceleración frente al tiempo en tres paneles."""
    # Importación diferida: el resumen por consola funciona sin matplotlib.
    import matplotlib
    matplotlib.use('Agg')  # Sin ventana: también funciona en el contenedor sin pantalla.
    import matplotlib.pyplot as plt

    figura, (eje_pos, eje_vel, eje_acc) = plt.subplots(
        3, 1, sharex=True, figsize=TAMANO_FIGURA_PULGADAS)
    for nombre, serie in series.items():
        eje_pos.plot(serie.tiempos_s, serie.posiciones_rad, label=nombre)
        eje_vel.plot(serie.tiempos_s, serie.velocidades_rad_s, label=nombre)
        eje_acc.plot(
            serie.tiempos_s,
            media_movil(serie.aceleraciones_rad_s2, VENTANA_SUAVIZADO),
            label=nombre,
        )
    eje_pos.set_ylabel('posición [rad]')
    eje_vel.set_ylabel('velocidad [rad/s]')
    eje_acc.set_ylabel(f'aceleración [rad/s²]\n(media móvil {VENTANA_SUAVIZADO})')
    eje_acc.set_xlabel('tiempo desde el inicio del movimiento [s]')
    for eje in (eje_pos, eje_vel, eje_acc):
        eje.grid(True, alpha=0.3)
    eje_pos.legend(loc='upper right', fontsize='small', ncol=2)
    figura.suptitle(f'Trayectoria «{nombre_trayectoria}»')
    figura.tight_layout()
    ruta_png.parent.mkdir(parents=True, exist_ok=True)
    figura.savefig(ruta_png, dpi=RESOLUCION_GRAFICA_DPI)
    plt.close(figura)


def main(args: list[str] | None = None) -> None:
    """Analiza la última captura de cada trayectoria de la carpeta indicada."""
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument(
        '--carpeta', type=Path, default=CARPETA_DATOS,
        help=f'carpeta con los CSV (por defecto {CARPETA_DATOS})')
    parser.add_argument(
        '--sin-graficas', action='store_true',
        help='solo imprime el resumen, sin generar los PNG')
    opciones = parser.parse_args(args)

    ficheros = ultimos_csv_por_trayectoria(opciones.carpeta)
    if not ficheros:
        raise SystemExit(f'No hay CSV en {opciones.carpeta}. Ejecuta antes capturar_trayectorias.')
    for nombre_trayectoria, ruta_csv in ficheros.items():
        series = agrupar_por_articulacion(leer_csv(ruta_csv))
        imprimir_resumen(nombre_trayectoria, series)
        if not opciones.sin_graficas:
            ruta_png = opciones.carpeta / NOMBRE_CARPETA_GRAFICAS / f'{ruta_csv.stem}.png'
            guardar_grafica(nombre_trayectoria, series, ruta_png)
            print(f'Gráfica guardada: {ruta_png}')


if __name__ == '__main__':
    main()
