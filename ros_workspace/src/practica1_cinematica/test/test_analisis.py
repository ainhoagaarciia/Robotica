"""Pruebas de lectura de CSV y análisis de trayectorias (no necesitan ROS)."""

from practica1_cinematica.almacenamiento import (
    guardar_csv,
    leer_csv,
    MuestraArticular,
    ultimos_csv_por_trayectoria,
)
from practica1_cinematica.analizar_trayectorias import (
    agrupar_por_articulacion,
    media_movil,
    resumir,
)
import pytest


def _muestra(tiempo: float, articulacion: str, posicion: float,
             velocidad: float | None, aceleracion: float | None) -> MuestraArticular:
    return {
        'trayectoria': 'lineal',
        'tiempo_s': tiempo,
        'fuente_tiempo': 'joint_states.header.stamp',
        'articulacion': articulacion,
        'posicion_rad': posicion,
        'velocidad_rad_s': velocidad,
        'aceleracion_rad_s2': aceleracion,
    }


def test_guardar_y_leer_csv_conserva_los_valores(tmp_path):
    muestras = [
        _muestra(10.0, 'elbow_joint', 0.1, 0.2, None),
        _muestra(10.1, 'elbow_joint', 0.12, -0.3, 1.5),
    ]
    ruta = guardar_csv('lineal', muestras, tmp_path)
    assert ruta.name.endswith('_lineal.csv')
    assert leer_csv(ruta) == muestras


def test_ultimos_csv_por_trayectoria_elige_el_mas_reciente(tmp_path):
    for nombre in ('20261101_100000_000000_joint.csv',
                   '20261102_100000_000000_joint.csv',
                   '20261101_100000_000000_circular.csv'):
        (tmp_path / nombre).write_text('')
    ultimos = ultimos_csv_por_trayectoria(tmp_path)
    assert ultimos['joint'].name.startswith('20261102')
    assert set(ultimos) == {'joint', 'circular'}


def test_resumen_por_articulacion():
    muestras = [
        _muestra(5.0, 'a', 0.0, 0.1, None),
        _muestra(5.5, 'a', 0.3, -0.4, 2.0),
        _muestra(6.0, 'a', 0.2, 0.0, -3.0),
        _muestra(5.0, 'b', 1.0, None, None),
    ]
    series = agrupar_por_articulacion(muestras)
    assert series['a'].tiempos_s == pytest.approx([0.0, 0.5, 1.0])
    resumen = resumir(series['a'])
    assert resumen.numero_muestras == 3
    assert resumen.duracion_s == pytest.approx(1.0)
    assert resumen.recorrido_rad == pytest.approx(0.3)
    assert resumen.velocidad_max_rad_s == pytest.approx(0.4)
    assert resumen.aceleracion_max_rad_s2 == pytest.approx(3.0)
    assert resumir(series['b']).velocidad_max_rad_s == 0.0


def test_media_movil_ignora_huecos():
    assert media_movil([None, 1.0, 3.0, None], 3) == pytest.approx([1.0, 2.0, 2.0, 3.0])
    assert media_movil([None, None], 3) == [None, None]
    with pytest.raises(ValueError):
        media_movil([1.0], 0)
