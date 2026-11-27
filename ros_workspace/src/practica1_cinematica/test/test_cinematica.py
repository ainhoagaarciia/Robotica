"""Pruebas del cálculo de velocidad y aceleración (no necesitan ROS)."""

import math
import random

from practica1_cinematica.cinematica import (
    EstadoArticular,
    EstimadorCinematico,
    hay_movimiento,
)
import pytest

VENTANA_S = 0.1
PERIODO_S = 0.002  # 500 Hz, como /joint_states en la simulación.
UMBRAL_VELOCIDAD = 0.001


def _alimentar(estimador, tiempos, posicion):
    """Pasa al estimador las posiciones ``posicion(t)`` y devuelve los resultados."""
    return [estimador.actualizar(t, posicion(t)) for t in tiempos]


def test_ventana_no_positiva_es_un_error():
    with pytest.raises(ValueError):
        EstimadorCinematico(0.0)


def test_sin_muestras_suficientes_usa_la_velocidad_medida():
    estimador = EstimadorCinematico(VENTANA_S)
    assert estimador.actualizar(0.0, 1.0) == (None, None)
    assert estimador.actualizar(PERIODO_S, 1.0, 0.25) == (0.25, None)


def test_robot_parado_da_velocidad_y_aceleracion_nulas():
    tiempos = [i * PERIODO_S for i in range(20)]
    velocidad, aceleracion = _alimentar(EstimadorCinematico(VENTANA_S), tiempos, lambda t: 0.7)[-1]
    assert velocidad == pytest.approx(0.0, abs=1e-9)
    assert aceleracion == pytest.approx(0.0, abs=1e-6)


def test_movimiento_uniformemente_acelerado_es_exacto():
    v0, a = 0.3, 2.0
    tiempos = [i * PERIODO_S for i in range(100)]
    resultados = _alimentar(
        EstimadorCinematico(VENTANA_S), tiempos, lambda t: v0 * t + 0.5 * a * t ** 2)
    for t, (velocidad, aceleracion) in list(zip(tiempos, resultados))[2:]:
        assert velocidad == pytest.approx(v0 + a * t, abs=1e-6)
        assert aceleracion == pytest.approx(a, abs=1e-4)


def test_filtra_el_ruido_de_las_marcas_de_tiempo():
    """Con jitter de ±0,2 ms el resultado sigue cerca del valor real."""
    generador = random.Random(0)
    velocidad_real = -0.314
    estimador = EstimadorCinematico(VENTANA_S)
    resultado = (None, None)
    for i in range(300):
        tiempo_real = i * PERIODO_S
        tiempo_con_jitter = tiempo_real + generador.uniform(-2e-4, 2e-4)
        resultado = estimador.actualizar(tiempo_con_jitter, velocidad_real * tiempo_real)
    velocidad, aceleracion = resultado
    assert velocidad == pytest.approx(velocidad_real, abs=0.01)
    assert abs(aceleracion) < 0.5


def test_sigue_un_movimiento_sinusoidal():
    """Movimiento suave del orden del robot (0,25 Hz, hasta ~0,8 rad/s)."""
    amplitud, omega = 0.5, 2.0 * math.pi * 0.25
    tiempos = [i * PERIODO_S for i in range(1000)]
    resultados = _alimentar(
        EstimadorCinematico(VENTANA_S), tiempos, lambda t: amplitud * math.sin(omega * t))
    for t, (velocidad, aceleracion) in list(zip(tiempos, resultados))[100::100]:
        assert velocidad == pytest.approx(amplitud * omega * math.cos(omega * t), abs=0.01)
        assert aceleracion == pytest.approx(-amplitud * omega ** 2 * math.sin(omega * t), abs=0.1)


def test_descarta_muestras_repetidas_o_desordenadas():
    estimador = EstimadorCinematico(VENTANA_S)
    tiempos = [i * PERIODO_S for i in range(10)]
    ultimo = _alimentar(estimador, tiempos, lambda t: 2.0 * t)[-1]
    assert estimador.actualizar(tiempos[-1], 99.0) == ultimo
    assert estimador.actualizar(tiempos[0], 99.0) == ultimo


def test_la_ventana_olvida_el_movimiento_antiguo():
    """Tras un tramo parado más largo que la ventana no queda rastro del anterior."""
    estimador = EstimadorCinematico(VENTANA_S)
    for i in range(50):
        estimador.actualizar(i * PERIODO_S, 1.0 * i * PERIODO_S)
    posicion_final = 49 * PERIODO_S
    resultado = (None, None)
    for i in range(50, 150):
        resultado = estimador.actualizar(i * PERIODO_S, posicion_final)
    assert resultado[0] == pytest.approx(0.0, abs=1e-9)
    assert resultado[1] == pytest.approx(0.0, abs=1e-6)


def test_hay_movimiento_respeta_el_umbral():
    parado = EstadoArticular('a', 0.0, UMBRAL_VELOCIDAD / 2, None)
    sin_dato = EstadoArticular('b', 0.0, None, None)
    moviendose = EstadoArticular('c', 0.0, -UMBRAL_VELOCIDAD * 2, None)
    assert not hay_movimiento([parado, sin_dato], UMBRAL_VELOCIDAD)
    assert hay_movimiento([parado, moviendose], UMBRAL_VELOCIDAD)
