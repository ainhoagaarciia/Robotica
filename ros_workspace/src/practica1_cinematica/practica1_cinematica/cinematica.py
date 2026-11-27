"""
Cálculo de velocidad y aceleración articular a partir de muestras sucesivas.

Este módulo no depende de ROS, de modo que la lógica numérica se puede probar
con pytest sin lanzar la simulación.
"""

from collections import deque
from dataclasses import dataclass

# Mínimo de muestras para ajustar una parábola (tres coeficientes).
MUESTRAS_MINIMAS_AJUSTE = 3
# Por debajo de este determinante las ecuaciones normales están mal
# condicionadas (p. ej. todas las muestras con la misma marca de tiempo).
DETERMINANTE_MINIMO = 1e-30


@dataclass(frozen=True)
class EstadoArticular:
    """Estado cinemático de una articulación en un instante de tiempo."""

    nombre: str
    posicion_rad: float
    velocidad_rad_s: float | None
    aceleracion_rad_s2: float | None

    def en_movimiento(self, umbral_velocidad_rad_s: float) -> bool:
        """Indica si la velocidad conocida supera el umbral de movimiento."""
        return (
            self.velocidad_rad_s is not None
            and abs(self.velocidad_rad_s) > umbral_velocidad_rad_s
        )


class EstimadorCinematico:
    """
    Estima la velocidad y la aceleración de una articulación.

    Derivar muestra a muestra no funciona bien: ``/joint_states`` llega a unos
    500 Hz y sus marcas de tiempo tienen variaciones de décimas de milisegundo,
    así que ``Δposición / Δtiempo`` oscila mucho y su derivada (la aceleración)
    es casi solo ruido.

    En su lugar se ajusta por mínimos cuadrados una parábola
    ``p(u) = c0 + c1·u + c2·u²`` a las posiciones de la última ventana de
    tiempo, con ``u`` = tiempo relativo a la muestra actual. En ``u = 0`` la
    velocidad es ``c1`` y la aceleración ``2·c2``. Es un filtro de
    Savitzky-Golay causal que admite muestreo no uniforme: promedia el ruido
    de la ventana y, para un movimiento uniformemente acelerado, es exacto.
    """

    def __init__(self, ventana_s: float) -> None:
        """Guarda la duración de la ventana de ajuste en segundos."""
        if ventana_s <= 0:
            raise ValueError('La ventana de ajuste debe ser positiva.')
        self._ventana_s = ventana_s
        self._historial: deque[tuple[float, float]] = deque()
        self._ultimo_resultado: tuple[float | None, float | None] = (None, None)

    def actualizar(
        self,
        tiempo_s: float,
        posicion_rad: float,
        velocidad_medida_rad_s: float | None = None,
    ) -> tuple[float | None, float | None]:
        """
        Incorpora una muestra y devuelve ``(velocidad, aceleracion)``.

        ``velocidad_medida_rad_s`` (la de ``JointState.velocity``) solo se usa
        mientras no hay muestras suficientes para el ajuste. Cualquiera de los
        dos valores devueltos puede ser ``None`` si aún no se puede calcular.
        """
        if self._historial and tiempo_s <= self._historial[-1][0]:
            # Muestra repetida o desordenada: no aporta información nueva.
            return self._ultimo_resultado
        self._historial.append((tiempo_s, posicion_rad))
        while tiempo_s - self._historial[0][0] > self._ventana_s:
            self._historial.popleft()

        coeficientes = self._ajustar_parabola(tiempo_s)
        if coeficientes is None:
            self._ultimo_resultado = (velocidad_medida_rad_s, None)
        else:
            _, pendiente, curvatura = coeficientes
            self._ultimo_resultado = (pendiente, 2.0 * curvatura)
        return self._ultimo_resultado

    def _ajustar_parabola(self, tiempo_actual_s: float) -> tuple[float, float, float] | None:
        """
        Resuelve las ecuaciones normales del ajuste cuadrático por mínimos cuadrados.

        Devuelve ``(c0, c1, c2)`` o ``None`` si hay pocas muestras o el sistema
        es singular. El tiempo se centra en la muestra actual para que los
        valores de ``u`` sean pequeños y el sistema esté bien condicionado.
        """
        if len(self._historial) < MUESTRAS_MINIMAS_AJUSTE:
            return None
        # s[k] = Σ u^k  y  t[k] = Σ p·u^k, con u el tiempo relativo.
        s = [0.0] * 5
        t = [0.0] * 3
        for tiempo, posicion in self._historial:
            u = tiempo - tiempo_actual_s
            potencia = 1.0
            for k in range(5):
                s[k] += potencia
                if k < 3:
                    t[k] += posicion * potencia
                potencia *= u
        matriz = [
            [s[0], s[1], s[2]],
            [s[1], s[2], s[3]],
            [s[2], s[3], s[4]],
        ]
        return _resolver_3x3(matriz, t)


def _determinante_3x3(m: list[list[float]]) -> float:
    """Determinante de una matriz 3x3 por la regla de Sarrus."""
    return (
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    )


def _resolver_3x3(
    matriz: list[list[float]],
    independiente: list[float],
) -> tuple[float, float, float] | None:
    """Resuelve un sistema 3x3 por la regla de Cramer; ``None`` si es singular."""
    determinante = _determinante_3x3(matriz)
    if abs(determinante) < DETERMINANTE_MINIMO:
        return None
    soluciones = []
    for columna in range(3):
        sustituida = [fila.copy() for fila in matriz]
        for fila in range(3):
            sustituida[fila][columna] = independiente[fila]
        soluciones.append(_determinante_3x3(sustituida) / determinante)
    return soluciones[0], soluciones[1], soluciones[2]


def hay_movimiento(estados: list[EstadoArticular], umbral_velocidad_rad_s: float) -> bool:
    """Devuelve ``True`` si al menos una articulación se está moviendo."""
    return any(estado.en_movimiento(umbral_velocidad_rad_s) for estado in estados)
