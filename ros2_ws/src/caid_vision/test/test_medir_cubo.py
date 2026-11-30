"""Distancia a los cubos por el alto de su caja (validador.medir_cubo)."""
from caid_vision.validador import CUBO_LADO_M, medir_cubo, medir_flecha
import pytest


def test_cubo_a_32_cm():
    fx = 554.0
    alto = fx * CUBO_LADO_M / 0.32          # ~35 px
    assert medir_cubo({'caja': (0, 0, 50, alto)}, fx) == pytest.approx(0.32)


def test_el_ancho_no_importa():
    # Girado 45° se ve 1,41 veces más ancho: la distancia no cambia
    a = medir_cubo({'caja': (0, 0, 35, 35)}, 554.0)
    b = medir_cubo({'caja': (0, 0, 49, 35)}, 554.0)
    assert a == b


def test_caja_vacia():
    assert medir_cubo({'caja': (0, 0, 10, 0)}, 554.0) is None


def _flecha(caja=None, angulo=0.0):
    f = {'punta': (200, 100), 'cuello': (180, 100), 'cola': (100, 100),
         'hombros': [(180, 80), (180, 120)], 'angulo': angulo}
    if caja:
        f['caja'] = caja
    return f


def test_flecha_de_yolo_usa_el_alto_de_la_caja():
    # Medido: a 30 cm la caja de una punta de 29 mm mide 64 px de alto (fx 685)
    d, _, _ = medir_flecha(_flecha(caja=(100, 70, 110, 64)), 685.0, 0.029)
    assert d == pytest.approx(0.31, abs=0.01)


def test_flecha_inclinada_o_sin_caja_usa_los_hombros():
    a = medir_flecha(_flecha(caja=(100, 70, 110, 64), angulo=60.0), 500.0)[0]
    b = medir_flecha(_flecha(), 500.0)[0]
    assert a == b == pytest.approx(500.0 * 0.029 / 40)
