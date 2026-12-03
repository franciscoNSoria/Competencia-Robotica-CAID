"""Pruebas del detector del canasto (canasto.py) con imágenes sintéticas."""
from caid_vision.canasto import detectar_canasto
import cv2
import numpy as np
import pytest

AZUL, VERDE, ROJO = (140, 50, 40), (50, 140, 50), (40, 40, 170)     # BGR


def escena(colores, x0=150, ancho=72, separacion=0, alto=60, y0=250):
    img = np.full((480, 640, 3), 170, np.uint8)
    for i, col in enumerate(colores):
        x = x0 + i * (ancho + separacion)
        cv2.rectangle(img, (x, y0), (x + ancho - 1, y0 + alto - 1), col, -1)
    return img


def test_canasto_de_frente():
    d = detectar_canasto(escena([AZUL, VERDE, ROJO]), 685.0)
    assert d is not None
    assert d['caja'] == (150, 250, 216, 60)
    assert d['centro'] == pytest.approx(150 + 72 + 36)          # el centro de la verde
    assert d['distancia'] == pytest.approx(685.0 * 0.093 / 60)  # ~1,06 m
    assert d['error'] == pytest.approx(258 / 640 - 0.5)


def test_canasto_visto_del_otro_lado():
    assert detectar_canasto(escena([ROJO, VERDE, AZUL]), 685.0) is not None


def test_cubos_sueltos_no_son_canasto():
    assert detectar_canasto(escena([AZUL, VERDE, ROJO], separacion=30), 685.0) is None


def test_hace_falta_un_color_a_cada_lado_del_verde():
    assert detectar_canasto(escena([AZUL, VERDE]), 685.0) is None
    assert detectar_canasto(escena([AZUL, ROJO, VERDE]), 685.0) is None


def test_alturas_distintas_no_son_canasto():
    img = escena([AZUL, VERDE, ROJO])
    cv2.rectangle(img, (150 + 72, 250), (150 + 143, 309), (170, 170, 170), -1)
    cv2.rectangle(img, (150 + 72, 250), (150 + 143, 270), VERDE, -1)   # verde de 21 px
    assert detectar_canasto(img, 685.0) is None


def test_juntas_entre_tablas_no_lo_cortan():
    img = escena([AZUL, VERDE, ROJO])
    for y in (270, 290):                       # líneas oscuras entre las tablas
        img[y:y + 2, 150:366] = (30, 30, 30)
    d = detectar_canasto(img, 685.0)
    assert d is not None and d['caja'][3] == 60
