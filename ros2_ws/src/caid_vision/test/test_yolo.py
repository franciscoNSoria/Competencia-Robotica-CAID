"""
Pruebas de yolo.py sin el modelo.

La decodificación con una salida armada a mano y combinar() con una flecha y un cubo dibujados.
"""
import math

from caid_vision import yolo
from caid_vision.detector import detectar
from caid_vision.validador import medir_flecha
import cv2
import numpy as np


def _salida(dets, n=50):
    """Salida cruda (1, 16, n) con las detecciones dadas en coordenadas de 640x640."""
    s = np.zeros((1, 16, n), np.float32)
    for i, (cx, cy, w, h, clase, conf, kps) in enumerate(dets):
        s[0, 0:4, i] = (cx, cy, w, h)
        s[0, 4 + clase, i] = conf
        for k, (u, v) in enumerate(kps):
            s[0, 10 + 3 * k:13 + 3 * k, i] = (u, v, 0.9)
    return s


def test_letterbox_640x480():
    img = np.zeros((480, 640, 3), np.uint8)
    lb, r, pad = yolo.letterbox(img)
    assert lb.shape == (640, 640, 3)
    assert r == 1.0 and pad == (0, 80)


def test_decodificar_vuelve_a_la_imagen_original():
    # Imagen 640x480: letterbox con r=1 y 80 px de relleno arriba
    s = _salida([(320, 320, 100, 60, 4, 0.9, [(300, 330), (340, 310)]),   # cubo_rojo
                 (322, 321, 98, 62, 4, 0.6, [(300, 330), (340, 310)]),    # duplicado (NMS)
                 (100, 200, 40, 40, 0, 0.3, [(0, 0), (0, 0)])])           # bajo el umbral
    d = yolo.decodificar(s, 1.0, (0, 80), 0.5, (480, 640, 3))
    assert len(d) == 1
    assert (d[0]['tipo'], d[0]['color']) == ('cubo', 'rojo')
    assert d[0]['caja'] == (270, 210, 100, 60)
    assert d[0]['kps'][0][:2] == (300.0, 250.0)


def _escena():
    """Fondo gris con una flecha roja hacia la derecha y un cubo verde."""
    img = np.full((480, 640, 3), 128, np.uint8)
    flecha = np.array([[100, 230], [180, 230], [180, 210], [220, 240], [180, 270], [180, 250],
                       [100, 250]], np.int32)
    cv2.fillPoly(img, [flecha], (0, 0, 220))
    cv2.rectangle(img, (400, 200), (460, 260), (0, 200, 0), -1)
    return img


def test_combinar_mide_la_flecha_y_el_cubo():
    img = _escena()
    dets = [{'tipo': 'flecha', 'color': 'rojo', 'conf': 0.9, 'caja': (98, 208, 124, 64),
             'kps': [(220, 240, 0.9), (100, 240, 0.9)]},
            {'tipo': 'cubo', 'color': 'verde', 'conf': 0.8, 'caja': (400, 200, 61, 61),
             'kps': [(0, 0, 0), (0, 0, 0)]}]
    det = yolo.combinar(img, detectar(img), dets)
    assert len(det['flechas']) == 1 and len(det['cubos']) == 1
    f = det['flechas'][0]
    assert f['color'] == 'rojo' and math.cos(math.radians(f['angulo'])) > 0.9   # derecha
    assert len(f['hombros']) == 2
    assert medir_flecha(f, 500.0)[0] is not None      # tiene hombros: se puede medir
    c = det['cubos'][0]
    assert c['color'] == 'verde' and 3000 < c['area'] < 3800


def test_combinar_descarta_lo_que_yolo_no_confirma():
    img = _escena()
    det = yolo.combinar(img, detectar(img), [])
    assert det['flechas'] == [] and det['cubos'] == []


def test_flecha_sin_contorno_usa_los_keypoints():
    # Una barra roja: es del color, pero no tiene forma de flecha medible
    img = np.full((480, 640, 3), 128, np.uint8)
    cv2.line(img, (100, 220), (200, 220), (0, 0, 220), 6)
    dets = [{'tipo': 'flecha', 'color': 'rojo', 'conf': 0.7, 'caja': (100, 200, 100, 40),
             'kps': [(100, 220, 0.9), (200, 220, 0.9)]}]
    f = yolo.combinar(img, detectar(img), dets, punta_kp=0)['flechas'][0]
    assert f['punta'] == (100, 220) and f['hombros'] == []
    assert math.cos(math.radians(f['angulo'])) < -0.9  # izquierda
    assert medir_flecha(f, 500.0) == (None, None, None)


def test_flecha_fuera_del_rango_de_color_se_mide_por_contraste():
    # Azul muy oscuro (V ~ 30): el rango de color no la agarra, pero se distingue de la pared
    img = np.full((480, 640, 3), (170, 190, 200), np.uint8)
    flecha = np.array([[100, 230], [180, 230], [180, 210], [220, 240], [180, 270], [180, 250],
                       [100, 250]], np.int32)
    cv2.fillPoly(img, [flecha], (30, 10, 5))
    dets = [{'tipo': 'flecha', 'color': 'azul', 'conf': 0.6, 'caja': (98, 208, 124, 64),
             'kps': [(220, 240, 0.9), (100, 240, 0.9)]}]
    f = yolo.combinar(img, detectar(img), dets)['flechas'][0]
    assert f['medida'] == 'contraste' and len(f['hombros']) == 2
    assert math.cos(math.radians(f['angulo'])) > 0.9   # derecha
    assert medir_flecha(f, 500.0)[0] is not None


def test_flecha_gris_que_yolo_toma_por_azul_se_descarta():
    # Gris azulado oscuro (croma ~12): la forma se mide por contraste, pero no es de color
    img = np.full((480, 640, 3), (170, 190, 200), np.uint8)
    flecha = np.array([[100, 230], [180, 230], [180, 210], [220, 240], [180, 270], [180, 250],
                       [100, 250]], np.int32)
    cv2.fillPoly(img, [flecha], (110, 100, 98))
    dets = [{'tipo': 'flecha', 'color': 'azul', 'conf': 0.6, 'caja': (98, 208, 124, 64),
             'kps': [(220, 240, 0.9), (100, 240, 0.9)]}]
    assert yolo.combinar(img, detectar(img), dets)['flechas'] == []


def test_mismo_cubo_con_dos_colores_queda_el_mas_confiable():
    s = _salida([(320, 320, 100, 60, 3, 0.70, [(0, 0), (0, 0)]),     # cubo_azul
                 (321, 320, 100, 61, 5, 0.85, [(0, 0), (0, 0)])])    # cubo_verde, mismo lugar
    d = yolo.decodificar(s, 1.0, (0, 80), 0.5, (480, 640, 3))
    assert [(x['tipo'], x['color']) for x in d] == [('cubo', 'verde')]


def test_cubo_y_flecha_superpuestos_no_se_pisan():
    s = _salida([(320, 320, 100, 60, 4, 0.9, [(0, 0), (0, 0)]),      # cubo_rojo
                 (320, 320, 100, 60, 1, 0.8, [(300, 320), (340, 320)])])   # flecha roja
    d = yolo.decodificar(s, 1.0, (0, 80), 0.5, (480, 640, 3))
    assert sorted(x['tipo'] for x in d) == ['cubo', 'flecha']
