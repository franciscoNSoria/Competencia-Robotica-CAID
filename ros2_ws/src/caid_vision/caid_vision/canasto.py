"""
El canasto de la competencia en una imagen BGR (OpenCV, sin ROS, para probarlo solo).

Es un cajón con el frente pintado en tres franjas iguales, una al lado de la otra: azul, verde y
rojo, de 112 mm de ancho y 93 mm de alto cada una (336 x 93 mm en total). Se busca eso: una
mancha verde con una azul pegada a un costado y una roja pegada al otro, de la misma altura.
Ninguna otra cosa del laberinto tiene las tres juntas (los cubos y las flechas van sueltos).

Devuelve None o un dict:
    {'caja': (x, y, w, h)     las tres franjas juntas (px)
     'centro': u              columna del centro del canasto: el de la franja verde (px)
     'error': e               centro / ancho de la imagen - 0,5 (+ = a la derecha)
     'distancia': d           m de la cámara al frente, por el alto (93 mm) de las franjas
     'franjas': {color: (x, y, w, h)}}

La distancia sale del alto y no del ancho: de costado el ancho se achica, el alto no. De muy
cerca las franjas de los costados se salen de la imagen: alcanza con que se vea un pedazo.
"""
import cv2
import numpy as np

ALTO = 0.093                  # m, alto de las franjas
ANCHO_FRANJA = 0.112          # m
# HSV de OpenCV (H 0-180). Más permisivos que los de cubos y flechas: el azul del canasto es
# oscuro y poco saturado (medido con la ESP32-CAM: azul H 118 S 97 V 97, verde H 66 S 100
# V 110, rojo H 177 S 128 V 151) y lo que importa es que estén las tres juntas.
RANGOS = {
    'azul': [((95, 50, 30), (135, 255, 255))],
    'verde': [((38, 50, 30), (90, 255, 255))],
    'rojo': [((0, 70, 40), (10, 255, 255)), ((165, 70, 40), (180, 255, 255))],
}
AREA_MIN = 150                # px² de cada franja (a 1,5 m una franja da ~40 x 40 px)
ALTO_MIN = 8                  # px


def manchas(hsv, color, area_min=AREA_MIN):
    """Rectángulos macizos de un color: [(x, y, w, h)]."""
    m = None
    for lo, hi in RANGOS[color]:
        r = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        m = r if m is None else cv2.bitwise_or(m, r)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    # cierra las juntas entre las tablas (líneas oscuras horizontales) y el ruido del JPEG
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((7, 5), np.uint8))
    n, _, stats, _ = cv2.connectedComponentsWithStats(m)
    salida = []
    for i in range(1, n):
        x, y, w, h, area = (int(v) for v in stats[i])
        if area >= area_min and h >= ALTO_MIN and area >= 0.5 * w * h:
            salida.append((x, y, w, h))
    return salida


def _junto(a, b, gap_rel=0.35, alto_rel=(0.6, 1.6), solape_min=0.6):
    """Decide si a y b están pegados en horizontal, a la misma altura y del mismo alto."""
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    if not alto_rel[0] <= bh / ah <= alto_rel[1]:
        return False
    solape = min(ay + ah, by + bh) - max(ay, by)
    if solape < solape_min * min(ah, bh):
        return False
    gap = max(bx - (ax + aw), ax - (bx + bw))       # < 0: se pisan
    return -0.3 * min(aw, bw) <= gap <= gap_rel * min(ah, bh)


def detectar_canasto(img, fx, area_min=AREA_MIN):
    """El canasto más grande que se vea (ver arriba), o None."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    franjas = {c: manchas(hsv, c, area_min) for c in RANGOS}
    mejor, mejor_area = None, 0
    for g in franjas['verde']:
        gx, _, gw, gh = g
        for a in franjas['azul']:
            if not _junto(g, a):
                continue
            for r in franjas['rojo']:
                # una a cada lado del verde
                lados = (a[0] + a[2] / 2 - (gx + gw / 2)) * (r[0] + r[2] / 2 - (gx + gw / 2))
                if lados >= 0 or not _junto(g, r):
                    continue
                area = a[2] * a[3] + gw * gh + r[2] * r[3]
                if area > mejor_area:
                    mejor, mejor_area = (a, g, r), area
    if mejor is None:
        return None
    a, g, r = mejor
    x0 = min(b[0] for b in mejor)
    y0 = min(b[1] for b in mejor)
    x1 = max(b[0] + b[2] for b in mejor)
    y1 = max(b[1] + b[3] for b in mejor)
    alto = float(np.median([b[3] for b in mejor]))
    centro = g[0] + g[2] / 2.0
    return {'caja': (int(x0), int(y0), int(x1 - x0), int(y1 - y0)),
            'centro': float(centro),
            'error': float(centro / img.shape[1] - 0.5),
            'distancia': float(fx * ALTO / alto),
            'franjas': {'azul': a, 'verde': g, 'rojo': r}}
