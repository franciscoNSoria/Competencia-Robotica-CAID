"""
Detector YOLO (cubos y flechas) combinado con el detector clásico (sin ROS, con pruebas).

El modelo es un YOLO11s-pose exportado a OpenVINO (tools/modelo/best_openvino_model): 6 clases
(flechas azul / roja / verde y cubo_azul / cubo_rojo / cubo_verde) y 2 keypoints por objeto.
Se corre con OpenVINO directo, sin ultralytics ni PyTorch, para no meterle otro numpy a ROS.
En una PC con Intel Core Ultra corre en el NPU (~20 ms por cuadro).

combinar() arma el MISMO formato que detector.detectar(), así vision_node y la navegación no
cambian nada:
  - cubos: los de YOLO. El área se cuenta con la máscara de color dentro de la caja, igual que
    el clásico, para que los umbrales de la navegación (area_cubo_cerca) sigan valiendo.
  - flechas: YOLO dice DÓNDE hay una flecha y de qué color; la geometría (punta, cuello, cola,
    hombros) la mide analizar_flecha() dentro de esa caja, porque de ahí salen la distancia,
    el tamaño P1/P2/P3 y la posición en el laberinto. El contorno sale del color calibrado o,
    si ese rango no la agarra, del contraste con la pared; en ese caso se confirma que sea de
    color (saturación y tono, color_confirmado): una flecha negra que YOLO tomó por azul se
    descarta. Si no se puede medir, sale con los 2 keypoints y sin hombros (también con el
    color confirmado): se ve, pero no vota (validador.medir_flecha da None).
    'medida' dice cómo se midió: 'color', 'contraste' o 'keypoints'.
  - canastos y zonas rojas: los del clásico (el modelo no los conoce).
Lo que el clásico vio como cubo o flecha y YOLO no confirma, se descarta: ahí están los falsos.
"""
import math

from caid_vision import detector
import cv2
import numpy as np

CLASES = {0: ('flecha', 'azul'), 1: ('flecha', 'rojo'), 2: ('flecha', 'verde'),
          3: ('cubo', 'azul'), 4: ('cubo', 'rojo'), 5: ('cubo', 'verde')}
IMGSZ = 640          # el modelo está exportado a 640x640 fijo
IOU_NMS = 0.7        # el mismo que usa ultralytics por defecto
MARGEN_CAJA = 0.15   # la caja de YOLO se agranda esto para buscar el contorno de la flecha
# Cuando la flecha se mide por contraste o por keypoints (sin el rango de color calibrado), se
# confirma que sea de color: la mitad de sus píxeles con al menos este croma (S * V / 255, la
# intensidad del color; la saturación sola se infla en lo oscuro) y en el tono de su clase.
# Medido con la ESP32-CAM: flecha negra ~9 (y tono 116, ¡azulado!), negra con ruido ~15, azul
# tenue ~32, azul bien iluminada ~91. Sin esto, YOLO a veces toma la negra por azul.
CROMA_MIN_FLECHA = 20
FRACCION_COLOR = 0.5
TONOS = {'azul': ((90, 135),), 'verde': ((35, 90),), 'rojo': ((0, 12), (160, 180))}   # H 0-180


def letterbox(img, tam=IMGSZ):
    """Escala la imagen sin deformarla y rellena con gris hasta tam x tam (como ultralytics)."""
    h, w = img.shape[:2]
    r = min(tam / h, tam / w)
    nw, nh = int(round(w * r)), int(round(h * r))
    dx, dy = (tam - nw) / 2, (tam - nh) / 2
    out = img
    if (nw, nh) != (w, h):
        out = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    top, left = int(round(dy - 0.1)), int(round(dx - 0.1))
    out = cv2.copyMakeBorder(out, top, tam - nh - top, left, tam - nw - left,
                             cv2.BORDER_CONSTANT, value=(114, 114, 114))
    return out, r, (left, top)


def a_tensor(img_lb):
    """BGR uint8 HxWx3 -> RGB float32 1x3xHxW en 0-1."""
    x = img_lb[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0
    return np.ascontiguousarray(x)


def decodificar(salida, r, pad, conf_min, forma_img, iou=IOU_NMS):
    """
    Salida cruda del modelo (1, 16, N) -> lista de detecciones en píxeles de la imagen original.

    Filas: 0-3 caja (cx, cy, w, h), 4-9 puntaje de cada clase, 10-15 keypoints (x, y, visib.).
    Cada detección: {'tipo', 'color', 'conf', 'caja': (x, y, w, h), 'kps': [(u, v, s), ...]}.
    """
    p = np.asarray(salida)[0].T                      # N x 16
    puntajes = p[:, 4:10]
    clase = puntajes.argmax(1)
    conf = puntajes.max(1)
    sel = conf >= conf_min
    p, clase, conf = p[sel], clase[sel], conf[sel]
    if not len(p):
        return []
    alto, ancho = forma_img[:2]
    cx, cy, w, h = ((p[:, i] - (pad[i % 2] if i < 2 else 0)) / r for i in range(4))
    x1 = np.clip(cx - w / 2, 0, ancho - 1)
    y1 = np.clip(cy - h / 2, 0, alto - 1)
    x2 = np.clip(cx + w / 2, 0, ancho - 1)
    y2 = np.clip(cy + h / 2, 0, alto - 1)
    # NMS por TIPO (cubo / flecha), no por color: si el mismo cubo sale como azul y como verde
    # (pasa con un verde agua visto de cerca), queda solo la detección más confiable. Cubos y
    # flechas se separan corriéndolos lejos para que no se pisen entre ellos.
    corr = (clase >= 3) * (ancho + alto) * 2
    cajas = np.stack([x1 + corr, y1, x2 - x1, y2 - y1], 1)
    idx = cv2.dnn.NMSBoxes(cajas.tolist(), conf.tolist(), conf_min, iou)
    salida_det = []
    for i in np.array(idx).reshape(-1):
        tipo, color = CLASES[int(clase[i])]
        kps = []
        for k in range(2):
            u = (p[i, 10 + 3 * k] - pad[0]) / r
            v = (p[i, 11 + 3 * k] - pad[1]) / r
            kps.append((float(u), float(v), float(p[i, 12 + 3 * k])))
        salida_det.append({
            'tipo': tipo, 'color': color, 'conf': float(conf[i]),
            'caja': (int(x1[i]), int(y1[i]), int(round(x2[i] - x1[i])),
                     int(round(y2[i] - y1[i]))),
            'kps': kps})
    return salida_det


class ModeloYolo:
    """El modelo OpenVINO cargado y compilado. dispositivo: 'NPU', 'CPU', 'GPU' o 'AUTO'."""

    def __init__(self, ruta_xml, dispositivo='NPU', conf=0.5, cache_dir=''):
        import openvino as ov          # solo hace falta si se usa YOLO
        core = ov.Core()
        if cache_dir:
            core.set_property({'CACHE_DIR': cache_dir})   # NPU: ~30 s la 1ª vez, ~1 s después
        if dispositivo not in core.available_devices and dispositivo != 'AUTO':
            dispositivo = 'CPU'
        self.dispositivo = dispositivo
        self.conf = conf
        self.modelo = core.compile_model(core.read_model(ruta_xml), dispositivo,
                                         {'PERFORMANCE_HINT': 'LATENCY'})

    def detectar(self, img):
        lb, r, pad = letterbox(img)
        salida = self.modelo(a_tensor(lb))[0]
        return decodificar(salida, r, pad, self.conf, img.shape)


def _recorte(caja, forma, margen=MARGEN_CAJA):
    x, y, w, h = caja
    mx, my = int(w * margen) + 2, int(h * margen) + 2
    x0, y0 = max(0, x - mx), max(0, y - my)
    x1, y1 = min(forma[1], x + w + mx), min(forma[0], y + h + my)
    return x0, y0, x1, y1


def _mascara_caja(hsv, color, caja):
    """Máscara del color dentro de la caja (agrandada) y su esquina, o (None, None)."""
    x0, y0, x1, y1 = _recorte(caja, hsv.shape)
    if x1 - x0 < 3 or y1 - y0 < 3:
        return None, None
    m = detector.mascara(hsv[y0:y1, x0:x1], color)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    return m, (x0, y0)


def _area_cubo(hsv, d):
    m, _ = _mascara_caja(hsv, d['color'], d['caja'])
    area = float(cv2.countNonZero(m)) if m is not None else 0.0
    x, y, w, h = d['caja']
    return area if area > 0 else float(w * h)


def _mascara_contraste(img, caja):
    """
    Lo que se distingue del fondo dentro de la caja (agrandada), sin depender del color.

    El fondo es la mediana del borde del recorte (la pared). Cada píxel se mide por su distancia
    de color (Lab) a ese fondo y Otsu separa flecha de pared. Sirve cuando el rango de color
    calibrado no agarra la flecha (otra luz, flecha oscura): YOLO ya dijo que ahí hay una.
    """
    x0, y0, x1, y1 = _recorte(caja, img.shape)
    if x1 - x0 < 8 or y1 - y0 < 8:
        return None, None
    lab = cv2.cvtColor(img[y0:y1, x0:x1], cv2.COLOR_BGR2LAB).astype(np.float32)
    borde = np.concatenate([lab[:2].reshape(-1, 3), lab[-2:].reshape(-1, 3),
                            lab[:, :2].reshape(-1, 3), lab[:, -2:].reshape(-1, 3)])
    dist = np.linalg.norm(lab - np.median(borde, 0), axis=2)
    if dist.max() < 15:          # nada se distingue del fondo
        return None, None
    dist8 = cv2.normalize(dist, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
    dist8 = cv2.GaussianBlur(dist8, (3, 3), 0)
    _, m = cv2.threshold(dist8, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    return m, (x0, y0)


def _flecha_en_mascara(m, esquina):
    """
    analizar_flecha() sobre el contorno más grande de la máscara, en coordenadas de imagen.

    Devuelve (flecha o None, contorno en coordenadas de imagen o None).
    """
    if m is None:
        return None, None
    cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not cnts:
        return None, None
    c = max(cnts, key=cv2.contourArea)
    c = c + np.array([[esquina[0], esquina[1]]])
    f = detector.analizar_flecha(c)
    if f:
        f['area'] = float(cv2.contourArea(c))
    return f, c


def color_confirmado(hsv, mascara, color):
    """Confirma que la mitad de los píxeles de la máscara tengan color y el tono de la clase."""
    px = hsv[mascara > 0].astype(np.float32)
    if not len(px):
        return False
    h, croma = px[:, 0], px[:, 1] * px[:, 2] / 255.0
    en_tono = np.zeros(len(px), bool)
    for a, b in TONOS[color]:
        en_tono |= (h >= a) & (h <= b)
    return float(np.mean(en_tono & (croma >= CROMA_MIN_FLECHA))) >= FRACCION_COLOR


def _geometria_flecha(img, hsv, d):
    """
    Punta, cuello, cola y hombros: primero por el color calibrado, si no por contraste.

    Devuelve (flecha o None, rechazada). rechazada = se encontró la forma pero no es del color
    de la clase (una flecha negra o gris que YOLO confundió): hay que descartarla.
    """
    f, _ = _flecha_en_mascara(*_mascara_caja(hsv, d['color'], d['caja']))
    if f:
        f['medida'] = 'color'
        return f, False
    f, c = _flecha_en_mascara(*_mascara_contraste(img, d['caja']))
    if not f:
        return None, False
    m = np.zeros(hsv.shape[:2], np.uint8)
    cv2.drawContours(m, [c], -1, 255, -1)
    if not color_confirmado(hsv, m, d['color']):
        return None, True
    f['medida'] = 'contraste'
    return f, False


def _flecha_por_keypoints(d, punta_kp):
    """Sin geometría medible: punta y cola de los keypoints. Sin hombros: no vota."""
    punta = d['kps'][punta_kp][:2]
    cola = d['kps'][1 - punta_kp][:2]
    cuello = (punta[0] * 0.7 + cola[0] * 0.3, punta[1] * 0.7 + cola[1] * 0.3)
    x, y, w, h = d['caja']
    return {'punta': punta, 'cuello': cuello, 'cola': cola, 'hombros': [],
            'angulo': math.degrees(math.atan2(cola[1] - punta[1], punta[0] - cola[0])),
            'area': float(w * h), 'medida': 'keypoints'}


def combinar(img, clasico, dets_yolo, punta_kp=0):
    """
    Detecciones finales en el formato de detector.detectar() (ver el docstring del módulo).

    clasico: salida de detector.detectar(img). dets_yolo: salida de ModeloYolo.detectar(img).
    punta_kp: cuál de los 2 keypoints del modelo es la punta de la flecha (solo se usa si la
    geometría no se puede medir).
    """
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    ancho = img.shape[1]
    salida = {'flechas': [], 'cubos': [], 'canastos': clasico['canastos'],
              'zonas': clasico['zonas']}
    for d in dets_yolo:
        x, y, w, h = d['caja']
        if d['tipo'] == 'cubo':
            if x <= 1 or x + w >= ancho - 1:
                continue    # cortado por el borde: la caja no sirve para medir (como el clásico)
            salida['cubos'].append({'color': d['color'], 'caja': (x, y, w, h),
                                    'area': _area_cubo(hsv, d), 'conf': d['conf']})
        else:
            f, rechazada = _geometria_flecha(img, hsv, d)
            if rechazada:
                continue    # tiene forma de flecha pero no es de color: no es de la competencia
            if f is None:
                f = _flecha_por_keypoints(d, punta_kp)
                m = np.zeros(hsv.shape[:2], np.uint8)
                cv2.line(m, tuple(int(v) for v in f['cola']), tuple(int(v) for v in f['punta']),
                         255, 3)
                if not color_confirmado(hsv, m, d['color']):
                    continue
            f.update(color=d['color'], conf=d['conf'], caja=(x, y, w, h))
            salida['flechas'].append(f)
    return salida
