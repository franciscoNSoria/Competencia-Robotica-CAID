"""
Agarre por visión: la cámara sigue al cubo y el brazo aprende de muestras (sin ROS).

1) Seguidor: el servo de la cámara (GPIO13 de la ESP32-CAM, se mueve por HTTP) gira hasta dejar
   el cubo en el centro de la imagen (control proporcional):
       error   = centro del cubo - centro de la imagen        (píxeles)
       ángulo -= SIGNO * GANANCIA * error / PX_POR_GRADO       (medido: ~13 px por grado)
   Con error < ZONA_MUERTA no se mueve (no tiembla). SIGNO = +1 con hmirror=1: subir el ángulo
   corre el cubo a la derecha en la imagen (medido 7/12); con hmirror=0 es al revés.

   Exigente para encontrar, tolerante para seguir:
     - 'cubo':   el detector de la navegación (caid_vision.detector, macizo y cuadrado).
     - 'oscuro': mismo tono pero S >= 130 y V >= 25. De cerca la mitad de abajo del cubo queda
                 en sombra (V 32-40 < 55 del detector); medido 7/12: el cubo en sombra tiene
                 S >= 156, la madera y el fondo otro tono o V < 15, la planta S ~70.
     - 'mancha': ya encontrado, la mancha del mismo color cerca de donde estaba y de tamaño
                 parecido (cubo mordido por la sombra o cortado por el borde).
     - nada:     barre (primero hacia donde se fue).

   Con fijar=True, cuando el cubo queda CENTRADO MUESTRAS_FIJAR cuadros seguidos se queda QUIETO
   y guarda la medición promediada (self.fijo). Así, al acercar el brazo (que tapa el cubo) la
   cámara no sale a buscarlo. buscar() lo vuelve a soltar.

2) Lo que se mide del cubo (entradas del aprendizaje):
       cam     ángulo del servo de la cámara con el cubo centrado  -> hacia qué lado está
       arriba  borde de ARRIBA del cubo en la imagen (px)          -> a qué distancia
       ancho   ancho del cubo en la imagen (px)                     -> a qué distancia
   Se usa el borde de arriba y el ancho (no el centro ni el alto) porque la sombra se come la
   parte de ABAJO del cubo: arriba y ancho casi no cambian.

3) Muestras (~/caid/config/agarre_muestras.json): cada una = lo medido + la pose del brazo con
   que vos lo agarraste (base, hombro, codo, pinza). predecir() estima la pose de un cubo nuevo:
     - pasa cada entrada a la escala 0..1 (del mínimo al máximo de las muestras), así los grados
       y los píxeles pesan parecido;
     - CADA SERVO MIRA LO QUE LE IMPORTA (USA): la base solo el ángulo de la cámara (giran
       igual); hombro y codo todo. Con pocas muestras, darle de más a la base la hacía encontrar
       relaciones de casualidad (8/12: error del examen 4,8° -> 3,7° al mirar solo la cámara).
     - REGLA GENERAL (con MIN_PLANO muestras o más): un plano por mínimos cuadrados, p. ej.
       hombro = a*cam + b*arriba + c*ancho + d. Capta la tendencia ("más a la izquierda -> más
       base") y sirve también un poco afuera de las muestras;
     - CORRECCIÓN con vecinos: lo que el plano erró en las VECINOS muestras más parecidas,
       promediado con peso 1/distancia² (la más parecida manda más). Capta las curvas que un plano
       no puede (el brazo no es lineal);
     - si el cubo cae fuera de la zona enseñada (más de MARGEN_ZONA afuera) avisa: extrapolar
       es adivinar.
   Con solo vecinos (sin plano) un cubo en el borde de la zona no puede salir del rango de las
   muestras: por eso el plano.
   validar() es el "examen" (leave-one-out): tapa cada muestra, la predice con las demás y
   compara con lo que hiciste vos. Error chico = alcanzan las muestras.

4) LA BASE TIENE SU PROPIO MODELO (8/12: "agarra desde la puntita y se le cae"):
   - GEOMETRÍA (paralaje): la cámara y la base no giran sobre el mismo eje. Si la cámara ve el
     cubo a un ángulo th y a una distancia d (d = K / ancho: más ancho = más cerca), el cubo está
     en x = d*sen(th), y = d*cos(th) desde la cámara; la base, corrida (ox, oy), lo ve a
         base = base0 + atan2(d*sen(th) - ox, d*cos(th) - oy)
     Con el cubo cerca y de costado, "base = cámara + algo" no alcanza: hay que mirar la distancia.
   - JUEGO del servo: el servo de la base tiene huelgo (~3° para cada lado). En tus muestras,
     si el último movimiento de la base fue SUBIENDO terminaste ~3° más arriba que la geometría,
     y BAJANDO ~2° más abajo: para dejar la pinza en el MISMO lugar hay que pedirle distinto
     según de qué lado llega. El modelo aprende ese juego (de los recorridos) y el robot lo suma
     según hacia dónde va a girar desde donde está.
   Examen (8/12, 23 muestras): plano 4,0°  ->  geometría 3,5°  ->  geometría + juego 2,2°.
   Los parámetros (base0, cam0, ox, oy, juego) los ajusta mínimos cuadrados (scipy). Con menos de
   MIN_FISICO muestras (o sin scipy) se usa el plano de siempre.
"""
import collections
import json
import math
import os
import threading
import time
import urllib.request

import cv2
import numpy as np

CAM_IP = '192.168.0.50'
REPO_COLORES = '~/Competencia-Robotica-CAID/ros2_ws/src/caid_vision/config/colores.yaml'
MUESTRAS_RUTA = '~/caid/config/agarre_muestras.json'
GRABAR_EN = '~/caid_datos/agarre'

PX_POR_GRADO = 13.0     # medido: 80° -> x 106, 90° -> 227, 100° -> 360
GANANCIA = 0.6          # < 1: corrige el 60 % del error por vez (no se pasa de largo)
ZONA_MUERTA = 12        # px
PASO_MAX = 8.0          # grados por cuadro, como mucho
ANG_MIN, ANG_MAX = 0.0, 150.0   # firmware viejo: corta el pulso en 2600 us = ~150° con la
                                # calibración (90° = 1820, 180° = 2980 us). El 0.2.0 informa en
                                # /status hasta dónde llega (servo_grados_min/max): se usa eso.
BORDE_PX = 4            # al tope del servo: el cubo tiene que estar entero (a 4 px del borde)
AREA_MIN = 1500         # px²: descarta manchas lejanas
S_MIN_OSCURO, V_MIN_OSCURO = 130, 25
MANCHA_AREA = (0.3, 2.0)  # la mancha vale si su área está entre 0,3 y 2 veces la del último cubo
MANCHA_DIST = 1.5       # ... y su centro a menos de 1,5 lados de donde estaba
PASO_BARRIDO = 6.0      # grados por cuadro (la imagen cubre ~45°: no se saltea el cubo)
CUADROS_PERDIDO = 3     # cuadros seguidos sin cubo antes de empezar a barrer
OLVIDAR = 10            # cuadros sin verlo: vuelve a exigir un cubo de verdad
ESPERA_SERVO_S = 0.15   # después de mover, esperar antes de la próxima foto
MUESTRAS_FIJAR = 5      # cuadros CENTRADOS seguidos (de cubo, no de mancha) para fijar

VECINOS = 3
MIN_PLANO = 3           # con 3 muestras o más se usa el plano + corrección
RIDGE = {'base': 0.05, 'hombro': 0.3, 'codo': 0.3}
MARGEN_ZONA = 0.15      # fuera de 0..1 por más de esto = fuera de la zona enseñada
MIN_FISICO = 8          # muestras para el modelo geométrico de la base (5 parámetros)
K_DIST = 2000.0         # d = K_DIST / ancho (unidad arbitraria: solo importa la proporción)
ENTRADAS = ('cam', 'arriba', 'ancho')
SALIDAS = ('base', 'hombro', 'codo')
USA = {'base': ('cam',), 'hombro': ENTRADAS, 'codo': ENTRADAS}   # qué mira cada servo
USA_GEO = {'base': ('r',), 'hombro': ('r',), 'codo': ('r',)}     # con geometría (ver 4); base aparte


# ---------------------------------------------------------------- cámara
def _pedir(ip, ruta, tope=3.0):
    with urllib.request.urlopen(f'http://{ip}{ruta}', timeout=tope) as r:
        return r.read()


def ruta_colores():
    """colores.yaml de caid_vision: el instalado (como el launch) o el del repo."""
    try:
        from ament_index_python.packages import get_package_share_directory
        ruta = os.path.join(get_package_share_directory('caid_vision'), 'config', 'colores.yaml')
        if os.path.exists(ruta):
            return ruta
    except Exception:  # noqa: BLE001 (sin ROS cargado)
        pass
    return os.path.expanduser(REPO_COLORES)


def aplicar_espejado(ip, ruta_yaml=None):
    """hmirror / vflip de colores.yaml (como camara_node) -> (hmirror, ángulo, mín, máx del servo)."""
    cam = {}
    try:
        import yaml
        with open(ruta_yaml or ruta_colores()) as fh:
            cam = (yaml.safe_load(fh) or {}).get('camara', {}) or {}
    except (OSError, ImportError):
        pass
    for var in ('hmirror', 'vflip'):
        if var in cam:
            _pedir(ip, f'/control?var={var}&val={int(cam[var])}')
    estado = json.loads(_pedir(ip, '/status'))
    return (int(estado.get('hmirror', 1)), float(estado['servo_grados']),
            float(estado.get('servo_grados_min', ANG_MIN)),
            float(estado.get('servo_grados_max', ANG_MAX)))


def _mascara_oscura(hsv, color, detector):
    m = None
    for lo, hi in detector.RANGOS[color]:
        k = cv2.inRange(hsv, np.array((lo[0], max(lo[1], S_MIN_OSCURO), V_MIN_OSCURO)), np.array(hi))
        m = k if m is None else m | k
    return cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))


def buscar_cubo(img, color, previo, ref_area, detector):
    """(cubo, modo) con cubo = {'color', 'caja', 'area'} o (None, None). Ver el encabezado."""
    cubos = [c for c in detector.detectar(img)['cubos']
             if c['area'] >= AREA_MIN and (color is None or c['color'] == color)]
    if cubos:
        return max(cubos, key=lambda c: c['area']), 'cubo'
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    ancho_img = img.shape[1]
    mejor = None
    for c in ([color] if color else list(detector.RANGOS)):
        cnts, _ = cv2.findContours(_mascara_oscura(hsv, c, detector), cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_NONE)
        for k in cnts:
            area = cv2.contourArea(k)
            if area < AREA_MIN or (mejor and area <= mejor['area']):
                continue
            x, y, w, h = cv2.boundingRect(k)
            if x <= 1 or x + w >= ancho_img - 1 or not detector.es_cubo(k):
                continue
            mejor = {'color': c, 'caja': (x, y, w, h), 'area': float(area)}
    if mejor:
        return mejor, 'oscuro'
    if previo is None:
        return None, None
    cnts, _ = cv2.findContours(_mascara_oscura(hsv, previo['color'], detector), cv2.RETR_EXTERNAL,
                               cv2.CHAIN_APPROX_SIMPLE)
    px, py, pw, ph = previo['caja']
    pcx, pcy, plado = px + pw / 2, py + ph / 2, max(pw, ph)
    for k in cnts:
        area = cv2.contourArea(k)
        if not MANCHA_AREA[0] * ref_area <= area <= MANCHA_AREA[1] * ref_area:
            continue
        x, y, w, h = cv2.boundingRect(k)
        if math.hypot(x + w / 2 - pcx, y + h / 2 - pcy) > MANCHA_DIST * plado:
            continue
        if mejor is None or area > mejor['area']:
            mejor = {'color': previo['color'], 'caja': (x, y, w, h), 'area': float(area)}
    return (mejor, 'mancha') if mejor else (None, None)


def borde_del_color(img, color, detector):
    """-1 / +1 si una mancha grande del color toca el borde izquierdo / derecho, si no 0.

    De muy cerca y de costado el cubo queda CORTADO por el borde de la imagen: el detector no
    lo acepta (no es un cuadrado entero), pero esa mancha dice hacia qué lado buscar.
    """
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    ancho_img = img.shape[1]
    mejor, lado = 2 * AREA_MIN, 0
    for c in ([color] if color else list(detector.RANGOS)):
        cnts, _ = cv2.findContours(_mascara_oscura(hsv, c, detector), cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
        for k in cnts:
            area = cv2.contourArea(k)
            x, _, w, _ = cv2.boundingRect(k)
            if area > mejor and (x <= 1 or x + w >= ancho_img - 1):
                mejor, lado = area, (-1 if x <= 1 else +1)
    return lado


def soltar_servo_camara(ip=CAM_IP):
    """Servo de la cámara sin pulsos (firmware de la cámara 0.2.0 o más). -> True si lo soltó."""
    datos = json.loads(_pedir(ip, '/servo?off=1'))
    return 'activo' in datos and not datos['activo']


class Seguidor(threading.Thread):
    """Hilo que sigue al cubo con el servo de la cámara. Leer .estado, .fijo y .jpeg."""

    def __init__(self, ip=CAM_IP, color=None, fijar=False, grabar=False, ang_inicial=None,
                 lado_inicial=0):
        """ang_inicial: adónde apuntar al arrancar; lado_inicial: -1 / +1 de qué lado de la
        imagen se vio el cubo por última vez (barre primero hacia ahí)."""
        super().__init__(daemon=True)
        from caid_vision import detector          # acá: brazo_pro abre aunque falte caid_vision
        self.detector = detector
        self.ip, self.color, self.fijar = ip, color, fijar
        self.ang_inicial, self.lado_inicial = ang_inicial, lado_inicial
        self.grabar = grabar
        self.vivo = True
        self.estado = {'texto': 'conectando con la cámara...', 't': time.time()}
        self.fijo = None              # medición fijada {'cam', 'arriba', 'ancho', 'color', 't'}
        self.jpeg = (0.0, b'')        # último cuadro con dibujos
        self.cuadro = None            # último cuadro con dibujos (BGR), para la ventana
        self.error = None
        self.mover_servo = True       # False: SOLTAR SERVO CÁMARA (no lo mueve hasta buscar())
        self._soltar = threading.Event()

    def buscar(self):
        """Suelta la medición fijada: vuelve a seguir / buscar el cubo (y a mover el servo)."""
        self.mover_servo = True
        self._soltar.set()

    def soltar_servo(self):
        """Deja el servo de la cámara libre y no lo vuelve a mover hasta buscar()."""
        self.mover_servo = False
        return soltar_servo_camara(self.ip)

    def parar(self):
        self.vivo = False

    def _fijar(self, centrados, cubo, texto):
        """Con MUESTRAS_FIJAR cuadros buenos seguidos, fija el promedio (cam, arriba, ancho)."""
        if not self.fijar or len(centrados) < MUESTRAS_FIJAR:
            return texto
        med = np.mean(np.array(centrados), axis=0)
        self.fijo = {'cam': round(float(med[0]), 1), 'arriba': round(float(med[1]), 1),
                     'ancho': round(float(med[2]), 1), 'color': cubo['color'], 't': time.time()}
        return 'FIJO'

    def run(self):
        try:
            self._correr()
        except Exception as e:  # noqa: BLE001 (se muestra en la ventana)
            self.error = f'{type(e).__name__}: {e}'
            self.estado = {'texto': f'ERROR cámara: {self.error}', 't': time.time()}

    def _correr(self):
        hmirror, ang, ang_min, ang_max = aplicar_espejado(self.ip)
        signo = +1 if hmirror else -1
        video = tabla = arch = None
        if self.grabar:
            carpeta = os.path.expanduser(GRABAR_EN)
            os.makedirs(carpeta, exist_ok=True)
            base = os.path.join(carpeta, time.strftime('seguir_%Y%m%d_%H%M%S'))
            arch = open(base + '.csv', 'w', buffering=1)
            arch.write('t,ang,estado,cx,arriba,ancho,alto,color,modo\n')
            self.archivo = base
        t0 = time.time()
        if self.ang_inicial is not None:
            ang = max(ang_min, min(ang_max, float(self.ang_inicial)))
            _pedir(self.ip, f'/servo?ang={ang:.1f}')
            time.sleep(0.3)
        perdido, ultimo_lado = 0, (self.lado_inicial or +1)
        previo, ref_area = None, 0.0
        centrados = collections.deque(maxlen=MUESTRAS_FIJAR)
        try:
            while self.vivo:
                if self._soltar.is_set():
                    self._soltar.clear()
                    self.fijo = None
                    centrados.clear()
                img = cv2.imdecode(np.frombuffer(_pedir(self.ip, '/capture'), np.uint8),
                                   cv2.IMREAD_COLOR)
                if img is None:
                    continue
                h, w = img.shape[:2]
                cubo, modo = buscar_cubo(img, self.color, previo, ref_area, self.detector)
                fila = ''
                if cubo:
                    previo, perdido = cubo, 0
                    if modo != 'mancha':
                        ref_area = cubo['area']
                    x, y, cw, ch = cubo['caja']
                    error = x + cw / 2 - w / 2
                    ultimo_lado = 1 if error > 0 else -1
                    if self.fijo:
                        texto = 'FIJO'
                    elif not self.mover_servo:
                        texto = 'servo suelto'
                    elif abs(error) > ZONA_MUERTA:
                        paso = max(-PASO_MAX, min(PASO_MAX, GANANCIA * error / PX_POR_GRADO))
                        nuevo = max(ang_min, min(ang_max, ang - signo * paso))
                        entero = x >= BORDE_PX and x + cw <= w - BORDE_PX
                        if nuevo == ang and not entero:
                            texto = 'FUERA DE ALCANCE: el cubo se corta en el borde'
                            centrados.clear()
                        elif nuevo == ang:
                            # En el tope del servo pero el cubo se ve entero: no hace falta
                            # centrarlo, alcanza con saber cuánto está corrido. 13 px = 1°:
                            # "si la cámara pudiera girar, lo centraría en este ángulo".
                            virtual = ang - signo * error / PX_POR_GRADO
                            texto = f'AL TOPE: ángulo virtual {virtual:.1f}'
                            if modo == 'mancha':
                                centrados.clear()
                            else:
                                centrados.append((virtual, y, cw))
                                texto = self._fijar(centrados, cubo, texto)
                        else:
                            ang = nuevo
                            _pedir(self.ip, f'/servo?ang={ang:.1f}')
                            texto = f'centrando {error:+.0f}px'
                            centrados.clear()
                    else:
                        texto = 'CENTRADO'
                        if modo == 'mancha':
                            centrados.clear()
                        else:
                            centrados.append((ang, y, cw))
                            texto = self._fijar(centrados, cubo, texto)
                    fila = f'{x + cw / 2:.0f},{y},{cw},{ch},{cubo["color"]},{modo}'
                    color_caja = {'cubo': (255, 255, 255), 'oscuro': (255, 200, 0)}.get(
                        modo, (0, 140, 255))
                    cv2.rectangle(img, (x, y), (x + cw, y + ch), color_caja, 2)
                    texto_largo = (f'{cubo["color"]} {modo}  cam {ang:.1f}  arriba {y}  '
                                   f'ancho {cw}  {texto}')
                else:
                    perdido += 1
                    centrados.clear()
                    if perdido > OLVIDAR:
                        previo = None
                    borde = 0 if self.fijo or not self.mover_servo or previo is not None \
                        else borde_del_color(img, self.color, self.detector)
                    if self.fijo:
                        texto = 'FIJO (cubo tapado)'
                    elif not self.mover_servo:
                        texto = 'servo suelto, sin cubo'
                    elif perdido >= CUADROS_PERDIDO or borde:
                        if borde:               # cubo cortado por el borde: barrer YA hacia ahí
                            ultimo_lado = borde
                        sentido = -signo * ultimo_lado
                        if not ang_min <= ang + sentido * PASO_BARRIDO <= ang_max:
                            ultimo_lado, sentido = -ultimo_lado, -sentido
                        ang += sentido * PASO_BARRIDO
                        _pedir(self.ip, f'/servo?ang={ang:.1f}')
                        texto = 'buscando'
                    else:
                        texto = 'sin cubo'
                    texto_largo = f'{texto}  cam {ang:.1f}'
                if self.fijo:
                    f = self.fijo
                    texto_largo = (f'FIJO  cam {f["cam"]:.1f}  arriba {f["arriba"]:.0f}  '
                                   f'ancho {f["ancho"]:.0f}  ({texto})')
                self.estado = {'texto': texto_largo, 't': time.time(), 'ang': ang}
                cv2.line(img, (w // 2, 40), (w // 2, 60), (0, 255, 255), 2)
                cv2.line(img, (w // 2, h - 20), (w // 2, h), (0, 255, 255), 2)
                cv2.putText(img, f'cam {ang:.1f}  {texto}', (10, 25), cv2.FONT_HERSHEY_SIMPLEX,
                            0.7, (0, 255, 255) if not self.fijo else (0, 255, 0), 2)
                self.cuadro = img
                ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 80])
                if ok:
                    self.jpeg = (time.time(), jpg.tobytes())
                if arch:
                    if video is None:
                        video = cv2.VideoWriter(base + '.mp4', cv2.VideoWriter_fourcc(*'mp4v'),
                                                6, (w, h))
                    video.write(img)
                    arch.write(f'{time.time() - t0:.2f},{ang:.1f},{texto},{fila}\n')
                time.sleep(ESPERA_SERVO_S)
        finally:
            if video is not None:
                video.release()
            if arch:
                arch.close()


# ---------------------------------------------------------------- muestras
def cargar_muestras(ruta=MUESTRAS_RUTA):
    try:
        with open(os.path.expanduser(ruta)) as fh:
            datos = json.load(fh)
        return [m for m in datos.get('muestras', []) if all(k in m for k in ENTRADAS + SALIDAS)]
    except (OSError, ValueError, AttributeError):
        return []


def guardar_muestras(muestras, ruta=MUESTRAS_RUTA):
    ruta = os.path.expanduser(ruta)
    os.makedirs(os.path.dirname(ruta), exist_ok=True)
    with open(ruta + '.tmp', 'w') as fh:
        json.dump({'entradas': ENTRADAS, 'salidas': SALIDAS, 'muestras': muestras}, fh, indent=1)
    os.replace(ruta + '.tmp', ruta)


def _escalas(muestras, entradas=ENTRADAS):
    """Mínimo y rango de cada entrada (para pasarlas a 0..1). Rango chico -> uno por defecto."""
    defecto = {'cam': 20.0, 'arriba': 60.0, 'ancho': 40.0, 'r': 5.0}
    esc = {}
    for k in entradas:
        v = [m[k] for m in muestras]
        esc[k] = (min(v), max(max(v) - min(v), defecto[k]))
    return esc


def sentido_base(muestra):
    """+1 si tu último movimiento de la base antes de M fue subiendo, -1 bajando, 0 si no se sabe."""
    r = muestra.get('recorrido')
    if not r or r.get('i_agarre') is None:
        return 0.0
    b = np.array([p[1] for p in r['puntos'][:r['i_agarre'] + 1]], dtype=float)
    d = np.diff(b)
    d = d[np.abs(d) > 0.1]
    return float(np.sign(d[-1])) if len(d) else 0.0


def _geometria(p, cam, ancho):
    cam0, base0, ox, oy = p[:4]
    th = np.radians(np.asarray(cam, dtype=float) - cam0)
    d = K_DIST / np.asarray(ancho, dtype=float)
    return base0 + np.degrees(np.arctan2(d * np.sin(th) - ox, d * np.cos(th) - oy))


def ajustar_base(muestras):
    """Parámetros [cam0, base0, ox, oy, juego] del modelo de la base, o None (pocas / sin scipy)."""
    if len(muestras) < MIN_FISICO:
        return None
    try:
        from scipy.optimize import least_squares
    except ImportError:
        return None
    cam = np.array([m['cam'] for m in muestras], dtype=float)
    ancho = np.array([m['ancho'] for m in muestras], dtype=float)
    base = np.array([m['base'] for m in muestras], dtype=float)
    sentido = np.array([sentido_base(m) for m in muestras])
    p0 = [90.0, float(np.median(base)), 0.0, -3.0, 2.0]
    lim = ([0.0, 0.0, -40.0, -40.0, 0.0], [180.0, 180.0, 40.0, 40.0, 8.0])
    try:
        r = least_squares(lambda p: _geometria(p, cam, ancho) + p[4] * sentido - base, p0,
                          bounds=lim)
    except (ValueError, np.linalg.LinAlgError):
        return None
    return r.x if r.success else None


def predecir(muestras, medida, vecinos=VECINOS, desde_base=None, sentido=None):
    """Igual que siempre; la base sale del modelo geométrico + juego (ver 4) si hay muestras.

    desde_base: dónde está la base ahora (el robot). Decide de qué lado llega -> suma el juego.
    sentido: +1/-1 directo (el examen usa el de tu muestra). Sin ninguno: geometría sola.
    """
    p = ajustar_base(muestras)
    if p is None:
        return _predecir_plano(muestras, medida, vecinos)
    # hombro y codo: lo único que les importa es a qué distancia del EJE DE LA BASE está el cubo
    # (r, de la misma geometría). Con el ángulo de la cámara no sabían qué hacer en un costado
    # nunca enseñado; con r sí: un cubo al costado a 18 es igual que uno adelante a 18.
    aug = [dict(m, r=alcance(p, m)) for m in muestras]
    pose, info = _predecir_plano(aug, dict(medida, r=alcance(p, medida)), vecinos, USA_GEO,
                                 corregir=False)   # 8/12: con r sola, corregir con vecinos empeora (codo 7,1° -> 9,0°)
    if pose:
        geo = float(_geometria(p, medida['cam'], medida['ancho']))
        if sentido is None:
            sentido = 0.0 if desde_base is None or abs(geo - desde_base) < 0.5 \
                else float(np.sign(geo - desde_base))
        pose['base'] = round(geo + p[4] * sentido, 1)
        info['juego'] = round(float(p[4]), 1)
    return pose, info


def alcance(p, medida):
    """r: distancia del cubo al eje de la base (unidades de K_DIST), según la geometría p."""
    th = math.radians(medida['cam'] - p[0])
    d = K_DIST / medida['ancho']
    return math.hypot(d * math.sin(th) - p[2], d * math.cos(th) - p[3])


def _predecir_plano(muestras, medida, vecinos=VECINOS, usa=None, corregir=True):
    """Pose {'base', 'hombro', 'codo'} para medida {'cam', 'arriba', 'ancho'}.

    Cada servo mira solo las entradas que le importan (USA): la base, el ángulo de la cámara (los
    dos giran igual); hombro y codo, todo (la distancia y un poco el costado). Con MIN_PLANO
    muestras o más: regla general (plano por mínimos cuadrados) + corrección con los vecinos (lo
    que el plano erró en las muestras más parecidas). Con menos: solo vecinos.
    Devuelve (pose, info) con info = {'vecinos': [(índice, peso)], 'fuera': [...], 'plano': bool}.
    """
    usa = usa or USA
    entradas = tuple(dict.fromkeys(k for v in usa.values() for k in v))
    if not muestras:
        return None, {'vecinos': [], 'fuera': list(entradas), 'plano': False}
    esc = _escalas(muestras, entradas)

    def norm(d, entradas):
        return np.array([(d[k] - esc[k][0]) / esc[k][1] for k in entradas])

    q_todo = norm(medida, entradas)
    fuera = [k for k, v in zip(entradas, q_todo) if v < -MARGEN_ZONA or v > 1 + MARGEN_ZONA]
    plano = len(muestras) >= MIN_PLANO
    pose, info_vec = {}, []
    for salida in SALIDAS:
        X = np.array([norm(m, usa[salida]) for m in muestras])
        q = norm(medida, usa[salida])
        y = np.array([m[salida] for m in muestras], dtype=float)
        if plano:
            # salida = a*cam + b*arriba + ... + d. RIDGE frena coeficientes exagerados cuando
            # hay pocas muestras o dos entradas dicen lo mismo (arriba y ancho: distancia).
            A = np.hstack([X, np.ones((len(X), 1))])
            reg = RIDGE[salida] * np.eye(A.shape[1])
            reg[-1, -1] = 0.0
            coef = np.linalg.solve(A.T @ A + reg, A.T @ y)
            base_q = float(np.append(q, 1.0) @ coef)
            resto = y - A @ coef                       # lo que el plano erra en cada muestra
        else:
            base_q, resto = 0.0, y
        dist = np.linalg.norm(X - q, axis=1)
        orden = list(np.argsort(dist)[:vecinos])
        if dist[orden[0]] < 1e-6:                        # es exactamente una muestra
            pesos = {int(orden[0]): 1.0}
        else:
            inv = {int(i): 1.0 / dist[i] ** 2 for i in orden}
            total = sum(inv.values())
            pesos = {i: p / total for i, p in inv.items()}
        corr = sum(p * resto[i] for i, p in pesos.items()) if corregir or not plano else 0.0
        pose[salida] = round(base_q + corr, 1)
        if salida == 'hombro':                           # los vecinos "de todo" para mostrar
            info_vec = [(i, round(p, 2)) for i, p in pesos.items()]
    return pose, {'vecinos': info_vec, 'fuera': fuera, 'plano': plano}


def validar(muestras, vecinos=VECINOS):
    """Examen leave-one-out: error medio (grados) de cada servo, o None con menos de 4 muestras."""
    if len(muestras) < 4:
        return None
    errores = {k: [] for k in SALIDAS}
    for i, m in enumerate(muestras):
        resto = muestras[:i] + muestras[i + 1:]
        pose, _ = predecir(resto, m, vecinos, sentido=sentido_base(m))
        for k in SALIDAS:
            errores[k].append(abs(pose[k] - m[k]))
    return {k: round(float(np.mean(v)), 1) for k, v in errores.items()}


# ---------------------------------------------------------------- recorridos y optimización
"""
Cada muestra puede traer 'recorrido': la posición de los servos 10 veces por segundo desde que
la cámara quedó FIJA (brazo en reposo) hasta que el brazo volvió al REPOSO, con la marca del
momento en que apretaste M (i_agarre). Separa dos tramos:
  ida     reposo -> agarre (lo que se va a automatizar)
  vuelta  agarre -> cerrar pinza -> reposo

analizar_recorridos() mide la ida de cada muestra:
  - duración (desde que empezaste a mover) y PAUSAS (ningún servo se mueve por >= QUIETO_S)
  - por servo: cuánto lo moviste en total vs. cuánto hacía falta (neto); la diferencia son
    idas y vueltas (correcciones). eficiencia = neto / total
  - cuándo empieza y termina cada servo -> ORDEN típico y qué servos moviste A LA VEZ
  - APROXIMACIÓN: la última pausa que hiciste antes del agarre, si estaba lejos del final
    (p. ej. "frenaste con el hombro 12° más arriba, miraste y bajaste") = pose previa al agarre
y propone una secuencia optimizada: mismo orden que usás vos, servos que moviste juntos van
juntos, sin idas y vueltas ni pausas, a la velocidad del robot. Se guarda en
~/caid/config/agarre_secuencia.json para el paso 3 (agarre solo).
"""
SECUENCIA_RUTA = '~/caid/config/agarre_secuencia.json'
SERVOS_BRAZO = ('base', 'hombro', 'codo')
UMBRAL_MOV = 3.0        # grados desde el comienzo: el servo "arrancó"
UMBRAL_LLEGO = 2.0      # grados del final: el servo "llegó"
QUIETO_S = 0.5          # pausa = ningún servo se mueve durante al menos esto
MOV_MIN = 0.15          # grados entre dos puntos: menos que esto es quieto
TRAMO_MIN = 1.5         # grados: un tramo en un sentido más corto que esto no cuenta como ida y vuelta
JUNTOS_MIN = 0.5        # se movieron "a la vez" si se superponen en la mitad (o más) de las muestras
VEL_ROBOT = {'base': 20.0, 'hombro_sube': 20.0, 'hombro_baja': 8.0, 'codo': 20.0}  # °/s (VEL_IR, bajada)


def _tramos(serie):
    """Cantidad de tramos en un mismo sentido (más de TRAMO_MIN cada uno)."""
    tramos, acum, sentido = 0, 0.0, 0
    for d in np.diff(serie):
        if abs(d) < MOV_MIN:
            continue
        s = 1 if d > 0 else -1
        if s != sentido and abs(acum) >= TRAMO_MIN:
            tramos += 1
            acum = 0.0
        elif s != sentido:
            acum = 0.0
        sentido = s
        acum += d
    return tramos + (1 if abs(acum) >= TRAMO_MIN else 0)


def _medir_ida(rec):
    """Mediciones de la ida (reposo -> M) de un recorrido, o None si no hay movimiento."""
    pts = np.array([p[:5] for p in rec['puntos'][:rec['i_agarre'] + 1]], dtype=float)
    if len(pts) < 3:
        return None
    t, S = pts[:, 0], pts[:, 1:4]
    moviendo = np.any(np.abs(np.diff(S, axis=0)) >= MOV_MIN, axis=1)
    if not moviendo.any():
        return None
    i0 = int(np.argmax(moviendo))                          # primer movimiento
    t0 = t[i0]
    pausa = 0.0
    racha = 0.0
    for k in range(i0, len(moviendo)):
        dt = t[k + 1] - t[k]
        if moviendo[k]:
            pausa += racha if racha >= QUIETO_S else 0.0
            racha = 0.0
        else:
            racha += dt
    inicio, final = S[i0], S[-1]
    servos = {}
    for j, n in enumerate(SERVOS_BRAZO):
        total = float(np.sum(np.abs(np.diff(S[i0:, j]))))
        neto = float(abs(final[j] - inicio[j]))
        d = {'total': round(total, 1), 'neto': round(neto, 1),
             'eficiencia': round(neto / total, 2) if total > 0.5 else 1.0,
             'tramos': _tramos(S[i0:, j]), 'desde': inicio[j], 'hasta': final[j]}
        if neto >= UMBRAL_MOV:
            arranca = np.nonzero(np.abs(S[i0:, j] - inicio[j]) > UMBRAL_MOV)[0]
            lejos = np.nonzero(np.abs(S[i0:, j] - final[j]) > UMBRAL_LLEGO)[0]
            d['arranca'] = float(t[i0 + arranca[0]] - t0)
            d['termina'] = float(t[min(i0 + lejos[-1] + 1, len(t) - 1)] - t0)
        servos[n] = d
    return {'duracion': float(t[-1] - t0), 'pausas': round(pausa, 1), 'servos': servos,
            't': t[i0:] - t0, 'S': S[i0:]}


def _tiempo_robot(n, desde, hasta):
    d = hasta - desde
    if n == 'hombro':
        vel = VEL_ROBOT['hombro_baja'] if d < 0 else VEL_ROBOT['hombro_sube']
    else:
        vel = VEL_ROBOT[n]
    return abs(d) / vel


def analizar_recorridos(muestras):
    """(informe en texto, secuencia propuesta | None). Ver el comentario de arriba."""
    idas = []
    for i, m in enumerate(muestras):
        rec = m.get('recorrido')
        if rec and rec.get('i_agarre') is not None:
            med = _medir_ida(rec)
            if med:
                idas.append((i, med))
    lineas = [f'Recorridos medidos: {len(idas)} de {len(muestras)} muestras']
    if len(idas) < 3:
        lineas.append('Hacen falta al menos 3 muestras con recorrido para sacar conclusiones.')
        return '\n'.join(lineas), None

    dur = np.array([m['duracion'] for _, m in idas])
    pau = np.array([m['pausas'] for _, m in idas])
    lineas.append(f'Ida (reposo -> agarre): {np.median(dur):.1f} s de mediana '
                  f'({dur.min():.1f} a {dur.max():.1f}); pausas {np.median(pau):.1f} s')
    lineas.append('Por servo (mediana):  movido / necesario  eficiencia  tramos')
    for n in SERVOS_BRAZO:
        tot = np.median([m['servos'][n]['total'] for _, m in idas])
        net = np.median([m['servos'][n]['neto'] for _, m in idas])
        efi = np.median([m['servos'][n]['eficiencia'] for _, m in idas])
        tra = np.median([m['servos'][n]['tramos'] for _, m in idas])
        nota = '  <- idas y vueltas' if efi < 0.7 and tot > 5 else ''
        lineas.append(f'  {n:7s} {tot:6.1f}° / {net:5.1f}°   {efi:4.2f}   {tra:.0f}{nota}')

    # Orden: cuándo arranca cada servo (en proporción de la ida), entre los que se movieron
    arranque = {}
    for n in SERVOS_BRAZO:
        v = [m['servos'][n]['arranca'] / max(m['duracion'], 0.1) for _, m in idas
             if 'arranca' in m['servos'][n]]
        if len(v) >= len(idas) / 2:
            arranque[n] = float(np.median(v))
    orden = sorted(arranque, key=arranque.get)
    if not orden:
        lineas.append('Casi no se movieron los servos: revisar las muestras.')
        return '\n'.join(lineas), None

    # Grupos: dos servos seguidos van juntos si se superpusieron en la mayoría de las muestras
    def superpuestos(a, b):
        si = no = 0
        for _, m in idas:
            sa, sb = m['servos'][a], m['servos'][b]
            if 'arranca' not in sa or 'arranca' not in sb:
                continue
            comun = min(sa['termina'], sb['termina']) - max(sa['arranca'], sb['arranca'])
            corto = min(sa['termina'] - sa['arranca'], sb['termina'] - sb['arranca'])
            if comun >= 0.3 * max(corto, 0.1):
                si += 1
            else:
                no += 1
        return si + no > 0 and si / (si + no) >= JUNTOS_MIN

    grupos = [[orden[0]]]
    for n in orden[1:]:
        if superpuestos(grupos[-1][-1], n):
            grupos[-1].append(n)
        else:
            grupos.append([n])
    lineas.append('Tu orden: ' + '  ->  '.join(' + '.join(g) for g in grupos)
                  + '   (con "+" = los movés a la vez)')

    # Aproximación: la ÚLTIMA PAUSA antes del agarre (frenaste a mirar), si quedaba lejos del final
    offs = {n: [] for n in SERVOS_BRAZO}
    con_pausa = 0
    for _, m in idas:
        t, S = m['t'], m['S']
        quieto = np.r_[np.all(np.abs(np.diff(S, axis=0)) < MOV_MIN, axis=1), False]
        pose_pausa, racha_t, k_ini = None, 0.0, 0
        for k in range(len(quieto) - 1):
            if quieto[k]:
                if racha_t == 0.0:
                    k_ini = k
                racha_t += t[k + 1] - t[k]
            else:
                if racha_t >= QUIETO_S and np.max(np.abs(S[k_ini] - S[-1])) >= UMBRAL_MOV \
                        and k_ini > 0:
                    pose_pausa = S[k_ini]
                racha_t = 0.0
        if pose_pausa is None:
            continue
        con_pausa += 1
        for j_, n in enumerate(SERVOS_BRAZO):
            offs[n].append(float(pose_pausa[j_] - S[-1][j_]))
    aproximacion = {}
    if con_pausa >= len(idas) / 2:
        for n, v in offs.items():
            med = float(np.median(v))
            if abs(med) >= UMBRAL_MOV:
                aproximacion[n] = round(med, 1)
    if aproximacion:
        lineas.append('Aproximación: antes del agarre solés frenar a mirar con el brazo en '
                      + ', '.join(f'{n} {v:+.1f}°' for n, v in aproximacion.items())
                      + f' del agarre ({con_pausa} de {len(idas)} veces). El plan pasa por ahí y'
                      ' después entra despacio.')
    else:
        lineas.append('Aproximación: no frenás antes del agarre (o muy cerca): sin pose previa.')

    # Tiempo del plan optimizado para la mediana de las idas
    planes = []
    for _, m in idas:
        pose = {n: m['servos'][n]['desde'] for n in SERVOS_BRAZO}
        meta = {n: m['servos'][n]['hasta'] for n in SERVOS_BRAZO}
        total = 0.0
        for g in grupos:
            tiempos = []
            for n in g:
                destino = meta[n] + aproximacion.get(n, 0.0)
                tiempos.append(_tiempo_robot(n, pose[n], destino))
                pose[n] = destino
            total += max(tiempos)
        if aproximacion:                                        # último tramo, todos juntos
            total += max(_tiempo_robot(n, pose[n], meta[n]) for n in aproximacion)
        planes.append(total)
    plan = float(np.median(planes))
    lineas.append(f'Plan optimizado (mismo orden, sin pausas ni idas y vueltas, a la velocidad '
                  f'del robot): {plan:.1f} s contra tus {np.median(dur):.1f} s')
    secuencia = {'grupos': grupos, 'aproximacion': aproximacion, 'velocidades': VEL_ROBOT,
                 'n_recorridos': len(idas), 'tiempo_usuario_s': round(float(np.median(dur)), 1),
                 'tiempo_plan_s': round(plan, 1), 'fecha': time.strftime('%Y-%m-%d %H:%M:%S')}
    return '\n'.join(lineas), secuencia


def guardar_secuencia(secuencia, ruta=SECUENCIA_RUTA):
    ruta = os.path.expanduser(ruta)
    os.makedirs(os.path.dirname(ruta), exist_ok=True)
    with open(ruta, 'w') as fh:
        json.dump(secuencia, fh, indent=1)


def error_esperado(muestras, medida, vecinos=VECINOS):
    """Cuánto se puede equivocar acá: el error del examen de las muestras vecinas (por servo).

    Si las muestras parecidas a este cubo se predicen mal entre ellas, esta también va a salir
    mal: es una zona poco enseñada (o donde agarraste distinto cada vez).
    """
    if len(muestras) < 4:
        return None
    esc = _escalas(muestras)
    q = np.array([(medida[k] - esc[k][0]) / esc[k][1] for k in ENTRADAS])
    X = np.array([[(m[k] - esc[k][0]) / esc[k][1] for k in ENTRADAS] for m in muestras])
    cerca = np.argsort(np.linalg.norm(X - q, axis=1))[:vecinos]
    errores = {k: [] for k in SALIDAS}
    for i in cerca:
        pose, _ = predecir(muestras[:i] + muestras[i + 1:], muestras[i], vecinos,
                           sentido=sentido_base(muestras[i]))
        for k in SALIDAS:
            errores[k].append(abs(pose[k] - muestras[i][k]))
    return {k: round(float(np.mean(v)), 1) for k, v in errores.items()}


def cierre_aprendido(muestras):
    """Cómo cerrás la pinza a mano después de M (de los recorridos) -> (ángulo, espera s) o None.

    ángulo: hasta dónde la cerrás (mediana del mínimo después de M).
    espera: cuánto la tenés cerrada antes de empezar a subir el hombro (mediana).
    """
    angulos, esperas = [], []
    for m in muestras:
        r = m.get('recorrido')
        if not r or r.get('i_agarre') is None:
            continue
        P = np.array([p[:5] for p in r['puntos']], dtype=float)
        i = r['i_agarre']
        if len(P) - i < 3:
            continue
        pinza, hombro, t = P[i:, 4], P[i:, 2], P[i:, 0]
        k = int(np.argmin(pinza))
        angulos.append(float(pinza[k]))
        sube = np.nonzero(hombro[k:] > hombro[0] + 3.0)[0]
        if len(sube):
            esperas.append(float(t[k + sube[0]] - t[k]))
    if len(angulos) < 3:
        return None
    return (round(float(np.median(angulos)), 1),
            round(float(np.median(esperas)), 1) if esperas else 1.0)


def apertura_aprendida(muestras, minimo=40.0):
    """Cuánto abrís la pinza al bajar a agarrar (mediana de la pinza en M) o None.

    8/12: vos bajás con ~68°; el robot abría a 91° (del todo) y al cerrar un dedo barría el
    cubo de costado antes de rodearlo. Menos de 'minimo' no se usa (M apretada ya cerrando).
    """
    v = [m['pinza'] for m in muestras if m.get('pinza') is not None and m['pinza'] >= minimo]
    return round(float(np.median(v)), 1) if len(v) >= 3 else None


def cargar_secuencia(ruta=SECUENCIA_RUTA):
    try:
        with open(os.path.expanduser(ruta)) as fh:
            s = json.load(fh)
        if s.get('grupos'):
            return s
    except (OSError, ValueError):
        pass
    return None
