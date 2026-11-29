#!/usr/bin/env python3
"""
Panel de control remoto del robot: lo maneja por teclado, ve todos los sensores en vivo y graba las pruebas.

    python3 tools/remoto/panel_remoto.py                 # busca el robot solo, por la red
    python3 tools/remoto/panel_remoto.py --robot 192.168.1.50
    # y abrir http://localhost:8090 en el navegador

Habla con el firmware firmware/s3_remoto (ESP32-S3) por UDP, puerto 4210, con comandos de texto. No necesita ROS.
  - Flechas: ruedas.   Teclado numerico: 4/6 base, 8/2 hombro, 7/1 codo, 9/3 pinza, 5 pose de reposo.
  - Control individual: un deslizador por rueda (comando "m") y, para cada servo, deslizador + limites min/max/reposo editables.
    Los limites se guardan en ~/caid/config/brazo_calibracion.json: el mismo archivo y formato que la ventana de sliders brazo_sliders.py.
    El firmware no los guarda: este programa se los vuelve a mandar al conectar y si el robot se reinicia.
    Lo mismo con el sentido de cada rueda (~/caid/config/ruedas_calibracion.json).
  - Prueba de arranque: sube el PWM de cada rueda y mide con el encoder desde que % gira y por debajo de cual se detiene.
  - Ajustes de la ESP32-CAM (espejo, volteo, brillo...) en vivo, con boton para guardarlos (~/caid/config/camara_ajustes.json).
  - Actualiza el firmware del robot por Wi-Fi (ver tools/remoto/ota.py).
  - El navegador manda el estado de las teclas ~20 veces por segundo. Si deja de mandar (se cierra la pestaña, se
    pierde el Wi-Fi...), este programa manda "d 0 0" y el firmware, ademas, frena solo a los 500 ms sin ordenes.
  - Graba cada prueba en CSV (todos los sensores + lo que mandaste) en --datos (por defecto ~/caid_datos/remoto).
    Las que te gustan se marcan "Buena" y se copian a la subcarpeta buenas/.
"""
import argparse
import csv
import ipaddress
import json
import math
import os
import re
import shutil
import socket
import subprocess
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from ota import BIN as OTA_BIN, OtaError, esperar_robot, subir as ota_subir

PUERTO_ROBOT = 4210
COLS_T = ['ms', 'e_FL', 'e_FR', 'e_RL', 'e_RR', 'r_FL', 'r_FR', 'r_RL', 'r_RR', 'p_FL', 'p_FR', 'p_RL', 'p_RR',
          'son_F', 'son_D', 'son_I', 'ax', 'ay', 'az', 'gx', 'gy', 'gz', 'yaw', 'yaw_rate', 'temp', 'imu_err']
COLS_S = ['ms', 'rssi', 'cap', 'wd', 'vel_servo', 'imu_ok', 'activos', 'sv_base', 'sv_hombro', 'sv_codo', 'sv_pinza',
          'lmin_base', 'lmax_base', 'lmin_hombro', 'lmax_hombro', 'lmin_codo', 'lmax_codo', 'lmin_pinza', 'lmax_pinza',
          'pol_FL', 'pol_FR', 'pol_RL', 'pol_RR']
RUEDAS = ['FL', 'FR', 'RL', 'RR']
# Servos: (minimo, maximo, pose de reposo) de arranque: los mismos limites que el firmware. El orden es el del firmware.
SERVOS = {'base': (0, 180, 95), 'hombro': (10, 125, 60), 'codo': (80, 200, 180), 'pinza': (100, 180, 150)}
# Tope absoluto de cada servo (fijo en el firmware): los limites nunca lo pasan. 180 grados = 2500 us; el codo llega a 200.
TOPES = {'base': 180.0, 'hombro': 180.0, 'codo': 200.0, 'pinza': 180.0}
ANCHO_MIN = 1.0                                   # un rango de limites tiene que medir al menos 1 grado
CAL_RUTA = os.path.expanduser('~/caid/config/brazo_calibracion.json')   # el mismo archivo y formato que la ventana brazo_sliders.py
RUEDAS_RUTA = os.path.expanduser('~/caid/config/ruedas_calibracion.json')   # sentido de cada rueda y resultados de la prueba de arranque
CAM_RUTA = os.path.expanduser('~/caid/config/camara_ajustes.json')          # ajustes de la ESP32-CAM guardados desde el panel
CAM_DEFECTO = '192.168.0.50'                                                  # IP fija de la camara (secrets.h de esp32_cam)
# Ajustes de la camara que se pueden cambiar y guardar: nombre -> (minimo, maximo). fps_max solo si el firmware de la camara lo informa.
CAM_AJUSTES = {'hmirror': (0, 1), 'vflip': (0, 1), 'brightness': (-2, 2), 'contrast': (-2, 2), 'saturation': (-2, 2),
               'quality': (4, 63), 'framesize': (0, 13)}
# Comandos "crudos" que el navegador puede mandar tal cual (todo lo demas se rechaza)
CMD_OK = re.compile(r'^(cal|yaw0|z|x|info|cap \d{1,3}|wd \d{1,5}|vel \d{1,4}|tele \d{1,3})$')


def limitar(x, lo, hi):
    return max(lo, min(hi, x))


def rango_valido(nombre, lo, hi):
    return all(math.isfinite(x) for x in (lo, hi)) and 0.0 <= lo and hi <= TOPES[nombre] and hi - lo >= ANCHO_MIN


def cargar_cal(ruta):
    """{servo: [min, max, reposo]} con lo guardado. Lo que falte o no sea valido se queda con el valor de arranque.
    Acepta la clave vieja 'centro' como 'reposo' (la de la version 2 de la ventana brazo_sliders.py)."""
    cal = {n: [float(x) for x in v] for n, v in SERVOS.items()}
    try:
        with open(ruta) as f:
            crudo = json.load(f)
    except (OSError, ValueError):
        return cal
    for n in cal:
        try:
            c = crudo[n]
            lo, hi = float(c['min']), float(c['max'])
        except (KeyError, TypeError, ValueError):
            continue
        if not rango_valido(n, lo, hi):
            continue
        try:
            reposo = float(c['reposo'] if 'reposo' in c else c['centro'])
        except (KeyError, TypeError, ValueError):
            reposo = cal[n][2]
        if not math.isfinite(reposo):
            reposo = cal[n][2]
        cal[n] = [lo, hi, limitar(reposo, lo, hi)]
    return cal


def guardar_json(ruta, datos):
    """Escribe de a un archivo temporal y lo renombra: si se corta a medias no queda un JSON roto."""
    os.makedirs(os.path.dirname(ruta), exist_ok=True)
    tmp = ruta + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(datos, f, indent=2)
    os.replace(tmp, ruta)


def cargar_json(ruta, defecto):
    try:
        with open(ruta) as f:
            d = json.load(f)
    except (OSError, ValueError):
        return defecto
    return d if isinstance(d, type(defecto)) else defecto


def guardar_cal(cal, ruta):
    guardar_json(ruta, {n: {'min': c[0], 'max': c[1], 'reposo': c[2]} for n, c in cal.items()})


def cargar_ruedas(ruta):
    """{'pol': {rueda: 1|-1}, 'arranque': {...}} con lo guardado; lo que falte o no sea valido queda por defecto."""
    d = cargar_json(ruta, {})
    pol = d.get('pol') if isinstance(d.get('pol'), dict) else {}
    return {'pol': {w: (pol[w] if isinstance(pol.get(w), int) and not isinstance(pol.get(w), bool) and pol[w] in (1, -1) else 1)
                    for w in RUEDAS},
            'arranque': d.get('arranque') if isinstance(d.get('arranque'), dict) else {}}


def broadcasts():
    """Direcciones de broadcast de cada interfaz de red (para encontrar al robot sin saber su IP)."""
    salida = {'255.255.255.255'}
    try:
        texto = subprocess.run(['ip', '-4', '-o', 'addr', 'show'], capture_output=True, text=True, timeout=2).stdout
        for m in re.finditer(r'inet (\d+\.\d+\.\d+\.\d+/\d+)', texto):
            red = ipaddress.ip_interface(m.group(1)).network
            if not red.is_loopback and red.prefixlen < 31:
                salida.add(str(red.broadcast_address))
    except (OSError, subprocess.SubprocessError, ValueError):
        pass
    return sorted(salida)


class Grabador:
    """Una prueba = un CSV con una fila por cada paquete de telemetria."""

    def __init__(self, carpeta):
        self.carpeta = carpeta
        self.f = None
        self.w = None
        self.archivo = None
        self.etiqueta = ''
        self.nota = ''
        self.filas = 0
        self.t0 = 0.0
        self.marca = ''
        self.ultima = None            # {'archivo', 'buena'}
        self.lock = threading.Lock()

    def activo(self):
        return self.f is not None

    def iniciar(self, etiqueta, nota):
        with self.lock:
            if self.f:
                return
            os.makedirs(self.carpeta, exist_ok=True)
            etiqueta = re.sub(r'[^A-Za-z0-9_-]', '_', etiqueta or 'libre')
            self.archivo = os.path.join(self.carpeta, f'{time.strftime("%Y%m%d_%H%M%S")}_{etiqueta}.csv')
            self.f = open(self.archivo, 'w', newline='')
            self.w = csv.writer(self.f)
            self.w.writerow(['t_pc'] + COLS_T + ['cmd_izq', 'cmd_der', 'cmd_FL', 'cmd_FR', 'cmd_RL', 'cmd_RR', 'potencia',
                                                 'sv_base', 'sv_hombro', 'sv_codo', 'sv_pinza', 'marca', 'etiqueta'])
            self.etiqueta, self.nota, self.filas, self.t0, self.marca = etiqueta, nota, 0, time.time(), ''

    def fila(self, T, mando, brazo):
        with self.lock:
            if not self.f:
                return
            self.w.writerow([f'{time.time():.3f}'] + [T.get(c, '') for c in COLS_T] +
                            [mando['izq'], mando['der']] + [mando['c'][w] for w in RUEDAS] + [mando['v']] +
                            [brazo[n] for n in SERVOS] + [self.marca, self.etiqueta])
            self.marca = ''
            self.filas += 1

    def parar(self):
        with self.lock:
            if not self.f:
                return None
            self.f.close()
            self.f = None
            meta = {'etiqueta': self.etiqueta, 'nota': self.nota, 'filas': self.filas,
                    'segundos': round(time.time() - self.t0, 1), 'buena': False}
            with open(self.archivo[:-4] + '.json', 'w') as fh:
                json.dump(meta, fh, indent=1, ensure_ascii=False)
            self.ultima = {'archivo': self.archivo, 'buena': False, **meta}
            return self.ultima

    def buena(self):
        with self.lock:
            if not self.ultima or self.f:
                raise ValueError('primero parar la grabacion')
            destino = os.path.join(self.carpeta, 'buenas')
            os.makedirs(destino, exist_ok=True)
            base = self.ultima['archivo'][:-4]
            meta = dict(json.load(open(base + '.json')), buena=True)
            json.dump(meta, open(base + '.json', 'w'), indent=1, ensure_ascii=False)
            for ext in ('.csv', '.json'):
                shutil.copy(base + ext, destino)
            self.ultima['buena'] = True
            return destino


class Cancelada(Exception):
    pass


class PruebaArranque:
    """Sube el PWM de una rueda de a poco y, con el encoder, mide desde que % empieza a girar y por debajo de cual se detiene.

    Va de `desde` a `hasta` de a `paso` % (esperando `espera` s en cada escalon), y baja de nuevo. Con "curva" sigue subiendo hasta
    el maximo (queda la curva velocidad contra PWM, util para calibrar el simulador); sin "curva" baja apenas arranca.
    Sube el tope de potencia del robot a 100 % mientras dura y lo restaura al terminar. SOLO CON LAS RUEDAS EN EL AIRE.
    Si se cancela, se cae la conexion o este programa se cierra, el robot frena solo (perro guardian de 500 ms)."""
    UMBRAL = 2                      # flancos del encoder en un escalon para decir "se esta moviendo"

    def __init__(self, robot):
        self.r = robot
        self.cancel = threading.Event()
        self.hilo = None
        self.estado = 'libre'       # libre | corriendo | lista | cancelada | error
        self.msg = ''
        self.rueda = ''
        self.pct = 0
        self.fase = ''
        self.res = {}
        self.params = {}

    def activa(self):
        return self.hilo is not None and self.hilo.is_alive()

    def cancelar(self):
        self.cancel.set()

    def iniciar(self, ruedas, sentido, desde, hasta, paso, espera, curva, aire):
        if self.activa():
            raise ValueError('ya hay una prueba en curso')
        if not aire:
            raise ValueError('confirma que las ruedas estan en el aire')
        if not self.r.conectado() or not self.r.T:
            raise ValueError('el robot no esta conectado')
        lista = RUEDAS if ruedas in (None, 'todas') else [str(ruedas).upper()]
        if any(w not in RUEDAS for w in lista):
            raise ValueError('rueda desconocida')
        sentido = 1 if int(sentido) >= 0 else -1
        desde, hasta, paso, espera = int(desde), int(hasta), int(paso), float(espera)
        if not (0 <= desde < hasta <= 100) or not 1 <= paso <= 20 or not 0.2 <= espera <= 3.0:
            raise ValueError('rangos no validos: desde < hasta (0 a 100), paso 1 a 20 y espera 0,2 a 3 s')
        self.params = {'ruedas': lista, 'sentido': sentido, 'desde': desde, 'hasta': hasta, 'paso': paso, 'espera': espera,
                       'curva': bool(curva)}
        self.cancel.clear()
        self.res, self.estado, self.msg, self.rueda, self.pct, self.fase = {}, 'corriendo', '', '', 0, ''
        self.hilo = threading.Thread(target=self._correr, args=(lista, sentido, desde, hasta, paso, espera, bool(curva)), daemon=True)
        self.hilo.start()

    # ----- lo que hace el hilo -----
    def _vigilar(self):
        if self.cancel.is_set():
            raise Cancelada()
        if not self.r.conectado():
            raise ValueError('se perdio la conexion con el robot')

    def _poner(self, w, pct):
        self.r.ind.update(activo=True, v={x: (float(pct) if x == w else 0.0) for x in RUEDAS}, t_pc=time.time())

    def _quieta(self, seg):
        fin = time.time() + seg
        while time.time() < fin:
            self._vigilar()
            self._poner('', 0)
            time.sleep(0.05)

    def _medir(self, w, pct, espera):
        """Manda `pct` a la rueda `w` durante `espera` s. Devuelve (flancos contados con el encoder, flancos/s al final).
        Solo cuenta la segunda parte de la espera: al cambiar de escalon la rueda sigue girando un rato por inercia
        (o tarda en arrancar) y eso no tiene que contar para el escalon nuevo."""
        t0 = time.time()
        asentar, fin = t0 + 0.4 * espera, t0 + espera
        e0 = None
        while time.time() < fin:
            self._vigilar()
            self._poner(w, pct)
            if e0 is None and time.time() >= asentar:
                e0 = self.r.T.get('e_' + w)
            time.sleep(0.05)
        e1, rate = self.r.T.get('e_' + w), self.r.T.get('r_' + w)
        if e0 is None or e1 is None:
            raise ValueError('el robot no esta mandando telemetria')
        return abs(e1 - e0), rate

    def _una(self, w, sentido, desde, hasta, paso, espera, curva):
        sub, baj, arranca, top = [], [], None, desde
        self.fase = 'subiendo'
        for pct in range(desde, hasta + 1, paso):
            self.pct, top = pct, pct
            c, rate = self._medir(w, sentido * pct, espera)
            sub.append({'pct': pct, 'cuentas': c, 'flancos_s': rate})
            if arranca is None and c >= self.UMBRAL:
                arranca = pct
                if not curva:
                    break
        frena = None
        if arranca is not None:
            self.fase = 'bajando'
            for pct in range(top, desde - 1, -paso):
                self.pct = pct
                c, rate = self._medir(w, sentido * pct, espera)
                baj.append({'pct': pct, 'cuentas': c, 'flancos_s': rate})
                if c < self.UMBRAL:
                    break
                frena = pct
        return {'arranca': arranca, 'frena': frena, 'subida': sub, 'bajada': baj}

    def _correr(self, lista, sentido, desde, hasta, paso, espera, curva):
        r = self.r
        cap_antes = r.S.get('cap', 60.0)
        try:
            r.enviar('cap 100')                       # el tope del robot (60 % por defecto) no dejaria llegar a 100
            self._quieta(0.4)
            for w in lista:
                self.rueda = w
                self.res[w] = self._una(w, sentido, desde, hasta, paso, espera, curva)
                self.fase = 'descanso'
                self._quieta(0.8)
            self.estado = 'lista'
            self.msg = ' · '.join(f'{w}: ' + (f'arranca a {x["arranca"]} %' + (f', se detiene a {x["frena"]} %' if x['frena'] is not None else '')
                                              if x['arranca'] is not None else f'no giro hasta {hasta} %') for w, x in self.res.items())
        except Cancelada:
            self.estado, self.msg = 'cancelada', 'cancelada'
        except Exception as e:                        # cualquier fallo: frenar y avisar, nunca dejar el tope en 100
            self.estado, self.msg = 'error', str(e)
        finally:
            self.rueda, self.fase, self.pct = '', '', 0
            r.ind.update(activo=False, v={x: 0.0 for x in RUEDAS}, t_pc=0.0)
            for _ in range(3):                        # UDP puede perder un paquete: se repite
                r.enviar('x')
                r.enviar(f'cap {cap_antes:.0f}')
                time.sleep(0.1)
            try:
                guardar_json(os.path.join(r.grab.carpeta, f'arranque_{time.strftime("%Y%m%d_%H%M%S")}.json'),
                             {'fecha': time.strftime('%Y-%m-%d %H:%M:%S'), 'estado': self.estado, 'params': self.params,
                              'cap_antes': cap_antes, 'resultados': self.res})
            except OSError:
                pass

    def datos(self):
        return {'estado': self.estado, 'msg': self.msg, 'rueda': self.rueda, 'pct': self.pct, 'fase': self.fase,
                'res': self.res, 'params': self.params, 'activa': self.activa()}


class Camara(threading.Thread):
    """La ESP32-CAM: lee sus ajustes (/status), los cambia en vivo (/control) y los guarda. Como la camara olvida todo al
    reiniciarse, cuando vuelve a aparecer (o se reinicia) se le mandan los ajustes guardados."""

    def __init__(self, destino, ruta):
        super().__init__(daemon=True)
        host, _, puerto = destino.partition(':')
        ipaddress.ip_address(host)                    # solo IPs: no se le pide nada a nombres raros
        self.host, self.puerto = host, int(puerto or 80)
        self.ruta = ruta
        self.guardada = {k: v for k, v in cargar_json(ruta, {}).items() if isinstance(v, int) and not isinstance(v, bool)}
        self.status = None
        self.ult_uptime = None
        self.sucio = False                            # hay cambios sin guardar
        self.msg = ''

    def get(self, ruta, timeout=2.5):
        with urllib.request.urlopen(f'http://{self.host}:{self.puerto}{ruta}', timeout=timeout) as r:
            return r.read()

    def rangos(self):
        r = dict(CAM_AJUSTES)
        if self.status and 'fps_max' in self.status:
            r['fps_max'] = (0, 60)
        return r

    def run(self):
        while True:
            try:
                st = json.loads(self.get('/status'))
                up = st.get('uptime_s')
                nueva = self.status is None or (up is not None and self.ult_uptime is not None and up < self.ult_uptime)
                self.status, self.ult_uptime = st, up
                if nueva and self.guardada:
                    self.aplicar_guardada()
            except (OSError, ValueError):
                self.status, self.ult_uptime = None, None
            time.sleep(3.0)

    def ajustar(self, var, val, usuario=True):
        rangos = self.rangos()
        if var not in rangos:
            raise ValueError(f'ajuste desconocido: {var}')
        lo, hi = rangos[var]
        v = int(max(lo, min(hi, int(val))))
        self.get(f'/control?var={var}&val={v}')
        if self.status is not None:
            self.status[var] = v
        if usuario:
            self.sucio, self.msg = True, ''
        return v

    def aplicar_guardada(self):
        for var, val in self.guardada.items():
            if var in self.rangos():
                try:
                    self.ajustar(var, val, usuario=False)
                except (OSError, ValueError):
                    break

    def guardar(self):
        st = json.loads(self.get('/status'))
        self.status = st
        bloque = {k: int(st[k]) for k in self.rangos() if k in st}
        guardar_json(self.ruta, bloque)
        self.guardada, self.sucio, self.msg = bloque, False, f'guardado en {self.ruta}'

    def datos(self):
        st = self.status
        return {'ip': self.host, 'ok': st is not None, 'rangos': self.rangos(), 'guardada': self.guardada,
                'ajustes': {k: st.get(k) for k in self.rangos()} if st else None,
                'fps': st.get('fps') if st else None, 'rssi': st.get('rssi_dbm') if st else None,
                'sucio': self.sucio, 'msg': self.msg, 'ruta': self.ruta,
                'url': f'http://{self.host}:81/stream'}


class Robot:
    def __init__(self, ip, datos, ruta_cal=CAL_RUTA, ruta_ruedas=RUEDAS_RUTA, camara=CAM_DEFECTO, ruta_cam=CAM_RUTA):
        self.ip_fija = ip
        self.ruta_cal = ruta_cal
        self.ruta_ruedas = ruta_ruedas
        cfg_ruedas = cargar_ruedas(ruta_ruedas)
        self.pol = cfg_ruedas['pol']                  # sentido de cada rueda (1 o -1): lo que la PC le manda al robot
        self.arranque_guardado = cfg_ruedas['arranque']
        self.ruedas_sin_guardar = False
        self.ruedas_msg = ''
        self.t_pol = {}
        self.version = ''
        self.ota = {'estado': 'libre', 'pct': 0.0, 'msg': ''}
        self.cal = cargar_cal(ruta_cal)               # {servo: [min, max, reposo]}: lo que la PC le manda al robot
        self.cal_sin_guardar = False
        self.cal_msg = ''
        self.t_lim = {}                               # cuando se le mando por ultima vez "lim" a cada servo
        self.t_brazo = 0.0                            # ultimo cambio de servos hecho desde aca
        self.brazo_on = {n: False for n in SERVOS}
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.sock.bind(('', 0))
        self.sock.settimeout(0.2)
        self.addr = None
        self.t_rx = 0.0
        self.T = {}
        self.S = {}
        self.rtt_ms = None
        self.msgs = []
        self.mando = {'f': 0, 't': 0, 'v': 40, 'g': 0.7, 'izq': 0, 'der': 0, 't_pc': 0.0, 'c': {w: 0 for w in RUEDAS}}
        self.ind = {'activo': False, 'v': {w: 0.0 for w in RUEDAS}, 't_pc': 0.0}     # control individual de ruedas
        self.brazo = {n: self.cal[n][2] for n in SERVOS}
        self.grab = Grabador(datos)
        self.prueba = PruebaArranque(self)
        self.cam = Camara(camara, ruta_cam)
        self.cam.start()
        threading.Thread(target=self.rx, daemon=True).start()
        threading.Thread(target=self.tx, daemon=True).start()

    # ----- red -----
    def conectado(self):
        return self.addr is not None and time.time() - self.t_rx < 1.5

    def enviar(self, texto, destino=None):
        try:
            self.sock.sendto(texto.encode(), destino or self.addr)
        except OSError:
            pass

    def rx(self):
        while True:
            try:
                datos, de = self.sock.recvfrom(1024)
            except socket.timeout:
                continue
            except OSError:
                time.sleep(0.2)
                continue
            self.t_rx = time.time()
            if self.addr != (de[0], PUERTO_ROBOT):
                self.addr = (de[0], PUERTO_ROBOT)
            for linea in datos.decode(errors='replace').splitlines():
                self.linea(linea.strip())

    def linea(self, l):
        if l.startswith('T,'):
            try:
                v = l.split(',')[1:]
                self.T = {c: float(x) for c, x in zip(COLS_T, v)}
            except ValueError:
                return
            self.grab.fila(self.T, self.mando, self.brazo)
        elif l.startswith('S,'):
            try:
                self.S = {c: float(x) for c, x in zip(COLS_S, l.split(',')[1:])}
            except ValueError:
                return
            self.sincronizar_servos()
        elif l.startswith('HOLA'):
            self.version = l[5:].strip()
            self.msgs = (self.msgs + [l])[-12:]
        elif l.startswith('PONG'):
            try:
                self.rtt_ms = round((time.time() - float(l.split()[1])) * 1000, 1)
            except (ValueError, IndexError):
                pass
        elif l:
            self.msgs = (self.msgs + [l])[-12:]

    def tx(self):
        ult_ping = ult_busca = 0.0
        while True:
            time.sleep(0.05)
            ahora = time.time()
            if not self.conectado():
                if ahora - ult_busca > 1.0:             # busca al robot: broadcast en cada interfaz (o la IP fija)
                    ult_busca = ahora
                    destinos = [self.ip_fija] if self.ip_fija else broadcasts()
                    for d in destinos:
                        self.enviar('hola', (d, PUERTO_ROBOT))
                continue
            m, ind = self.mando, self.ind
            if ind['activo'] and ahora - ind['t_pc'] <= 0.4:     # control individual: una orden "m" por rueda
                v = [ind['v'][w] for w in RUEDAS]
                for w, x in zip(RUEDAS, v):
                    self.enviar(f'm {w.lower()} {x:.0f}')
                izq, der = (v[0] + v[2]) / 2, (v[1] + v[3]) / 2    # solo para mostrar en el panel
                m['c'] = {w: round(x) for w, x in zip(RUEDAS, v)}
            else:
                if ahora - m['t_pc'] > 0.4:             # el navegador dejo de mandar teclas: quieto
                    izq = der = 0
                else:
                    izq = max(-100, min(100, (m['f'] + m['t'] * m['g']) * m['v']))
                    der = max(-100, min(100, (m['f'] - m['t'] * m['g']) * m['v']))
                self.enviar(f'd {izq:.0f} {der:.0f}')
                m['c'] = {'FL': round(izq), 'FR': round(der), 'RL': round(izq), 'RR': round(der)}
            m['izq'], m['der'] = round(izq), round(der)
            if ahora - ult_ping > 1.0:
                ult_ping = ahora
                self.enviar(f'ping {ahora:.3f}')

    # ----- ordenes del navegador -----
    def poner_mando(self, f, t, v, g):
        self.mando.update(f=max(-1, min(1, int(f))), t=max(-1, min(1, int(t))), v=max(0, min(100, float(v))),
                          g=max(0.0, min(1.5, float(g))), t_pc=time.time())

    def poner_ruedas(self, activo, valores):
        """Control individual: valores = {'fl': pct, 'fr': pct, 'rl': pct, 'rr': pct}. El navegador lo manda ~20 veces por segundo;
        si deja de mandar, tx() vuelve a las flechas (quietas) y el robot frena."""
        if self.prueba.activa():
            return                                    # la prueba de arranque maneja las ruedas
        v = {}
        for w in RUEDAS:
            x = float(valores[w.lower()])
            if not math.isfinite(x):
                raise ValueError('valor de rueda no valido')
            v[w] = limitar(x, -100.0, 100.0)
        self.ind.update(activo=bool(activo), v=v, t_pc=time.time())

    def mover_servo(self, nombre, grados):
        lo, hi, _ = self.cal[nombre]
        g = float(grados)
        if not math.isfinite(g):
            raise ValueError('angulo no valido')
        g = limitar(g, lo, hi)
        self.brazo[nombre] = g
        self.brazo_on[nombre] = True
        self.t_brazo = time.time()
        self.enviar(f'sv {nombre} {g:.1f}')

    def soltar_servo(self, nombre):
        self.brazo_on[nombre] = False
        self.t_brazo = time.time()
        self.enviar(f'sv {nombre} off')

    def activar_brazo(self):
        for n in SERVOS:
            self.mover_servo(n, self.cal[n][2])

    def soltar_brazo(self):
        for n in SERVOS:
            self.brazo_on[n] = False
        self.t_brazo = time.time()
        self.enviar('sv off')

    def poner_limites(self, nombre, lo, hi, reposo):
        """Cambia los limites y el reposo de un servo: se lo manda al robot (que los vuelve a validar) y queda "sin guardar"."""
        if nombre not in self.cal:
            raise ValueError('servo desconocido')
        lo, hi, reposo = (round(float(x), 1) for x in (lo, hi, reposo))
        if not all(math.isfinite(x) for x in (lo, hi, reposo)):
            raise ValueError('numero no valido')
        if not rango_valido(nombre, lo, hi):
            raise ValueError(f'{nombre}: el maximo tiene que superar al minimo en {ANCHO_MIN:g} grado como minimo y '
                             f'estar entre 0 y {TOPES[nombre]:g}')
        self.cal[nombre] = [lo, hi, limitar(reposo, lo, hi)]
        self.brazo[nombre] = limitar(self.brazo[nombre], lo, hi)
        self.cal_sin_guardar = True
        self.cal_msg = ''
        self.t_lim[nombre] = time.time()
        self.enviar(f'lim {nombre} {lo:g} {hi:g}')

    def guardar_limites(self):
        guardar_cal(self.cal, self.ruta_cal)
        self.cal_sin_guardar = False
        self.cal_msg = f'guardado en {self.ruta_cal}'

    def poner_pol(self, rueda, valor):
        """Invierte (o no) el sentido de una rueda: se lo manda al robot y queda "sin guardar"."""
        w = str(rueda).upper()
        if w not in RUEDAS:
            raise ValueError('rueda desconocida')
        v = int(valor)
        if v not in (1, -1):
            raise ValueError('el sentido es 1 o -1')
        self.pol[w] = v
        self.ruedas_sin_guardar, self.ruedas_msg = True, ''
        self.t_pol[w] = time.time()
        self.enviar(f'pol {w.lower()} {v}')

    def guardar_ruedas(self):
        arranque = dict(self.arranque_guardado)
        for w, x in self.prueba.res.items():
            arranque[w] = {'arranca': x['arranca'], 'frena': x['frena'], 'sentido': self.prueba.params.get('sentido'),
                           'fecha': time.strftime('%Y-%m-%d %H:%M')}
        guardar_json(self.ruta_ruedas, {'pol': dict(self.pol), 'arranque': arranque})
        self.arranque_guardado = arranque
        self.ruedas_sin_guardar, self.ruedas_msg = False, f'guardado en {self.ruta_ruedas}'

    def actualizar_firmware(self):
        if not self.conectado():
            raise ValueError('el robot no esta conectado')
        if self.ota['estado'] in ('subiendo', 'reiniciando'):
            raise ValueError('ya se esta actualizando')
        if not os.path.exists(OTA_BIN):
            raise ValueError('no encuentro el firmware compilado: corre idf.py build en firmware/s3_remoto')
        self.ota = {'estado': 'subiendo', 'pct': 0.0, 'msg': ''}
        threading.Thread(target=self._ota, args=(self.addr[0],), daemon=True).start()

    def _ota(self, ip):
        try:
            v = ota_subir(ip, OTA_BIN, None, lambda f: self.ota.update(pct=round(f * 100, 1)))
            self.ota.update(estado='reiniciando', pct=100.0, msg=f'enviado ({v}), reiniciando...')
            despues = esperar_robot(ip)
            self.ota.update(estado='listo' if despues else 'error',
                            msg=f'el robot volvio con {despues}' if despues else 'el robot no volvio a contestar en 60 s: apagalo y prendelo')
        except OtaError as e:
            self.ota = {'estado': 'error', 'pct': 0.0, 'msg': str(e)}

    def sincronizar_servos(self):
        """Cada vez que llega el estado "S": (1) si los limites del robot no son los de aca (recien conectado o reiniciado), se
        los vuelve a mandar; (2) si pasaron un rato desde el ultimo cambio hecho aca, los servos activos son los que dice el robot."""
        ahora = time.time()
        for n in SERVOS:
            a, b = self.S.get('lmin_' + n), self.S.get('lmax_' + n)
            if a is None or b is None:
                continue                                  # firmware viejo: no informa limites
            lo, hi, _ = self.cal[n]
            if (abs(a - lo) > 0.06 or abs(b - hi) > 0.06) and ahora - self.t_lim.get(n, 0.0) > 1.5:
                self.t_lim[n] = ahora
                self.enviar(f'lim {n} {lo:g} {hi:g}')
        for w in RUEDAS:                                  # sentido de las ruedas: igual, el firmware no lo recuerda
            p = self.S.get('pol_' + w)
            if p is not None and int(p) != self.pol[w] and ahora - self.t_pol.get(w, 0.0) > 1.5:
                self.t_pol[w] = ahora
                self.enviar(f'pol {w.lower()} {self.pol[w]}')
        if 'activos' in self.S and ahora - self.t_brazo > 1.5:
            mascara = int(self.S['activos'])
            self.brazo_on = {n: bool((mascara >> i) & 1) for i, n in enumerate(SERVOS)}

    def estado(self):
        g = self.grab
        con = self.conectado()
        lim_robot = {n: [self.S.get('lmin_' + n), self.S.get('lmax_' + n)] for n in SERVOS}
        return {'conectado': con, 'ip': self.addr[0] if self.addr else None, 'rtt_ms': self.rtt_ms,
                'T': self.T, 'S': self.S, 'mando': {k: self.mando[k] for k in ('izq', 'der', 'v', 'g')},
                'brazo': self.brazo, 'brazo_on': {n: con and self.brazo_on[n] for n in SERVOS}, 'msgs': self.msgs,
                'grabando': {'activo': g.activo(), 'archivo': os.path.basename(g.archivo) if g.archivo else None,
                             'filas': g.filas, 'segundos': round(time.time() - g.t0, 1) if g.activo() else 0},
                'ultima': g.ultima and {k: g.ultima[k] for k in ('archivo', 'buena', 'filas', 'segundos', 'etiqueta')},
                'servos': {n: list(c) for n, c in self.cal.items()}, 'topes': TOPES, 'lim_robot': lim_robot,
                'cal': {'sin_guardar': self.cal_sin_guardar, 'msg': self.cal_msg, 'ruta': self.ruta_cal},
                'pol': dict(self.pol),
                'ruedas_cfg': {'sin_guardar': self.ruedas_sin_guardar, 'msg': self.ruedas_msg, 'ruta': self.ruta_ruedas,
                               'arranque': self.arranque_guardado},
                'arranque': self.prueba.datos(), 'camara': self.cam.datos(), 'version': self.version, 'ota': self.estado_ota()}

    def estado_ota(self):
        o = dict(self.ota)
        try:
            st = os.stat(OTA_BIN)
            o['bin'] = {'ruta': os.path.relpath(OTA_BIN), 'bytes': st.st_size, 'fecha': time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(st.st_mtime))}
        except OSError:
            o['bin'] = None
        return o


def handler(robot, pagina):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _json(self, d, codigo=200):
            cuerpo = json.dumps(d).encode()
            self.send_response(codigo)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(cuerpo)))
            self.end_headers()
            self.wfile.write(cuerpo)

        def do_GET(self):
            if self.path in ('/', '/index.html'):
                with open(pagina, 'rb') as fh:
                    cuerpo = fh.read()
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Content-Length', str(len(cuerpo)))
                self.end_headers()
                self.wfile.write(cuerpo)
            elif self.path.startswith('/api/estado'):
                self._json(robot.estado())
            else:
                self.send_error(404)

        def do_POST(self):
            try:
                n = int(self.headers.get('Content-Length') or 0)
                d = json.loads(self.rfile.read(n) or b'{}')
                ruta = self.path
                if ruta == '/api/mando':
                    robot.poner_mando(d['f'], d['t'], d['v'], d['g'])
                elif ruta == '/api/ruedas':
                    robot.poner_ruedas(d.get('activo'), d)
                elif ruta == '/api/servo':
                    if d['nombre'] not in SERVOS:
                        raise ValueError('servo desconocido')
                    if d.get('off'):
                        robot.soltar_servo(d['nombre'])
                    else:
                        robot.mover_servo(d['nombre'], d['grados'])
                elif ruta == '/api/brazo':
                    {'activar': robot.activar_brazo, 'soltar': robot.soltar_brazo}[d['accion']]()
                elif ruta == '/api/limites':
                    robot.poner_limites(d['nombre'], d['min'], d['max'], d['reposo'])
                elif ruta == '/api/guardar_limites':
                    robot.guardar_limites()
                elif ruta == '/api/cmd':
                    if not CMD_OK.match(d['cmd']):
                        raise ValueError('comando no permitido')
                    if d['cmd'] == 'x':
                        robot.prueba.cancelar()               # PARAR tambien corta la prueba de arranque
                    robot.enviar(d['cmd'])
                elif ruta == '/api/pol':
                    robot.poner_pol(d['rueda'], d['valor'])
                elif ruta == '/api/guardar_ruedas':
                    robot.guardar_ruedas()
                elif ruta == '/api/arranque':
                    if d['accion'] == 'cancelar':
                        robot.prueba.cancelar()
                    else:
                        robot.prueba.iniciar(d.get('ruedas'), d.get('sentido', 1), d.get('desde', 10), d.get('hasta', 100),
                                             d.get('paso', 2), d.get('espera', 0.4), d.get('curva', True), d.get('aire'))
                elif ruta == '/api/cam/set':
                    robot.cam.ajustar(d['var'], d['val'])
                elif ruta == '/api/cam/guardar':
                    robot.cam.guardar()
                elif ruta == '/api/ota':
                    robot.actualizar_firmware()
                elif ruta == '/api/grabar':
                    if d['accion'] == 'iniciar':
                        robot.grab.iniciar(d.get('etiqueta'), d.get('nota', ''))
                    else:
                        robot.grab.parar()
                elif ruta == '/api/marca':
                    robot.grab.marca = str(d['texto'])[:80]
                elif ruta == '/api/buena':
                    robot.grab.buena()
                else:
                    self.send_error(404)
                    return
                self._json({'ok': True})
            except (KeyError, ValueError, TypeError, OSError) as e:
                self._json({'ok': False, 'error': str(e)}, 400)
    return H


def main():
    ap = argparse.ArgumentParser(description='Panel de control remoto del robot CAID')
    ap.add_argument('--robot', help='IP del robot (si no se da, lo busca por broadcast)')
    ap.add_argument('--puerto', type=int, default=8090, help='puerto web del panel (por defecto 8090)')
    ap.add_argument('--datos', default=os.path.expanduser('~/caid_datos/remoto'), help='carpeta de las grabaciones')
    ap.add_argument('--calibracion', default=CAL_RUTA, help='JSON con los limites y el reposo de los servos')
    ap.add_argument('--ruedas', default=RUEDAS_RUTA, help='JSON con el sentido de cada rueda')
    ap.add_argument('--camara', default=CAM_DEFECTO, help='IP de la ESP32-CAM (o IP:puerto); por defecto la IP fija de secrets.h')
    ap.add_argument('--ajustes-camara', default=CAM_RUTA, help='JSON con los ajustes de la camara que se guardan desde el panel')
    args = ap.parse_args()
    pagina = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'panel_remoto.html')
    robot = Robot(args.robot, args.datos, args.calibracion, args.ruedas, args.camara, args.ajustes_camara)
    srv = ThreadingHTTPServer(('0.0.0.0', args.puerto), handler(robot, pagina))
    srv.daemon_threads = True
    print(f'Panel en http://localhost:{args.puerto}   robot: {args.robot or "buscando por la red..."}   datos: {args.datos}')
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        robot.enviar('x') if robot.addr else None


if __name__ == '__main__':
    main()
