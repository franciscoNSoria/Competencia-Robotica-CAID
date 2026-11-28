#!/usr/bin/env python3
"""
Panel de control remoto del robot: lo maneja por teclado, ve todos los sensores en vivo y graba las pruebas.

    python3 tools/remoto/panel_remoto.py                 # busca el robot solo, por la red
    python3 tools/remoto/panel_remoto.py --robot 192.168.1.50
    # y abrir http://localhost:8090 en el navegador

Habla con el firmware firmware/s3_remoto (ESP32-S3) por UDP, puerto 4210, con comandos de texto. No necesita ROS.
  - Flechas: ruedas.   Teclado numerico: 4/6 base, 8/2 hombro, 7/1 codo, 9/3 pinza, 5 pose de reposo.
  - El navegador manda el estado de las teclas ~20 veces por segundo. Si deja de mandar (se cierra la pestaña, se
    pierde el Wi-Fi...), este programa manda "d 0 0" y el firmware, ademas, frena solo a los 500 ms sin ordenes.
  - Graba cada prueba en CSV (todos los sensores + lo que mandaste) en --datos (por defecto ~/caid_datos/remoto).
    Las que te gustan se marcan "Buena" y se copian a la subcarpeta buenas/.
"""
import argparse
import csv
import ipaddress
import json
import os
import re
import shutil
import socket
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PUERTO_ROBOT = 4210
COLS_T = ['ms', 'e_FL', 'e_FR', 'e_RL', 'e_RR', 'r_FL', 'r_FR', 'r_RL', 'r_RR', 'p_FL', 'p_FR', 'p_RL', 'p_RR',
          'son_F', 'son_D', 'son_I', 'ax', 'ay', 'az', 'gx', 'gy', 'gz', 'yaw', 'yaw_rate', 'temp', 'imu_err']
COLS_S = ['ms', 'rssi', 'cap', 'wd', 'vel_servo', 'imu_ok', 'activos', 'sv_base', 'sv_hombro', 'sv_codo', 'sv_pinza']
# Servos: (minimo, maximo, pose de reposo). Los mismos limites que el firmware.
SERVOS = {'base': (0, 180, 95), 'hombro': (10, 125, 60), 'codo': (80, 200, 180), 'pinza': (100, 180, 150)}
# Comandos "crudos" que el navegador puede mandar tal cual (todo lo demas se rechaza)
CMD_OK = re.compile(r'^(cal|yaw0|z|x|info|cap \d{1,3}|wd \d{1,5}|vel \d{1,4}|tele \d{1,3}|pol (fl|fr|rl|rr) -?1)$')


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
            self.w.writerow(['t_pc'] + COLS_T + ['cmd_izq', 'cmd_der', 'potencia', 'sv_base', 'sv_hombro', 'sv_codo',
                                                 'sv_pinza', 'marca', 'etiqueta'])
            self.etiqueta, self.nota, self.filas, self.t0, self.marca = etiqueta, nota, 0, time.time(), ''

    def fila(self, T, mando, brazo):
        with self.lock:
            if not self.f:
                return
            self.w.writerow([f'{time.time():.3f}'] + [T.get(c, '') for c in COLS_T] +
                            [mando['izq'], mando['der'], mando['v']] + [brazo[n] for n in SERVOS] +
                            [self.marca, self.etiqueta])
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


class Robot:
    def __init__(self, ip, datos):
        self.ip_fija = ip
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
        self.mando = {'f': 0, 't': 0, 'v': 40, 'g': 0.7, 'izq': 0, 'der': 0, 't_pc': 0.0}
        self.brazo = {n: float(p[2]) for n, p in SERVOS.items()}
        self.brazo_activo = False
        self.grab = Grabador(datos)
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
                pass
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
            m = self.mando
            if ahora - m['t_pc'] > 0.4:                 # el navegador dejo de mandar teclas: quieto
                izq = der = 0
            else:
                izq = max(-100, min(100, (m['f'] + m['t'] * m['g']) * m['v']))
                der = max(-100, min(100, (m['f'] - m['t'] * m['g']) * m['v']))
            m['izq'], m['der'] = round(izq), round(der)
            self.enviar(f'd {izq:.0f} {der:.0f}')
            if ahora - ult_ping > 1.0:
                ult_ping = ahora
                self.enviar(f'ping {ahora:.3f}')

    # ----- ordenes del navegador -----
    def poner_mando(self, f, t, v, g):
        self.mando.update(f=max(-1, min(1, int(f))), t=max(-1, min(1, int(t))), v=max(0, min(100, float(v))),
                          g=max(0.0, min(1.5, float(g))), t_pc=time.time())

    def mover_servo(self, nombre, grados):
        lo, hi, _ = SERVOS[nombre]
        g = max(lo, min(hi, float(grados)))
        self.brazo[nombre] = g
        self.enviar(f'sv {nombre} {g:.1f}')

    def activar_brazo(self):
        for n, (_, _, reposo) in SERVOS.items():
            self.mover_servo(n, reposo)
        self.brazo_activo = True

    def soltar_brazo(self):
        self.enviar('sv off')
        self.brazo_activo = False

    def estado(self):
        g = self.grab
        return {'conectado': self.conectado(), 'ip': self.addr[0] if self.addr else None, 'rtt_ms': self.rtt_ms,
                'T': self.T, 'S': self.S, 'mando': {k: self.mando[k] for k in ('izq', 'der', 'v', 'g')},
                'brazo': self.brazo, 'brazo_activo': self.brazo_activo, 'msgs': self.msgs,
                'grabando': {'activo': g.activo(), 'archivo': os.path.basename(g.archivo) if g.archivo else None,
                             'filas': g.filas, 'segundos': round(time.time() - g.t0, 1) if g.activo() else 0},
                'ultima': g.ultima and {k: g.ultima[k] for k in ('archivo', 'buena', 'filas', 'segundos', 'etiqueta')},
                'servos': {n: list(p) for n, p in SERVOS.items()}}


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
                elif ruta == '/api/servo':
                    robot.mover_servo(d['nombre'], d['grados'])
                elif ruta == '/api/brazo':
                    {'activar': robot.activar_brazo, 'soltar': robot.soltar_brazo}[d['accion']]()
                elif ruta == '/api/cmd':
                    if not CMD_OK.match(d['cmd']):
                        raise ValueError('comando no permitido')
                    robot.enviar(d['cmd'])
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
    args = ap.parse_args()
    pagina = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'panel_remoto.html')
    robot = Robot(args.robot, args.datos)
    srv = ThreadingHTTPServer(('0.0.0.0', args.puerto), handler(robot, pagina))
    srv.daemon_threads = True
    print(f'Panel en http://localhost:{args.puerto}   robot: {args.robot or "buscando por la red..."}   datos: {args.datos}')
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        robot.enviar('x') if robot.addr else None


if __name__ == '__main__':
    main()
