#!/usr/bin/env python3
"""
Robot de mentira: habla el mismo protocolo UDP que firmware/s3_remoto, para probar el panel sin el auto.

    python3 tools/remoto/robot_falso.py                       # escucha en el puerto 4210
    python3 tools/remoto/panel_remoto.py --robot 127.0.0.1    # en otra terminal

Simula: ruedas (los flancos/s salen de la potencia, y cada rueda arranca recien a su propio % de PWM, como las reales), un IMU con
ruido, un sonar frontal que se acerca a una pared al avanzar, servos con limites, el sentido de cada rueda, el perro guardian de
500 ms, el tope de potencia y la actualizacion por Wi-Fi (POST /ota en el puerto 8032, clave "caid").
NO es un modelo del robot real: es solo para probar los programas.
"""
import http.server
import math
import random
import socket
import threading
import time

PUERTO = 4210
PUERTO_OTA = 8032
VERSION = 's3_remoto 0.3.0 FALSO'
UMBRAL_ARRANQUE = [60.0, 66.0, 72.0, 80.0]      # % de PWM al que arranca cada rueda (FL FR RL RR); se detiene ~8 % mas abajo
SERVOS = {'base': [0, 180, 95], 'hombro': [10, 125, 60], 'codo': [80, 200, 180], 'pinza': [100, 180, 150]}
TOPES = {'base': 180.0, 'hombro': 180.0, 'codo': 200.0, 'pinza': 180.0}


class Falso:
    def __init__(self):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(('', PUERTO))
        self.s.settimeout(0.02)
        self.cliente = None
        self.t_cliente = 0
        self.cap, self.wd, self.vel = 60.0, 500, 60.0
        self.obj = [0.0] * 4              # potencia pedida por rueda (FL FR RL RR), %
        self.p = [0.0] * 4
        self.enc = [0.0] * 4
        self.pol = [1] * 4
        self.t_orden = time.time()
        self.yaw = 0.0
        self.x = 0.0
        self.act = {n: False for n in SERVOS}
        self.ang = {n: float(v[2]) for n, v in SERVOS.items()}
        self.lim = {n: [float(v[0]), float(v[1])] for n, v in SERVOS.items()}      # limites vigentes (los cambia "lim")
        self.mueve = [False] * 4          # cada rueda necesita pasar su umbral para arrancar (y baja un poco menos para frenar)
        self.version = VERSION
        self.sordo_hasta = 0.0            # mientras "reinicia" (despues de una actualizacion) no contesta
        self.t0 = time.time()

    def resp(self, txt, de=None):
        d = de or self.cliente
        if d:
            self.s.sendto(txt.encode(), d)

    def comando(self, linea, de):
        p = linea.split()
        if not p:
            return
        c = p[0]
        try:
            if c == 'hola':
                self.resp(f'HOLA {self.version}\n', de)
            elif c == 'ping':
                self.resp(f'PONG {p[1]}\n', de)
            elif c == 'd':
                lim = self.cap
                izq, der = (max(-lim, min(lim, float(v))) for v in p[1:3])
                self.obj = [izq, der, izq, der]
                self.t_orden = time.time()
            elif c == 'm':
                i = 'fl fr rl rr'.split().index(p[1].lower())
                self.obj[i] = max(-self.cap, min(self.cap, float(p[2])))
                self.t_orden = time.time()
            elif c == 'x':
                self.obj = [0.0] * 4
                self.p = [0.0] * 4
                self.resp('OK frenado\n')
            elif c == 'cap':
                self.cap = max(0.0, min(100.0, float(p[1])))
                self.resp(f'OK cap={self.cap:.0f}%\n')
            elif c == 'wd':
                self.wd = int(p[1])
            elif c == 'vel':
                self.vel = float(p[1])
            elif c == 'sv':
                if p[1] == 'off':
                    self.act = {n: False for n in SERVOS}
                elif p[1] in SERVOS:
                    if p[2] == 'off':
                        self.act[p[1]] = False
                    else:
                        lo, hi = self.lim[p[1]]
                        self.ang[p[1]] = max(lo, min(hi, float(p[2])))
                        self.act[p[1]] = True
            elif c == 'lim':
                n, lo, hi = p[1], float(p[2]), float(p[3])
                if n not in SERVOS:
                    self.resp(f'ERR servo desconocido: {n}\n')
                else:
                    lo, hi = max(0.0, min(TOPES[n], lo)), max(0.0, min(TOPES[n], hi))
                    if hi - lo < 1.0:
                        self.resp(f'ERR lim {n}: rango de menos de 1 grado o fuera de 0..{TOPES[n]:.0f}\n')
                    else:
                        self.lim[n] = [lo, hi]
                        self.ang[n] = max(lo, min(hi, self.ang[n]))
                        self.resp(f'OK lim {n} {lo:.1f} {hi:.1f}\n')
            elif c == 'yaw0':
                self.yaw = 0.0
            elif c == 'z':
                self.enc = [0.0] * 4
            elif c == 'cal':
                self.resp('OK calibrando el IMU: no mover el robot ~2 s\n')
            elif c == 'pol':
                self.pol['fl fr rl rr'.split().index(p[1])] = int(p[2])
            elif c == 'info':
                self.resp('INFO s3_remoto FALSO wifi=simulado\n')
        except (IndexError, ValueError):
            self.resp(f'ERR argumentos: {linea}\n')

    def fisica(self, dt):
        if (time.time() - self.t_orden) * 1000 > self.wd:
            self.obj = [0.0] * 4
        for i in range(4):
            paso = 80 * dt
            self.p[i] += max(-paso, min(paso, self.obj[i] - self.p[i]))
        for i in range(4):
            a = abs(self.p[i])
            if a >= UMBRAL_ARRANQUE[i]:
                self.mueve[i] = True
            elif a < UMBRAL_ARRANQUE[i] - 8:
                self.mueve[i] = False
        eps = [abs(v) * 3.0 if m else 0.0 for v, m in zip(self.p, self.mueve)]
        for i in range(4):
            self.enc[i] += math.copysign(eps[i] * dt, self.p[i] * self.pol[i]) if eps[i] else 0
        izq, der = (self.p[0] + self.p[2]) / 2, (self.p[1] + self.p[3]) / 2
        self.yaw += (der - izq) * 0.9 * dt * -1          # der mas rapida que izq = gira a la izquierda (antihorario +)
        self.x += (izq + der) / 2 * 0.002 * dt * 50
        return eps

    def T(self, eps):
        ms = int((time.time() - self.t0) * 1000)
        son = max(0.04, 1.2 - (self.x % 1.2)) + random.gauss(0, 0.004)
        g = random.gauss(0, 0.05)
        return (f'T,{ms},' + ','.join(f'{e:.0f}' for e in self.enc) + ',' + ','.join(f'{e:.1f}' for e in eps) + ',' +
                ','.join(f'{v:.0f}' for v in self.p) + f',{son:.3f},{0.35 + random.gauss(0, 0.003):.3f},-1,'
                f'{random.gauss(0, 0.004):.4f},{random.gauss(0, 0.004):.4f},{1 + random.gauss(0, 0.004):.4f},'
                f'{g:.3f},{g:.3f},{random.gauss(0, 0.05) + (self.p[1] - self.p[0]) * 0.9 * -1:.3f},{self.yaw:.2f},'
                f'{(self.p[1] - self.p[0]) * -0.9:.3f},31.5,0\n')

    def S(self):
        mask = sum((1 << i) for i, n in enumerate(SERVOS) if self.act[n])
        return (f'S,{int((time.time() - self.t0) * 1000)},-55,{self.cap:.0f},{self.wd},{self.vel:.0f},1,{mask},' +
                ','.join(f'{self.ang[n]:.1f}' for n in SERVOS) + ',' +
                ','.join(f'{v:.1f}' for n in SERVOS for v in self.lim[n]) + ',' +
                ','.join(str(v) for v in self.pol) + '\n')

    def reiniciar(self):
        """Como despues de una actualizacion: vuelve a los valores de fabrica y tarda un rato en contestar."""
        self.version = VERSION + ' (OTA)'
        self.act = {n: False for n in SERVOS}
        self.lim = {n: [float(v[0]), float(v[1])] for n, v in SERVOS.items()}
        self.pol = [1] * 4
        self.cap = 60.0
        self.obj = [0.0] * 4
        self.cliente = None
        self.sordo_hasta = time.time() + 2.5

    def servidor_ota(self):
        falso = self

        class H(http.server.BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_POST(self):
                n = int(self.headers.get('Content-Length') or 0)
                if self.path != '/ota' or self.headers.get('X-Token') != 'caid':
                    self.send_error(401, 'clave (X-Token) incorrecta')
                    return
                cuerpo = self.rfile.read(n)
                if n < 100000 or cuerpo[:1] != b'\xe9':
                    self.send_error(400, 'esa imagen no es del firmware s3_remoto para ESP32-S3')
                    return
                self.send_response(200)
                self.send_header('Content-Length', '15')
                self.end_headers()
                self.wfile.write(b'OK reiniciando\n')
                print(f'OTA: recibidos {n} bytes, "reiniciando"')
                falso.reiniciar()

        srv = http.server.ThreadingHTTPServer(('', PUERTO_OTA), H)
        threading.Thread(target=srv.serve_forever, daemon=True).start()

    def run(self):
        print(f'Robot falso escuchando en UDP {PUERTO} y OTA en TCP {PUERTO_OTA}')
        self.servidor_ota()
        ant = ult_t = ult_s = time.time()
        while True:
            try:
                datos, de = self.s.recvfrom(256)
                if time.time() >= self.sordo_hasta:
                    self.cliente, self.t_cliente = de, time.time()
                    for linea in datos.decode(errors='replace').splitlines():
                        self.comando(linea.strip(), de)
            except socket.timeout:
                pass
            ahora = time.time()
            eps = self.fisica(ahora - ant)
            ant = ahora
            if self.cliente and ahora - self.t_cliente < 3:
                if ahora - ult_t >= 0.05:
                    ult_t = ahora
                    self.resp(self.T(eps))
                if ahora - ult_s >= 1.0:
                    ult_s = ahora
                    self.resp(self.S())


if __name__ == '__main__':
    try:
        Falso().run()
    except KeyboardInterrupt:
        pass
