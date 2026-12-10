#!/usr/bin/env python3
"""
Registra y analiza el zig-zag del robot al seguir un pasillo. Solo LEE (no manda nada al robot).

  grabar    [segundos]   escucha /odom, los 3 sonares, /cmd_vel y /nav/estado y guarda un CSV en
                         ~/caid_datos/rumbo/ (Ctrl+C también lo guarda). Con el launch andando.
  analizar  archivo.csv  mide en los tramos AVANZAR: a qué frecuencia y con qué amplitud oscila el
                         rumbo y la distancia a las paredes, y cuánto gira REALMENTE el robot
                         comparado con lo que se le pide (ganancia y retardo aparentes).
"""
import csv
import math
import os
import sys
import time

import numpy as np

COLS = ['t', 'x', 'y', 'yaw_deg', 'v', 'w_odom', 'cmd_v', 'cmd_w', 'son_f', 'son_i', 'son_d',
        'estado']


def grabar(segundos):
    import json
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import Range
    from std_msgs.msg import String

    class R(Node):
        def __init__(self):
            super().__init__('registrar_rumbo_solo_lectura')
            self.f = self.i = self.d = math.inf
            self.cmd = (0.0, 0.0)
            self.estado = ''
            self.filas = []
            self.t0 = None
            for lado in ('frente', 'izquierda', 'derecha'):
                self.create_subscription(Range, f'/robot/ultrasonico/{lado}',
                                         lambda m, lado=lado: self.sonar(lado, m.range), 10)
            self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
            lat = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(String, '/nav/estado', self.on_estado, lat)
            self.create_subscription(Odometry, '/odom', self.on_odom, 10)
            self.json = json

        def sonar(self, lado, v):
            setattr(self, {'frente': 'f', 'izquierda': 'i', 'derecha': 'd'}[lado], v)

        def on_cmd(self, m):
            self.cmd = (m.linear.x, m.angular.z)

        def on_estado(self, m):
            self.estado = self.json.loads(m.data).get('estado', '')

        def on_odom(self, m):
            q = m.pose.pose.orientation
            yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y),
                                          1 - 2 * (q.y * q.y + q.z * q.z)))
            t = time.time()
            self.t0 = self.t0 or t
            self.filas.append([round(t - self.t0, 4), m.pose.pose.position.x,
                               m.pose.pose.position.y, round(yaw, 4), m.twist.twist.linear.x,
                               m.twist.twist.angular.z, self.cmd[0], self.cmd[1], self.f, self.i,
                               self.d, self.estado])

    rclpy.init()
    n = R()
    fin = time.time() + segundos if segundos else None
    print('Grabando (Ctrl+C para terminar). Cada 5 s te muestro cómo va:')
    t_msg = time.time() + 5.0
    try:
        while fin is None or time.time() < fin:
            rclpy.spin_once(n, timeout_sec=0.1)
            if time.time() >= t_msg:
                t_msg = time.time() + 5.0
                if not n.filas:
                    print('  ... todavía NO llega nada de /odom (¿está el launch conectado al robot?)')
                else:
                    f = n.filas[-1]
                    avanza = sum(1 for r in n.filas if r[11] == 'AVANZAR' and r[4] > 0.05) * 0.05
                    print(f'  {f[0]:5.0f} s | {len(n.filas):5d} filas | estado {f[11] or "-":<12} | '
                          f'yendo a {f[4]:.2f} m/s | AVANZANDO acumulado: {avanza:4.0f} s (hacen falta 60+)')
    except KeyboardInterrupt:
        pass
    if not n.filas:
        print('No llegó ningún dato de /odom: NO guardé nada. Revisá que el launch esté conectado.')
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        return
    carpeta = os.path.expanduser('~/caid_datos/rumbo')
    os.makedirs(carpeta, exist_ok=True)
    ruta = os.path.join(carpeta, time.strftime('corrida_%Y%m%d_%H%M%S.csv'))
    with open(ruta, 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(COLS)
        w.writerows(n.filas)
    avanza = sum(1 for r in n.filas if r[11] == 'AVANZAR' and r[4] > 0.05) * 0.05
    print(f'{len(n.filas)} filas guardadas en {ruta}')
    print(f'Tiempo AVANZANDO por el pasillo: {avanza:.0f} s ' +
          ('(suficiente)' if avanza >= 60 else '(POCO: para analizar bien hacen falta 60 s o más)'))
    n.destroy_node()
    if rclpy.ok():                       # Ctrl+C ya apagó rclpy: no apagarlo dos veces
        rclpy.shutdown()


def tramos(estado, t, v):
    """Índices (ini, fin) de los tramos continuos en AVANZAR y yendo (v > 5 cm/s), de >= 3 s."""
    ok = (estado == 'AVANZAR') & (v > 0.05)
    salida, ini = [], None
    for i, b in enumerate(list(ok) + [False]):
        if b and ini is None:
            ini = i
        elif not b and ini is not None:
            if t[i - 1] - t[ini] >= 3.0:
                salida.append((ini, i))
            ini = None
    return salida


def frecuencia(serie, dt):
    """(frecuencia Hz, amplitud pico) del componente dominante entre 0,1 y 5 Hz."""
    s = serie - np.mean(serie)
    espectro = np.abs(np.fft.rfft(s * np.hanning(len(s)))) * 2 / len(s)
    f = np.fft.rfftfreq(len(s), dt)
    m = (f >= 0.1) & (f <= 5.0)
    if not m.any():
        return 0.0, 0.0
    k = np.argmax(espectro[m])
    return float(f[m][k]), float(espectro[m][k] * 2)


def identificar(cmd_w, w_real, max_lag=10):
    """(retardo en muestras, ganancia aparente, R²) de w_real ~ g * cmd_w(t - retardo)."""
    mejor = (0, 0.0, -1.0)
    for lag in range(max_lag + 1):
        a = cmd_w[:len(cmd_w) - lag] if lag else cmd_w
        b = w_real[lag:]
        if np.std(a) < 1e-6 or np.std(b) < 1e-6:
            continue
        r = np.corrcoef(a, b)[0, 1]
        if r > mejor[2]:
            mejor = (lag, float(np.cov(a, b)[0, 1] / np.var(a, ddof=1)), float(r))
    return mejor[0], mejor[1], mejor[2] ** 2


def analizar(ruta):
    with open(ruta) as fh:
        filas = list(csv.DictReader(fh))
    a = {c: np.array([f[c] for f in filas]) for c in COLS}
    t = a['t'].astype(float)
    num = {c: a[c].astype(float) for c in COLS if c != 'estado'}
    dt = float(np.median(np.diff(t)))
    ts = tramos(a['estado'], t, num['v'])
    print(f'{len(filas)} muestras ({t[-1]:.0f} s, {1 / dt:.1f} Hz). Tramos AVANZAR de >= 3 s: {len(ts)}')
    if not ts:
        print('No hay tramos de avance para analizar (¿el robot avanzó con el navegador?)')
        return
    todos_cmd, todos_w = [], []
    print(f"\n{'tramo':>5} {'dur s':>6} | {'rumbo ±°':>9} {'Hz':>5} | {'lateral ±cm':>11} {'Hz':>5} "
          f"| {'cruces rumbo/10s':>16}")
    for k, (i0, i1) in enumerate(ts, 1):
        yaw = np.degrees(np.unwrap(np.radians(num['yaw_deg'][i0:i1])))
        yaw_rel = yaw - np.median(yaw)
        e = (num['son_i'][i0:i1] - num['son_d'][i0:i1]) / 2.0
        dos = (num['son_i'][i0:i1] < 0.5) & (num['son_d'][i0:i1] < 0.5)
        fy, ay = frecuencia(yaw_rel, dt)
        fe, ae = (frecuencia(e[dos], dt) if dos.sum() > 40 else (0.0, float('nan')))
        cruces = int(np.sum(yaw_rel[:-1] * yaw_rel[1:] < 0))
        dur = t[i1 - 1] - t[i0]
        print(f'{k:5d} {dur:6.1f} | {ay:9.1f} {fy:5.2f} | {ae * 100:11.1f} {fe:5.2f} | '
              f'{cruces / dur * 10:16.1f}')
        todos_cmd.append(num['cmd_w'][i0:i1])
        todos_w.append(num['w_odom'][i0:i1])
    lag, g, r2 = identificar(np.concatenate(todos_cmd), np.concatenate(todos_w))
    print(f'\nCuánto gira el robot respecto de lo que se le pide (todos los tramos):')
    print(f'  retardo aparente : {lag} muestras = {lag * dt * 1000:.0f} ms')
    print(f'  ganancia aparente: {g:.2f}  (1 = gira lo pedido)   ajuste R² = {r2:.2f}')
    print('\nCuánto gira REALMENTE para cada orden de giro (con el retardo ya compensado):')
    print('  (si para órdenes chicas la respuesta es ~0 hay ZONA MUERTA: el robot no obedece '
          'correcciones suaves)')
    a_ = np.concatenate(todos_cmd)
    b_ = np.concatenate(todos_w)
    a_ = a_[:len(a_) - lag] if lag else a_
    b_ = b_[lag:]
    cortes = [0.0, 0.05, 0.10, 0.20, 0.30, 0.50, 1.01]
    for lo, hi in zip(cortes, cortes[1:]):
        m = (np.abs(a_) >= lo) & (np.abs(a_) < hi)
        if m.sum() < 5:
            continue
        r = float(np.mean(b_[m] * np.sign(a_[m])))
        print(f'  pedido {lo:4.2f}-{min(hi, 1.0):4.2f} rad/s -> respuesta media {r:+.3f} rad/s '
              f'({r / float(np.mean(np.abs(a_[m]))) * 100:4.0f} % de lo pedido)  '
              f'[{int(m.sum())} muestras]')
    print('\nLectura rápida:')
    print('  - Frecuencia del rumbo > ~0,7 Hz: oscila el lazo INTERNO (k_rumbo muy alto para este '
          'robot) -> bajar k_rumbo.')
    print('  - Frecuencia < ~0,4 Hz: oscila el lazo de las PAREDES -> bajar kp_pared / kd_pared o '
          'usar la cascada.')
    print('  - Ganancia aparente: SUBESTIMA la real (el retraso del giro la atenúa; en pruebas, 1,2 '
          'aparente = 2 real). Si pasa de ~1 con R² alto, el robot gira más de lo pedido: bajar '
          'las ganancias de giro.')
    print('  - Si R² < 0,7 casi no hubo excitación (el robot iba recto sin corregir): la '
          'ganancia no es confiable; mirá solo la amplitud y la frecuencia.')


if __name__ == '__main__':
    if len(sys.argv) >= 2 and sys.argv[1] == 'grabar':
        grabar(float(sys.argv[2]) if len(sys.argv) > 2 else None)
    elif len(sys.argv) == 3 and sys.argv[1] == 'analizar':
        analizar(sys.argv[2])
    else:
        print(__doc__)
