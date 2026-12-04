"""
Puente entre ROS 2 y el robot real (ESP32-S3 con firmware/s3_remoto, por UDP).

Hace que el robot real se vea como el de la simulación para la navegación (caid_navigation):
Lee:
  cmd_vel_topic (geometry_msgs/Twist)  m/s y rad/s -> "d <izq> <der>" a la S3, 20 veces por
               segundo. Sin órdenes nuevas en timeout_cmd s, manda 0 (y el firmware frena
               solo a los 500 ms si se corta todo).
Publica:
  odom_topic (nav_msgs/Odometry)       pose de encoders + IMU (protocolo.Odometria)
  <sonar>_topic (sensor_msgs/Range)    frente / izquierda / derecha, en m (inf = sin eco)
  /robot/estado (std_msgs/String)      JSON: conectado, ip, versión, rssi, tope, rtt, calibrado,
                                       habilitado
  /robot/brazo (std_msgs/String, lo lee): comandos del brazo ("sv codo 120", "sv off",
               "lim codo 10 190", "vel 90"; ver brazo.py) que se reenvían a la S3. El resto
               (ruedas, cap, ota...) se rechaza. Los límites de cada
               servo los sostiene el puente con brazo_json (como el sentido de las ruedas).
  /robot/arrancar, /robot/parar (std_msgs/Empty, los lee): con esperar_arranque=True el robot
               queda frenado al lanzar aunque la navegación pida moverse, hasta /robot/arrancar.
               /robot/parar lo vuelve a frenar (y espera otro /robot/arrancar).

Al conectarse le manda a la S3 el tope de potencia (cap) y el sentido de cada rueda del
panel (~/caid/config/ruedas_calibracion.json), y los vuelve a mandar si la S3 se reinicia.
El panel remoto (tools/remoto) y el puente NO pueden usarse a la vez: la S3 le manda la
telemetría al último que le habló.

Los números de la calibración son parámetros (config/puente.yaml): mientras calibrado sea
False, el puente lo avisa al arrancar.
"""
import ipaddress
import json
import math
import os
import re
import socket
import subprocess
import sys
import threading
import time

from caid_puente.brazo import cargar_cal, comando_valido, hay_cal, leer_lim, SERVOS
from caid_puente.protocolo import leer_linea, Mezclador, Odometria, PUERTO, RUEDAS, \
    sonar_a_metros
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import Empty, String

SONARES = (('frente', 'son_F', 'sonar_frente'), ('izquierda', 'son_I', 'sonar_izquierda'),
           ('derecha', 'son_D', 'sonar_derecha'))


def broadcasts():
    """Direcciones de broadcast de cada interfaz (para encontrar a la S3 sin saber su IP)."""
    salida = {'255.255.255.255'}
    try:
        texto = subprocess.run(['ip', '-4', '-o', 'addr', 'show'], capture_output=True,
                               text=True, timeout=2).stdout
        for m in re.finditer(r'inet (\d+\.\d+\.\d+\.\d+/\d+)', texto):
            red = ipaddress.ip_interface(m.group(1)).network
            if not red.is_loopback and red.prefixlen < 31:
                salida.add(str(red.broadcast_address))
    except (OSError, subprocess.SubprocessError, ValueError):
        pass
    return sorted(salida)


def cargar_pol(ruta):
    """Sentido de cada rueda guardado por el panel ({'FL': 1 | -1, ...}); 1 si no hay archivo."""
    try:
        with open(os.path.expanduser(ruta)) as fh:
            pol = json.load(fh).get('pol', {})
    except (OSError, ValueError, AttributeError):
        pol = {}
    return {r: pol[r] if pol.get(r) in (1, -1) else 1 for r in RUEDAS}


class Puente(Node):

    def __init__(self):
        super().__init__('puente_s3')
        p = {
            'robot_ip': '',             # vacío = la busca por broadcast
            'cap': 100,                 # tope de potencia del robot (%); el firmware arranca en 60
            'ruedas_json': '~/caid/config/ruedas_calibracion.json',
            # límites de los servos (los guarda el panel); '' = no tocar los de la S3
            'brazo_json': '~/caid/config/brazo_calibracion.json',
            'timeout_cmd': 0.5,         # s sin cmd_vel -> 0
            'esperar_arranque': False,  # True: frenado hasta /robot/arrancar
            'cmd_vel_topic': '/cmd_vel',
            'odom_topic': '/odom',
            'sonar_frente_topic': '/robot/ultrasonico/frente',
            'sonar_izquierda_topic': '/robot/ultrasonico/izquierda',
            'sonar_derecha_topic': '/robot/ultrasonico/derecha',
            # ---- calibración (ver config/puente.yaml) ----
            'calibrado': False,
            'pulsos_por_metro': 1000.0,
            'ancho_via': 0.131,
            'usar_imu': True,
            'signo_encoder': [1, 1, 1, 1],
            'signo_yaw': 1,
            'v_max': 0.5,
            'pwm_min': 60.0,
            'pwm_arranque': 90.0,
            't_arranque': 0.25,
            'ganancia_izq': 1.0,
            'ganancia_der': 1.0,
            'quieto_flancos_s': 2.0,    # menos que esto en las dos ruedas del lado = quieto
            'pwm_giro': 0.0,            # % mínimo al girar en el lugar (0 = sin mínimo)
        }
        for nombre, valor in p.items():
            self.declare_parameter(nombre, valor)
        g = {n: self.get_parameter(n).value for n in p}
        self.cfg = g
        self.odo = Odometria(g['pulsos_por_metro'], g['ancho_via'], g['usar_imu'],
                             g['signo_encoder'], g['signo_yaw'])
        self.mezcla = Mezclador(g['ancho_via'], g['v_max'], g['pwm_min'], g['pwm_arranque'],
                                g['t_arranque'], g['ganancia_izq'], g['ganancia_der'],
                                tope=float(g['cap']), pwm_giro=g['pwm_giro'])
        self.pol = cargar_pol(g['ruedas_json'])
        self.lim_brazo = {}               # {servo: (min, max)} a sostener en la S3
        if g['brazo_json'] and hay_cal(g['brazo_json']):
            self.lim_brazo = {n: (v[0], v[1]) for n, v in cargar_cal(g['brazo_json']).items()}

        self.pub_odom = self.create_publisher(Odometry, g['odom_topic'], 10)
        self.pub_sonar = {lado: self.create_publisher(Range, g[param + '_topic'], 10)
                          for lado, _, param in SONARES}
        self.pub_estado = self.create_publisher(String, '/robot/estado', 10)
        self.create_subscription(Twist, g['cmd_vel_topic'], self.on_cmd, 10)
        self.habilitado = not g['esperar_arranque']
        self.create_subscription(Empty, '/robot/arrancar', lambda _: self.habilitar(True), 10)
        self.create_subscription(Empty, '/robot/parar', lambda _: self.habilitar(False), 10)
        self.create_subscription(String, '/robot/brazo', self.on_brazo, 10)

        self.lock = threading.Lock()
        self.cmd = (0.0, 0.0, 0.0)          # (v, w, hora)
        self.quieto = (True, True)
        self.ultimo_pct = (0, 0)
        self.addr = None
        self.t_rx = 0.0
        self.S = {}
        self.version = ''
        self.rtt_ms = None
        self.t_sync = 0.0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.sock.bind(('', 0))
        self.sock.settimeout(0.2)
        self.vivo = True
        threading.Thread(target=self.rx, daemon=True).start()
        self.ult_busca = self.ult_ping = self.ult_estado = 0.0
        self.create_timer(0.05, self.tx)

        if not g['calibrado']:
            self.get_logger().warn(
                'SIN CALIBRAR: pulsos_por_metro, pwm_min, pwm_arranque, v_max y las ganancias '
                'son valores de ejemplo. Calibrá con el panel remoto y completá '
                'config/puente.yaml (calibrado: true).')
        if not self.habilitado:
            self.get_logger().warn('Robot FRENADO hasta: ros2 topic pub --once /robot/arrancar '
                                   'std_msgs/msg/Empty')
        self.get_logger().info(
            f"Buscando la S3 en {g['robot_ip'] or 'broadcast'}:{PUERTO}. Sentido de ruedas: "
            f'{self.pol}. Recordá cerrar el panel remoto.')

    # ---------- red ----------

    def conectado(self):
        return self.addr is not None and time.time() - self.t_rx < 1.5

    def enviar(self, texto, destino=None):
        try:
            self.sock.sendto(texto.encode(), destino or self.addr)
        except (OSError, TypeError):
            pass

    def rx(self):
        while self.vivo:
            try:
                datos, de = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                time.sleep(0.2)
                continue
            if self.addr is None or self.addr[0] != de[0]:
                self.get_logger().info(f'Conectado con la S3 en {de[0]}')
                self.sincronizar(forzar=True, destino=(de[0], PUERTO))
            self.addr, self.t_rx = (de[0], PUERTO), time.time()
            for linea in datos.decode(errors='replace').splitlines():
                self.linea(linea)

    def linea(self, texto):
        if not self.vivo or not rclpy.ok():
            return                  # cerrando: no publicar con ROS ya apagado
        tipo, d = leer_linea(texto)
        if tipo == 'T':
            self.on_telemetria(d)
        elif tipo == 'S':
            reinicio = self.S and d['ms'] < self.S.get('ms', 0)
            self.S = d
            self.sincronizar(forzar=reinicio)
        elif tipo == 'HOLA':
            self.version = d
        elif tipo == 'PONG':
            try:
                self.rtt_ms = round((time.time() - float(d.split()[0])) * 1000, 1)
            except (ValueError, IndexError):
                pass
        elif d:
            self.get_logger().info(f'S3: {d}')

    def sincronizar(self, forzar=False, destino=None):
        """Tope de potencia y sentido de las ruedas: si la S3 tiene otros (o se reinició)."""
        ahora = time.time()
        if not forzar and ahora - self.t_sync < 1.5:
            return
        S = self.S
        cap = float(self.cfg['cap'])
        if forzar or S.get('cap') != cap:
            self.enviar(f'cap {cap:.0f}', destino)
        for r in RUEDAS:
            if forzar or S.get('pol_' + r) != self.pol[r]:
                self.enviar(f'pol {r.lower()} {self.pol[r]}', destino)
        for n, (lo, hi) in self.lim_brazo.items():
            a, b = S.get('lmin_' + n), S.get('lmax_' + n)
            if forzar or a is None or b is None or abs(a - lo) > 0.06 or abs(b - hi) > 0.06:
                self.enviar(f'lim {n} {lo:g} {hi:g}', destino)
        self.t_sync = ahora

    def tx(self):
        ahora = time.time()
        if not self.conectado():
            if ahora - self.ult_busca > 1.0:
                self.ult_busca = ahora
                ip = self.cfg['robot_ip']
                for d in ([ip] if ip else broadcasts()):
                    self.enviar('hola', (d, PUERTO))
            self.publicar_estado(ahora)
            return
        with self.lock:
            v, w, t = self.cmd
            quieto = self.quieto
        if ahora - t > float(self.cfg['timeout_cmd']) or not self.habilitado:
            v = w = 0.0
        izq, der = self.mezcla.porcentajes(v, w, ahora, quieto)
        self.ultimo_pct = (izq, der)
        self.enviar(f'd {izq:.0f} {der:.0f}')
        if ahora - self.ult_ping > 1.0:
            self.ult_ping = ahora
            self.enviar(f'ping {ahora:.3f}')
        self.publicar_estado(ahora)

    # ---------- ROS ----------

    def habilitar(self, si):
        if si != self.habilitado:
            self.habilitado = si
            if si:
                self.get_logger().info('ARRANCA: el robot obedece a la navegación')
            else:
                self.get_logger().warn('PARADO: el robot queda frenado (/robot/arrancar sigue)')

    def on_brazo(self, msg):
        """Comando del brazo (panel_brazo, brazo_sliders): a la S3 tal cual, si es válido."""
        texto = msg.data.strip()
        if not comando_valido(texto):
            self.get_logger().warn(f'/robot/brazo: no reenvío "{texto}" (solo sv / lim / vel)')
            return
        lim = leer_lim(texto)
        if lim:             # límites nuevos: desde ahora el puente sostiene estos
            self.lim_brazo[lim[0]] = (lim[1], lim[2])
        if self.conectado():
            self.enviar(texto)

    def on_cmd(self, msg):
        with self.lock:
            self.cmd = (float(msg.linear.x), float(msg.angular.z), time.time())

    def on_telemetria(self, T):
        umbral = float(self.cfg['quieto_flancos_s'])
        with self.lock:
            self.quieto = (abs(T['r_FL']) < umbral and abs(T['r_RL']) < umbral,
                           abs(T['r_FR']) < umbral and abs(T['r_RR']) < umbral)
        x, y, th, v, w = self.odo.actualizar(T)
        stamp = self.get_clock().now().to_msg()
        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id = 'odom'
        o.child_frame_id = 'base_footprint'
        o.pose.pose.position.x = x
        o.pose.pose.position.y = y
        o.pose.pose.orientation.z = math.sin(th / 2)
        o.pose.pose.orientation.w = math.cos(th / 2)
        o.twist.twist.linear.x = v
        o.twist.twist.angular.z = w
        self.pub_odom.publish(o)
        for lado, col, _ in SONARES:
            r = Range()
            r.header.stamp = stamp
            r.header.frame_id = f'ultrasonido_{lado}'
            r.radiation_type = Range.ULTRASOUND
            r.field_of_view = 0.5
            r.min_range, r.max_range = 0.02, 4.0
            r.range = sonar_a_metros(T.get(col))
            self.pub_sonar[lado].publish(r)

    def publicar_estado(self, ahora):
        if ahora - self.ult_estado < 0.5:
            return
        self.ult_estado = ahora
        e = {'conectado': self.conectado(), 'ip': self.addr[0] if self.addr else None,
             'version': self.version, 'rssi': self.S.get('rssi'), 'cap': self.S.get('cap'),
             'rtt_ms': self.rtt_ms, 'pct': self.ultimo_pct, 'calibrado': self.cfg['calibrado'],
             'habilitado': self.habilitado,
             'brazo': {'activos': self.S.get('activos'), 'vel': self.S.get('vel_servo'),
                       'ms': self.S.get('ms'),
                       'objetivo': {n: self.S.get('sv_' + n) for n in SERVOS},
                       'lim': {n: [self.S.get('lmin_' + n), self.S.get('lmax_' + n)]
                               for n in SERVOS}}}
        self.pub_estado.publish(String(data=json.dumps(e)))

    def frenar(self):
        for _ in range(3):
            self.enviar('x')
            time.sleep(0.02)


def main():
    rclpy.init()
    node = Puente()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.vivo = False
        node.frenar()
        node.destroy_node()
        rclpy.try_shutdown()
        # Salida directa, como vision_node: que nunca quede un puente colgado mandando órdenes
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(0)
