"""
Prueba del brazo: frente a un cubo, se acerca, frena, espera que lo agarres a mano y gira 180°.

  ESPERA    hasta /robot/arrancar (el puente avisa en /robot/estado)
  ACERCAR   derecho hacia el cubo, centrándolo con la cámara, con el MISMO frenado que el
            navegador (favorito 3/12): dónde está el cubo sale de varias lecturas del sonar +
            los encoders (pasillos.EstimaCubo) y corta cuando lo que falta menos lo que sigue de
            largo llega a objetivo_cubo (pasillos.cortar_ante_cubo).
  BRAZO     quieto, para siempre, hasta /carga/listo (Enter en el panel_brazo o
            ros2 topic pub --once /carga/listo std_msgs/msg/Empty)
  GIRAR     180° en el lugar (lo girado se suma de la odometría), ASENTAR y una corrección
  FIN       quieto

No toca al navegador por pasillos: usa sus funciones de pasillos.py tal cual.
"""
import json
import math
import time

from caid_navigation.pasillos import ang_dif, cortar_ante_cubo, EstimaCubo, lateral_cubo, \
    Mediana
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Range
from std_msgs.msg import Empty, String

LADOS = ('frente', 'izquierda', 'derecha')


def limitar(x, tope):
    return max(-tope, min(tope, x))


class PruebaBrazo(Node):

    def __init__(self):
        super().__init__('prueba_brazo')
        p = {
            'cmd_vel_topic': '/cmd_vel',
            'odom_topic': '/odom',
            'frente_topic': '/robot/ultrasonico/frente',
            'izquierda_topic': '/robot/ultrasonico/izquierda',
            'derecha_topic': '/robot/ultrasonico/derecha',
            'color': '',                # '' = el cubo más cercano de cualquier color
            # Frenado: los mismos valores que el favorito
            'objetivo_cubo': 0.11,      # m (en lo que marcaría el sonar) donde tiene que quedar
            'inercia_cubo': 0.25,       # s: sigue de largo esto por la velocidad al cortar
            'cubo_tope_camara': 0.09,   # m (cámara): corte de seguridad
            'frente_cubo': 0.07,        # m (sonar): corte de seguridad
            'frenado_cubo': 0.09,       # sin predicción: corta a frente_cubo + esto
            'vel': 0.07,                # m/s pedidos (como el último tramo del navegador)
            'distancia_max': 1.2,       # m: avanzó esto sin frenar, no hay cubo: termina
            'tiempo_max': 25.0,         # s en ACERCAR
            'offset_brazo': 0.0,        # m (izq +): dónde tiene que quedar el cubo vs el centro
            'ang_final_cubo': 20.0,     # grados: tope del ángulo hacia el cubo
            'lado_min': 0.12,           # m: un costado más cerca, se aleja
            'fx': 685.0,
            'ancho_imagen': 640,
            'centro_cubo': 0.5,
            'k_rumbo': 3.5,
            'kd_rumbo': 0.6,
            # Giro final
            'giro_grados': 180.0,
            'sentido_giro': 'izquierda',   # 'izquierda' | 'derecha'
            'vel_angular': 1.0,
            'anticipo_giro_grados': 25.0,  # corta antes: sigue girando de largo
            'tolerancia_giro_grados': 3.0,
        }
        for nombre, valor in p.items():
            self.declare_parameter(nombre, valor)
        self.cfg = c = {n: self.get_parameter(n).value for n in p}

        self.pub_cmd = self.create_publisher(Twist, c['cmd_vel_topic'], 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_estado = self.create_publisher(String, '/nav/estado', latched)
        self.create_subscription(Odometry, c['odom_topic'], self.on_odom, 10)
        self.son = {lado: Mediana(3) for lado in LADOS}
        for lado in LADOS:
            self.create_subscription(Range, c[lado + '_topic'],
                                     lambda m, lado=lado: self.on_sonar(lado, m.range), 10)
        self.create_subscription(String, '/robot/estado', self.on_estado_robot, 10)
        self.create_subscription(String, '/vision/detecciones', self.on_detecciones, 10)
        self.create_subscription(Empty, '/carga/listo', self.on_listo, 10)

        self.pose = None
        self.w_medida = self.v_medida = 0.0
        self.odometro = 0.0               # m hacia adelante (atrás resta)
        self.girado = 0.0                 # rad acumulados (izquierda +)
        self.est = EstimaCubo()
        self.cubo = None                  # (hora, distancia, error, lateral)
        self.habilitado = None
        self.listo = False
        self.rumbo0 = None
        self.odo0 = 0.0
        self.giro_obj = 0.0               # rad a girar en total (con signo), contado en girado
        self.sentido = None
        self.giro_total = 0.0
        self.correcciones = 0
        self.t_aviso = 0.0
        self.medido = False
        self.estado = 'ESPERA'
        self.t_estado = time.time()
        self.create_timer(0.05, self.tick)
        self.publicar_estado()
        self.get_logger().warn('PRUEBA DEL BRAZO: poné el robot mirando al cubo y mandá '
                               'ros2 topic pub --once /robot/arrancar std_msgs/msg/Empty')

    # ---------- entradas ----------

    def on_estado_robot(self, msg):
        try:
            self.habilitado = bool(json.loads(msg.data).get('habilitado'))
        except ValueError:
            pass

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        if self.pose is not None:
            self.odometro += (x - self.pose[0]) * math.cos(th) + (y - self.pose[1]) * math.sin(th)
            self.girado += ang_dif(th, self.pose[2])
        self.pose = (x, y, th)
        self.w_medida = msg.twist.twist.angular.z
        self.v_medida = msg.twist.twist.linear.x

    def on_sonar(self, lado, valor):
        self.son[lado].agregar(valor)
        if lado == 'frente' and self.estado == 'ACERCAR':
            self.est.agregar(time.time(), self.odometro, valor)

    def on_detecciones(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        c = self.cfg
        cubos = [k for k in d.get('cubos', [])
                 if k.get('distancia') is not None and k.get('caja')
                 and (not c['color'] or k.get('color') == c['color'])]
        if not cubos:
            return
        k = min(cubos, key=lambda k: k['distancia'])
        x, _, w, _ = k['caja']
        err = (x + w / 2.0) / float(c['ancho_imagen']) - c['centro_cubo']
        lat = lateral_cubo(err, k['distancia'], c['fx'], c['ancho_imagen'], c['centro_cubo'])
        self.cubo = (time.time(), k['distancia'], err, lat, k.get('color', '?'))

    def on_listo(self, _):
        if self.estado == 'BRAZO':
            self.listo = True

    # ---------- utilidades ----------

    def dist(self, lado):
        return self.son[lado].valor()

    def visto(self):
        return self.cubo is not None and time.time() - self.cubo[0] <= 0.5

    def mover(self, v, w):
        m = Twist()
        m.linear.x = float(v)
        m.angular.z = float(w)
        self.pub_cmd.publish(m)

    def cambiar(self, estado):
        self.estado = estado
        self.t_estado = time.time()
        self.publicar_estado()

    def publicar_estado(self):
        self.pub_estado.publish(String(data=json.dumps(
            {'estado': self.estado, 'navegador': 'prueba_brazo'})))

    # ---------- máquina de estados ----------

    def tick(self):
        if self.pose is None:
            return
        e = self.estado
        if e == 'ESPERA':
            self.mover(0.0, 0.0)
            if self.habilitado:
                self.rumbo0, self.odo0 = self.pose[2], self.odometro
                self.est.borrar()
                self.get_logger().info('Arranco: voy hacia el cubo')
                self.cambiar('ACERCAR')
        elif e == 'ACERCAR':
            self.tick_acercar()
        elif e == 'BRAZO':
            self.tick_brazo()
        elif e == 'GIRAR':
            self.tick_girar()
        elif e == 'ASENTAR':
            self.tick_asentar()
        else:
            self.mover(0.0, 0.0)

    def tick_acercar(self):
        c = self.cfg
        ahora = time.time()
        visto = self.visto()
        frente = self.dist('frente')
        falta = self.est.falta(ahora, self.odometro)
        if falta is not None:
            cortar = cortar_ante_cubo(falta, self.v_medida, c['objetivo_cubo'],
                                      c['inercia_cubo']) \
                or frente < c['frente_cubo'] \
                or (visto and self.cubo[1] < c['cubo_tope_camara'])
            como = f'predicción: faltaban {falta * 100:.0f} cm a {self.v_medida:.2f} m/s, '
        else:
            cortar = frente < c['frente_cubo'] + c['frenado_cubo'] \
                or (visto and self.cubo[1] < c['cubo_tope_camara'])
            como = 'sin predicción, '
        avanzado = self.odometro - self.odo0
        if cortar:
            self.mover(0.0, 0.0)
            cam = f', cámara {self.cubo[1] * 100:.0f} cm' if visto else ''
            self.get_logger().info(f'Cubo enfrente ({como}sonar {frente * 100:.0f} cm{cam}, '
                                   f'avancé {avanzado * 100:.0f} cm): freno')
            self.listo = False
            self.medido = False
            self.cambiar('BRAZO')
            return
        if avanzado > c['distancia_max'] or ahora - self.t_estado > c['tiempo_max']:
            self.mover(0.0, 0.0)
            self.get_logger().error(f'Avancé {avanzado * 100:.0f} cm sin llegar a un cubo: '
                                    'termino')
            self.cambiar('FIN')
            return
        objetivo = 0.0
        if visto:   # como el último tramo del navegador: apunta a la línea del cubo
            _, d, _, lat, _ = self.cubo
            phi = ang_dif(self.pose[2], self.rumbo0)
            lateral = lat * math.cos(phi) + d * math.sin(phi) - c['offset_brazo']
            resto = max(d * math.cos(phi) - 0.10, 0.08)
            tope = math.radians(c['ang_final_cubo']) * min(1.0, d / 0.35)
            objetivo = max(-tope, min(tope, math.atan2(lateral, resto)))
        w = c['k_rumbo'] * ang_dif(self.rumbo0 + objetivo, self.pose[2]) \
            - c['kd_rumbo'] * self.w_medida
        if self.dist('izquierda') < c['lado_min']:
            w = -0.4
        elif self.dist('derecha') < c['lado_min']:
            w = 0.4
        self.mover(c['vel'], limitar(w, 0.6))

    def tick_brazo(self):
        self.mover(0.0, 0.0)
        ahora = time.time()
        if not self.medido and ahora - self.t_estado > 0.8:     # ya quieto: dónde quedó
            self.medido = True
            cam = (f', cámara {self.cubo[1] * 100:.0f} cm, corrido {self.cubo[2] * 100:+.0f} % '
                   f'del ancho ({self.cubo[4]})') if self.visto() else ', la cámara no lo ve'
            self.get_logger().info(f'Quieto: sonar {self.dist("frente") * 100:.1f} cm{cam}')
        if self.listo:
            g = math.radians(self.cfg['giro_grados'])
            self.giro_obj = self.girado + (g if self.cfg['sentido_giro'] == 'izquierda' else -g)
            self.sentido = None
            self.correcciones = 0
            self.get_logger().info(f"OK recibido: giro {self.cfg['giro_grados']:.0f}° a la "
                                   f"{self.cfg['sentido_giro']}")
            self.cambiar('GIRAR')
            return
        if ahora - self.t_aviso > 10.0:
            self.t_aviso = ahora
            self.get_logger().warn('ESPERANDO EL BRAZO: agarrá el cubo con el panel (pad '
                                   'numérico) y apretá Enter, o: ros2 topic pub --once '
                                   '/carga/listo std_msgs/msg/Empty')

    def tick_girar(self):
        c = self.cfg
        err = self.giro_obj - self.girado
        if self.sentido is None:
            self.sentido = math.copysign(1.0, err)
            self.giro_total = abs(err)
        anticipo = min(math.radians(c['anticipo_giro_grados']), 0.4 * self.giro_total)
        if abs(err) < math.radians(c['tolerancia_giro_grados']) or self.sentido * err < anticipo:
            self.mover(0.0, 0.0)
            self.cambiar('ASENTAR')
            return
        w = limitar(2.0 * err, c['vel_angular'])
        self.mover(0.0, math.copysign(max(abs(w), 0.3), w))

    def tick_asentar(self):
        self.mover(0.0, 0.0)
        if time.time() - self.t_estado < 0.4:
            return
        err = self.giro_obj - self.girado
        if self.giro_total > math.radians(30):
            self.get_logger().info(f'Giro de {math.degrees(self.giro_total):.0f}°: me pasé '
                                   f'{-self.sentido * math.degrees(err):+.1f}°')
        self.sentido = None
        if abs(err) > math.radians(6.0) and self.correcciones < 1:
            self.correcciones += 1
            self.get_logger().info(f'Corrijo {math.degrees(err):+.0f}°')
            self.cambiar('GIRAR')
            return
        self.get_logger().info(f'PRUEBA TERMINADA (quedé a {math.degrees(err):+.1f}° del giro)')
        self.cambiar('FIN')


def main():
    rclpy.init()
    nodo = PruebaBrazo()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            nodo.mover(0.0, 0.0)
        except Exception:
            pass
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
