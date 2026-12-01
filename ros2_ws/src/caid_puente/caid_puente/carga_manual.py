"""
Servidor de la action /cargar (caid_interfaces/action/Cargar) para el robot real, sin brazo.

Mientras el brazo no esté integrado: cuando el explorador llega frente a un cubo y pide
cargarlo, el robot queda quieto (el explorador no manda movimiento durante la carga) y acá se
avisa en el log. Sigue cuando alguien confirma:
    ros2 topic pub --once /carga/listo std_msgs/msg/Empty
o solo, a los 'espera' segundos (0 = espera la confirmación para siempre). Responde éxito: el
explorador sigue como si lo llevara (vuelve a la entrada, sale, entra y busca el próximo).
"""
import threading
import time

from caid_interfaces.action import Cargar
import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Empty


class CargaManual(Node):

    def __init__(self):
        super().__init__('carga_manual')
        self.declare_parameter('espera', 15.0)   # s; 0 = solo con /carga/listo
        self.listo = threading.Event()
        grupo = ReentrantCallbackGroup()
        self.create_subscription(Empty, '/carga/listo', lambda _: self.listo.set(), 10,
                                 callback_group=grupo)
        ActionServer(self, Cargar, '/cargar', self.ejecutar, callback_group=grupo)

    def ejecutar(self, goal):
        color = goal.request.color
        espera = float(self.get_parameter('espera').value)
        self.listo.clear()
        cuando = f'o solo en {espera:.0f} s' if espera > 0 else '(espera la confirmación)'
        self.get_logger().warn(
            f'CUBO {color.upper()} ENFRENTE: el robot queda quieto. Para seguir: '
            f'ros2 topic pub --once /carga/listo std_msgs/msg/Empty {cuando}')
        avance = Cargar.Feedback()
        avance.etapa = 'esperando confirmación'
        t0 = time.time()
        while rclpy.ok() and not self.listo.wait(0.5):
            avance.progreso = min(1.0, (time.time() - t0) / espera) if espera > 0 else 0.0
            try:
                goal.publish_feedback(avance)
            except Exception:       # cerrando (Ctrl+C): ROS ya no publica
                break
            if espera > 0 and time.time() - t0 >= espera:
                break
        goal.succeed()
        self.get_logger().info(f'Cubo {color}: sigo (como si lo llevara)')
        resultado = Cargar.Result()
        resultado.exito = True
        return resultado


def main():
    rclpy.init()
    node = CargaManual()
    ejecutor = MultiThreadedExecutor()
    ejecutor.add_node(node)
    try:
        ejecutor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
