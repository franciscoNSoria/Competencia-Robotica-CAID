"""
Mini panel del brazo con el pad numérico (ventana chica, con el launch del robot corriendo).

    7 / 1  pinza  + / -          8 / 2  codo  + / -          9 / 3  hombro  + / -
    4 / 6  base   - / +          5      reposo (hombro y codo, después la base; la pinza no)
    + / -  paso más grande / más chico (1, 2, 5, 10 grados)
    Enter  OK: el cubo está agarrado -> /carga/listo (la prueba sigue sola)
    0      suelta los 4 servos (sv off): ojo, el brazo cae

Manda los comandos por /robot/brazo (std_msgs/String, "sv codo 120") y el puente los reenvía a
la S3: con el launch corriendo la S3 solo le habla al puente, por eso el panel remoto no sirve
al mismo tiempo. Los ángulos respetan los límites de ~/caid/config/brazo_calibracion.json (los
mismos que el puente le pone a la S3). La S3 mueve cada servo de a poco (60 grados/s), así
que mantener apretada una tecla lo lleva suave.

La ventana tiene que tener el foco (clic encima) para recibir las teclas.
    ros2 run caid_puente panel_brazo --ros-args -p invertir:="['base']"
"""
import json
import time
import tkinter as tk

from caid_puente.brazo import CAL_RUTA, cargar_cal, hay_cal, mover, SERVOS, tecla, TECLAS
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, String

PASOS = (1.0, 2.0, 5.0, 10.0)
NOMBRE = {'pinza': 'Pinza  (7/1)', 'codo': 'Codo   (8/2)', 'hombro': 'Hombro (9/3)',
          'base': 'Base   (4/6)'}


class PanelBrazo(Node):

    def __init__(self):
        super().__init__('panel_brazo')
        self.declare_parameter('calibracion', CAL_RUTA)
        self.declare_parameter('invertir', [''])     # servos con las teclas al revés
        self.declare_parameter('paso', 2.0)
        ruta = self.get_parameter('calibracion').value
        self.cal = cargar_cal(ruta)
        if not hay_cal(ruta):
            self.get_logger().warn(f'No encuentro {ruta}: uso los límites del firmware')
        self.invertir = {n for n in self.get_parameter('invertir').value if n}
        paso = float(self.get_parameter('paso').value)
        self.paso_i = min(range(len(PASOS)), key=lambda i: abs(PASOS[i] - paso))
        self.pub = self.create_publisher(String, '/robot/brazo', 10)
        self.pub_ok = self.create_publisher(Empty, '/carga/listo', 10)
        self.create_subscription(String, '/robot/estado', self.on_estado, 10)
        self.create_subscription(String, '/nav/estado', self.on_nav, 10)
        self.ang = {n: self.cal[n][2] for n in SERVOS}     # lo último pedido (o el reposo)
        self.tocado = set()          # servos movidos desde acá (los otros siguen a la S3)
        self.robot = None            # /robot/estado
        self.t_robot = 0.0
        self.nav = ''
        self.msg = 'Clic en la ventana y usá el pad numérico'

    # ---------- ROS ----------

    def on_estado(self, msg):
        try:
            self.robot = json.loads(msg.data)
        except ValueError:
            return
        self.t_robot = time.time()
        obj = (self.robot.get('brazo') or {}).get('objetivo') or {}
        for n in SERVOS:            # al arrancar, parte de donde la S3 tiene cada servo
            if n not in self.tocado and obj.get(n) is not None:
                lo, hi, _ = self.cal[n]
                self.ang[n] = max(lo, min(hi, float(obj[n])))

    def on_nav(self, msg):
        try:
            self.nav = json.loads(msg.data).get('estado', '')
        except (ValueError, AttributeError):
            self.nav = msg.data

    def conectado(self):
        return (self.robot is not None and time.time() - self.t_robot < 2.0
                and self.robot.get('conectado'))

    def mandar(self, texto):
        self.pub.publish(String(data=texto))

    # ---------- teclas ----------

    def apretar(self, k):
        if k in TECLAS:
            n, sentido = TECLAS[k]
            lo, hi, _ = self.cal[n]
            self.ang[n] = mover(self.ang[n], sentido, PASOS[self.paso_i], lo, hi,
                                n in self.invertir)
            self.tocado.add(n)
            self.mandar(f'sv {n} {self.ang[n]:.1f}')
            self.msg = f'{n} -> {self.ang[n]:.0f}°'
        elif k == '5':
            self.reposo()
        elif k == '+':
            self.paso_i = min(self.paso_i + 1, len(PASOS) - 1)
            self.msg = f'paso {PASOS[self.paso_i]:g}°'
        elif k == '-':
            self.paso_i = max(self.paso_i - 1, 0)
            self.msg = f'paso {PASOS[self.paso_i]:g}°'
        elif k == 'Return':
            self.pub_ok.publish(Empty())
            self.msg = 'OK enviado: el robot sigue'
            self.get_logger().info('OK: /carga/listo')
        elif k == '0':
            self.mandar('sv off')
            self.tocado.clear()
            self.msg = 'servos sueltos'

    def reposo(self, despues=None):
        """Hombro y codo primero; la base 1 s después (así no barre con el brazo estirado)."""
        for n in ('hombro', 'codo'):
            self.ang[n] = self.cal[n][2]
            self.tocado.add(n)
            self.mandar(f'sv {n} {self.ang[n]:.1f}')
        self.msg = 'reposo: hombro y codo; la base en 1 s'
        if despues:
            despues(1000, self.reposo_base)

    def reposo_base(self):
        self.ang['base'] = self.cal['base'][2]
        self.tocado.add('base')
        self.mandar(f"sv base {self.ang['base']:.1f}")
        self.msg = 'reposo (la pinza queda como estaba)'


def main():
    rclpy.init()
    nodo = PanelBrazo()
    raiz = tk.Tk()
    raiz.title('Brazo (pad numérico)')
    raiz.attributes('-topmost', True)
    fuente = ('DejaVu Sans Mono', 13)
    cab = tk.Label(raiz, font=fuente, anchor='w', justify='left')
    cab.pack(fill='x', padx=8, pady=(8, 2))
    filas = {}
    for n in ('pinza', 'codo', 'hombro', 'base'):
        f = tk.Label(raiz, font=fuente, anchor='w')
        f.pack(fill='x', padx=8)
        filas[n] = f
    pie = tk.Label(raiz, font=('DejaVu Sans Mono', 10), anchor='w', justify='left',
                   text='5 reposo   +/- paso   Enter = OK (cubo agarrado)   0 = soltar todo')
    pie.pack(fill='x', padx=8, pady=(6, 0))
    estado = tk.Label(raiz, font=fuente, anchor='w', fg='#0a5')
    estado.pack(fill='x', padx=8, pady=(2, 8))
    botones = tk.Frame(raiz)
    botones.pack(pady=(0, 8))
    tk.Button(botones, text='OK (Enter)', width=12,
              command=lambda: nodo.apretar('Return')).pack(side='left', padx=4)
    tk.Button(botones, text='Reposo (5)', width=12,
              command=lambda: nodo.reposo(raiz.after)).pack(side='left', padx=4)

    def tecla_ev(ev):
        k = tecla(ev.keysym, ev.char)
        if k == '5':
            nodo.reposo(raiz.after)
        else:
            nodo.apretar(k)

    raiz.bind('<Key>', tecla_ev)

    def refrescar():
        if not rclpy.ok():
            raiz.destroy()
            return
        rclpy.spin_once(nodo, timeout_sec=0)
        r = nodo.robot or {}
        b = r.get('brazo') or {}
        act = b.get('activos')
        if nodo.conectado():
            con = 'S3 conectada' + ('' if r.get('habilitado') else ' (ruedas frenadas)')
        else:
            con = 'SIN S3: ¿corre el launch?'
        cab.config(text=f'{con}   paso {PASOS[nodo.paso_i]:g}°   nav: {nodo.nav or "-"}',
                   fg='#000' if nodo.conectado() else '#c00')
        for i, n in enumerate(SERVOS):
            lo, hi, rep = nodo.cal[n]
            on = '' if act is None else ('  ON' if (int(act) >> i) & 1 else '  off')
            inv = ' (inv)' if n in nodo.invertir else ''
            filas[n].config(text=f'{NOMBRE[n]} {nodo.ang[n]:6.1f}°   [{lo:g}-{hi:g}, '
                                 f'reposo {rep:g}]{on}{inv}')
        estado.config(text=nodo.msg)
        raiz.after(50, refrescar)

    raiz.after(50, refrescar)
    raiz.focus_force()
    try:
        raiz.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
