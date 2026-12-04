"""
Brazo con joystick: la ventana de brazo_sliders más dos palancas (teclado o mouse).

    Flechas  izquierda / derecha: base      arriba / abajo: hombro
    A / D    pinza - / +
    W / S    codo + / -
    + / -    palancas más rápidas / más lentas
    R        reposo
    Espacio  frena (los servos quedan donde van)

Mientras se mantiene la tecla, el servo se mueve; al soltarla, queda quieto. Usa los límites,
el reposo, la velocidad y el modo de brazo_sliders (la velocidad de cada servo es su tope).
El hombro tiene otra velocidad para BAJAR con las palancas (casilla "bajada hombro"). Subir y
REPOSO siguen con la velocidad de siempre.
Las palancas NO activan servos: primero ACTIVAR (todos o uno por uno), sosteniendo el brazo.

    ros2 run caid_puente brazo_joystick                  (elige solo)
    ros2 run caid_puente brazo_joystick --modo directo --robot <IP>
"""
import argparse
import sys
import time
import tkinter as tk

from caid_puente.brazo import CAL_RUTA, limitar, SERVOS
from caid_puente.brazo_sliders import APAGADO, EnlaceDirecto, EnlacePuente, FONDO, hay_puente, \
    ROJO, TARJETA, TEXTO, Ventana
import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

# tecla -> (servo, sentido). Hombro en este robot: número más GRANDE = brazo ARRIBA.
# Base: 4/12 estaba al revés en el robot (← giraba a la derecha): número más GRANDE = izquierda.
EJES = {'left': ('base', +1), 'right': ('base', -1),
        'up': ('hombro', +1), 'down': ('hombro', -1),
        'a': ('pinza', -1), 'd': ('pinza', +1),
        'w': ('codo', +1), 's': ('codo', -1)}
# palanca: (título, servo horizontal, servo vertical, signo vertical al empujar hacia arriba)
PALANCAS = (('FLECHAS\nbase  ·  hombro', 'base', 'hombro', +1),
            ('W A S D\npinza  ·  codo', 'pinza', 'codo', +1))
# palanca horizontal: signo al empujar hacia la derecha (la base, como las flechas)
SIGNO_HORIZONTAL = {'base': -1, 'pinza': +1}
VELOCIDADES = (10.0, 20.0, 40.0, 60.0, 90.0)      # grados/s
LADO, RADIO = 170, 62
ZONA_MUERTA = 0.15
BAJADA_HOMBRO = 8.0                              # grados/s al bajar con las palancas


class VentanaJoystick(Ventana):

    def __init__(self, raiz, nodo, enlace, *args):
        self.apretadas = set()
        self.soltando = {}                    # tecla -> after() pendiente (autorrepetición)
        self.raton = [(0.0, 0.0), (0.0, 0.0)]  # (x, y) de cada palanca con el mouse, -1 a 1
        self.vel_i = 2
        self.t_joy = None
        self.meta = [None] * 4
        self.v_bajada = None
        super().__init__(raiz, nodo, enlace, *args)
        raiz.title(f'Brazo: joystick ({enlace.nombre})')

    def _armar(self):
        super()._armar()
        for d in self.desliz:
            d.config(resolution=0.1)          # con 1 grado, los pasos chicos se perderían
        self.raiz.pack_slaves()[0].pack_configure(side='left')
        panel = tk.Frame(self.raiz, bg=TARJETA, padx=18, pady=18)
        panel.pack(side='left', fill='y', padx=(0, 24), pady=24)
        self.palancas = []
        for j, (titulo, *_) in enumerate(PALANCAS):
            tk.Label(panel, text=titulo, fg=TEXTO, bg=TARJETA,
                     font=('DejaVu Sans Mono', 10, 'bold')).pack(pady=(6, 4))
            c = tk.Canvas(panel, width=LADO, height=LADO, bg=TARJETA, highlightthickness=0)
            c.pack()
            m = LADO / 2
            c.create_oval(m - RADIO, m - RADIO, m + RADIO, m + RADIO, outline='#3a3a44',
                          width=2, fill=FONDO)
            perilla = c.create_oval(0, 0, 0, 0, fill=ROJO, outline='')
            c.bind('<ButtonPress-1>', lambda ev, k=j: self._arrastrar(k, ev))
            c.bind('<B1-Motion>', lambda ev, k=j: self._arrastrar(k, ev))
            c.bind('<ButtonRelease-1>', lambda _e, k=j: self._centrar(k))
            self.palancas.append((c, perilla))
        self.et_joy = tk.Label(panel, text='', fg=APAGADO, bg=TARJETA, justify='left',
                               font=('DejaVu Sans Mono', 9))
        self.et_joy.pack(pady=(10, 0))
        self._mostrar_vel()
        f = tk.Frame(panel, bg=TARJETA)
        f.pack(pady=(10, 0))
        tk.Label(f, text='bajada hombro °/s', fg=TEXTO, bg=TARJETA,
                 font=('DejaVu Sans Mono', 9)).pack(side='left', padx=(0, 6))
        self.v_bajada = tk.StringVar(value=f'{BAJADA_HOMBRO:g}')
        caja = tk.Spinbox(f, from_=2, to=60, increment=1, width=4, textvariable=self.v_bajada,
                          buttonbackground='#2b2b33',
                          **self._entrada(font=('DejaVu Sans Mono', 11)))
        caja.pack(side='left')
        caja.bind('<Return>', lambda _e: self.raiz.focus_set())
        self.raiz.bind('<KeyRelease>', self._suelta)
        self.raiz.bind('<FocusOut>', self._sin_foco)

    # --- entradas
    def _mostrar_vel(self):
        self.et_joy.config(text=f'velocidad {VELOCIDADES[self.vel_i]:g}°/s (+/-)\n'
                                'R reposo  ·  Espacio frena')

    def _bajada(self):
        try:
            return limitar(float(self.v_bajada.get().replace(',', '.')), 2.0, 60.0)
        except ValueError:
            return BAJADA_HOMBRO

    def _frenar(self):
        self.apretadas.clear()
        self.raton = [(0.0, 0.0), (0.0, 0.0)]

    def _sin_foco(self, ev):
        if ev.widget is self.raiz and self.raiz.focus_displayof() is None:
            self._frenar()                    # sin foco no llega el "soltar la tecla"

    def _tecla(self, ev):
        k = ev.keysym.lower()
        escribiendo = isinstance(ev.widget, (tk.Spinbox, tk.Entry))
        if not escribiendo:
            if k in EJES:
                if k in self.soltando:
                    self.raiz.after_cancel(self.soltando.pop(k))
                self.apretadas.add(k)
                return 'break'
            if k == 'space':
                self._frenar()
                for i in range(4):            # donde van ahora, no adonde iban
                    if self.activo[i].get():
                        self.angulo[i].set(self.pos[i])
                        self._valor(i)
                if 'reposo' in self._ids:
                    self.raiz.after_cancel(self._ids.pop('reposo'))
                return 'break'
            if k == 'r':
                self._frenar()
                self._reposo_si_activo()
                return 'break'
        if k in ('plus', 'minus', 'kp_add', 'kp_subtract') and not escribiendo:
            paso = 1 if k in ('plus', 'kp_add') else -1
            self.vel_i = int(limitar(self.vel_i + paso, 0, len(VELOCIDADES) - 1))
            self._mostrar_vel()
            return 'break'
        return super()._tecla(ev)

    def _suelta(self, ev):
        k = ev.keysym.lower()
        if k in self.apretadas:
            # al mantener una tecla, Linux manda soltar+apretar seguidos: esperar un poco
            if k in self.soltando:
                self.raiz.after_cancel(self.soltando[k])
            self.soltando[k] = self.raiz.after(40, lambda: self.apretadas.discard(k))

    def _reposo_si_activo(self):
        if all(v.get() for v in self.activo[:3]):
            self._ir_a_reposo()
        else:
            self._avisar('REPOSO: primero activá base, hombro y codo', ROJO)

    def _arrastrar(self, j, ev):
        self.raiz.focus_set()
        x, y = (ev.x - LADO / 2) / RADIO, (ev.y - LADO / 2) / RADIO
        largo = max(1.0, (x * x + y * y) ** 0.5)
        self.raton[j] = (x / largo, y / largo)

    def _centrar(self, j):
        self.raton[j] = (0.0, 0.0)

    # --- movimiento
    def _empuje(self):
        """Cuánto se empuja cada servo (-1 a 1), sumando teclado y mouse."""
        e = [0.0] * 4
        for k in self.apretadas:
            n, sentido = EJES[k]
            e[SERVOS.index(n)] += sentido
        for j, (_, horizontal, vertical, signo) in enumerate(PALANCAS):
            x, y = self.raton[j]
            if abs(x) > ZONA_MUERTA:
                e[SERVOS.index(horizontal)] += x * SIGNO_HORIZONTAL[horizontal]
            if abs(y) > ZONA_MUERTA:
                e[SERVOS.index(vertical)] += -y * signo     # y de la pantalla crece hacia abajo
        return [limitar(v, -1.0, 1.0) for v in e]

    def _dibujar(self, empuje):
        for (c, perilla), (_, horizontal, vertical, signo) in zip(self.palancas, PALANCAS):
            x = empuje[SERVOS.index(horizontal)] * SIGNO_HORIZONTAL[horizontal]
            y = -empuje[SERVOS.index(vertical)] * signo
            largo = max(1.0, (x * x + y * y) ** 0.5)
            cx = LADO / 2 + x / largo * RADIO
            cy = LADO / 2 + y / largo * RADIO
            c.coords(perilla, cx - 16, cy - 16, cx + 16, cy + 16)

    def _tarea(self):
        ahora = time.monotonic()
        dt = min(ahora - self.t_joy, 0.1) if self.t_joy else 0.0
        self.t_joy = ahora
        empuje = self._empuje()
        edad = self.enlace.edad()
        conectado = self.sincronizado and edad is not None and edad <= 1.5
        for i, v in enumerate(empuje):
            if not v or not conectado or not self.activo[i].get():
                self.meta[i] = None
                continue
            if self.meta[i] is None:
                self.meta[i] = self.angulo[i].get()
            vel = min(VELOCIDADES[self.vel_i], self._vel(i))
            if SERVOS[i] == 'hombro' and v < 0:             # número que baja = brazo que baja
                vel = min(vel, self._bajada())
            self.meta[i] = limitar(self.meta[i] + v * vel * dt, *self.limites[i])
            self.angulo[i].set(round(self.meta[i], 1))
            self._movio(i)
        self._dibujar(empuje)
        if any(empuje):
            if not conectado:
                self._avisar('Sin conexión con la S3: las palancas no mueven nada', ROJO)
            elif any(v and not self.activo[i].get() for i, v in enumerate(empuje)):
                self._avisar('Ese servo está suelto: marcá "activo" (sostené el brazo)', ROJO)
        super()._tarea()


def main():
    p = argparse.ArgumentParser(description='Joystick del brazo para la S3 (s3_remoto)')
    p.add_argument('--modo', choices=('auto', 'puente', 'directo'), default='auto')
    p.add_argument('--robot', default='', help='IP de la S3 en modo directo (vacío = la busca)')
    p.add_argument('--cal', default=CAL_RUTA, help='archivo de límites y reposo')
    args = p.parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init()
    nodo = Node('brazo_joystick')
    modo = args.modo
    if modo == 'auto':
        print('Busco el puente (launch) unos segundos...', flush=True)
        modo = 'puente' if hay_puente(nodo) else 'directo'
    print(f'Modo {modo}', flush=True)
    enlace = EnlacePuente(nodo) if modo == 'puente' else EnlaceDirecto(args.robot)
    raiz = tk.Tk()
    ventana = VentanaJoystick(raiz, nodo, enlace, args.cal)
    try:
        raiz.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        ventana.detener()
        enlace.cerrar()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
