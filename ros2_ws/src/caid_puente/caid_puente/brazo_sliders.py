"""
Ventana con sliders para los 4 servos del brazo, para la S3 de hoy (firmware/s3_remoto).

Imita a tools/brazo/brazo_sliders.py (v3, la de micro-ROS): sliders, "activo" por servo,
velocidad, ACTIVAR / SOLTAR / REPOSO, límites y reposo editables y GUARDAR LIMITES en
~/caid/config/brazo_calibracion.json (el mismo archivo que el panel remoto, el puente y la
prueba del brazo). Además: el pad numérico (7/1 pinza, 8/2 codo, 9/3 hombro, 4/6 base,
5 reposo, Enter = OK) y el botón OK (cubo agarrado -> /carga/listo, para prueba_brazo).

Habla con la S3 de una de dos maneras (sola elige, o --modo):
  puente   con el launch corriendo: comandos por /robot/brazo, estado por /robot/estado.
  directo  sin el launch: por UDP, como el panel remoto (la S3 atiende a uno solo: no abrir
           el panel remoto al mismo tiempo, ni lanzar el robot con la ventana en directo).

Movimiento: lo hace la PC, por servo. La S3 queda en "vel 0" (va directo a lo que le piden) y
la ventana le manda, 50 veces por segundo, por dónde va cada servo:
  suave    rampa con aceleración y frenado a la velocidad de ese servo (sin saltitos)
  salto    directo al valor final: más fuerza (el servo ve un error grande). Arrastrando el
           slider no manda nada: salta al SOLTARLO (del valor viejo al nuevo de una vez)
  salto +  salta cuando el ángulo sube y baja suave (salto -: al revés). Para el hombro:
           salto para subir, suave para bajar
Velocidad y modo se guardan con GUARDAR en ~/caid/config/brazo_movimiento.json.

Comandos a la S3: sv <servo> <grados|off>, lim <servo> <min> <max>, vel 0. La ventana repite
lo que la S3 no confirma (se pierde algún paquete por el Wi-Fi). No manda nada hasta saber cómo
está la S3 (así no suelta el brazo al abrirse).
Los grados son NOMINALES: 500 us = 0 grados y 2500 us = 180 grados.

    ros2 run caid_puente brazo_sliders                  (elige solo)
    ros2 run caid_puente brazo_sliders --modo directo --robot 192.168.0.60
"""
import argparse
import json
import socket
import sys
import threading
import time
import tkinter as tk

from caid_puente.brazo import CAL_RUTA, cargar_cal, cargar_mov, estado_de_puente, \
    estado_de_S, guardar_cal, guardar_mov, hay_cal, limitar, MODOS, MOV_RUTA, rampa, salta, \
    SERVOS, tecla, TECLAS, TOPES, us_de_grados, VEL_MOV
from caid_puente.protocolo import leer_linea, PUERTO
import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Empty, String

MOSTRAR = [3, 2, 1, 0]                  # pinza arriba, base abajo (como la ventana vieja)
PERIODO_MS = 20                        # 50 veces por segundo (el servo recibe 50 pulsos/s)
REPETIR_S = 0.6                         # sin confirmación de la S3, repite a los REPETIR_S
ACEL = 3.0                              # aceleración de la rampa: ACEL * velocidad (grados/s²)
PASOS = (1.0, 2.0, 5.0, 10.0)
FONDO, TARJETA, TEXTO, APAGADO, ROJO, AMBAR = ('#0d0d10', '#15151a', '#f2f2f2', '#8a8a93',
                                               '#ff3b30', '#ffb020')
VERDE = '#30d158'


# --------------------------------------------------------------------------------------------
# Enlaces con la S3: los dos dan estado() (dict de brazo.estado_de_S), edad() y enviar(texto)
# --------------------------------------------------------------------------------------------
class EnlacePuente:
    """Con el launch: el puente reenvía /robot/brazo y publica el estado en /robot/estado."""

    nombre = 'puente'

    def __init__(self, nodo):
        self.pub = nodo.create_publisher(String, '/robot/brazo', 10)
        nodo.create_subscription(String, '/robot/estado', self.on_estado, 10)
        self.e, self.t, self.con = None, 0.0, False

    def on_estado(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        self.con = bool(d.get('conectado'))
        e = estado_de_puente(d)
        if e is not None and self.con:
            self.e, self.t = e, time.time()

    def estado(self):
        return self.e

    def edad(self):
        return time.time() - self.t if self.e else None

    def enviar(self, texto):
        self.pub.publish(String(data=texto))

    def cerrar(self):
        pass


class EnlaceDirecto:
    """Sin el launch: UDP con la S3, como el panel remoto (hola, ping cada 1 s)."""

    nombre = 'directo'

    def __init__(self, ip=''):
        self.ip = ip
        self.addr = None
        self.e, self.t = None, 0.0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.sock.bind(('', 0))
        self.sock.settimeout(0.2)
        self.vivo = True
        threading.Thread(target=self.rx, daemon=True).start()
        threading.Thread(target=self.latido, daemon=True).start()

    def rx(self):
        while self.vivo:
            try:
                datos, de = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                time.sleep(0.2)
                continue
            self.addr = (de[0], PUERTO)
            for linea in datos.decode(errors='replace').splitlines():
                tipo, d = leer_linea(linea)
                if tipo == 'S':
                    e = estado_de_S(d)
                    if e is not None:
                        self.e, self.t = e, time.time()

    def latido(self):
        from caid_puente.puente_node import broadcasts
        while self.vivo:
            if self.addr is None or time.time() - self.t > 2.0:
                for d in ([self.ip] if self.ip else broadcasts()):
                    self._mandar('hola', (d, PUERTO))
            else:
                self._mandar(f'ping {time.time():.3f}', self.addr)
            time.sleep(1.0)

    def _mandar(self, texto, destino):
        try:
            self.sock.sendto(texto.encode(), destino)
        except (OSError, TypeError):
            pass

    def estado(self):
        return self.e

    def edad(self):
        return time.time() - self.t if self.e else None

    def enviar(self, texto):
        if self.addr:
            self._mandar(texto, self.addr)

    def cerrar(self):
        self.vivo = False
        try:
            self.sock.close()
        except OSError:
            pass


def hay_puente(nodo, espera=2.5):
    """Mira unos segundos si el puente publica que está conectado con la S3."""
    visto = []
    sub = nodo.create_subscription(
        String, '/robot/estado',
        lambda m: visto.append(json.loads(m.data).get('conectado')
                               if m.data.startswith('{') else False), 10)
    fin = time.time() + espera
    while time.time() < fin and not any(visto):
        rclpy.spin_once(nodo, timeout_sec=0.1)
    nodo.destroy_subscription(sub)
    return any(visto)


# --------------------------------------------------------------------------------------------
# Ventana
# --------------------------------------------------------------------------------------------
class Ventana:

    def __init__(self, raiz, nodo, enlace, ruta_cal=CAL_RUTA, ruta_mov=MOV_RUTA):
        self.raiz, self.nodo, self.enlace, self.ruta_cal = raiz, nodo, enlace, ruta_cal
        self.ruta_mov = ruta_mov
        mov = cargar_mov(ruta_mov)
        self.v_vel = [tk.StringVar(value=f'{mov[n][0]:g}') for n in SERVOS]
        self.v_modo = [tk.StringVar(value=mov[n][1]) for n in SERVOS]
        self.pos = [0.0] * 4               # por dónde va cada servo (lo que se le manda)
        self.vv = [0.0] * 4                # su velocidad en la rampa (grados/s)
        self.arrastra = [False] * 4        # slider agarrado con el mouse
        self.t_tick = None
        self.pub_ok = nodo.create_publisher(Empty, '/carga/listo', 10)
        cal = cargar_cal(ruta_cal)
        self.cal_archivo = cal if hay_cal(ruta_cal) else None
        self.limites = [tuple(cal[n][:2]) for n in SERVOS]
        self.sincronizado = False          # nada se manda hasta saber cómo está la S3
        self.ms_ant = None
        self.enviado = [None] * 4          # (ángulo, activo) último mandado
        self.t_env = [0.0] * 4
        self.t_lim = [0.0] * 4
        self.t_vel = 0.0
        self.paso_i = 1
        self.seleccionado = None
        self.angulo = [tk.DoubleVar(value=cal[n][2]) for n in SERVOS]
        self.activo = [tk.BooleanVar(value=False) for _ in SERVOS]
        self.v_min = [tk.StringVar() for _ in SERVOS]
        self.v_max = [tk.StringVar() for _ in SERVOS]
        self.v_reposo = [tk.StringVar(value=f'{cal[n][2]:g}') for n in SERVOS]
        raiz.title(f'Brazo: servos ({enlace.nombre})')
        raiz.configure(bg=FONDO)
        self._armar()
        raiz.bind('<Key>', self._tecla)
        self._ids = {}
        self._tarea()

    # --- construcción (como la ventana vieja)
    def _entrada(self, **extra):
        return dict(bg='#2b2b33', fg=TEXTO, insertbackground=TEXTO, highlightthickness=1,
                    highlightbackground='#3a3a44', highlightcolor=ROJO, bd=0, justify='center',
                    **extra)

    def _boton(self, padre, texto, accion, color=TEXTO):
        return tk.Button(padre, text=texto, command=accion, bg='#2b2b33', fg=color,
                         activebackground=ROJO, activeforeground=TEXTO, bd=0, padx=12, pady=6)

    def _armar(self):
        t = tk.Frame(self.raiz, bg=TARJETA, padx=24, pady=18)
        t.pack(padx=24, pady=24)
        cab = tk.Frame(t, bg=TARJETA)
        cab.pack(fill='x', pady=(0, 10))
        tk.Label(cab, text='■', fg=ROJO, bg=TARJETA).pack(side='left')
        tk.Label(cab, text=' MODO PRO', fg=TEXTO, bg=TARJETA,
                 font=('DejaVu Sans Mono', 10, 'bold')).pack(side='left')
        tk.Label(cab, text=f'S3 · {self.enlace.nombre.upper()} · GRADOS', fg=APAGADO,
                 bg=TARJETA, font=('DejaVu Sans Mono', 10)).pack(side='right')

        self.et_valor, self.et_us, self.et_va = [None] * 4, [None] * 4, [None] * 4
        self.desliz, self.nombre = [None] * 4, [None] * 4
        teclas = {'pinza': '7/1', 'codo': '8/2', 'hombro': '9/3', 'base': '4/6'}
        for i in MOSTRAR:
            n = SERVOS[i]
            f = tk.Frame(t, bg=TARJETA, padx=8, pady=4)
            f.pack(fill='x')
            nom = tk.Label(f, text=n.capitalize(), fg=APAGADO, bg=TARJETA, width=7, anchor='w',
                           font=('DejaVu Sans', 12))
            nom.pack(side='left')
            tk.Label(f, text=teclas[n], fg='#55555e', bg=TARJETA, width=4,
                     font=('DejaVu Sans Mono', 9)).pack(side='left')
            lo, hi = self.limites[i]
            d = tk.Scale(f, from_=lo, to=hi, orient='horizontal', length=380, showvalue=False,
                         variable=self.angulo[i], resolution=1, bg=TARJETA, fg=TEXTO,
                         troughcolor='#2b2b33', highlightthickness=0, bd=0, sliderlength=22,
                         activebackground=ROJO, command=lambda _v, k=i: self._movio(k))
            d.pack(side='left', padx=10)
            d.bind('<ButtonPress-1>', lambda _e, k=i: self._agarra(k, True))
            d.bind('<ButtonRelease-1>', lambda _e, k=i: self._agarra(k, False))
            v = tk.Label(f, text='090°', fg=TEXTO, bg=TARJETA, width=5,
                         font=('DejaVu Sans Mono', 15, 'bold'))
            v.pack(side='left')
            us = tk.Label(f, text='', fg=APAGADO, bg=TARJETA, width=8, anchor='w',
                          font=('DejaVu Sans Mono', 9))
            us.pack(side='left')
            va = tk.Label(f, text='', fg=APAGADO, bg=TARJETA, width=12, anchor='w',
                          font=('DejaVu Sans Mono', 9))
            va.pack(side='left')
            tk.Checkbutton(f, text='activo', variable=self.activo[i], fg=TEXTO, bg=TARJETA,
                           selectcolor='#2b2b33', activebackground=TARJETA,
                           activeforeground=TEXTO,
                           command=lambda k=i: self._movio(k)).pack(side='left')
            self.et_valor[i], self.et_us[i], self.et_va[i] = v, us, va
            self.desliz[i], self.nombre[i] = d, nom
            self._valor(i)

        pie = tk.Frame(t, bg=TARJETA, pady=10)
        pie.pack(fill='x')
        tk.Label(pie, text='Velocidad y modo de cada servo: abajo (suave = rampa, salto = '
                           'directo al soltar el slider)', fg=APAGADO, bg=TARJETA,
                 font=('DejaVu Sans Mono', 9)).pack(side='left')
        self.et_paso = tk.Label(pie, text='', fg=APAGADO, bg=TARJETA,
                                font=('DejaVu Sans Mono', 9))
        self.et_paso.pack(side='left', padx=14)
        self._mostrar_paso()

        b = tk.Frame(t, bg=TARJETA)
        b.pack(fill='x', pady=(4, 8))
        for texto, accion in (('ACTIVAR TODOS', lambda: self._activos(True)),
                              ('SOLTAR TODOS', lambda: self._activos(False)),
                              ('REPOSO (5)', self._ir_a_reposo)):
            self._boton(b, texto, accion).pack(side='left', padx=(0, 8))
        self._boton(b, 'OK: CUBO AGARRADO (Enter)', self._ok, VERDE).pack(side='right')

        tk.Frame(t, bg='#2b2b33', height=1).pack(fill='x', pady=(6, 8))
        tk.Label(t, text='LIMITES Y REPOSO (grados nominales: 500 us = 0, 2500 us = 180). '
                         'REPOSO: hombro y codo primero, la base 1 s después; la pinza no',
                 fg=APAGADO, bg=TARJETA, anchor='w',
                 font=('DejaVu Sans Mono', 9, 'bold')).pack(fill='x')
        self.cajas = [[] for _ in SERVOS]
        self.et_pulsos = [None] * 4
        for i in MOSTRAR:
            f = tk.Frame(t, bg=TARJETA, padx=8, pady=2)
            f.pack(fill='x')
            tk.Label(f, text=SERVOS[i].capitalize(), fg=TEXTO, bg=TARJETA, width=9, anchor='w',
                     font=('DejaVu Sans', 11)).pack(side='left')
            for texto, var in (('min', self.v_min[i]), ('max', self.v_max[i]),
                               ('reposo', self.v_reposo[i])):
                tk.Label(f, text=texto, fg=APAGADO, bg=TARJETA,
                         font=('DejaVu Sans Mono', 9)).pack(side='left', padx=(12, 4))
                e = tk.Spinbox(f, from_=0, to=TOPES[SERVOS[i]], increment=1, width=6,
                               textvariable=var, command=lambda k=i: self._aplicar_limites(k),
                               buttonbackground='#2b2b33',
                               **self._entrada(font=('DejaVu Sans Mono', 11)))
                e.pack(side='left')
                e.bind('<Return>', lambda _e, k=i: self._aplicar_limites(k))
                e.bind('<FocusOut>', lambda _e, k=i: self._aplicar_limites(k))
                self.cajas[i].append(e)
            tk.Label(f, text='vel', fg=APAGADO, bg=TARJETA,
                     font=('DejaVu Sans Mono', 9)).pack(side='left', padx=(18, 4))
            e = tk.Spinbox(f, from_=VEL_MOV[0], to=VEL_MOV[1], increment=10, width=5,
                           textvariable=self.v_vel[i], buttonbackground='#2b2b33',
                           **self._entrada(font=('DejaVu Sans Mono', 11)))
            e.pack(side='left')
            m = tk.OptionMenu(f, self.v_modo[i], *MODOS)
            m.config(bg='#2b2b33', fg=TEXTO, activebackground=ROJO, activeforeground=TEXTO,
                     bd=0, highlightthickness=0, width=7, font=('DejaVu Sans Mono', 9))
            m['menu'].config(bg='#2b2b33', fg=TEXTO, activebackground=ROJO)
            m.pack(side='left', padx=(6, 0))
            p = tk.Label(f, text='', fg=APAGADO, bg=TARJETA, anchor='w',
                         font=('DejaVu Sans Mono', 9))
            p.pack(side='left', padx=14)
            self.et_pulsos[i] = p
            self._mostrar_limites(i)
        guardar = self._boton(t, 'GUARDAR LIMITES Y MOVIMIENTO', self._guardar)
        guardar.pack(anchor='w', pady=(8, 4))
        self.aviso = tk.Label(t, text='', fg=APAGADO, bg=TARJETA, anchor='w', justify='left',
                              font=('DejaVu Sans Mono', 9))
        self.aviso.pack(fill='x')
        self.et_estado = tk.Label(t, text='Esperando a la S3...', fg=APAGADO, bg=TARJETA,
                                  anchor='w', font=('DejaVu Sans Mono', 9))
        self.et_estado.pack(fill='x')
        if self.cal_archivo is None:
            self._avisar(f'No hay {self.ruta_cal}: los límites salen de la S3', AMBAR)

    # --- acciones
    def _avisar(self, texto, color=APAGADO):
        self.aviso.config(text=texto, fg=color)

    def _movio(self, k):
        self._valor(k)
        if self.seleccionado is not None and self.seleccionado != k:
            self._pintar(self.seleccionado, False)
        self.seleccionado = k
        self._pintar(k, True)

    def _agarra(self, k, si):
        self.arrastra[k] = si

    def _vel(self, k):
        try:
            return limitar(float(self.v_vel[k].get().replace(',', '.')), *VEL_MOV)
        except ValueError:
            return 60.0

    def _valor(self, k):
        a = self.angulo[k].get()
        self.et_valor[k].config(text=f'{int(round(a)):03d}°')
        self.et_us[k].config(text=f'{us_de_grados(a):4.0f} us')

    def _pintar(self, k, si):
        self.et_valor[k].config(fg=ROJO if si else TEXTO)
        self.nombre[k].config(fg=ROJO if si else APAGADO)

    def _activos(self, si):
        for v in self.activo:
            v.set(si)

    def _reposo(self, k):
        lo, hi = self.limites[k]
        try:
            r = float(self.v_reposo[k].get().replace(',', '.'))
        except ValueError:
            r = (lo + hi) / 2
        return limitar(r, lo, hi)

    def _poner(self, k, angulo):
        self.angulo[k].set(limitar(angulo, *self.limites[k]))
        self.activo[k].set(True)
        self._movio(k)

    def _ir_a_reposo(self):
        """Hombro y codo al reposo; la base 1 s después (no barre con el brazo estirado)."""
        for k in (1, 2):
            self._poner(k, self._reposo(k))
        self._ids['reposo'] = self.raiz.after(1000, lambda: self._poner(0, self._reposo(0)))
        self._avisar('REPOSO: hombro y codo; la base en 1 s (la pinza queda como está)')

    def _ok(self):
        self.pub_ok.publish(Empty())
        self._avisar('OK enviado (/carga/listo): la prueba sigue', VERDE)

    def _mostrar_paso(self):
        self.et_paso.config(text=f'pad: paso {PASOS[self.paso_i]:g}° (+/-)')

    def _tecla(self, ev):
        if isinstance(ev.widget, (tk.Spinbox, tk.Entry)):
            if not ev.keysym.startswith('KP_'):
                return          # escribiendo en una casilla: los números van ahí
            self.raiz.focus_set()   # el pad mueve el brazo aunque hubiera una casilla con foco
        k = tecla(ev.keysym, ev.char)
        if k not in TECLAS and k not in ('5', '+', '-', 'Return'):
            return
        if k in TECLAS:
            n, sentido = TECLAS[k]
            i = SERVOS.index(n)
            self._poner(i, self.angulo[i].get() + sentido * PASOS[self.paso_i])
        elif k == '5':
            self._ir_a_reposo()
        elif k == '+':
            self.paso_i = min(self.paso_i + 1, len(PASOS) - 1)
            self._mostrar_paso()
        elif k == '-':
            self.paso_i = max(self.paso_i - 1, 0)
            self._mostrar_paso()
        elif k == 'Return':
            self._ok()
        return 'break'

    def _mostrar_limites(self, k):
        lo, hi = self.limites[k]
        self.v_min[k].set(f'{lo:g}')
        self.v_max[k].set(f'{hi:g}')
        self.v_reposo[k].set(f'{self._reposo(k):g}')
        self.et_pulsos[k].config(text=f'{us_de_grados(lo):.0f} - {us_de_grados(hi):.0f} us')

    def _aplicar_limites(self, k):
        n = SERVOS[k]
        try:
            lo = float(self.v_min[k].get().replace(',', '.'))
            hi = float(self.v_max[k].get().replace(',', '.'))
        except ValueError:
            self._avisar(f'{n.capitalize()}: número no válido, quedan los límites de antes', ROJO)
            self._mostrar_limites(k)
            return
        lo, hi = limitar(lo, 0.0, TOPES[n]), limitar(hi, 0.0, TOPES[n])
        if hi - lo < 1.0:
            self._avisar(f'{n.capitalize()}: el máximo tiene que superar al mínimo en 1 grado',
                         ROJO)
            self._mostrar_limites(k)
            return
        if (lo, hi) != self.limites[k]:
            self.limites[k] = (lo, hi)
            self.t_lim[k] = 0.0                       # mandarlos ya
            self._avisar('Límites cambiados (sin guardar)', AMBAR)
        self.desliz[k].config(from_=lo, to=hi)        # Tk acota el slider si quedó afuera
        self._mostrar_limites(k)
        self._valor(k)

    def _guardar(self):
        cal = {n: [self.limites[i][0], self.limites[i][1], self._reposo(i)]
               for i, n in enumerate(SERVOS)}
        mov = {n: [self._vel(i), self.v_modo[i].get()] for i, n in enumerate(SERVOS)}
        try:
            guardar_cal(cal, self.ruta_cal)
            guardar_mov(mov, self.ruta_mov)
        except OSError as e:
            self._avisar(f'No se pudo guardar: {e}', ROJO)
            return
        self.cal_archivo = cal
        self._avisar(f'Guardado en {self.ruta_cal} y {self.ruta_mov}')

    # --- con la S3
    def _sincronizar(self, e, primera):
        """Los sliders toman lo que tiene la S3: sin saltos ni soltar nada al abrir."""
        avisos = []
        for i, n in enumerate(SERVOS):
            if primera and self.cal_archivo is None:
                self.limites[i] = e['lim'][i]
            lo, hi = self.limites[i]
            self.desliz[i].config(from_=lo, to=hi)
            self._mostrar_limites(i)
            obj = e['obj'][i]
            if e['activos'][i] and not lo <= obj <= hi:
                avisos.append(f'{n} estaba en {obj:.0f}° (fuera de sus límites): va a '
                              f'{limitar(obj, lo, hi):.0f}°')
            self.angulo[i].set(limitar(obj, lo, hi))
            self.activo[i].set(e['activos'][i])
            self.pos[i], self.vv[i] = self.angulo[i].get(), 0.0
            self.enviado[i] = (round(self.pos[i], 1), e['activos'][i])
            self._valor(i)
        if avisos:
            self._avisar(' | '.join(avisos), ROJO)
        self.sincronizado = True

    def _mover(self, i, dt):
        """Avanza por dónde va el servo i hacia su slider: rampa o salto según su modo."""
        objetivo = self.angulo[i].get()
        if not self.activo[i].get() or not (self.enviado[i] and self.enviado[i][1]):
            self.pos[i], self.vv[i] = objetivo, 0.0   # suelto o recién activado: va directo
            return
        if salta(self.v_modo[i].get(), self.pos[i], objetivo):
            if not self.arrastra[i]:                  # arrastrando no: salta al soltar
                self.pos[i], self.vv[i] = objetivo, 0.0
            return
        vel = self._vel(i)
        self.pos[i], self.vv[i] = rampa(self.pos[i], self.vv[i], objetivo, vel, ACEL * vel, dt)

    def _mandar(self, e, dt):
        ahora = time.time()
        for i, n in enumerate(SERVOS):
            self._mover(i, dt)
            quiero = (round(self.pos[i], 1), bool(self.activo[i].get()))
            confirma = (e['activos'][i] == quiero[1]
                        and (not quiero[1] or abs(e['obj'][i] - quiero[0]) < 0.6))
            nuevo = quiero != self.enviado[i]
            if nuevo or (not confirma and ahora - self.t_env[i] > REPETIR_S):
                self.enlace.enviar(f'sv {n} {quiero[0]:.1f}' if quiero[1] else f'sv {n} off')
                self.enviado[i], self.t_env[i] = quiero, ahora
            lo, hi = self.limites[i]
            a, b = e['lim'][i]
            if (abs(a - lo) > 0.06 or abs(b - hi) > 0.06) and ahora - self.t_lim[i] > 1.5:
                self.enlace.enviar(f'lim {n} {lo:g} {hi:g}')
                self.t_lim[i] = ahora
        if e['vel'] != 0 and ahora - self.t_vel > 0.5:   # la rampa la hace la PC
            self.enlace.enviar('vel 0')
            self.t_vel = ahora

    def _tarea(self):
        rclpy.spin_once(self.nodo, timeout_sec=0)
        ahora = time.monotonic()
        dt = min(ahora - self.t_tick, 0.1) if self.t_tick else PERIODO_MS / 1000.0
        self.t_tick = ahora
        e = self.enlace.estado()
        if e is not None:
            reinicio = self.ms_ant is not None and e['ms'] < self.ms_ant
            self.ms_ant = e['ms']
            if not self.sincronizado or reinicio:
                self._sincronizar(e, not self.sincronizado)
                if reinicio:
                    self._avisar('La S3 se reinició: servos sueltos, límites mandados otra vez',
                                 AMBAR)
            self._mandar(e, dt)
            for i in range(4):
                self.et_va[i].config(text=f'S3 {e["obj"][i]:5.1f}°' if e['activos'][i]
                                     else 'suelto')
        edad = self.enlace.edad()
        if edad is None:
            extra = '(¿launch corriendo?)' if self.enlace.nombre == 'puente' else \
                '(¿robot prendido? ¿panel remoto o launch abiertos?)'
            self.et_estado.config(text=f'Esperando a la S3... {extra}', fg=APAGADO)
        elif edad > 1.5:
            self.et_estado.config(text=f'Sin datos de la S3 hace {edad:.0f} s', fg=ROJO)
        else:
            self.et_estado.config(text=f'S3 conectada ({self.enlace.nombre})', fg=APAGADO)
        self._ids['tarea'] = self.raiz.after(PERIODO_MS, self._tarea)

    def detener(self):
        for i in self._ids.values():
            try:
                self.raiz.after_cancel(i)
            except tk.TclError:
                pass


def main():
    p = argparse.ArgumentParser(description='Sliders del brazo para la S3 (s3_remoto)')
    p.add_argument('--modo', choices=('auto', 'puente', 'directo'), default='auto')
    p.add_argument('--robot', default='', help='IP de la S3 en modo directo (vacío = la busca)')
    p.add_argument('--cal', default=CAL_RUTA, help='archivo de límites y reposo')
    args = p.parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init()
    nodo = Node('brazo_sliders')
    modo = args.modo
    if modo == 'auto':
        print('Busco el puente (launch) unos segundos...', flush=True)
        modo = 'puente' if hay_puente(nodo) else 'directo'
    print(f'Modo {modo}', flush=True)
    enlace = EnlacePuente(nodo) if modo == 'puente' else EnlaceDirecto(args.robot)
    raiz = tk.Tk()
    ventana = Ventana(raiz, nodo, enlace, args.cal)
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
