"""
Brazo completo en una ventana: sliders + joystick + cámara + botón de la action + grabador.

Teclas: las de brazo_joystick (flechas, W A S D, +/-, R, Espacio), H y Enter = SEGUIR.

PINZA (A cerrar, D abrir, la palanca o los botones): cada toque pasa a la siguiente de las
posiciones POS_PINZA y, al llegar, SUELTA el servo para que no quede haciendo fuerza.
Los sliders y el pad numérico no la sueltan solos.

REPOSO (botón, R o 5): va a la posición de reposo y, al llegar, SUELTA los 4 servos para que
no se calienten. Espacio, o mover algo antes de que termine, cancela el soltado.

SUBIR HOMBRO (H): suelta el hombro un instante y lo reactiva con el destino en el reposo. Así
el servo salta de una vez, con fuerza (moviéndolo de a poco no levanta el brazo).
Con el hombro más abajo que el reposo, un toque de ↑ (o la palanca hacia arriba) hace eso
mismo. Del reposo para arriba, ↑ mueve de a poco como siempre. ↓ baja despacio.

Cámara: muestra /vision/debug/compressed (con lo detectado dibujado) y, si no hay visión,
/camera/image_raw/compressed. Hacen falta camara_node / vision_node (los launch los abren).

SEGUIR publica /carga/listo. El botón se pone verde cuando /nav/estado avisa que el robot está
esperando (BRAZO en prueba_brazo; CARGAR o ENTREGAR en el navegador).

Grabador (~/caid/config/brazo_acciones.json):
  GUARDAR POSE   la posición actual de los 4 servos, con nombre
  GRABAR         el movimiento mientras lo manejás; otra vez para terminar
  REPRODUCIR     va despacio al comienzo y repite. Necesita los 4 servos activos.
Espacio o DETENER cortan la reproducción.

    ros2 launch caid_bringup brazo_pro.launch.xml        (cámara + visión + esta ventana)
"""
import argparse
import json
import os
import sys
import time
import tkinter as tk

from caid_puente.brazo import CAL_RUTA, limitar, SERVOS
from caid_puente.brazo_joystick import SIGNO_HORIZONTAL, VentanaJoystick
from caid_puente.brazo_sliders import APAGADO, EnlaceDirecto, EnlacePuente, hay_puente, ROJO, \
    TARJETA, TEXTO, VERDE
import cv2
import numpy as np
from PIL import Image, ImageTk
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

ACCIONES_RUTA = '~/caid/config/brazo_acciones.json'
ANCHO_CAM, ALTO_CAM = 400, 300
MUESTRA_S = 0.1               # grabando: una muestra cada tanto
SUELTO_MS = 300               # SUBIR HOMBRO: cuánto queda suelto antes de reactivarlo
VEL_IR = 20.0                 # grados/s para ir al comienzo antes de reproducir
# posiciones de la pinza en grados, de cerrada a abierta (número más grande = más abierta)
POS_PINZA = (12.0, 38.0, 65.0, 91.0)
PINZA_ACTIVA_MS = 100         # entre activar la pinza y darle el destino (así no salta)
PINZA_SUELTA_S = 0.5          # ya en el destino, cuánto espera antes de soltarla
REPOSO_SUELTA_S = 1.0         # en el reposo, cuánto espera antes de soltar los 4 servos
PINZA_PALANCA = 0.6           # cuánto hay que empujar la palanca (que no salte al mover el codo)
ESPERAN = ('BRAZO', 'CARGAR', 'ENTREGAR')


def cargar_acciones(ruta=ACCIONES_RUTA):
    """{nombre: [[t, base, hombro, codo, pinza], ...]}; una pose es una sola muestra."""
    try:
        with open(os.path.expanduser(ruta)) as fh:
            datos = json.load(fh)
        return {n: m for n, m in datos.items() if m and all(len(f) == 5 for f in m)}
    except (OSError, ValueError, AttributeError, TypeError):
        return {}


def guardar_acciones(acciones, ruta=ACCIONES_RUTA):
    ruta = os.path.expanduser(ruta)
    os.makedirs(os.path.dirname(ruta), exist_ok=True)
    with open(ruta + '.tmp', 'w') as fh:
        json.dump(acciones, fh)
    os.replace(ruta + '.tmp', ruta)


class VentanaPro(VentanaJoystick):

    def __init__(self, raiz, nodo, enlace, ruta_cal=CAL_RUTA, *args, ruta_acc=ACCIONES_RUTA):
        self.ruta_acc = ruta_acc
        self.acciones = cargar_acciones(ruta_acc)
        self.grabando = None          # (t0, muestras)
        self.repro = None             # dict de la reproducción en curso
        self.cuadro = {}              # 'debug' | 'cruda' -> (hora, bytes JPEG)
        self.t_dibujo = 0.0
        self.foto = None
        self.estado_nav = None
        self.t_pro = None
        self.subio = False            # este toque de ↑ ya hizo el salto al reposo
        self.pinza_dest = None        # destino de la pinza mientras se mueve sola
        self.pinza_llego = None       # desde cuándo está en el destino
        self.pinza_toco = False       # este toque de A / D ya dio el paso
        self.en_reposo = None         # [cuándo se pidió REPOSO, desde cuándo está ahí]
        super().__init__(raiz, nodo, enlace, ruta_cal, *args)
        raiz.title(f'Brazo PRO ({enlace.nombre})')
        for nombre, topic in (('debug', '/vision/debug/compressed'),
                              ('cruda', '/camera/image_raw/compressed')):
            nodo.create_subscription(
                CompressedImage, topic,
                lambda m, k=nombre: self.cuadro.__setitem__(k, (time.time(), bytes(m.data))),
                qos_profile_sensor_data)
        nodo.create_subscription(
            String, '/nav/estado', self._on_nav,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    # --- construcción
    def _armar(self):
        super()._armar()                       # sliders + palancas
        principal, palancas = self.raiz.pack_slaves()[:2]
        principal.config(padx=8, pady=6)
        principal.pack_configure(padx=4, pady=4)
        for d in self.desliz:
            d.config(length=170)
        for hijo in principal.winfo_children():          # textos largos: en varias líneas
            for et in [hijo] + hijo.winfo_children():
                if isinstance(et, tk.Label) and len(et.cget('text')) > 50:
                    et.config(wraplength=430, justify='left')
        self.aviso.config(wraplength=640)
        palancas.destroy()
        for hijo in principal.winfo_children():          # botón al lado de REPOSO
            if any(isinstance(b, tk.Button) and b.cget('text') == 'ACTIVAR TODOS'
                   for b in hijo.winfo_children()):
                self._boton(hijo, 'SUBIR HOMBRO (H)', self._subir_hombro).pack(side='left')

        col = tk.Frame(self.raiz, bg=TARJETA, padx=8, pady=6)
        col.pack(side='left', fill='y', padx=(0, 4), pady=4)
        marco = tk.Frame(col, width=ANCHO_CAM, height=ALTO_CAM, bg='#000000')
        marco.pack()
        marco.pack_propagate(False)
        self.et_cam = tk.Label(marco, text='sin imagen de la cámara', fg=APAGADO, bg='#000000')
        self.et_cam.pack(expand=True)
        self.b_seguir = tk.Button(col, text='SEGUIR  (Enter)', command=self._ok, bd=0,
                                  bg='#2b2b33', fg=TEXTO, pady=8,
                                  font=('DejaVu Sans', 12, 'bold'))
        self.b_seguir.pack(fill='x', pady=(6, 2))
        self.et_nav = tk.Label(col, text='robot: sin navegador', fg=APAGADO, bg=TARJETA,
                               font=('DejaVu Sans Mono', 9))
        self.et_nav.pack()
        self._armar_palancas(col)
        p = tk.Frame(col, bg=TARJETA)
        p.pack(pady=(2, 0))
        self._chico(p, 'CERRAR PINZA (A)', lambda: self._paso_pinza(-1))
        self._chico(p, 'ABRIR PINZA (D)', lambda: self._paso_pinza(+1))
        self._armar_grabador(col)

    def _armar_palancas(self, col):
        f = tk.Frame(col, bg=TARJETA)
        f.pack(pady=(4, 0))
        self.palancas = []
        for j, titulo in enumerate(('flechas: base · hombro', 'WASD: pinza · codo')):
            g = tk.Frame(f, bg=TARJETA)
            g.pack(side='right', padx=14)      # base · hombro queda a la derecha
            tk.Label(g, text=titulo, fg=TEXTO, bg=TARJETA,
                     font=('DejaVu Sans Mono', 8)).pack()
            c = tk.Canvas(g, width=110, height=110, bg=TARJETA, highlightthickness=0)
            c.pack()
            c.create_oval(15, 15, 95, 95, outline='#3a3a44', width=2, fill='#0d0d10')
            perilla = c.create_oval(0, 0, 0, 0, fill=ROJO, outline='')
            c.bind('<ButtonPress-1>', lambda ev, k=j: self._arrastrar(k, ev))
            c.bind('<B1-Motion>', lambda ev, k=j: self._arrastrar(k, ev))
            c.bind('<ButtonRelease-1>', lambda _e, k=j: self._centrar(k))
            self.palancas.append((c, perilla))
        h = tk.Frame(col, bg=TARJETA)
        h.pack()
        self.et_joy = tk.Label(h, text='', fg=APAGADO, bg=TARJETA, font=('DejaVu Sans Mono', 8))
        self.et_joy.pack(side='left', padx=(0, 10))
        tk.Label(h, text='bajada hombro', fg=TEXTO, bg=TARJETA,
                 font=('DejaVu Sans Mono', 8)).pack(side='left')
        caja = tk.Spinbox(h, from_=2, to=60, width=4, textvariable=self.v_bajada,
                          **self._entrada(font=('DejaVu Sans Mono', 10)))
        caja.pack(side='left', padx=4)
        caja.bind('<Return>', lambda _e: self.raiz.focus_set())
        self._mostrar_vel()

    def _mostrar_vel(self):
        self.et_joy.config(text=f'vel {VELOCIDAD(self)}°/s (+/-)')

    def _dibujar(self, empuje):                  # palancas de 110 px (las otras son de 170)
        for (c, perilla), ejes in zip(self.palancas, (('base', 'hombro', 1),
                                                      ('pinza', 'codo', 1))):
            x = empuje[SERVOS.index(ejes[0])] * SIGNO_HORIZONTAL[ejes[0]]
            y = -empuje[SERVOS.index(ejes[1])] * ejes[2]
            largo = max(1.0, (x * x + y * y) ** 0.5)
            cx, cy = 55 + x / largo * 40, 55 + y / largo * 40
            c.coords(perilla, cx - 11, cy - 11, cx + 11, cy + 11)

    # --- pinza por posiciones: se mueve a la siguiente y se suelta
    def _paso_pinza(self, sentido):
        """Paso de la pinza: +1 abre, -1 cierra."""
        i = SERVOS.index('pinza')
        edad = self.enlace.edad()
        if self.repro or not self.sincronizado or edad is None or edad > 1.5:
            self._avisar('PINZA: necesita la S3 conectada y nada reproduciéndose', ROJO)
            return
        # desde donde va (o adonde iba), la siguiente posición; en el extremo, repite esa
        desde = self.pinza_dest if self.pinza_dest is not None else self.angulo[i].get()
        quedan = [a for a in POS_PINZA if (a - desde) * sentido > 0.6]
        if quedan:
            destino = min(quedan) if sentido > 0 else max(quedan)
        else:
            destino = POS_PINZA[-1] if sentido > 0 else POS_PINZA[0]
        self._cancelar_pinza()
        self.pinza_dest = limitar(destino, *self.limites[i])
        espera = 0 if self.activo[i].get() else PINZA_ACTIVA_MS
        self.activo[i].set(True)
        self._ids['pinza'] = self.raiz.after(espera, self._mover_pinza)
        self._avisar(f'Pinza a {self.pinza_dest:.0f}°', VERDE)

    def _mover_pinza(self):
        del self._ids['pinza']
        i = SERVOS.index('pinza')
        self.angulo[i].set(self.pinza_dest)
        self._movio(i)

    def _cancelar_pinza(self):
        if 'pinza' in self._ids:
            self.raiz.after_cancel(self._ids.pop('pinza'))
        self.pinza_dest = self.pinza_llego = None

    def _vigilar_pinza(self, ahora):
        """Llegó (aunque el cubo no la deje cerrar del todo): soltarla."""
        i = SERVOS.index('pinza')
        if self.pinza_dest is None or 'pinza' in self._ids:
            return
        if abs(self.pos[i] - self.pinza_dest) > 0.1:
            self.pinza_llego = None
        elif self.pinza_llego is None:
            self.pinza_llego = ahora
        elif ahora - self.pinza_llego >= PINZA_SUELTA_S:
            self.activo[i].set(False)
            self._avisar(f'Pinza en {self.pinza_dest:.0f}°: servo suelto', VERDE)
            self.pinza_dest = self.pinza_llego = None

    # --- reposo: ir y soltar todo
    def _ir_a_reposo(self):
        self._cancelar_subida()
        self._cancelar_pinza()
        if 'reposo' in self._ids:
            self.raiz.after_cancel(self._ids.pop('reposo'))
        super()._ir_a_reposo()
        self.en_reposo = [time.monotonic(), None]
        self._avisar('REPOSO: al llegar se sueltan los 4 servos (Espacio cancela)')

    def _vigilar_reposo(self, ahora):
        if self.en_reposo is None or ahora - self.en_reposo[0] < 1.2:     # la base sale al 1 s
            return
        edad = self.enlace.edad()
        # base, hombro y codo; si algo los movió o los soltó, no se suelta nada solo
        if self.repro or edad is None or edad > 1.5 or any(
                not self.activo[i].get() or abs(self.angulo[i].get() - self._reposo(i)) > 0.6
                for i in range(3)):
            self.en_reposo = None
        elif any(abs(self.pos[i] - self.angulo[i].get()) > 0.1 for i in range(3)):
            self.en_reposo[1] = None
        elif self.en_reposo[1] is None:
            self.en_reposo[1] = ahora
        elif ahora - self.en_reposo[1] >= REPOSO_SUELTA_S:
            self._activos(False)
            self._avisar('En reposo: los 4 servos sueltos', VERDE)

    # --- subir el hombro con fuerza: soltar y reactivar en el reposo
    def _subir_hombro(self):
        i = SERVOS.index('hombro')
        edad = self.enlace.edad()
        if 'subir' in self._ids or not self.sincronizado or edad is None or edad > 1.5 \
                or not self.activo[i].get():
            self._avisar('SUBIR HOMBRO: necesita la S3 conectada y el hombro activo', ROJO)
            return
        if self.repro:
            self._frenar()
        destino = self._reposo(i)
        self.activo[i].set(False)
        self._ids['subir'] = self.raiz.after(SUELTO_MS,
                                             lambda: self._reactivar_hombro(destino))

    def _reactivar_hombro(self, destino):
        del self._ids['subir']
        i = SERVOS.index('hombro')
        self._poner(i, destino)
        self._avisar(f'Hombro reactivado en {destino:.0f}°. Si no sube o zumba: desactivalo',
                     VERDE)

    def _empuje(self):
        """↑ con el hombro más abajo que el reposo: un solo salto al reposo por toque."""
        empuje = super()._empuje()
        p = SERVOS.index('pinza')
        if abs(empuje[p]) < PINZA_PALANCA:
            self.pinza_toco = False
        elif not self.pinza_toco:
            self.pinza_toco = True
            self._paso_pinza(1 if empuje[p] > 0 else -1)
        empuje[p] = 0.0                       # la pinza no se mueve de a poco
        i = SERVOS.index('hombro')
        if empuje[i] <= 0:
            self.subio = False
            return empuje
        # número menor = brazo más abajo
        if not self.subio and 'subir' not in self._ids and self.activo[i].get() \
                and self.angulo[i].get() < self._reposo(i) - 0.5:
            self.subio = True
            self._subir_hombro()
        if self.subio or 'subir' in self._ids:
            empuje[i] = 0.0
        return empuje

    def _cancelar_subida(self):
        if 'subir' in self._ids:
            self.raiz.after_cancel(self._ids.pop('subir'))
            self._avisar('Subida cancelada: el hombro quedó SUELTO', ROJO)

    def _activos(self, si):
        self._cancelar_subida()
        self._cancelar_pinza()
        self.en_reposo = None
        super()._activos(si)

    def _tecla(self, ev):
        if ev.keysym.lower() == 'h' and not isinstance(ev.widget, (tk.Spinbox, tk.Entry)):
            self._subir_hombro()
            return 'break'
        if ev.keysym == 'space':
            self.en_reposo = None
            self._cancelar_subida()
        return super()._tecla(ev)

    def _armar_grabador(self, col):
        f = tk.Frame(col, bg=TARJETA)
        f.pack(fill='x', pady=(4, 0))
        self.v_nombre = tk.StringVar(value='accion1')
        a = tk.Frame(f, bg=TARJETA)
        a.pack(fill='x')
        tk.Label(a, text='nombre', fg=APAGADO, bg=TARJETA,
                 font=('DejaVu Sans Mono', 8)).pack(side='left')
        e = tk.Entry(a, textvariable=self.v_nombre, width=14,
                     **self._entrada(font=('DejaVu Sans Mono', 10)))
        e.pack(side='left', padx=4)
        e.bind('<Return>', lambda _e: self.raiz.focus_set())
        self._chico(a, 'GUARDAR POSE', self._guardar_pose)
        self.b_grabar = self._chico(a, '● GRABAR', self._grabar)
        b = tk.Frame(f, bg=TARJETA)
        b.pack(fill='x', pady=(4, 0))
        self.lista = tk.Listbox(b, height=4, width=28, bg='#2b2b33', fg=TEXTO, bd=0,
                                highlightthickness=0, selectbackground=ROJO,
                                exportselection=False, font=('DejaVu Sans Mono', 9))
        self.lista.pack(side='left')
        self.lista.bind('<<ListboxSelect>>', self._elegida)
        g = tk.Frame(b, bg=TARJETA)
        g.pack(side='left', padx=6)
        for texto, accion in (('▶ REPRODUCIR', self._reproducir), ('■ DETENER', self._frenar),
                              ('BORRAR', self._borrar)):
            self._chico(g, texto, accion, 'top')
        self._listar()

    def _chico(self, padre, texto, accion, lado='left'):
        def hacer():
            self.raiz.focus_set()
            accion()
        b = tk.Button(padre, text=texto, command=hacer, bg='#2b2b33', fg=TEXTO, bd=0, padx=6,
                      pady=1, activebackground=ROJO, font=('DejaVu Sans Mono', 9))
        b.pack(side=lado, padx=2, pady=1, fill='x')
        return b

    # --- estado del robot y cámara
    def _on_nav(self, msg):
        try:
            self.estado_nav = json.loads(msg.data).get('estado')
        except (ValueError, AttributeError):
            return
        espera = self.estado_nav in ESPERAN
        self.b_seguir.config(bg=VERDE if espera else '#2b2b33', fg='#000000' if espera else TEXTO)
        self.et_nav.config(text=f'robot: {self.estado_nav}'
                           + ('  ->  ESPERA TU OK' if espera else ''),
                           fg=VERDE if espera else APAGADO)

    def _mostrar_camara(self):
        ahora = time.time()
        if ahora - self.t_dibujo < 0.1:
            return
        self.t_dibujo = ahora
        for k in ('debug', 'cruda'):
            t, datos = self.cuadro.get(k, (0.0, b''))
            if ahora - t < 1.5:
                img = cv2.imdecode(np.frombuffer(datos, np.uint8), cv2.IMREAD_COLOR)
                if img is None:
                    continue
                escala = min(ANCHO_CAM / img.shape[1], ALTO_CAM / img.shape[0])
                img = cv2.resize(img, None, fx=escala, fy=escala)
                self.foto = ImageTk.PhotoImage(
                    Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB)), master=self.raiz)
                self.et_cam.config(image=self.foto, text='')
                return
        self.foto = None
        self.et_cam.config(image='', text='sin imagen de la cámara')

    # --- grabador
    def _listar(self, elegir=None):
        self.lista.delete(0, 'end')
        for i, (n, m) in enumerate(self.acciones.items()):
            que = 'pose' if len(m) == 1 else f'{m[-1][0]:.1f} s'
            self.lista.insert('end', f'{n}  ({que})')
            if n == elegir:
                self.lista.selection_set(i)

    def _elegida(self, _ev=None):
        i = self.lista.curselection()
        if i:
            self.v_nombre.set(list(self.acciones)[i[0]])
        self.raiz.focus_set()

    def _guardar_en_disco(self, nombre):
        try:
            guardar_acciones(self.acciones, self.ruta_acc)
        except OSError as e:
            self._avisar(f'No se pudo guardar: {e}', ROJO)
            return
        self._listar(nombre)

    def _muestra(self, t):
        return [round(t, 2)] + [round(p, 1) for p in self.pos]

    def _guardar_pose(self):
        nombre = self.v_nombre.get().strip()
        if not nombre or not self.sincronizado:
            self._avisar('Poné un nombre y esperá la conexión con la S3', ROJO)
            return
        self.acciones[nombre] = [self._muestra(0.0)]
        self._guardar_en_disco(nombre)
        self._avisar(f'Pose "{nombre}" guardada', VERDE)

    def _grabar(self):
        if self.grabando is None:
            if not self.v_nombre.get().strip() or not self.sincronizado or self.repro:
                self._avisar('Para grabar: nombre, S3 conectada y nada reproduciéndose', ROJO)
                return
            self.grabando = (time.monotonic(), [self._muestra(0.0)], self.v_nombre.get().strip())
            self.b_grabar.config(text='■ TERMINAR', bg=ROJO)
            return
        _, muestras, nombre = self.grabando
        self.grabando = None
        self.b_grabar.config(text='● GRABAR', bg='#2b2b33')
        self.acciones[nombre] = muestras
        self._guardar_en_disco(nombre)
        self._avisar(f'Grabado "{nombre}": {muestras[-1][0]:.1f} s', VERDE)

    def _borrar(self):
        i = self.lista.curselection()
        if not i:
            return
        nombre = list(self.acciones)[i[0]]
        del self.acciones[nombre]
        self._guardar_en_disco(None)
        self._avisar(f'Borrado "{nombre}"', APAGADO)

    def _reproducir(self):
        i = self.lista.curselection()
        if not i or self.grabando:
            self._avisar('Elegí una acción de la lista (y no estés grabando)', ROJO)
            return
        # la pinza suele estar suelta: reproducir la activa
        if not self.sincronizado or not all(v.get() for v in self.activo[:3]):
            self._avisar('Para reproducir: S3 conectada y los 4 servos activos', ROJO)
            return
        self._frenar()
        self._cancelar_pinza()
        self.activo[SERVOS.index('pinza')].set(True)
        nombre = list(self.acciones)[i[0]]
        self.repro = {'nombre': nombre, 'm': self.acciones[nombre], 't0': None,
                      'meta': [a.get() for a in self.angulo]}
        self._avisar(f'Reproduciendo "{nombre}" (Espacio detiene)', VERDE)

    def _frenar(self):
        super()._frenar()
        if self.pinza_dest is not None:       # queda donde va y después se suelta
            i = SERVOS.index('pinza')
            if 'pinza' in self._ids:
                self.raiz.after_cancel(self._ids.pop('pinza'))
            self.pinza_dest = round(self.pos[i], 1)
            self.angulo[i].set(self.pinza_dest)
        if self.repro:
            self.repro = None
            for i in range(4):
                if self.activo[i].get():
                    self.angulo[i].set(round(self.pos[i], 1))
                    self._valor(i)
            self._avisar('Reproducción detenida', ROJO)

    def _paso_repro(self, dt):
        r = self.repro
        edad = self.enlace.edad()
        if edad is None or edad > 1.5 or not all(v.get() for v in self.activo):
            self._frenar()                         # sin conexión o se soltó un servo
            return
        if r['t0'] is None:                        # primero, despacio hasta el comienzo
            llego = True
            for i, destino in enumerate(r['m'][0][1:]):
                destino = limitar(destino, *self.limites[i])
                d = destino - r['meta'][i]
                vel = VEL_IR
                if SERVOS[i] == 'hombro' and d < 0:
                    vel = min(vel, self._bajada())
                r['meta'][i] += limitar(d, -vel * dt, vel * dt)
                self.angulo[i].set(round(r['meta'][i], 1))
                llego = llego and abs(destino - r['meta'][i]) < 0.1 \
                    and abs(destino - self.pos[i]) < 0.6
                self._valor(i)
            if llego:
                r['t0'] = time.monotonic()
            return
        t = time.monotonic() - r['t0']
        actual = r['m'][0]
        for muestra in r['m']:
            if muestra[0] > t:
                break
            actual = muestra
        for i, a in enumerate(actual[1:]):
            self.angulo[i].set(limitar(a, *self.limites[i]))
            self._valor(i)
        if t >= r['m'][-1][0]:
            self.repro = None
            self.pinza_dest = limitar(actual[4], *self.limites[3])     # y soltarla
            self._avisar(f'Terminó "{r["nombre"]}"', VERDE)

    def _tarea(self):
        for _ in range(6):                          # la cámara llena la cola: vaciarla
            rclpy.spin_once(self.nodo, timeout_sec=0)
        ahora = time.monotonic()
        dt = min(ahora - self.t_pro, 0.1) if self.t_pro else 0.0
        self.t_pro = ahora
        if self.repro:
            self._paso_repro(dt)
        if self.grabando and ahora - self.grabando[0] - self.grabando[1][-1][0] >= MUESTRA_S:
            self.grabando[1].append(self._muestra(ahora - self.grabando[0]))
        self._vigilar_pinza(ahora)
        self._vigilar_reposo(ahora)
        self._mostrar_camara()
        super()._tarea()


def VELOCIDAD(v):
    from caid_puente.brazo_joystick import VELOCIDADES
    return f'{VELOCIDADES[v.vel_i]:g}'


def main():
    p = argparse.ArgumentParser(description='Brazo con cámara, joystick y grabador')
    p.add_argument('--modo', choices=('auto', 'puente', 'directo'), default='auto')
    p.add_argument('--robot', default='', help='IP de la S3 en modo directo (vacío = la busca)')
    p.add_argument('--cal', default=CAL_RUTA, help='archivo de límites y reposo')
    args = p.parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init()
    nodo = Node('brazo_pro')
    modo = args.modo
    if modo == 'auto':
        print('Busco el puente (launch) unos segundos...', flush=True)
        modo = 'puente' if hay_puente(nodo) else 'directo'
    print(f'Modo {modo}', flush=True)
    enlace = EnlacePuente(nodo) if modo == 'puente' else EnlaceDirecto(args.robot)
    raiz = tk.Tk()
    ventana = VentanaPro(raiz, nodo, enlace, args.cal)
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
