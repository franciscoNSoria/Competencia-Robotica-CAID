"""
Brazo completo en una ventana: sliders + joystick + cámara + botón de la action + grabador.

Teclas: las de brazo_joystick (flechas, W A S D, +/-, R, Espacio), H y Enter = SEGUIR.

PINZA (A cerrar, D abrir, la palanca o los botones): cada toque pasa a la siguiente de las
posiciones POS_PINZA y, al llegar, SUELTA el servo para que no quede haciendo fuerza.
Los sliders y el pad numérico no la sueltan solos.

REPOSO (botón, R o 5): el hombro sube al reposo en HOMBRO_PASOS escalones (como SUBIR
HOMBRO); cuando termina, el codo va a CODO_REPOSO (media altura) y, con el codo ahí, la base
al centro (BASE_REPOSO), una sola vez. Al llegar, SUELTA los 4 servos para que no se calienten.
Espacio, o mover algo antes de que termine, cancela el soltado.

SUBIR HOMBRO (H): suelta el hombro un instante y lo reactiva UN escalón más arriba (de
HOMBRO_PASOS escalones entre donde estaba y el reposo): cada toque, el siguiente. Así salta
con fuerza (moviéndolo de a poco no levanta el brazo) pero no todo de golpe. REPOSO los hace
todos seguidos.
Con el hombro más abajo que el reposo, un toque de ↑ (o la palanca hacia arriba) hace eso
mismo. Del reposo para arriba, ↑ mueve de a poco como siempre. ↓ baja despacio.

Cámara: muestra /vision/debug/compressed (con lo detectado dibujado) y, si no hay visión,
/camera/image_raw/compressed. Hacen falta camara_node / vision_node (los launch los abren).

SEGUIR publica /carga/listo. El botón se pone verde cuando /nav/estado avisa que el robot está
esperando (BRAZO en prueba_brazo; CARGAR o ENTREGAR en el navegador).

AGARRE AUTOMÁTICO (casilla, o --auto true): reemplaza al telecomando. Se le enseña una vez
con GUARDAR POSE (robot frenado frente a un cubo, como siempre):
  agarre    el brazo alrededor del cubo con la pinza ABIERTA, justo antes de cerrarla
  entrega   (opcional) donde soltar el cubo en el canasto; sin ella abre la pinza donde está
Cuando el navegador queda en CARGAR: activa base, hombro y codo, abre la pinza, va despacio a
"agarre" (el hombro baja a la velocidad de bajada), cierra la pinza, REPOSO y SEGUIR.
En ENTREGAR: va a "entrega" (si está), abre la pinza, REPOSO y SEGUIR.
CON MUESTRAS DE AGARRE (SOLO_MIN_MUESTRAS o más) en CARGAR usa el agarre por VISIÓN en vez
de la pose "agarre": prende CÁMARA SIGUE CUBO, espera FIJO, AGARRAR SOLO, y al terminar vuelve
la cámara al frente (CAM_NAVEGAR) y SEGUIR. Si no puede (no fija, fuera de zona) avisa y se
sigue a mano. SEGUIR a mano con la cámara siguiendo también la vuelve al frente.
Espacio, DETENER o R lo cortan: se sigue a mano. Para que el robot espere al brazo, lanzar con
espera_carga:=0.0 espera_entrega:=0.0.

APRENDER AGARRE (paso 2 del agarre por visión, ver caid_puente/agarre_vision.py):
  CÁMARA SIGUE CUBO  el servo de la cámara busca el cubo y lo centra; al quedar centrado se
                     queda FIJO (así el brazo puede taparlo sin que la cámara salga a buscar).
  BUSCAR (B)         suelta lo fijado: para la próxima posición del cubo.
  GUARDAR MUESTRA (M)  lo que midió la cámara + la pose del brazo agarrando el cubo (pinza
                     abierta alrededor, justo antes de cerrar) -> ~/caid/config/agarre_muestras.json
  ¿QUÉ HARÍA?        con lo que ve ahora, la pose que calcularía con las muestras (no mueve nada)
  RECORRIDO: desde FIJO (brazo en reposo) hasta que el brazo vuelve al REPOSO después de M, se
             guarda la posición de los servos 10 veces por segundo, dentro de la muestra.
  ANALIZAR RECORRIDOS  orden en que movés los servos, idas y vueltas, pausas, pose de
             aproximación y un plan optimizado -> ~/caid/config/agarre_secuencia.json
  SOLTAR SERVO CÁMARA  el servo de la cámara queda libre (firmware de la cámara 0.2.0); B lo
             vuelve a activar.
  AGARRAR SOLO (G)  paso 3: con el cubo FIJO calcula la pose con las muestras y la muestra
             1,5 s; después abre la pinza, mueve los servos en el orden y por la aproximación de
             ANALIZAR RECORRIDOS (agarre_secuencia.json; sin ella: base, después codo + hombro;
             la base siempre va sola y primero, aunque a mano la muevas junto con los demás),
             cierra la pinza como vos (tu ángulo y tu espera, de los recorridos) SIN soltarla,
             y hace REPOSO apretando (los servos se sueltan al final del REPOSO). No se anima si el cubo está fuera de la zona
             enseñada. Avisa el error esperado (el examen de las muestras vecinas).
             Espacio, R o DETENER lo cortan.
  Con 4 muestras o más muestra el "examen": el error de predecir cada muestra con las demás.
  La cámara se maneja por HTTP (--cam IP): no hace falta el launch.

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
import threading
import time
import tkinter as tk

from caid_puente.agarre_vision import _pedir, analizar_recorridos, CAM_IP, PX_POR_GRADO, cargar_muestras, \
    apertura_aprendida, cargar_secuencia, cierre_aprendido, ENTRADAS, error_esperado, guardar_muestras, guardar_secuencia, predecir, \
    Seguidor, soltar_servo_camara, validar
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
# 4/12: de un solo salto al reposo el hombro subía de golpe y se rompía el servo. Ahora sube en
# HOMBRO_PASOS escalones iguales hasta el reposo, cada uno soltando y reactivando como antes
HOMBRO_PASOS = 2              # 4/12: con 3 no tenía fuerza para el escalón
HOMBRO_PASO_MS = 700          # ms quieto en cada escalón antes del siguiente
VEL_IR = 20.0                 # grados/s para ir al comienzo antes de reproducir
# posiciones de la pinza en grados, de cerrada a abierta (número más grande = más abierta)
POS_PINZA = (12.0, 38.0, 65.0, 91.0)
PINZA_ACTIVA_MS = 100         # entre activar la pinza y darle el destino (así no salta)
PINZA_SUELTA_S = 0.5          # ya en el destino, cuánto espera antes de soltarla
REPOSO_SUELTA_S = 1.0         # en el reposo, cuánto espera antes de soltar los 4 servos
# REPOSO, después del hombro, lleva el codo acá (a media altura): estirado quedaba mal
CODO_REPOSO = 130.0
BASE_REPOSO = 84.0            # REPOSO, al final (con el codo ya en su lugar): base centrada
# 10/12: al terminar el REPOSO el HOMBRO queda ACTIVO sosteniendo el brazo (suelto, andando se
# caía delante de la cámara y no veía cubos ni flechas). Se sueltan base y codo, y la pinza salvo
# que apriete un cubo. False = como antes (suelta los 4)
REPOSO_HOMBRO_ACTIVO = True
PINZA_PALANCA = 0.6           # cuánto hay que empujar la palanca (que no salte al mover el codo)
ESPERAN = ('BRAZO', 'CARGAR', 'ENTREGAR')
# AGARRE AUTOMÁTICO: poses que hay que enseñarle (GUARDAR POSE) y tiempos de cada etapa
POSE_AGARRE, POSE_ENTREGA = 'agarre', 'entrega'
REC_DT = 0.1                  # APRENDER AGARRE: recorrido del brazo, un punto cada tanto
REC_TOPE_S = 120.0            # FIJO y sin M en 2 minutos: el recorrido se descarta
REC_VUELTA_S = 60.0           # después de M, hasta el REPOSO, como mucho
NOMBRE_ENTRADA = {'r': 'distancia a la base: más cerca o más lejos de lo enseñado'}
SOLO_MIN_MUESTRAS = 5         # AGARRAR SOLO: con menos no se anima
SOLO_MOSTRAR_S = 1.5          # muestra la pose calculada este tiempo antes de moverse
SOLO_TOPE_S = {'pinza': 3.0, 'cerrar': 8.0, 'ir': 25.0, 'reposo': 15.0}
SOLO_APRIETE_S = 3.0    # aprieta al menos esto antes del REPOSO (si se cae, subirlo)
SOLO_CIERRE = (0.0, 1.0)      # si no hay recorridos: cerrar del todo y esperar 1 s apretando
SOLO_GRUPOS = [['base'], ['codo', 'hombro']]   # si todavía no hay ANALIZAR RECORRIDOS
AUTO_PAUSA_S = 0.5            # quieto entre una etapa y la siguiente
AUTO_TOPE_S = {'abrir': 3.0, 'ir': 25.0, 'cerrar': 3.0, 'soltar': 3.0, 'reposo': 15.0,
               'fijar': 25.0, 'solo': 60.0}
VISTO_VIGENCIA_S = 20.0       # el cubo que vio la navegación sirve para apuntar la cámara
ANCHO_NAV = 640               # px de la imagen de la navegación (la misma cámara, VGA)
CAM_NAVEGAR = 90.0            # ángulo de la cámara para navegar (el de arranque del firmware)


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

    def __init__(self, raiz, nodo, enlace, ruta_cal=CAL_RUTA, *args, ruta_acc=ACCIONES_RUTA,
                 auto=False, cam=CAM_IP):
        self.ruta_acc = ruta_acc
        self.cam_ip = cam
        self.seguidor = None          # APRENDER AGARRE: hilo que mueve la cámara
        self.fijo_guardado = None     # medición fijada que ya se guardó (no repetirla)
        self.rec = None               # recorrido en curso (desde FIJO hasta el REPOSO después de M)
        self.rec_fijo = None          # medición fijada cuyo recorrido ya se empezó
        self.solo = None              # AGARRAR SOLO en marcha: {'pasos', 'i', 't', 'etapa'}
        self.solo_ok = False          # el último AGARRAR SOLO llegó al final (no lo cortaron)
        self.pinza_cubo = False       # AGARRAR SOLO cerró sobre un cubo: la pinza no se suelta
        self.muestras = cargar_muestras()
        self.t_aprender = 0.0
        self.auto_inicial = auto
        self.auto = None              # AGARRE AUTOMÁTICO en marcha: {'que', 'etapa', 't'}
        self.auto_hecho = False       # ya lo hizo en esta parada (CARGAR / ENTREGAR)
        self.acciones = cargar_acciones(ruta_acc)
        self.grabando = None          # (t0, muestras)
        self.repro = None             # dict de la reproducción en curso
        self.cuadro = {}              # 'debug' | 'cruda' -> (hora, bytes JPEG)
        self.t_dibujo = 0.0
        self.foto = None
        self.estado_nav = None
        self.t_pro = None
        self.subio = False            # este toque de ↑ ya hizo el salto al reposo
        self.plan_hombro = None       # SUBIR HOMBRO a mano: un escalón por toque
        self.haciendo_reposo = False  # REPOSO en marcha: otro toque (o R sostenida) no lo repite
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
        self.busca_nav = None         # color que busca la navegación (/nav/estado)
        self.visto_nav = {}           # color -> (hora, x del centro en la imagen) (/vision)
        nodo.create_subscription(String, '/vision/detecciones', self._on_detecciones, 10)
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
        self.v_auto = tk.BooleanVar(value=self.auto_inicial)
        tk.Checkbutton(col, text='AGARRE AUTOMÁTICO (poses "agarre" y "entrega")',
                       variable=self.v_auto, fg=TEXTO, bg=TARJETA, selectcolor='#2b2b33',
                       activebackground=TARJETA, activeforeground=TEXTO,
                       command=self._cambio_auto).pack()
        self.et_nav = tk.Label(col, text='robot: sin navegador', fg=APAGADO, bg=TARJETA,
                               font=('DejaVu Sans Mono', 9))
        self.et_nav.pack()
        self._armar_aprender(col)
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
        self.pinza_cubo = False                  # la movés a mano: se suelta como siempre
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

    # --- reposo: hombro en escalones, codo a media altura, base al centro y soltar todo
    def _ir_a_reposo(self):
        if self.haciendo_reposo:
            self._avisar('REPOSO ya en marcha (Espacio cancela)')
            return
        h, c, b = SERVOS.index('hombro'), SERVOS.index('codo'), SERVOS.index('base')
        if 'subir' not in self._ids and all(
                abs(self.angulo[i].get() - self._meta_reposo(i)) < 0.5 for i in (h, c, b)) \
                and (self.activo[h].get() or not REPOSO_HOMBRO_ACTIVO):
            # ya está en reposo: no repetir los escalones ni el codo, solo soltar (con el hombro
            # suelto, p. ej. recién prendido, hace el REPOSO entero: los escalones lo levantan)
            self._avisar('Ya está en reposo: ' + self._soltar_reposo(), VERDE)
            return
        self._cancelar_subida()
        self._cancelar_pinza()
        if 'reposo' in self._ids:
            self.raiz.after_cancel(self._ids.pop('reposo'))
        self.en_reposo = None
        self.haciendo_reposo = True
        if abs(self.angulo[h].get() - self._reposo(h)) > 0.5 or not self.activo[h].get():
            self._escalones_hombro()
        self._avisar('REPOSO: hombro en escalones, después el codo (Espacio cancela)')
        self._esperar_hombro()

    def _esperar_hombro(self):
        """Cuando el hombro terminó sus escalones: el codo a CODO_REPOSO y vigilar para soltar."""
        self._ids.pop('reposo', None)
        if 'subir' in self._ids:
            self._ids['reposo'] = self.raiz.after(50, self._esperar_hombro)
            return
        c = SERVOS.index('codo')
        self._poner(c, CODO_REPOSO)
        self._avisar(f'REPOSO: codo a {self.angulo[c].get():.0f}°, después la base '
                     '(Espacio cancela)')
        self._esperar_codo(time.monotonic())

    def _esperar_codo(self, t0):
        """Con el codo en su lugar: la base al centro, una sola vez, y vigilar para soltar."""
        self._ids.pop('reposo', None)
        c = SERVOS.index('codo')
        if abs(self.pos[c] - self.angulo[c].get()) > 0.5 and time.monotonic() - t0 < 4.0:
            self._ids['reposo'] = self.raiz.after(50, lambda: self._esperar_codo(t0))
            return
        b = SERVOS.index('base')
        self._poner(b, BASE_REPOSO)
        self.en_reposo = [time.monotonic(), None]
        self._avisar(f'REPOSO: base a {self.angulo[b].get():.0f}°; al llegar se sueltan '
                     + ('base y codo' if REPOSO_HOMBRO_ACTIVO else 'los 4 servos')
                     + ' (Espacio cancela)')

    def _meta_reposo(self, i):
        """Dónde termina REPOSO: hombro en su reposo, codo a media altura, base centrada."""
        if i == SERVOS.index('codo'):
            return limitar(CODO_REPOSO, *self.limites[i])
        if i == SERVOS.index('base'):
            return limitar(BASE_REPOSO, *self.limites[i])
        return self._reposo(i)

    def _vigilar_reposo(self, ahora):
        if self.en_reposo is None or 'subir' in self._ids:
            return
        edad = self.enlace.edad()
        hc = (SERVOS.index('hombro'), SERVOS.index('codo'), SERVOS.index('base'))
        # si algo los movió o los soltó, no se suelta nada solo
        if self.repro or edad is None or edad > 1.5 or any(
                not self.activo[i].get() or abs(self.angulo[i].get() - self._meta_reposo(i))
                > 0.6 for i in hc):
            self.en_reposo = None
            self.haciendo_reposo = False
        elif any(abs(self.pos[i] - self.angulo[i].get()) > 0.1 for i in hc):
            self.en_reposo[1] = None
        elif self.en_reposo[1] is None:
            self.en_reposo[1] = ahora
        elif ahora - self.en_reposo[1] >= REPOSO_SUELTA_S:
            self._avisar('En reposo: ' + self._soltar_reposo(), VERDE)

    def _soltar_reposo(self):
        """Fin del REPOSO: suelta base y codo; el hombro queda activo (REPOSO_HOMBRO_ACTIVO) y la
        pinza también si aprieta un cubo. Devuelve qué hizo, para el aviso."""
        if not REPOSO_HOMBRO_ACTIVO:
            if self.pinza_cubo:
                self._soltar_menos_pinza()
                return 'base, hombro y codo sueltos; la pinza sigue apretando el cubo'
            self._activos(False)
            return 'los 4 servos sueltos'
        self._cancelar_subida()
        if 'reposo' in self._ids:
            self.raiz.after_cancel(self._ids.pop('reposo'))
        self.en_reposo = None
        self.haciendo_reposo = False
        sueltos = ['base', 'codo']
        if not self.pinza_cubo:
            self._cancelar_pinza()
            sueltos.append('pinza')
        for nombre in sueltos:
            self.activo[SERVOS.index(nombre)].set(False)
        return ('base y codo sueltos; el HOMBRO sigue activo (sostiene el brazo)'
                + ('; la pinza sigue apretando el cubo' if self.pinza_cubo else
                   ' y la pinza suelta'))

    def _quedan_activos_reposo(self):
        """¿Sigue activo algún servo que el REPOSO suelta? (el hombro no, si queda activo)"""
        nombres = ('base', 'codo') if REPOSO_HOMBRO_ACTIVO else ('base', 'hombro', 'codo')
        return any(self.activo[SERVOS.index(n)].get() for n in nombres)

    def _soltar_menos_pinza(self):
        """Como _activos(False) pero la pinza sigue activa, apretando el cubo (9/12: suelta,
        el cubo viajaba sostenido solo por el roce y se caía). Sin soltarla ni un instante."""
        self._cancelar_subida()
        if 'reposo' in self._ids:
            self.raiz.after_cancel(self._ids.pop('reposo'))
        self.en_reposo = None
        self.haciendo_reposo = False
        for i in range(3):                   # base, hombro, codo
            if self.activo[i].get():
                self.activo[i].set(False)

    # --- AGARRE AUTOMÁTICO: lo que se hacía con el telecomando, en etapas
    def _cambio_auto(self):
        self.raiz.focus_set()
        if not self.v_auto.get() and self.auto:
            self._cortar_auto('apagado: seguí a mano')

    def _cortar_auto(self, motivo):
        self.auto = None
        self._avisar(f'AUTOMÁTICO {motivo}', ROJO)

    def _etapa(self, etapa, ahora):
        self.auto['etapa'], self.auto['t'] = etapa, ahora

    def _pinza_a(self, destino):
        """La pinza a un ángulo (al llegar se suelta sola, como con A / D)."""
        i = SERVOS.index('pinza')
        self._cancelar_pinza()
        self.pinza_cubo = False                  # la pinza se mueve: ya no sostiene el cubo
        self.pinza_dest = limitar(destino, *self.limites[i])
        espera = 0 if self.activo[i].get() else PINZA_ACTIVA_MS
        self.activo[i].set(True)
        self._ids['pinza'] = self.raiz.after(espera, self._mover_pinza)

    def _ir_a_pose(self, nombre):
        """Despacio hasta la pose (como REPRODUCIR; el hombro baja a la velocidad de bajada)."""
        self._cancelar_pinza()
        self.activo[SERVOS.index('pinza')].set(True)
        self.repro = {'nombre': nombre, 'm': self.acciones[nombre], 't0': None,
                      'meta': [a.get() for a in self.angulo]}

    def _vigilar_auto(self, ahora):
        espera = self.estado_nav in ('CARGAR', 'ENTREGAR')
        if not espera:
            self.auto_hecho = False
            if self.auto:
                self._cortar_auto('cortado: el robot ya no espera')
            return
        if not self.v_auto.get():
            return
        edad = self.enlace.edad()
        if self.auto is None:
            if self.auto_hecho or self.grabando or not self.sincronizado \
                    or edad is None or edad > 1.5:
                return
            self.auto_hecho = True
            que = 'agarrar' if self.estado_nav == 'CARGAR' else 'entregar'
            if que == 'agarrar' and len(self.muestras) >= SOLO_MIN_MUESTRAS:
                self._auto_vision(ahora)
                return
            if que == 'agarrar' and POSE_AGARRE not in self.acciones:
                self._avisar(f'AUTOMÁTICO: falta la pose "{POSE_AGARRE}" (GUARDAR POSE): '
                             'hacelo a mano', ROJO)
                return
            self._frenar()
            self._cancelar_subida()
            self.en_reposo, self.haciendo_reposo = None, False
            for i in range(3):                      # base, hombro y codo (sueltos en reposo)
                self.activo[i].set(True)
            self.auto = {'que': que}
            self._avisar(f'AUTOMÁTICO: {que} (Espacio corta)', VERDE)
            if que == 'agarrar':
                self._pinza_a(POS_PINZA[-1])        # pinza abierta antes de bajar
                self._etapa('abrir', ahora)
            elif POSE_ENTREGA in self.acciones:     # con el cubo agarrado hasta la pose
                self._ir_a_pose(POSE_ENTREGA)
                self._etapa('ir', ahora)
            else:                                   # sin pose: lo suelta donde está
                self._pinza_a(POS_PINZA[-1])
                self._etapa('soltar', ahora)
            return
        if edad is None or edad > 1.5:
            self._cortar_auto('cortado: sin datos de la S3')
            return
        a = self.auto
        t = ahora - a['t']
        if t > AUTO_TOPE_S.get(a['etapa'], 30.0):
            self._cortar_auto(f'cortado: tardó demasiado en "{a["etapa"]}"')
            return
        if a.get('vision'):
            self._vigilar_auto_vision(a)
            return
        pose = POSE_AGARRE if a['que'] == 'agarrar' else POSE_ENTREGA
        if a['etapa'] == 'abrir':                   # pinza abierta (y suelta): bajar
            if self.pinza_dest is None and t >= AUTO_PAUSA_S:
                self._ir_a_pose(pose)
                self._etapa('ir', ahora)
                self._avisar(f'AUTOMÁTICO: voy a la pose "{pose}"', VERDE)
        elif a['etapa'] == 'ir':                    # llegó a la pose (REPRODUCIR terminó)
            if self.repro is None and t >= AUTO_PAUSA_S:
                if a['que'] == 'agarrar':
                    self._pinza_a(POS_PINZA[0])     # cierra sobre el cubo
                    self._etapa('cerrar', ahora)
                    self._avisar('AUTOMÁTICO: cierro la pinza', VERDE)
                else:
                    self._pinza_a(POS_PINZA[-1])    # abre: el cubo cae en el canasto
                    self._etapa('soltar', ahora)
                    self._avisar('AUTOMÁTICO: suelto el cubo', VERDE)
        elif a['etapa'] in ('cerrar', 'soltar'):    # pinza en su lugar: subir y descansar
            if self.pinza_dest is None and t >= AUTO_PAUSA_S:
                self._ir_a_reposo()
                self._etapa('reposo', ahora)
        elif a['etapa'] == 'reposo':                # REPOSO terminó (soltó los servos): SEGUIR
            if not self.haciendo_reposo and t >= AUTO_PAUSA_S:
                if self._quedan_activos_reposo():
                    self._cortar_auto('cortado: REPOSO no terminó (¿se movió algo?)')
                    return
                self.auto = None
                self._ok()
                self._avisar(f'AUTOMÁTICO: listo ({a["que"]}), SEGUIR enviado', VERDE)

    def _auto_vision(self, ahora):
        """CARGAR con muestras: la cámara busca el cubo y, cuando queda FIJO, AGARRAR SOLO.

        La cámara arranca apuntando adonde la navegación vio el cubo por última vez (la misma
        cámara, mirando al frente: cada PX_POR_GRADO px del centro es 1°) y busca solo ese
        color. 9/12: arrancaba al frente con el cubo 26° a un costado, fuera de la imagen,
        barría para el otro lado y se pasaba de los 15 s.
        """
        color = self.busca_nav
        visto = self.visto_nav.get(color) if color else None
        ang, lado = None, 0
        if visto and time.time() - visto[0] <= VISTO_VIGENCIA_S:
            corrido = visto[1] - ANCHO_NAV / 2.0  # px, + = a la derecha en la imagen
            ang = limitar(CAM_NAVEGAR - corrido / PX_POR_GRADO, 0.0, 180.0)
            lado = 1 if corrido > 0 else -1
        if self.seguidor:                        # lo FIJO de antes es de otro cubo
            s, self.seguidor = self.seguidor, None
            s.parar()
            s.join(timeout=1.5)
        try:
            self.seguidor = Seguidor(self.cam_ip, color=color, fijar=True, grabar=True,
                                     ang_inicial=ang, lado_inicial=lado)
        except ImportError as e:
            self._avisar(f'AUTOMÁTICO: falta caid_vision ({e}): hacelo a mano', ROJO)
            return
        self.seguidor.start()
        self.v_seguir.set(True)
        self.auto = {'que': 'agarrar', 'vision': True, 'desde': time.time()}
        self._etapa('fijar', ahora)
        donde = (f'apunto la cámara a {ang:.0f}° (donde lo vio la navegación)' if ang is not None
                 else 'no sé dónde lo vio la navegación: busco')
        self._avisar(f'AUTOMÁTICO: agarre por visión del cubo {color or "?"}, {donde} '
                     '(Espacio corta)', VERDE)

    def _vigilar_auto_vision(self, a):
        s = self.seguidor
        if a['etapa'] == 'fijar':
            if not s:
                self._cortar_auto('cortado: se apagó CÁMARA SIGUE CUBO')
            elif s.fijo and s.fijo['t'] > a['desde']:
                if self._agarrar_solo(desde_auto=True):
                    self._etapa('solo', time.monotonic())
                else:
                    self._cortar_auto('cortado: no puedo agarrar solo este cubo (ver arriba). '
                                      'Agarralo a mano y SEGUIR')
        elif a['etapa'] == 'solo' and self.solo is None:
            if self.solo_ok:
                self.auto = None
                self._ok()                       # vuelve la cámara al frente y SEGUIR
                self._avisar('AUTOMÁTICO: agarré por visión, cámara al frente, SEGUIR enviado',
                             VERDE)
            else:
                self._cortar_auto('cortado: AGARRAR SOLO no terminó. Seguí a mano y SEGUIR')

    def _ok(self):
        """SEGUIR: si la cámara estaba siguiendo al cubo, primero la deja mirando al frente.

        La navegación necesita la cámara derecha (CAM_NAVEGAR): con la cámara girada vería las
        flechas y paredes corridas. Solo cuando el robot espera (así un Enter suelto mientras
        enseñás no apaga la cámara).
        """
        if self.seguidor and self.estado_nav in ESPERAN:
            s, self.seguidor = self.seguidor, None
            self.v_seguir.set(False)
            s.parar()
            s.join(timeout=4.0)                  # que no la mueva más después de centrarla
            try:
                _pedir(self.cam_ip, f'/servo?ang={CAM_NAVEGAR:.0f}', tope=2.0)
                time.sleep(0.4)                  # que llegue antes de que el robot arranque
            except OSError as e:
                self._avisar(f'No pude volver la cámara al frente ({e}): revisala', ROJO)
        super()._ok()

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
        # a mano: UN escalón por toque (vos decidís cuánto sube); el reposo los hace todos solo
        a, r = self.angulo[i].get(), self._reposo(i)
        if abs(a - r) < 0.5:
            self.plan_hombro = None
            self._avisar(f'Hombro ya en el reposo ({r:.0f}°)', VERDE)
            return
        plan = self.plan_hombro
        if plan is None or abs(a - plan['en']) > 0.6:  # empieza (o lo movieron): escalones de acá
            plan = {'pasos': self._pasos_hombro(), 'n': 0, 'en': a}
        destino = plan['pasos'][plan['n']]
        plan['n'] += 1
        plan['en'] = destino
        self.plan_hombro = plan if plan['n'] < HOMBRO_PASOS else None
        self._soltar_hombro([destino], plan['n'])

    def _pasos_hombro(self):
        """Los HOMBRO_PASOS escalones del ángulo actual al reposo."""
        i = SERVOS.index('hombro')
        desde, hasta = self.angulo[i].get(), self._reposo(i)
        return [desde + (hasta - desde) * n / HOMBRO_PASOS for n in range(1, HOMBRO_PASOS + 1)]

    def _escalones_hombro(self):
        """REPOSO: del ángulo actual al reposo, todos los escalones seguidos."""
        self.plan_hombro = None
        self._soltar_hombro(self._pasos_hombro(), 1)

    def _soltar_hombro(self, destinos, n):
        """Escalón n: suelta el hombro SUELTO_MS y lo reactiva en destinos[0]."""
        self._ids.pop('subir', None)
        self.activo[SERVOS.index('hombro')].set(False)
        self._ids['subir'] = self.raiz.after(SUELTO_MS,
                                             lambda: self._reactivar_hombro(destinos, n))

    def _reactivar_hombro(self, destinos, n):
        del self._ids['subir']
        i = SERVOS.index('hombro')
        self._poner(i, destinos[0])
        reposo = ' (reposo)' if abs(destinos[0] - self._reposo(i)) < 0.5 else ''
        self._avisar(f'Hombro escalón {n}/{HOMBRO_PASOS} en {destinos[0]:.0f}°{reposo}', VERDE)
        if len(destinos) > 1:
            self._ids['subir'] = self.raiz.after(
                HOMBRO_PASO_MS, lambda: self._soltar_hombro(destinos[1:], n + 1))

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
            suelto = not self.activo[SERVOS.index('hombro')].get()
            self._avisar('Subida cancelada' + (': el hombro quedó SUELTO' if suelto else ''), ROJO)

    def _activos(self, si):
        if not si:
            self.pinza_cubo = False              # soltar todo a propósito: la pinza también
        self._cancelar_subida()
        self._cancelar_pinza()
        if 'reposo' in self._ids:
            self.raiz.after_cancel(self._ids.pop('reposo'))
        self.en_reposo = None
        self.haciendo_reposo = False
        super()._activos(si)

    def _tecla(self, ev):
        if ev.keysym.lower() == 'h' and not isinstance(ev.widget, (tk.Spinbox, tk.Entry)):
            self._subir_hombro()
            return 'break'
        if ev.keysym.lower() in ('b', 'm', 'g') and not isinstance(ev.widget, (tk.Spinbox, tk.Entry)):
            {'b': self._buscar_cubo, 'm': self._guardar_muestra,
             'g': self._agarrar_solo}[ev.keysym.lower()]()
            return 'break'
        if ev.keysym == 'space':
            self.en_reposo = None
            self.haciendo_reposo = False
            self._cancelar_subida()
        return super()._tecla(ev)

    def _armar_aprender(self, col):
        f = tk.Frame(col, bg=TARJETA)
        f.pack(fill='x', pady=(4, 0))
        tk.Label(f, text='APRENDER AGARRE', fg=APAGADO, bg=TARJETA,
                 font=('DejaVu Sans Mono', 9, 'bold')).pack(anchor='w')
        a = tk.Frame(f, bg=TARJETA)
        a.pack(fill='x')
        self.v_seguir = tk.BooleanVar(value=False)
        tk.Checkbutton(a, text='CÁMARA SIGUE CUBO', variable=self.v_seguir, fg=TEXTO,
                       bg=TARJETA, selectcolor='#2b2b33', activebackground=TARJETA,
                       activeforeground=TEXTO, command=self._cambio_seguir).pack(side='left')
        self._chico(a, 'BUSCAR (B)', self._buscar_cubo)
        b = tk.Frame(f, bg=TARJETA)
        b.pack(fill='x')
        self._chico(b, 'GUARDAR MUESTRA (M)', self._guardar_muestra)
        self._chico(b, 'BORRAR ÚLTIMA', self._borrar_muestra)
        self._chico(b, '¿QUÉ HARÍA?', self._que_haria)
        c = tk.Frame(f, bg=TARJETA)
        c.pack(fill='x')
        self._chico(c, 'ANALIZAR RECORRIDOS', self._analizar)
        self._chico(c, 'SOLTAR SERVO CÁMARA', self._soltar_camara)
        self.b_solo = self._chico(c, 'AGARRAR SOLO (G)', self._agarrar_solo)
        self.et_aprender = tk.Label(f, text='', fg=APAGADO, bg=TARJETA, anchor='w',
                                    justify='left', wraplength=ANCHO_CAM,
                                    font=('DejaVu Sans Mono', 8))
        self.et_aprender.pack(fill='x')

    # --- APRENDER AGARRE
    def _cambio_seguir(self):
        if self.v_seguir.get():
            try:
                self.seguidor = Seguidor(self.cam_ip, fijar=True, grabar=True)
            except ImportError as e:
                self.v_seguir.set(False)
                self._avisar(f'Falta caid_vision ({e}): ¿cargaste el workspace?', ROJO)
                return
            self.seguidor.start()
            self._avisar(f'Cámara {self.cam_ip}: buscando el cubo', VERDE)
        elif self.seguidor:
            self.seguidor.parar()
            self.seguidor = None

    def _buscar_cubo(self):
        if not self.seguidor:
            self._avisar('Prendé CÁMARA SIGUE CUBO', ROJO)
            return
        self.seguidor.buscar()
        self._avisar('Buscando el cubo: esperá FIJO', VERDE)

    def _guardar_muestra(self):
        s = self.seguidor
        if not s or not s.fijo:
            self._avisar('MUESTRA: prendé CÁMARA SIGUE CUBO y esperá FIJO (cubo centrado)', ROJO)
            return
        if not self.sincronizado or not all(v.get() for v in self.activo[:3]):
            self._avisar('MUESTRA: base, hombro y codo activos, en la pose de agarre', ROJO)
            return
        if self.haciendo_reposo or self.en_reposo:
            self._avisar('MUESTRA: el brazo está yendo al REPOSO. La muestra se guarda ANTES: '
                         'con el brazo en el cubo y la pinza abierta', ROJO)
            return
        if all(abs(self.pos[i] - self._meta_reposo(i)) < 3.0 for i in range(3)):
            self._avisar('MUESTRA: el brazo está en REPOSO. Primero llevalo al cubo (pinza '
                         'abierta alrededor) y después M', ROJO)
            return
        if s.fijo['t'] == self.fijo_guardado:
            self._avisar('MUESTRA: esta posición del cubo ya está guardada. REPOSO, mové el cubo '
                         'y B para la próxima', ROJO)
            return
        self.fijo_guardado = s.fijo['t']
        m = {k: s.fijo[k] for k in ENTRADAS}
        m['color'] = s.fijo['color']
        for i, k in enumerate(SERVOS):
            m[k] = round(self.pos[i], 1)
        m['fecha'] = time.strftime('%Y-%m-%d %H:%M:%S')
        self.muestras.append(m)
        r = self.rec
        if r and r['fijo_t'] == s.fijo['t']:
            self._punto_recorrido(time.monotonic())
            r['i_agarre'] = len(r['puntos']) - 1
            r['muestra'], r['t_m'] = m, time.monotonic()
        if self._guardar_muestras():
            self._avisar(f'Muestra {len(self.muestras)} guardada: cam {m["cam"]}° arriba '
                         f'{m["arriba"]:.0f} ancho {m["ancho"]:.0f} -> base {m["base"]} '
                         f'hombro {m["hombro"]} codo {m["codo"]}. Cerrá la pinza y REPOSO: '
                         'ahí se guarda el recorrido. Después mové el cubo y B.', VERDE)

    def _borrar_muestra(self):
        if not self.muestras:
            self._avisar('No hay muestras', ROJO)
            return
        self.muestras.pop()
        if self._guardar_muestras():
            self._avisar(f'Borrada la última: quedan {len(self.muestras)}', VERDE)

    def _guardar_muestras(self):
        try:
            guardar_muestras(self.muestras)
            return True
        except OSError as e:
            self._avisar(f'No se pudieron guardar las muestras: {e}', ROJO)
            return False

    def _que_haria(self):
        s = self.seguidor
        if not s or not s.fijo:
            self._avisar('¿QUÉ HARÍA?: hace falta el cubo FIJO', ROJO)
            return
        if len(self.muestras) < 2:
            self._avisar('¿QUÉ HARÍA?: guardá al menos 2 muestras', ROJO)
            return
        pose, info = predecir(self.muestras, s.fijo, desde_base=self.pos[0])
        vec = ', '.join(f'#{i + 1} {p * 100:.0f}%' for i, p in info['vecinos'])
        texto = (f'Calcularía base {pose["base"]} hombro {pose["hombro"]} codo {pose["codo"]} '
                 + (f'(regla general + corrección de {vec})' if info['plano']
                    else f'(mezcla de {vec})')
                 + (f'; base por geometría + juego ±{info["juego"]}°' if 'juego' in info else ''))
        if info['fuera']:
            self._avisar(texto + f'. OJO: fuera de la zona enseñada ({", ".join(NOMBRE_ENTRADA.get(k, k) for k in info["fuera"])})',
                         ROJO)
        else:
            self._avisar(texto, VERDE)

    def _punto_recorrido(self, ahora):
        r = self.rec
        activos = sum(1 << i for i, v in enumerate(self.activo) if v.get())
        r['puntos'].append([round(ahora - r['t0'], 2)] + [round(p, 1) for p in self.pos]
                           + [activos])

    def _registrar_recorrido(self, ahora):
        s = self.seguidor
        fijo = s.fijo if s else None
        r = self.rec
        if r is None:
            if fijo and fijo['t'] != self.rec_fijo:
                self.rec_fijo = fijo['t']
                self.rec = {'fijo_t': fijo['t'], 't0': ahora, 'puntos': [], 'i_agarre': None,
                            'muestra': None, 't_m': None}
            return
        if not r['puntos'] or ahora - r['t0'] - r['puntos'][-1][0] >= 0.9 * REC_DT:
            self._punto_recorrido(ahora)
        cambio = not fijo or fijo['t'] != r['fijo_t']
        if r['muestra'] is None:
            if cambio or ahora - r['t0'] > REC_TOPE_S:
                self.rec = None                      # sin M: no sirve
            return
        volvio = (not self._quedan_activos_reposo()
                  and not self.activo[SERVOS.index('pinza')].get() and not self.haciendo_reposo
                  and ahora - r['t_m'] > 1.0)
        if volvio or cambio or ahora - r['t_m'] > REC_VUELTA_S:
            r['muestra']['recorrido'] = {
                'dt': REC_DT, 'i_agarre': r['i_agarre'],
                'fin': 'reposo' if volvio else ('B' if cambio else 'tope'),
                'columnas': ['t'] + list(SERVOS) + ['activos'], 'puntos': r['puntos']}
            self.rec = None
            if self._guardar_muestras():
                self._avisar(f'Recorrido guardado: {r["puntos"][-1][0]:.0f} s, '
                             f'{len(r["puntos"])} puntos. Mové el cubo y B.', VERDE)

    def _analizar(self):
        texto, secuencia = analizar_recorridos(self.muestras)
        ruta = os.path.expanduser(time.strftime('~/caid_datos/agarre/analisis_%Y%m%d_%H%M%S.txt'))
        try:
            os.makedirs(os.path.dirname(ruta), exist_ok=True)
            with open(ruta, 'w') as fh:
                fh.write(texto + '\n')
            if secuencia:
                guardar_secuencia(secuencia)
                texto += '\n\nSecuencia guardada en ~/caid/config/agarre_secuencia.json'
        except OSError as e:
            texto += f'\n\nNo se pudo guardar: {e}'
        print(texto, flush=True)
        v = tk.Toplevel(self.raiz, bg=TARJETA)
        v.title('Análisis de recorridos')
        tk.Label(v, text=texto, fg=TEXTO, bg=TARJETA, justify='left', padx=14, pady=12,
                 font=('DejaVu Sans Mono', 10)).pack()
        tk.Button(v, text='Cerrar', command=v.destroy, bg='#2b2b33', fg=TEXTO, bd=0).pack(pady=6)

    def _soltar_camara(self):
        import threading

        def hacer():
            try:
                ok = (self.seguidor.soltar_servo() if self.seguidor
                      else soltar_servo_camara(self.cam_ip))
                msg = ('Servo de la cámara suelto (B lo vuelve a activar)', VERDE) if ok else \
                    ('La cámara no sabe soltar el servo: hace falta su firmware 0.2.0', ROJO)
            except (OSError, ValueError) as e:
                msg = (f'No contesta la cámara ({self.cam_ip}): {e}', ROJO)
            self.raiz.after(0, lambda: self._avisar(*msg))
        threading.Thread(target=hacer, daemon=True).start()

    # --- paso 3: AGARRAR SOLO
    def _agarrar_solo(self, desde_auto=False):
        """Arma los pasos del agarre por visión. True si arrancó (False: avisó por qué no)."""
        s = self.seguidor
        edad = self.enlace.edad()
        if self.solo:
            self._avisar('AGARRAR SOLO ya está en marcha (Espacio corta)', ROJO)
            return False
        if not s or not s.fijo:
            self._avisar('AGARRAR SOLO: CÁMARA SIGUE CUBO y esperá FIJO', ROJO)
            return False
        if s.error or time.time() - s.estado.get('t', 0.0) > 1.5:
            self._avisar('AGARRAR SOLO: la cámara no responde (lo FIJO puede ser viejo). '
                         '¿WiFi Tenda? Destildá y tildá CÁMARA SIGUE CUBO', ROJO)
            return False
        if not self.sincronizado or edad is None or edad > 1.5:
            self._avisar('AGARRAR SOLO: la S3 no está conectada', ROJO)
            return False
        if self.repro or (self.auto and not desde_auto) or self.grabando or self.haciendo_reposo:
            self._avisar('AGARRAR SOLO: hay otra cosa en marcha (reproducción, REPOSO...)', ROJO)
            return False
        if len(self.muestras) < SOLO_MIN_MUESTRAS:
            self._avisar(f'AGARRAR SOLO: hacen falta {SOLO_MIN_MUESTRAS} muestras', ROJO)
            return False
        # desde_base: la base llega a la meta desde donde está ahora -> suma el juego de ese lado
        pose, info = predecir(self.muestras, s.fijo, desde_base=self.pos[0])
        if info['fuera']:
            self._avisar('AGARRAR SOLO: el cubo está fuera de la zona enseñada ('
                         + ', '.join(NOMBRE_ENTRADA.get(k, k) for k in info['fuera']) + '). Acercalo o enseñá esa zona.', ROJO)
            return False
        meta = {}
        for i, k in enumerate(SERVOS[:3]):
            meta[k] = limitar(pose[k], *self.limites[i])
        sec = cargar_secuencia()
        if sec is None:
            _, sec = analizar_recorridos(self.muestras)
        grupos = [list(g) for g in (sec['grupos'] if sec else SOLO_GRUPOS)]
        aprox = sec.get('aproximacion', {}) if sec else {}
        # Regla de seguridad por encima de lo aprendido: la base termina de girar ANTES de que el
        # brazo baje (si no, la pinza puede barrer el cubo de costado). A mano a veces corregís
        # la base mientras bajás; el robot no.
        for g in grupos:
            if 'base' in g and len(g) > 1:
                g.remove('base')
                grupos = [['base']] + [x for x in grupos if x]
                break
        # Pasos: abrir, cada grupo (con la aproximación si tiene), entrar, cerrar, REPOSO
        # Abrir como vos (mediana de la pinza en M), no del todo: muy abierta, al cerrar un dedo
        # barre el cubo de costado (video 8/12 18:09: el cubo quieto hasta cerrar y ahí 150 px)
        apertura = apertura_aprendida(self.muestras) or POS_PINZA[-1]
        apertura = limitar(apertura, *self.limites[SERVOS.index('pinza')])
        pasos = [{'tipo': 'pinza', 'ang': apertura, 'texto': f'abro la pinza a {apertura:.0f}°'}]
        objetivo = [self.angulo[i].get() for i in range(4)]
        for g in grupos:
            for k in g:
                i = SERVOS.index(k)
                objetivo[i] = limitar(meta[k] + aprox.get(k, 0.0), *self.limites[i])
            pasos.append({'tipo': 'ir', 'meta': list(objetivo),
                          'texto': ' + '.join(g) + (' (aproximación)' if any(k in aprox for k in g)
                                                     else '')})
        if aprox:
            final = list(objetivo)
            for k in SERVOS[:3]:
                final[SERVOS.index(k)] = meta[k]
            pasos.append({'tipo': 'ir', 'meta': final, 'texto': 'entro al cubo'})
        # Cerrar como vos (de tus recorridos): hasta tu ángulo, APRETANDO (sin soltar el servo)
        # y esperar lo que esperás vos antes de subir. La pinza se suelta al final del REPOSO.
        cierre, espera = cierre_aprendido(self.muestras) or SOLO_CIERRE
        # 8/12: con tu 1,5 s subía antes de que la pinza prendiera el cubo (la espera arranca
        # cuando la S3 dice "llegué", pero el servo todavía está apretando): mínimo SOLO_APRIETE_S
        espera = max(espera, SOLO_APRIETE_S)
        pasos.append({'tipo': 'cerrar', 'ang': limitar(cierre, *self.limites[SERVOS.index('pinza')]),
                      'espera': espera,
                      'texto': f'cierro la pinza a {cierre:.0f}° y aprieto {espera:.1f} s'})
        pasos.append({'tipo': 'reposo', 'texto': 'REPOSO'})
        err = error_esperado(self.muestras, s.fijo)
        texto = (f'AGARRAR SOLO: base {meta["base"]:.0f} hombro {meta["hombro"]:.0f} '
                 f'codo {meta["codo"]:.0f}')
        if err:
            texto += (f'  (error esperado acá: base {err["base"]:.0f}° hombro '
                      f'{err["hombro"]:.0f}° codo {err["codo"]:.0f}°)')
        texto += '. Espacio corta.'
        # _frenar corta el AUTOMÁTICO (es lo que hace Espacio): si me llamó él, que siga vivo
        # (9/12: se colgaba en CARGAR con 'NoneType' en _etapa)
        auto, self.auto = self.auto, None
        self._frenar()
        self.auto = auto
        self._cancelar_subida()
        self.en_reposo, self.haciendo_reposo = None, False
        self.solo = {'pasos': pasos, 'i': -1, 't': time.monotonic(), 'meta': meta}
        self.solo_ok = False
        self.rec = None                  # lo que hace solo no es un recorrido tuyo: no se graba
        poco = err and max(err.values()) > 10.0
        self._avisar(texto + ('  OJO: zona poco enseñada' if poco else ''), ROJO if poco else VERDE)
        return True

    def _vigilar_solo(self, ahora):
        v = self.solo
        if not v:
            return
        edad = self.enlace.edad()
        if edad is None or edad > 1.5:
            self.solo = None
            self._avisar('AGARRAR SOLO cortado: sin datos de la S3', ROJO)
            return
        t = ahora - v['t']
        if v['i'] < 0:                                   # mostrando la pose calculada
            if t < SOLO_MOSTRAR_S:
                return
            for i in range(3):                           # base, hombro, codo (sueltos en reposo)
                self.activo[i].set(True)
            listo = True
        else:
            p = v['pasos'][v['i']]
            if t > SOLO_TOPE_S[p['tipo']]:
                self.solo = None
                self._avisar(f'AGARRAR SOLO cortado: tardó demasiado en "{p["texto"]}"', ROJO)
                return
            if p['tipo'] == 'pinza':
                listo = self.pinza_dest is None and t >= AUTO_PAUSA_S
            elif p['tipo'] == 'cerrar':
                i = SERVOS.index('pinza')
                if abs(self.pos[i] - p['ang']) > 0.6:
                    v['cerro'] = None
                elif v.get('cerro') is None:
                    v['cerro'] = ahora
                listo = v.get('cerro') is not None and ahora - v['cerro'] >= p['espera']
            elif p['tipo'] == 'ir':
                listo = self.repro is None and t >= AUTO_PAUSA_S
            else:
                listo = (not self.haciendo_reposo and t >= AUTO_PAUSA_S
                         and not self._quedan_activos_reposo())
        if not listo:
            return
        v['i'] += 1
        v['t'] = ahora
        if v['i'] >= len(v['pasos']):
            self.solo = None
            self.solo_ok = True
            self.rec_fijo = None         # si falló: tu corrección a mano (y M) se graba entera
            self._avisar('AGARRAR SOLO: listo. Si NO lo agarró: llevá el brazo vos al cubo y M '
                         '(así aprende esta posición). Si lo agarró: mové el cubo y B.', VERDE)
            return
        p = v['pasos'][v['i']]
        if p['tipo'] == 'pinza':
            self._pinza_a(p['ang'])
        elif p['tipo'] == 'cerrar':                     # sin _pinza_a: esa la suelta al llegar
            self._cancelar_pinza()
            self.pinza_cubo = True                      # y tampoco la suelta el REPOSO
            i = SERVOS.index('pinza')
            self.activo[i].set(True)
            self.angulo[i].set(p['ang'])
            self._valor(i)
            v['cerro'] = None
        elif p['tipo'] == 'ir':
            self._cancelar_pinza()
            pinza = SERVOS.index('pinza')
            self.activo[pinza].set(True)
            meta = list(p['meta'])
            meta[pinza] = self.angulo[pinza].get()
            self.repro = {'nombre': 'AGARRAR SOLO', 'm': [[0.0] + meta], 't0': None,
                          'meta': [a.get() for a in self.angulo]}
        else:
            self._ir_a_reposo()
        self._avisar(f'AGARRAR SOLO {v["i"] + 1}/{len(v["pasos"])}: {p["texto"]}', VERDE)

    def _mostrar_aprender(self, ahora):
        if ahora - self.t_aprender < 0.3:
            return
        self.t_aprender = ahora
        n = len(self.muestras)
        texto = f'muestras: {n}'
        examen = validar(self.muestras)
        if examen:
            texto += ('   examen (error medio): ' +
                      '  '.join(f'{k} {v:.1f}°' for k, v in examen.items()))
        elif n:
            texto += '   (examen con 4 o más)'
        if self.rec:
            r = self.rec
            texto += ('   ● grabando recorrido' if r['muestra'] is None
                      else '   ● recorrido: esperando el REPOSO')
        if self.seguidor:
            texto = f'cámara: {self.seguidor.estado["texto"]}\n' + texto
        self.et_aprender.config(text=texto, fg=VERDE if self.seguidor and self.seguidor.fijo
                                else APAGADO)

    def _avisar(self, texto, color=APAGADO):
        super()._avisar(texto, color)
        # Registro para revisar después (~/caid_datos/agarre/brazo_pro.log)
        try:
            ruta = os.path.expanduser('~/caid_datos/agarre/brazo_pro.log')
            os.makedirs(os.path.dirname(ruta), exist_ok=True)
            cam = self.seguidor.estado['texto'] if getattr(self, 'seguidor', None) else '-'
            activos = ''.join('1' if v.get() else '0' for v in self.activo) \
                if hasattr(self, 'activo') else '?'
            pos = ' '.join(f'{p:.0f}' for p in self.pos) if hasattr(self, 'pos') else '?'
            with open(ruta, 'a') as fh:
                fh.write(f'{time.strftime("%H:%M:%S")} | {texto} | activos {activos} '
                         f'pos {pos} | cámara: {cam}\n')
        except OSError:
            pass

    def detener(self):
        if self.seguidor:
            self.seguidor.parar()
            # Esperar a que cierre el video: si el programa sale antes, el .mp4 queda roto
            # ("moov atom not found"). Una vuelta tarda como mucho una foto (tope 3 s).
            self.seguidor.join(timeout=4.0)
        super().detener()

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
    def _on_detecciones(self, msg):
        try:
            cubos = json.loads(msg.data).get('cubos', [])
        except (ValueError, AttributeError):
            return
        ahora = time.time()
        for c in cubos:
            if c.get('caja') and c.get('color'):
                x, _, w, _ = c['caja']
                self.visto_nav[c['color']] = (ahora, x + w / 2.0)

    def _on_nav(self, msg):
        try:
            d = json.loads(msg.data)
            self.estado_nav = d.get('estado')
            self.busca_nav = d.get('busca') or self.busca_nav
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
        if self.seguidor:
            self.cuadro['seguidor'] = self.seguidor.jpeg
        for k in ('seguidor', 'debug', 'cruda'):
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

    def _sin_foco(self, ev):
        """Sin foco solo se olvidan las teclas apretadas (no llega el "soltar"). Antes frenaba
        todo: tocar RViz o la terminal cortaba el AGARRAR SOLO / AUTOMÁTICO a la mitad (9/12)."""
        if ev.widget is self.raiz and self.raiz.focus_displayof() is None:
            VentanaJoystick._frenar(self)

    def _frenar(self):
        if self.auto:
            self._cortar_auto('cortado: seguí a mano (SEGUIR cuando termines)')
        if getattr(self, 'solo', None):
            self.solo = None
            self._avisar('AGARRAR SOLO cortado: seguí a mano', ROJO)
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
        self._vigilar_auto(ahora)
        self._registrar_recorrido(ahora)
        self._vigilar_solo(ahora)
        self._mostrar_aprender(ahora)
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
    p.add_argument('--auto', default='false', help='true: AGARRE AUTOMÁTICO encendido al abrir')
    p.add_argument('--cam', default=CAM_IP, help='IP de la ESP32-CAM (APRENDER AGARRE)')
    args = p.parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init()
    nodo = Node('brazo_pro')
    modo = args.modo
    if modo == 'auto':
        print('Busco el puente (launch) unos segundos...', flush=True)
        modo = 'puente' if hay_puente(nodo) else 'directo'
    print(f'Modo {modo}', flush=True)
    enlace = EnlacePuente(nodo) if modo == 'puente' else EnlaceDirecto(args.robot)
    if modo == 'puente':
        # Con el robot navegando la cámara tiene que mirar al frente: si quedó girada de enseñar
        # el agarre, el navegador vería flechas y paredes corridas. En un hilo: no frena el arranque.
        def _camara_al_frente():
            try:
                _pedir(args.cam, f'/servo?ang={CAM_NAVEGAR:.0f}', tope=3.0)
            except OSError as e:
                print(f'No pude poner la cámara al frente ({e})', flush=True)
        threading.Thread(target=_camara_al_frente, daemon=True).start()
    raiz = tk.Tk()
    ventana = VentanaPro(raiz, nodo, enlace, args.cal,
                         auto=args.auto.strip().lower() in ('true', '1', 'si', 'sí'), cam=args.cam)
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
