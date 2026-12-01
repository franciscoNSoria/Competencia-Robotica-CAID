"""
Navegador por pasillos para el robot real: laberinto de segmentos rectos de largo variable.

No cuenta celdas: avanza por el pasillo y frena cuando cambia algo.
  ESPERA      hasta tener odometría y los 3 sonares.
  AVANZAR     derecho (rumbo del IMU) y centrado entre las paredes si hay dos. Frena si:
              - hay pared adelante a menos de parar_frente  -> INTERSECCION
              - se abre un costado: sigue avance_extra (para quedar en el medio de la
                bocacalle) y -> INTERSECCION
              - ve de cerca el cubo que busca               -> CARGAR
  INTERSECCION quieto tiempo_medir, mide los 3 lados y decide (pasillos.decidir): primero la
              flecha del color buscado (/vision/proximo_giro), si no la regla de la mano.
  GIRAR       al rumbo de partida + k*90° (con el IMU) y vuelve a AVANZAR.
  ACERCAR     ve el cubo que busca a menos de cubo_ver: curva suave (como mucho
              ang_max_cubo del rumbo del pasillo) para quedar en la línea del cubo, sin giros
              en el lugar; a dist_final -> FINAL. Si lo pierde de vista, vuelve a AVANZAR.
  MEDIR_CUBO  parado a dist_alinear del cubo, mide cuánto está corrido al costado.
  (alinear)   si está corrido más de tol_lateral: una S suave (pasillos.plan_alineacion): gira
              un ángulo chico hacia el cubo (GIRAR), avanza en diagonal (DESPLAZAR), vuelve
              al rumbo del pasillo (GIRAR) y MIDE OTRA VEZ (hasta intentos_alinear veces).
              Sin lugar para la S, primero RETROCEDER.
  FINAL       avanza derecho hasta tener el cubo a cubo_cerca -> CARGAR.
  CARGAR      pide /cargar (sin brazo: carga_manual frena y avisa), sigue con el próximo color
              y da media vuelta.
  TERMINADO   ya buscó los tres colores.

Lee:     odom_topic (Odometry), los 3 sonares (Range), /vision/proximo_giro (String JSON),
         /vision/detecciones (String JSON, para el cubo)
Publica: cmd_vel_topic (Twist), /nav/estado (String JSON con 'busca': vision_node usa ese color
         para elegir la flecha)
"""
import json
import math
import time

from caid_interfaces.action import Cargar
from caid_navigation.pasillos import abiertos, ang_dif, ControlPared, decidir, DetectorAbertura, \
    direccion_flecha, LADOS, lateral_cubo, Mediana, MemoriaCruces, MemoriaPared, \
    plan_alineacion, rumbo_objetivo, va_a_la_entrada, VotosFlecha
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Range
from std_msgs.msg import String


def limitar(x, tope):
    return max(-tope, min(tope, x))


class Pasillos(Node):

    def __init__(self):
        super().__init__('navegador_pasillos')
        p = {
            'cmd_vel_topic': '/cmd_vel',
            'odom_topic': '/odom',
            'frente_topic': '/robot/ultrasonico/frente',
            'izquierda_topic': '/robot/ultrasonico/izquierda',
            'derecha_topic': '/robot/ultrasonico/derecha',
            'colores': ['verde', 'rojo', 'azul'],   # orden en que se buscan los cubos
            'mano': 'derecha',          # regla sin flecha: primera abertura de este lado
            'ancho_pasillo': 0.675,     # m, de pared a pared
            'umbral_pared': 0.50,       # m (sensor): menos = pared a ese lado
            # Distancias medidas con el panel en el robot real (2026-12-01): centrado en un
            # pasillo los costados dan 27 cm y, frenado ante la pared, el frente 16 cm
            'parar_frente': 0.16,       # m (sensor frontal): dónde tiene que QUEDAR frenado
            'nominal_lado': 0.27,       # m (sensor lateral) con el robot centrado
            'emergencia_lado': 0.10,    # m: un costado más cerca, despacio y giro máximo afuera
            'frente_cubo': 0.07,        # m (sonar frontal) para quedar frente al cubo (medido: 6)
            'frenado_cubo': 0.09,       # m antes de frente_cubo en los que corta (sigue de largo)
            'margen_s': 0.25,           # m: la S para alinearse no se acerca más que esto al cubo
            # Giros: si el sonar de adelante o un costado marcan menos que esto, corta, retrocede
            # retroceso_giro m y sigue girando
            'giro_frente_min': 0.10,
            'giro_lado_min': 0.08,
            'retroceso_giro': 0.08,
            'k_cubo_final': 0.8,        # rad/s por fracción del ancho: centrado final en el cubo
            # m que sigue andando después de cortar (prueba de frenado: ~10-14 cm). Se frena esto
            # antes ante la pared de enfrente y se descuenta del avance hasta el medio de una
            # bocacalle.
            'distancia_frenado': 0.10,
            'zona_lenta': 0.60,         # m al frente: más cerca, va a vel_lenta
            'frenar_ya': 0.08,          # m: pared casi encima, frena sí o sí
            'sensor_lateral_x': 0.096,  # m, de los sonares laterales delante del centro
            'sensor_lateral_y': 0.0815,  # m, del centro a cada sonar lateral
            'avance_extra': -1.0,       # m tras ver una abertura; <0 = ancho/2 - sensor_lateral_x
            'salir_interseccion': 0.30,  # m después de girar sin buscar aberturas nuevas
            'vel_lineal': 0.20,         # m/s
            'vel_lenta': 0.10,          # m/s cerca de la pared de enfrente
            'vel_angular': 1.0,         # rad/s, tope en los giros
            # PD de rumbo: w = k_rumbo * error - kd_rumbo * velocidad de giro medida (IMU). Con
            # k_rumbo 2 corregía muy lento; con 5 y sin D oscilaba unos segundos
            'k_rumbo': 3.5,
            'kd_rumbo': 0.6,
            # PD de distancia a las paredes (pasillos.ControlPared): w = kp*e + kd*de/dt, con e
            # el error lateral en m (centrado con dos paredes; a 'nominal' de la única que hay)
            'kp_pared': 3.5,            # rad/s por metro de error
            'kd_pared': 3.0,            # rad/s por m/s de acercamiento a la pared
            'peligro': 0.20,            # m: un costado más cerca, giro fuerte (medido: 20 cm ya
            #                             es peligroso; a 14 no tiene que llegar)
            'k_peligro': 8.0,           # rad/s por metro dentro de la zona de peligro
            'w_max_avanzando': 1.0,     # rad/s, tope de las correcciones mientras avanza
            'tolerancia_giro_grados': 3.0,
            # Con mucha potencia sigue girando por inercia: corta cuando le faltan estos grados
            'anticipo_giro_grados': 12.0,
            'tiempo_medir': 0.8,        # s quieto en la intersección antes de decidir
            'vigencia_flecha': 6.0,     # s: un /vision/proximo_giro más viejo no se usa
            # /vision/proximo_giro: la visión lo sigue mandando un rato después de doblar y se
            # aplicaba en la intersección siguiente. Apagado: deciden los votos del tramo
            'usar_flecha_fija': False,
            # Flechas vistas cuadro a cuadro: cuentan las del color buscado más cerca que esto
            # (por el alto de la caja de YOLO: fx * 0,029 m / alto), desde que salió de la
            # intersección anterior (frenado a 16 cm ya no la ve bien: la vio al acercarse)
            'flecha_cerca': 1.0,
            # Un cuadro cuenta solo si YOLO está seguro del color (a veces confunde una flecha
            # verde con roja en algunos cuadros), y hacen falta votos_flecha cuadros
            'conf_flecha': 0.6,
            'votos_flecha': 5,
            'ventana_flecha': 60.0,
            'fx': 685.0,
            'ancho_punta': 0.029,
            # La entrada (único hueco al exterior) queda justo detrás de donde arranca: cerca de
            # ella no se elige una salida que vuelva para allá (si hay otra)
            'entrada_atras': 0.35,      # m detrás del centro del robot al arrancar
            # m alrededor de la entrada en los que, en una intersección, se descarta la salida
            # que apunta hacia ella. 0 = no (la barrera de abajo ya impide salir; con 1,5 m
            # descartaba pasillos buenos cerca de la entrada)
            'radio_entrada': 0.0,
            'barrera_entrada': 0.45,    # m: avanzando hacia la entrada más cerca que esto, vuelve
            'radio_cruce': 0.35,        # m: dos intersecciones más cerca son la misma (Trémaux)
            'lejos': 3.5,               # m: más (o sin eco) = probablemente afuera del laberinto
            'cubo_ver': 1.0,            # m (de la cámara): más cerca, va hacia el cubo (ACERCAR)
            'cubo_soltar': 1.6,         # m: yendo hacia el cubo, lo suelta solo si se aleja más
            'cubo_cerca': 0.40,         # m (de la cámara): más cerca y centrado, carga
            'cubo_cargable': 0.60,      # m: frenado por una pared con el cubo más lejos, no carga
            'dist_alinear': 0.60,       # m: (maniobra S, ya no se usa)
            'ang_max_cubo': 20.0,       # grados: tope de la desviación al ir hacia el cubo
            'ang_final_cubo': 20.0,     # grados: tope en el último tramo (baja al acercarse)
            'dist_final': 0.35,         # m (cámara): de acá al cubo, derecho por el pasillo
            'tol_lateral': 0.06,        # m: corrido menos que esto, no hace la S (lo centra la
            #                             cámara en el tramo final, más suave)
            'libre_lado_s': 0.15,       # m: la S nunca deja al robot más cerca de esa pared
            'lado_min_s': 0.12,         # m: en la diagonal, un costado más cerca corta la diagonal
            'max_lateral': 0.25,        # m: tope del desplazamiento al costado
            'intentos_alinear': 3,      # S como mucho (después de cada una vuelve a medir)
            'retroceder': 0.20,         # m que retrocede si no hay lugar para la S
            'offset_brazo': 0.0,        # m (izq +): dónde tiene que quedar el cubo vs el centro
            'retencion_pared': 0.5,     # s que se sostiene una pared si el sonar pierde el eco
            'ancho_imagen': 640,        # px
            'centro_cubo': 0.5,         # dónde tiene que quedar el cubo (fracción del ancho)
            'centrado_ok': 0.08,        # error admitido (fracción del ancho)
            'k_cubo': 1.5,              # rad/s por fracción del ancho de error
            'vel_cubo': 0.12,           # m/s acercándose
            'perder_cubo': 1.5,         # s sin verlo: vuelve al pasillo
        }
        for nombre, valor in p.items():
            self.declare_parameter(nombre, valor)
        self.cfg = {n: self.get_parameter(n).value for n in p}
        c = self.cfg
        if c['avance_extra'] < 0:
            c['avance_extra'] = max(0.0, c['ancho_pasillo'] / 2 - c['sensor_lateral_x']
                                    - c['distancia_frenado'])

        self.pub_cmd = self.create_publisher(Twist, c['cmd_vel_topic'], 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_estado = self.create_publisher(String, '/nav/estado', latched)
        self.create_subscription(Odometry, c['odom_topic'], self.on_odom, 10)
        self.son = {lado: Mediana(3) for lado in LADOS}
        for lado in LADOS:
            self.create_subscription(Range, c[lado + '_topic'],
                                     lambda m, lado=lado: self.on_sonar(lado, m.range), 10)
        self.create_subscription(String, '/vision/proximo_giro', self.on_giro, 10)
        self.create_subscription(String, '/vision/detecciones', self.on_detecciones, 10)
        self.cargar = ActionClient(self, Cargar, '/cargar')

        self.pose = None                  # (x, y, rumbo)
        self.w_medida = 0.0               # velocidad de giro medida (rad/s, de la odometría)
        self.base = None                  # rumbo de partida: los pasillos van a base + k*90°
        self.entrada = None               # (x, y) del hueco de entrada
        self.memoria = MemoriaCruces(c['radio_cruce'])
        self.pd = ControlPared(c['kp_pared'], c['kd_pared'], c['nominal_lado'], c['umbral_pared'],
                               c['peligro'], c['k_peligro'])
        self.t_pd = None
        self.mem_pared = {lado: MemoriaPared(c['umbral_pared'], c['retencion_pared'])
                          for lado in ('izquierda', 'derecha')}
        self.despues_giro = None          # a qué estado ir al terminar un giro (None = AVANZAR)
        self.rumbo_pasillo = None         # rumbo del pasillo del cubo durante la maniobra
        self.lateral = []                 # muestras del corrimiento del cubo
        self.desplazar = 0.0              # m a avanzar en DESPLAZAR
        self.intentos = 0                 # S hechas con este cubo
        self.giro_total = None            # rad del giro en curso (para el anticipo)
        # Solo lecturas MUY cercanas (el sonar pegado a la pared devuelve basura); se borra en
        # cada giro (con 0,40 m y sin borrar, después de doblar seguía "viendo" la pared vieja)
        self.mem_frente = MemoriaPared(0.15, 1.0)
        self.siguiente_giro = None        # a dónde ir después de asentar el giro
        self.correcciones = 0             # giros de corrección hechos en este giro
        self.retrocesos = 0               # retrocesos por pared durante este giro
        self.en_maniobra = False          # alineándose con el cubo (MEDIR_CUBO .. FINAL)
        self.cubo_ignorado = False        # descartado en esta intersección (pared adelante)
        # Ganancias en vivo: ros2 param set /navegador_pasillos kp_pared 4.0
        self.add_on_set_parameters_callback(self.on_parametros)
        self.rumbo_obj = None
        self.giro_vision = None           # (hora, 'izquierda' | 'derecha', color)
        self.cubo_cerca = False
        self.cubo = None                  # (hora, distancia m, error horizontal) del buscado
        self.t_log_cubo = 0.0
        self.votos = VotosFlecha(c['ventana_flecha'], c['votos_flecha'])
        self.abertura = DetectorAbertura(c['umbral_pared'])
        self.desde = None                 # (x, y) donde empezó el tramo actual
        self.frenar_en = None             # metros del tramo en los que frenar (abertura vista)
        self.buscando = 0                 # índice en colores
        self.carga = None
        self.estado = 'ESPERA'
        self.t_estado = time.time()
        self.ultima = ''                  # última decisión, para el log y /nav/estado
        self.sentido_giro = None          # +1 / -1 mientras gira (para cortar antes)
        self.create_timer(0.05, self.tick)
        self.publicar_estado()

    def on_parametros(self, params):
        """Cambios en vivo de cualquier parámetro numérico (sobre todo las ganancias del PD)."""
        for p in params:
            if p.name in self.cfg and p.type_ in (Parameter.Type.DOUBLE, Parameter.Type.INTEGER):
                self.cfg[p.name] = p.value
                self.get_logger().info(f'{p.name} = {p.value}')
        self.pd.kp, self.pd.kd = self.cfg['kp_pared'], self.cfg['kd_pared']
        self.pd.peligro, self.pd.k_peligro = self.cfg['peligro'], self.cfg['k_peligro']
        return SetParametersResult(successful=True)

    # ---------- entradas ----------

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, th)
        self.w_medida = msg.twist.twist.angular.z

    def on_sonar(self, lado, valor):
        self.son[lado].agregar(valor)
        if self.estado == 'AVANZAR' and lado != 'frente' and self.frenar_en is None \
                and self.recorrido() >= self.cfg['salir_interseccion']:
            if self.abertura.actualizar(lado, self.son[lado].valor()):
                self.frenar_en = self.recorrido() + self.cfg['avance_extra']
                self.get_logger().info(f'Se abrió la {lado}: freno en '
                                       f"{self.cfg['avance_extra'] * 100:.0f} cm")

    def busca(self):
        cols = self.cfg['colores']
        return cols[self.buscando] if self.buscando < len(cols) else None

    def on_giro(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if d.get('color') == self.busca() and d.get('giro') in ('izquierda', 'derecha'):
            self.giro_vision = (time.time(), d['giro'], d['color'])

    def on_detecciones(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        col = self.busca()
        ahora = time.time()
        for f in d.get('flechas', []):
            caja = f.get('caja')
            if f.get('color') != col or not caja or caja[3] < 2 or \
                    f.get('conf', 1.0) < self.cfg['conf_flecha']:
                continue
            if self.cfg['fx'] * self.cfg['ancho_punta'] / caja[3] <= self.cfg['flecha_cerca']:
                hacia = direccion_flecha(f.get('angulo', 0.0))
                if hacia:
                    self.votos.agregar(ahora, hacia)
        cubos = [c for c in d.get('cubos', [])
                 if c.get('color') == col and c.get('distancia') is not None and c.get('caja')]
        if cubos:
            c = min(cubos, key=lambda c: c['distancia'])
            x, _, w, _ = c['caja']
            err = (x + w / 2.0) / float(self.cfg['ancho_imagen']) - self.cfg['centro_cubo']
            lat = lateral_cubo(err, c['distancia'], self.cfg['fx'], self.cfg['ancho_imagen'],
                               self.cfg['centro_cubo'])
            self.cubo = (ahora, c['distancia'], err, lat)
            self.cubo_cerca = c['distancia'] < self.cfg['cubo_cerca']
            if ahora - self.t_log_cubo > 2.0:
                self.t_log_cubo = ahora
                lado = 'centrado' if abs(err) < self.cfg['centrado_ok'] else (
                    'a la derecha' if err > 0 else 'a la izquierda')
                self.get_logger().info(f"Veo el cubo {col} a {c['distancia']:.2f} m, {lado}")
        else:
            self.cubo_cerca = False

    # ---------- utilidades ----------

    def dist(self, lado):
        valor = self.son[lado].valor()
        if lado == 'frente':                # muy cerca el sonar devuelve "sin eco": sostener
            return self.mem_frente.filtrar(time.time(), valor)
        return valor

    def recorrido(self):
        if self.pose is None or self.desde is None:
            return 0.0
        return math.dist(self.pose[:2], self.desde)

    def mover(self, v, w):
        m = Twist()
        m.linear.x = float(v)
        m.angular.z = float(w)
        self.pub_cmd.publish(m)

    def cambiar(self, estado):
        if estado in ('GIRAR', 'ASENTAR', 'RETRO_GIRO') or self.estado in ('GIRAR', 'ASENTAR'):
            self.mem_frente.borrar()          # la pared de antes del giro ya no está enfrente
            for m in self.mem_pared.values():
                m.borrar()
        self.estado = estado
        self.t_estado = time.time()
        if estado in ('AVANZAR', 'ACERCAR'):
            self.pd.reiniciar()
            self.t_pd = None
        if estado == 'ACERCAR':
            self.rumbo_pasillo = rumbo_objetivo(self.base, self.pose[2], 'frente')
        if estado in ('DESPLAZAR', 'RETROCEDER', 'RETRO_GIRO'):
            self.desde = self.pose[:2]
        if estado == 'AVANZAR':
            self.cubo_ignorado = False
            self.desde = self.pose[:2]
            self.frenar_en = None
            self.abertura.reiniciar()
            self.votos.borrar()           # las flechas cuentan desde acá hasta la próxima
        self.publicar_estado()

    def publicar_estado(self):
        d = {'estado': self.estado, 'busca': self.busca(), 'decision': self.ultima,
             'navegador': 'pasillos'}
        self.pub_estado.publish(String(data=json.dumps(d)))

    # ---------- máquina de estados ----------

    def tick(self):
        e = self.estado
        if e == 'ESPERA':
            if self.pose is not None and all(s.lleno() for s in self.son.values()):
                self.base = self.rumbo_obj = rumbo_objetivo(self.pose[2], self.pose[2], 'frente')
                x, y, th = self.pose
                atras = self.cfg['entrada_atras']
                self.entrada = (x - atras * math.cos(th), y - atras * math.sin(th))
                self.get_logger().info('Sensores listos: avanzo por el pasillo '
                                       f'(busco el cubo {self.busca()})')
                self.cambiar('AVANZAR')
        elif e == 'AVANZAR':
            self.tick_avanzar()
        elif e == 'INTERSECCION' and self.cubo_a_la_vista():
            # Parado en una intersección con el cubo adelante: voy hacia él
            self.get_logger().info(f'Veo el cubo {self.busca()} ({self.cubo[1]:.2f} m): '
                                   'voy hacia él')
            self.cambiar('ACERCAR')
        elif e == 'INTERSECCION':
            self.mover(0.0, 0.0)
            if time.time() - self.t_estado >= self.cfg['tiempo_medir']:
                self.decidir()
        elif e == 'GIRAR':
            self.tick_girar()
        elif e == 'ACERCAR':
            self.tick_acercar()
        elif e == 'MEDIR_CUBO':
            self.tick_medir_cubo()
        elif e == 'DESPLAZAR':
            self.tick_desplazar()
        elif e == 'RETROCEDER':
            self.tick_retroceder()
        elif e == 'ASENTAR':
            self.tick_asentar()
        elif e == 'RETRO_GIRO':
            self.tick_retro_giro()
        elif e == 'FINAL':
            self.tick_final()
        elif e == 'CARGAR':
            self.mover(0.0, 0.0)
            self.tick_cargar()
        else:
            self.mover(0.0, 0.0)

    def tick_avanzar(self):
        c = self.cfg
        frente = self.dist('frente')
        if self.cubo_a_la_vista():
            self.get_logger().info(f'Voy hacia el cubo {self.busca()} '
                                   f'({self.cubo[1]:.2f} m)')
            self.cambiar('ACERCAR')
            return
        if self.entrada and self.recorrido() > 0.10 and va_a_la_entrada(
                self.pose[:2], self.pose[2], self.entrada, c['barrera_entrada']):
            self.mover(0.0, 0.0)
            self.get_logger().info('Llego a la entrada: no salgo, doy media vuelta')
            self.rumbo_obj = rumbo_objetivo(self.base, self.pose[2], 'atras')
            self.cambiar('GIRAR')
            return
        if frente < c['parar_frente'] + c['distancia_frenado'] or frente < c['frenar_ya']:
            self.mover(0.0, 0.0)
            self.cambiar('INTERSECCION')
            return
        if self.frenar_en is not None and self.recorrido() >= self.frenar_en:
            self.mover(0.0, 0.0)
            self.cambiar('INTERSECCION')
            return
        # Cerca de la pared de enfrente, más despacio: frena en menos distancia
        v = c['vel_lineal'] if frente > c['zona_lenta'] else c['vel_lenta']
        self.mover(self.velocidad(v), self.w_pasillo())

    def cubo_a_la_vista(self, limite=None):
        """Cubo buscado visto hace menos de perder_cubo s y más cerca que limite (cubo_ver)."""
        limite = self.cfg['cubo_ver'] if limite is None else limite
        return (not self.cubo_ignorado and self.cubo is not None
                and time.time() - self.cubo[0] <= self.cfg['perder_cubo']
                and self.cubo[1] < limite)

    def tick_acercar(self):
        """
        Va hacia el cubo en una curva suave, sin giros en el lugar.

        Apunta a un rumbo = rumbo del pasillo + phi, con phi el ángulo hacia la línea del cubo
        (atan del corrimiento lateral sobre lo que falta avanzar), como mucho ang_max_cubo. A
        medida que se acerca, el corrimiento baja y phi también: llega alineado. Cerca del cubo
        (dist_final, o el sonar a frente_cubo + 18 cm) -> FINAL, derecho por el rumbo del pasillo.
        """
        c = self.cfg
        if not self.cubo_a_la_vista(c['cubo_soltar']):
            self.get_logger().info('Perdí de vista el cubo: sigo por el pasillo')
            self.cambiar('AVANZAR')
            return
        _, dist, _, lat = self.cubo
        frente = self.dist('frente')
        if dist < c['dist_final'] or frente < c['frente_cubo'] + 0.18:
            self.mover(0.0, 0.0)
            if dist < c['cubo_cargable']:
                self.get_logger().info(f'Cubo {self.busca()} a {dist:.2f} m: último tramo derecho')
                self.cambiar('FINAL')
            else:
                self.get_logger().info(f'Pared adelante y el cubo sigue lejos ({dist:.2f} m): '
                                       'no es este, sigo buscando')
                self.cubo = None
                self.cubo_ignorado = True     # hasta salir de esta intersección
                self.cambiar('INTERSECCION')
            return
        # Corrimiento del cubo en el marco del pasillo (la cámara mide en el del robot)
        phi = ang_dif(self.pose[2], self.rumbo_pasillo)
        lateral = lat * math.cos(phi) + dist * math.sin(phi) - c['offset_brazo']
        falta = max(dist * math.cos(phi) - c['dist_final'], 0.15)
        tope = math.radians(c['ang_max_cubo'])
        objetivo = max(-tope, min(tope, math.atan2(lateral, falta)))
        w = self.w_rumbo(self.rumbo_pasillo + objetivo)
        if self.dist('izquierda') < c['lado_min_s']:      # nunca contra una pared
            w = min(w, -0.4)
        elif self.dist('derecha') < c['lado_min_s']:
            w = max(w, 0.4)
        self.mover(self.velocidad(c['vel_cubo']), limitar(w, c['w_max_avanzando']))

    def w_pasillo(self):
        """Giro para seguir el pasillo: rumbo del IMU + PD de distancia a las paredes."""
        c = self.cfg
        ahora = time.time()
        dt = ahora - self.t_pd if self.t_pd else 0.0
        self.t_pd = ahora
        w = self.w_rumbo(self.rumbo_obj)
        izq = self.mem_pared['izquierda'].filtrar(ahora, self.dist('izquierda'))
        der = self.mem_pared['derecha'].filtrar(ahora, self.dist('derecha'))
        w += self.pd.calcular(izq, der, dt)
        if min(izq, der) < c['emergencia_lado']:
            w = c['w_max_avanzando'] * (-1.0 if izq < der else 1.0)   # todo para afuera
        return limitar(w, c['w_max_avanzando'])

    def w_rumbo(self, objetivo):
        """PD de rumbo: hacia 'objetivo', frenando la corrección si ya está girando rápido."""
        c = self.cfg
        return c['k_rumbo'] * ang_dif(objetivo, self.pose[2]) - c['kd_rumbo'] * self.w_medida

    def velocidad(self, v):
        """Más despacio si un costado está en la zona de emergencia."""
        if min(self.dist('izquierda'), self.dist('derecha')) < self.cfg['emergencia_lado']:
            return min(v, self.cfg['vel_lenta'] * 0.6)
        return v

    def medir_cubo(self):
        self.lateral = []
        self.intentos = 0
        self.en_maniobra = True
        self.rumbo_pasillo = rumbo_objetivo(self.base, self.pose[2], 'frente')
        self.cambiar('MEDIR_CUBO')

    def tick_medir_cubo(self):
        """Parado: junta el corrimiento del cubo 0,6 s y decide si hace la maniobra."""
        c = self.cfg
        self.mover(0.0, 0.0)
        if self.cubo is not None and time.time() - self.cubo[0] < 0.1:
            self.lateral.append(self.cubo[3])
        if time.time() - self.t_estado < 0.6:
            return
        if not self.lateral:
            self.get_logger().info('No veo el cubo para medirlo: voy derecho')
            self.cambiar('FINAL')
            return
        lat = sorted(self.lateral)[len(self.lateral) // 2] - c['offset_brazo']
        self.lateral = []
        if abs(lat) < c['tol_lateral'] or self.intentos >= c['intentos_alinear']:
            self.get_logger().info(f'Cubo enfrente (corrido {lat * 100:+.0f} cm): voy derecho')
            self.cambiar('FINAL')
            return
        lat = math.copysign(min(abs(lat), c['max_lateral']), lat)
        lado_cubo = 'izquierda' if lat > 0 else 'derecha'
        espacio = self.dist(lado_cubo) - c['libre_lado_s']
        if espacio < 0.02:
            self.get_logger().info(f'Cubo corrido {lat * 100:+.0f} cm pero sin lugar a la '
                                   f'{lado_cubo}: voy derecho y lo centro con la cámara')
            self.cambiar('FINAL')
            return
        lat = math.copysign(min(abs(lat), espacio), lat)
        lugar = (self.cubo[1] if self.cubo else c['dist_alinear']) - c['margen_s']
        lugar = min(lugar, self.dist('frente') - c['frente_cubo'] - 0.15)
        plan = plan_alineacion(lat, lugar)
        if plan[0] == 'atras':
            self.get_logger().info(f'Cubo corrido {lat * 100:+.0f} cm y sin lugar: retrocedo')
            self.cambiar('RETROCEDER')
            return
        _, ang, largo = plan
        self.intentos += 1
        self.desplazar = largo
        lado = 'izquierda' if lat > 0 else 'derecha'
        self.get_logger().info(f'Cubo corrido {abs(lat) * 100:.0f} cm a la {lado}: giro '
                               f'{math.degrees(abs(ang)):.0f}°, avanzo {largo * 100:.0f} cm y me '
                               f'enderezo (intento {self.intentos})')
        self.rumbo_obj = self.rumbo_pasillo + ang
        self.despues_giro = 'DESPLAZAR'
        self.cambiar('GIRAR')

    def tick_retroceder(self):
        """Marcha atrás derecho (rumbo del pasillo) para tener lugar, y vuelve a medir."""
        c = self.cfg
        if self.recorrido() >= c['retroceder'] or time.time() - self.t_estado > 4.0:
            self.mover(0.0, 0.0)
            self.cambiar('MEDIR_CUBO')
            return
        w = limitar(c['k_rumbo'] * ang_dif(self.rumbo_pasillo, self.pose[2]),
                    c['w_max_avanzando'])
        self.mover(-c['vel_lenta'], -w)     # marcha atrás: el giro va al revés

    def tick_desplazar(self):
        """Avanza en diagonal self.desplazar m y vuelve al rumbo del pasillo; después mide."""
        c = self.cfg
        lado = 'izquierda' if ang_dif(self.rumbo_obj, self.rumbo_pasillo) > 0 else 'derecha'
        pared = self.dist(lado) < c['lado_min_s']
        if self.recorrido() >= self.desplazar - 0.01 or self.dist('frente') < 0.15 or pared:
            self.mover(0.0, 0.0)
            if pared:
                self.get_logger().info(f'Pared a la {lado} en la diagonal: me enderezo')
            self.rumbo_obj = self.rumbo_pasillo
            self.despues_giro = 'MEDIR_CUBO'
            self.cambiar('GIRAR')
            return
        w = limitar(self.w_rumbo(self.rumbo_obj), c['w_max_avanzando'])
        self.mover(c['vel_lenta'], w)

    def tick_final(self):
        """
        Último tramo hasta quedar a frente_cubo (sonar) del cubo, centrándolo.

        Apunta a la línea del cubo con un ángulo que se achica al acercarse: llega centrado y
        casi alineado con el pasillo.
        """
        c = self.cfg
        visto = self.cubo is not None and time.time() - self.cubo[0] <= 0.5
        frente = self.dist('frente')
        muy_cerca = visto and self.cubo[1] < 0.12           # por si el sonar no lo ve
        if frente < c['frente_cubo'] + c['frenado_cubo'] or muy_cerca or \
                time.time() - self.t_estado > 10.0:
            self.mover(0.0, 0.0)
            centro = f', corrido {self.cubo[2] * 100:+.0f} % del ancho' if visto else ''
            self.get_logger().info(f'Cubo {self.busca()} enfrente (sonar {frente * 100:.0f} cm'
                                   f'{centro}): lo cargo')
            self.en_maniobra = False
            self.cambiar('CARGAR')
            return
        objetivo = 0.0
        if visto:
            # Sigue corrigiendo el costado: apunta a la línea del cubo con un ángulo que se
            # achica al acercarse (tope ang_final_cubo, que también baja con la distancia), así
            # llega centrado y casi derecho. Antes se enderezaba y arrastraba el corrimiento.
            _, dist, _, lat = self.cubo
            phi = ang_dif(self.pose[2], self.rumbo_pasillo)
            lateral = lat * math.cos(phi) + dist * math.sin(phi) - c['offset_brazo']
            falta = max(dist * math.cos(phi) - 0.10, 0.08)
            tope = math.radians(c['ang_final_cubo']) * min(1.0, dist / 0.35)
            objetivo = max(-tope, min(tope, math.atan2(lateral, falta)))
        w = self.w_rumbo(self.rumbo_pasillo + objetivo)
        # la cámara nunca lo lleva contra una pared: un costado muy cerca, se aleja
        if self.dist('izquierda') < c['lado_min_s']:
            w = -0.4
        elif self.dist('derecha') < c['lado_min_s']:
            w = 0.4
        self.mover(c['vel_lenta'] * 0.7, limitar(w, 0.6))

    def decidir(self):
        c = self.cfg
        if self.cubo_a_la_vista():
            self.get_logger().info(f'Voy hacia el cubo {self.busca()} ({self.cubo[1]:.2f} m)')
            self.cambiar('ACERCAR')
            return
        dist = {lado: self.dist(lado) for lado in LADOS}
        paso = abiertos(dist, c['umbral_pared'])
        evitada = [lado for lado in LADOS if paso[lado] and self.entrada and c['radio_entrada']
                   > 0 and va_a_la_entrada(
            self.pose[:2], rumbo_objetivo(self.base, self.pose[2], lado), self.entrada,
            c['radio_entrada'])]
        if evitada and any(paso[lado] for lado in LADOS if lado not in evitada):
            for lado in evitada:
                paso[lado] = False          # volver a la entrada solo si no queda otra
        else:
            evitada = []
        giro, fuente = None, ''
        vista = self.votos.mayoria(time.time())
        if vista:
            n = self.votos.conteo(time.time())
            giro, fuente = vista, (f"flecha {self.busca()} vista: {n['izquierda']} izq / "
                                   f"{n['frente']} frente / {n['derecha']} der")
        elif c['usar_flecha_fija'] and self.giro_vision and \
                time.time() - self.giro_vision[0] <= c['vigencia_flecha']:
            giro, fuente = self.giro_vision[1], f'flecha {self.giro_vision[2]} fija'

        def k_de(lado):
            return round(ang_dif(rumbo_objetivo(self.base, self.pose[2], lado), self.base)
                         / (math.pi / 2)) % 4
        pos = self.pose[:2]
        veces = {lado: self.memoria.veces(pos, k_de(lado)) for lado in LADOS}
        hacia = decidir(paso, giro, c['mano'], dist, c['lejos'], veces)
        self.memoria.registrar(pos, k_de(hacia))
        motivo = fuente if giro and giro == hacia else f"mano {c['mano']}"
        libres_lejos = [lado for lado in LADOS if paso[lado] and dist[lado] > c['lejos']]
        if libres_lejos and hacia not in libres_lejos and not (giro and giro == hacia):
            motivo += f" (evito {', '.join(libres_lejos)}: sin pared a la vista)"
        if giro and giro != hacia:
            motivo += f' (la flecha decía {giro}, pero ese lado tiene pared)'
        if evitada:
            motivo += f" (no vuelvo a la entrada por {', '.join(evitada)})"
        usadas = {lado: n for lado, n in veces.items() if n and paso[lado]}
        if usadas:
            motivo += f' (ya pasé por acá; salidas usadas: {usadas})'
        if hacia == 'atras':
            motivo = 'sin salida'
        self.giro_vision = None           # una flecha se usa una sola vez
        self.votos.borrar()
        self.ultima = hacia
        self.get_logger().info(
            f"Intersección: frente {dist['frente']:.2f} izq {dist['izquierda']:.2f} "
            f"der {dist['derecha']:.2f} m -> {hacia.upper()} ({motivo})")
        self.rumbo_obj = rumbo_objetivo(self.base, self.pose[2], hacia)
        self.cambiar('AVANZAR' if hacia == 'frente' else 'GIRAR')

    def tick_girar(self):
        c = self.cfg
        err = ang_dif(self.rumbo_obj, self.pose[2])
        if self.sentido_giro is None:
            self.sentido_giro = math.copysign(1.0, err)
            self.giro_total = abs(err)
        # Pared encima mientras gira: corta, retrocede un poco y sigue
        if (self.dist('frente') < c['giro_frente_min']
                or min(self.dist('izquierda'), self.dist('derecha')) < c['giro_lado_min']) \
                and self.retrocesos < 3:
            self.mover(0.0, 0.0)
            if self.en_maniobra:
                # con el cubo: nada de ida y vuelta, derecho y la cámara lo centra
                self.get_logger().info('Pared en la maniobra del cubo: voy derecho')
                self.sentido_giro = None
                self.despues_giro = self.siguiente_giro = None
                self.cambiar('FINAL')
                return
            self.retrocesos += 1
            self.get_logger().info('Pared encima girando: retrocedo y sigo')
            self.cambiar('RETRO_GIRO')
            return
        anticipo = min(math.radians(c['anticipo_giro_grados']), 0.4 * self.giro_total)
        llega = self.sentido_giro * err < anticipo
        if abs(err) < math.radians(c['tolerancia_giro_grados']) or llega:
            self.mover(0.0, 0.0)
            if self.siguiente_giro is None:
                self.siguiente_giro = self.despues_giro or 'AVANZAR'
                self.despues_giro = None
            self.cambiar('ASENTAR')
            return
        w = limitar(2.0 * err, c['vel_angular'])
        self.mover(0.0, math.copysign(max(abs(w), 0.3), w))

    def tick_asentar(self):
        """
        Quieto 0,4 s después de un giro: mide cuánto se pasó y aprende el anticipo.

        Si quedó a más de 6° del rumbo, un giro chico de corrección (una sola vez).
        """
        c = self.cfg
        self.mover(0.0, 0.0)
        if time.time() - self.t_estado < 0.4:
            return
        err = ang_dif(self.rumbo_obj, self.pose[2])
        if self.giro_total and self.giro_total > math.radians(30) and self.correcciones == 0:
            pasado = -self.sentido_giro * math.degrees(err)    # > 0: se pasó
            nuevo = max(3.0, min(35.0, c['anticipo_giro_grados'] + 0.5 * pasado))
            self.get_logger().info(f'Giro de {math.degrees(self.giro_total):.0f}°: me pasé '
                                   f'{pasado:+.1f}°. Anticipo {c["anticipo_giro_grados"]:.1f} '
                                   f'-> {nuevo:.1f}°')
            c['anticipo_giro_grados'] = nuevo
        self.sentido_giro = None
        if abs(err) > math.radians(6.0) and self.correcciones < 1:
            self.correcciones += 1
            self.get_logger().info(f'Corrijo {math.degrees(err):+.0f}° de rumbo')
            self.cambiar('GIRAR')
            return
        siguiente, self.siguiente_giro = self.siguiente_giro, None
        self.correcciones = 0
        self.retrocesos = 0
        self.cambiar(siguiente)

    def tick_retro_giro(self):
        """Retrocede retroceso_giro m (derecho) y vuelve a GIRAR."""
        if self.recorrido() >= self.cfg['retroceso_giro'] or time.time() - self.t_estado > 2.0:
            self.mover(0.0, 0.0)
            self.cambiar('GIRAR')
            return
        self.mover(-self.cfg['vel_lenta'], 0.0)

    def tick_cargar(self):
        if self.carga is None:
            if not self.cargar.server_is_ready():
                return
            self.carga = 'enviada'
            envio = self.cargar.send_goal_async(Cargar.Goal(color=self.busca()))
            envio.add_done_callback(self.on_carga_aceptada)
        elif self.carga in (True, False):
            col = self.busca()
            self.get_logger().info(f'Cubo {col}: ' + ('listo' if self.carga else 'no se pudo'))
            self.carga = None
            self.buscando += 1
            self.cubo_cerca = False
            self.cubo = None
            if self.busca() is None:
                self.get_logger().info('Busqué los tres colores: TERMINADO')
                self.cambiar('TERMINADO')
                return
            self.get_logger().info(f'Ahora busco el cubo {self.busca()}: doy media vuelta')
            self.rumbo_obj = rumbo_objetivo(self.base, self.pose[2], 'atras')
            self.cambiar('GIRAR')

    def on_carga_aceptada(self, envio):
        meta = envio.result()
        if not meta.accepted:
            self.carga = False
            return
        meta.get_result_async().add_done_callback(
            lambda fut: setattr(self, 'carga', bool(fut.result().result.exito)))


def main():
    rclpy.init()
    node = Pasillos()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
