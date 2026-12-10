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
  VOLVER      (modo, no estado) con un cubo cargado, según el parámetro 'volver':
              'pila'      recorre al revés el camino anotado al ir (pasillos.RutaPila, sin los
                          callejones); si se desfasa, sigue como 'odometria'
              'odometria' en cada intersección, la salida que más lo acerca al inicio
                          (pasillos.elegir_hacia_casa), y entre empatadas la menos usada
              'no'        no vuelve: sigue con el color siguiente (como antes)
              No sigue flechas ni cubos.
  ENTREGAR    a radio_llegada del inicio: frena y deja el cubo (espera espera_entrega s o
              /carga/listo), se pone mirando hacia adentro, toma ese lugar como nuevo inicio
              (corrige la deriva de la odometría) y sale a buscar el color siguiente. Con el
              último -> TERMINADO.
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
from caid_navigation.pasillos import abiertos, ang_dif, ControlPared, cortar_ante_cubo, decidir, \
    DetectorAbertura, direccion_flecha, elegir_hacia_casa, EstimaCubo, LADOS, lateral_cubo, \
    me_pase_de_la_abertura, Mediana, \
    MemoriaCruces, MemoriaPared, paso_de_vuelta_pos, plan_alineacion, rumbo_objetivo, RutaPila, \
    va_a_la_entrada, VotosFlecha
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
from std_msgs.msg import ColorRGBA, Empty, String
from visualization_msgs.msg import Marker, MarkerArray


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
            'cubo_muy_cerca': 0.12,     # m (cámara): último tramo: corta si ve el cubo a menos
            # Frenado ante el cubo por PREDICCIÓN (False = el corte de antes, por la lectura del
            # sonar): dónde está el cubo sale de varias lecturas del sonar + los encoders, y
            # corta cuando lo que falta menos lo que sigue de largo (inercia_cubo * velocidad)
            # llega a objetivo_cubo. Medido 3/12: el sonar quieto marca ~7,5 cm con el cubo
            # tocando; 9 cm quedó sin tocar
            'frenado_predictivo': True,
            'objetivo_cubo': 0.11,      # m (en lo que marcaría el sonar) donde tiene que quedar
            'inercia_cubo': 0.25,       # s: sigue de largo esto por la velocidad al cortar
            'cubo_tope_camara': 0.09,   # m (cámara): con la predicción, corte de seguridad
            'radio_llegada': 0.45,      # m del inicio (odometría): volviendo, llegó
            # Volviendo por la pila: llega cuando pasó la PRIMERA intersección del camino y
            # recorrió (encoders) lo mismo que había de ella al inicio. False = por radio_llegada
            # (se paraba a ~43 cm y a veces en un pasillo vecino)
            'llegada_por_camino': True,
            'inercia_llegada': 0.30,    # s: avanzando, sigue de largo esto por la velocidad
            #                             (medido en 79 paradas: 0,30 s; a 0,2 m/s, 6,5 cm)
            # En ese último tramo (el pasillo de la entrada), si algo ENFRENTE lo frena y le
            # faltan esto o menos m: llegó (es el canasto, justo detrás del inicio). 4/12: se
            # frenaba a 17 cm del inicio con el canasto a 25 cm, lo tomaba por un callejón, daba
            # media vuelta y buscaba el canasto mirando para adentro. 0 = como antes
            'llegada_frente_max': 0.60,
            # Canasto (3 franjas azul-verde-rojo, afuera de la salida): al llegar al inicio lo
            # busca con la cámara, va hasta quedar frente a su centro (mismo frenado que con los
            # cubos), entrega, retrocede lo mismo que avanzó y sale desde el inicio otra vez.
            # Sin canasto a la vista: entrega donde está, como antes. False = como antes
            'entregar_en_canasto': True,
            'objetivo_canasto': 0.10,   # m (en lo que marcaría el sonar) donde quedar frenado
            'canasto_max': 2.5,         # m (cámara): más lejos no se usa
            'canasto_tope_camara': 0.18,  # m (cámara): sin lecturas del sonar, corta acá
            'espera_canasto': 1.0,      # s quieto en el inicio mirando si aparece el canasto
            'vel_canasto': 0.12,        # m/s yendo al canasto
            # 4/12 15:28: con el azul la cámara no vio el canasto y entregó a 36 cm. Si no lo ve
            # pero el sonar marca algo enfrente a esto o menos m, va derecho y frena con el
            # sonar. 0 = como antes (entrega donde está)
            'canasto_por_sonar': 0.60,
            # 4/12: en el último tramo, si la cámara ve el canasto a esto o menos m, ya llegó:
            # va hacia él como con el rojo (centrado, frena, entrega, retrocede). Con el verde
            # frenaba por el sonar a 25 cm, ahí la cámara ya no lo ve entero y entregaba torcido.
            # 0 = como antes. APAGADO (4/12 12:14): arrancaba a 38 cm del inicio dentro del
            # pasillo, iba en diagonal, quedaba a 3 cm y al retroceder quedaba torcido y pegado
            # a la pared: la salida siguiente chocó y desordenó la ida al rojo
            'canasto_llegada': 0.0,
            'espera_entrega': 10.0,     # s quieto dejando el cubo (o hasta /carga/listo)
            # Interruptores (cada cosa nueva se prueba de a una)
            'volver': 'pila',           # 'pila' | 'odometria' | 'no'
            'flecha_bocacalle': True,   # True: en una bocacalle lateral con paso libre adelante,
            #                             la flecha vista se guarda para la intersección siguiente
            # 4/12: ENCENDIDO. Yendo al azul, 3er cruce: ve de lejos la flecha IZQ de la pared del
            # fondo, se abre una bocacalle a la izquierda antes y a veces dobla ahí (11:22, 12:45,
            # 3/12 13:35) -> otro camino y la vuelta se pierde. En ~190 flechas usadas, esas son las
            # ÚNICAS con el frente libre. False = favorito
            # 10/12 (y 4/12 15:28, 4/12 13:01): yendo al azul, pasada la bocacalle roza la pared
            # izquierda (5-7 cm), se tuerce ~60° a la derecha, el sonar derecho ve en diagonal
            # una abertura que no hay y frena 25 cm antes del cruce bueno; sin ninguna salida lo
            # tomaba por fondo sin salida y se volvía. Si frenó por un costado, no hay ninguna
            # salida y adelante quedan esto o más m, no era un cruce: sigue derecho (la flecha
            # vista queda para el cruce de adelante). 0 = como antes
            'abertura_falsa_frente': 0.30,
            'anticipo_suave': False,    # True: el anticipo de giro aprende al 30 % (tope 25°) e
            #                             ignora las mediciones raras (giros que algo bloqueó)
            'rviz': True,               # publicar /nav/pasillos_rviz (RViz: lo que va anotando)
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
            # Después de un giro, si quedó a más de 6° del rumbo, un giro chico de corrección.
            # 4/12: en 14 grabaciones lo EMPEORÓ 71 de 74 veces (6-12° -> 17-32° del otro lado:
            # el giro chico arranca igual de fuerte y frena tarde) y lo tiraba contra la pared.
            # False = no corrige: el control de pared endereza avanzando. True = favorito
            'corregir_giro': True,      # 4/12 13:20: vuelto al favorito (sin corrección se perdió el rojo)
            # Con mucha potencia sigue girando por inercia: corta cuando le faltan estos grados
            'anticipo_giro_grados': 25.0,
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
            'vuelta_cerca_junta': 0.55,  # m: volviendo, cerca de la próxima anotada
            'abertura_clara': 0.75,     # m: ahí, más libre que esto vale sin pared antes
            'avance_extra_cerca': 0.14,  # m: ahí, despacio; con 0 cortaba las esquinas (15-20 cm)
            'retro_abertura_max': 0.40,  # m: volviendo, cuánto retrocede como mucho si se pasó
            'retro_cerrado': 0.35,      # m: solo si ese costado está claramente cerrado
            'radio_junta': 0.5,         # m: volviendo, una parada a menos de esto de una
            #                             intersección anotada se reconoce como esa
            'vuelta_sin_atras': True,   # 4/12: no reconoce una que lo haría dar media vuelta
            #                             (era la del pasillo de al lado; False = favorito)
            'cubo_en_fondo': 12.0,      # s: en un fondo sin salida, cubo visto hace menos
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
        self.create_subscription(String, '/robot/estado', self.on_estado_robot, 10)
        self.create_subscription(Empty, '/carga/listo',
                                 lambda _: setattr(self, 'entrega_ok', True), 10)
        self.create_subscription(String, '/vision/detecciones', self.on_detecciones, 10)
        self.cargar = ActionClient(self, Cargar, '/cargar')

        self.pose = None                  # (x, y, rumbo)
        self.w_medida = 0.0               # velocidad de giro medida (rad/s, de la odometría)
        self.v_medida = 0.0               # velocidad de avance medida (m/s, de los encoders)
        self.odometro = 0.0               # m avanzados (atrás resta), para medir tramos
        self.est_cubo = EstimaCubo()      # dónde está el cubo en el odómetro (frenado)
        self.tramo_final = None           # volviendo: (odómetro al pasar la 1.ª junta, m hasta
        #                                   el inicio); None = todavía faltan intersecciones
        self.perdido = False              # volviendo: la pila no supo qué hacer (mano izquierda)
        self.canasto = None               # (hora, distancia m, error horizontal) del canasto
        self.rumbo_canasto = None         # rumbo (marco odom) hacia el centro del canasto
        self.odo_canasto = None           # odómetro al salir del inicio hacia el canasto
        self.volver_canasto = None        # m a retroceder después de entregar en el canasto
        self.rumbo_salida = None          # rumbo que sostiene al retroceder
        self.base = None                  # rumbo de partida: los pasillos van a base + k*90°
        self.entrada = None               # (x, y) del hueco de entrada
        self.inicio = None                # (x, y) de donde arrancó (se re-toma en cada entrega)
        self.modo = 'BUSCAR'              # BUSCAR el cubo del color actual o VOLVER con él
        self.llevando = None              # color del cubo que lleva
        self.memoria_volver = MemoriaCruces(c['radio_cruce'])
        self.entrega_ok = False           # /carga/listo recibido en ENTREGAR
        self.habilitado = None            # del puente (/robot/estado): None = todavía no sé
        self.t_nodo = time.time()
        self.ruta = RutaPila()            # camino anotado desde el inicio, sin callejones
        self.plan = []                    # decisiones para volver (la pila al revés)
        self.plan_i = 0                   # cuántas ya usó volviendo
        self.desfase = False              # volver:=odometria (sin camino anotado)
        self.juntas = []                  # intersecciones de la ida: ((x, y), k de llegada)
        self.j_idx = -1                   # la próxima que le toca reconocer volviendo
        self.trayecto = []                # (x, y) por donde pasó, para RViz
        self.cruces_viz = []              # (pos, hacia, modo) de cada decisión, para RViz
        self.cubos_viz = []               # (color, pos) donde cargó cada cubo, para RViz
        self.pub_rviz = self.create_publisher(MarkerArray, '/nav/pasillos_rviz', 10)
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
        self.parada_por = 'frente'        # por qué frenó en la intersección: 'frente' o 'lado'
        self.lado_abertura = None         # de qué lado estaba la abertura que lo hizo frenar
        self.retro_hecho = False          # ya retrocedió en esta parada (vuelve a ver la abertura)
        self.conservar_votos = False      # no borrar las flechas al salir de esta intersección
        # Ganancias en vivo: ros2 param set /navegador_pasillos kp_pared 4.0
        self.add_on_set_parameters_callback(self.on_parametros)
        self.rumbo_obj = None
        self.giro_vision = None           # (hora, 'izquierda' | 'derecha', color)
        self.cubo_cerca = False
        self.cubo = None                  # (hora, distancia m, error horizontal) del buscado
        self.cubo_visto = None            # (hora, lado) de la última vez, aunque se haya perdido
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
        if c['rviz']:
            self.create_timer(0.5, self.publicar_rviz)
        self.publicar_estado()

    def on_estado_robot(self, msg):
        """El puente avisa si el robot está habilitado (/robot/arrancar) o frenado."""
        try:
            self.habilitado = bool(json.loads(msg.data).get('habilitado'))
        except ValueError:
            pass

    def on_parametros(self, params):
        """Cambios en vivo de los parámetros numéricos y de los interruptores (True / False)."""
        for p in params:
            numerico = (Parameter.Type.DOUBLE, Parameter.Type.INTEGER, Parameter.Type.BOOL)
            if p.name in self.cfg and p.type_ in numerico:
                self.cfg[p.name] = p.value
                self.get_logger().info(f'{p.name} = {p.value}')
        self.pd.kp, self.pd.kd = self.cfg['kp_pared'], self.cfg['kd_pared']
        self.pd.peligro, self.pd.k_peligro = self.cfg['peligro'], self.cfg['k_peligro']
        return SetParametersResult(successful=True)

    # ---------- entradas ----------

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        if self.pose is not None:     # avance en la dirección en que mira (girando en el lugar ~0)
            self.odometro += (x - self.pose[0]) * math.cos(th) + (y - self.pose[1]) * math.sin(th)
        self.pose = (x, y, th)
        self.w_medida = msg.twist.twist.angular.z
        self.v_medida = msg.twist.twist.linear.x
        if not self.trayecto or math.dist(self.trayecto[-1], self.pose[:2]) > 0.04:
            self.trayecto.append(self.pose[:2])
            del self.trayecto[:-5000]

    def on_sonar(self, lado, valor):
        self.son[lado].agregar(valor)
        if lado == 'frente' and (self.estado in ('ACERCAR', 'FINAL') or (
                self.estado == 'IR_CANASTO' and self.alineado_canasto())):
            self.est_cubo.agregar(time.time(), self.odometro, valor)
        if self.estado == 'AVANZAR' and lado != 'frente' and self.frenar_en is None \
                and self.recorrido() >= self.cfg['salir_interseccion']:
            cerca = self.cerca_de_junta()
            if self.abertura.actualizar(lado, self.son[lado].valor(), cerca,
                                        self.cfg['abertura_clara']):
                extra = self.cfg['avance_extra_cerca'] if cerca else self.cfg['avance_extra']
                self.frenar_en = self.recorrido() + extra
                self.lado_abertura = lado
                self.get_logger().info(f'Se abrió la {lado}: freno en {extra * 100:.0f} cm')

    def cerca_de_junta(self):
        """Volviendo por el camino anotado y a menos de vuelta_cerca_junta m de la próxima."""
        if self.modo != 'VOLVER' or self.cfg['volver'] != 'pila' or self.pose is None \
                or not 0 <= self.j_idx < len(self.juntas):
            return False
        return math.dist(self.pose[:2], self.juntas[self.j_idx][0]) \
            <= self.cfg['vuelta_cerca_junta']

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
        k = d.get('canasto')
        if k and k.get('distancia') is not None and k['distancia'] <= self.cfg['canasto_max']:
            self.canasto = (ahora, k['distancia'], k['error'])
            if self.pose is not None:
                # rumbo hacia su centro: el que tiene ahora menos el ángulo en la imagen
                ang = math.atan(k['error'] * self.cfg['ancho_imagen'] / self.cfg['fx'])
                self.rumbo_canasto = self.pose[2] - ang
        for f in (d.get('flechas', []) if self.modo == 'BUSCAR' else []):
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
            if self.modo == 'BUSCAR':
                self.cubo_visto = (ahora, 'derecha' if err > 0 else 'izquierda')
            self.cubo_cerca = c['distancia'] < self.cfg['cubo_cerca']
            if ahora - self.t_log_cubo > 2.0 and self.modo == 'BUSCAR' \
                    and self.estado not in ('CARGAR', 'FINAL', 'ENTREGAR'):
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
            self.est_cubo.borrar()        # lo de otro cubo u otro pasillo no sirve
        if estado == 'IR_CANASTO':
            self.est_cubo.borrar()
        if estado in ('DESPLAZAR', 'RETROCEDER', 'RETRO_GIRO', 'RETRO_ABERTURA'):
            self.desde = self.pose[:2]
        if estado == 'AVANZAR':
            self.lado_abertura = None
            self.retro_hecho = False
            self.cubo_ignorado = False
            self.desde = self.pose[:2]
            self.frenar_en = None
            self.abertura.reiniciar()
            if self.conservar_votos:      # bocacalle pasada derecho: flecha de más adelante
                self.conservar_votos = False
            else:
                self.votos.borrar()       # las flechas cuentan desde acá hasta la próxima
        self.publicar_estado()

    def marcador(self, tipo, ns, ident, color, escala, pos, z=0.05, **kw):
        m = Marker()
        m.header.frame_id = 'odom'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, ident, tipo, Marker.ADD
        m.pose.orientation.w = 1.0
        if pos is not None:
            m.pose.position.x = float(pos[0])
            m.pose.position.y = float(pos[1])
            m.pose.position.z = float(z)
        m.scale.x, m.scale.y, m.scale.z = (float(v) for v in escala)
        m.color = ColorRGBA(r=float(color[0]), g=float(color[1]), b=float(color[2]),
                            a=float(color[3]) if len(color) > 3 else 1.0)
        for k, v in kw.items():
            setattr(m, k, v)
        return m

    def publicar_rviz(self):
        """Lo que va anotando el robot, para RViz (marco 'odom'): /nav/pasillos_rviz."""
        if self.pose is None:
            return
        from geometry_msgs.msg import Point
        borrar = Marker()
        borrar.action = Marker.DELETEALL
        ms = [borrar]
        pts = lambda lista: [Point(x=float(p[0]), y=float(p[1]), z=0.02) for p in lista]  # noqa
        colores = {'rojo': (1.0, 0.1, 0.1), 'verde': (0.1, 0.9, 0.1), 'azul': (0.2, 0.3, 1.0)}
        if self.trayecto:                                   # por dónde pasó (gris)
            ms.append(self.marcador(Marker.LINE_STRIP, 'trayecto', 0, (0.7, 0.7, 0.7, 0.8),
                                    (0.012, 0, 0), None, points=pts(self.trayecto)))
        if self.inicio:                                     # inicio y entrada
            ms.append(self.marcador(Marker.CUBE, 'inicio', 0, (0.0, 0.8, 0.2),
                                    (0.18, 0.18, 0.04), self.inicio))
            ms.append(self.marcador(Marker.TEXT_VIEW_FACING, 'inicio', 1, (1, 1, 1),
                                    (0, 0, 0.1), self.inicio, z=0.25, text='INICIO'))
        if self.entrada:
            ms.append(self.marcador(Marker.CUBE, 'inicio', 2, (1.0, 0.5, 0.0),
                                    (0.1, 0.25, 0.04), self.entrada))
        camino = [self.inicio] if self.inicio else []         # el camino bueno (verde)
        camino += [pos for _, pos in self.ruta.pasos]
        camino.append(self.pose[:2])
        ms.append(self.marcador(Marker.LINE_STRIP, 'camino_bueno', 0, (0.1, 1.0, 0.2, 0.9),
                                (0.03, 0, 0), None, points=pts(camino)))
        for i, (pos, hacia, modo) in enumerate(self.cruces_viz):   # cada decisión
            color = ((1.0, 0.1, 0.1) if hacia == 'atras' else (0.0, 0.9, 0.9) if modo == 'VOLVER'
                     else (1.0, 0.85, 0.0) if hacia != 'frente' else (0.3, 0.5, 1.0))
            ms.append(self.marcador(Marker.SPHERE, 'cruces', i, color, (0.1, 0.1, 0.1), pos))
            ms.append(self.marcador(Marker.TEXT_VIEW_FACING, 'cruces_texto', i, (1, 1, 1),
                                    (0, 0, 0.09), pos, z=0.2, text=hacia.upper()))
        for i, (color, pos) in enumerate(self.cubos_viz):          # cubos cargados
            ms.append(self.marcador(Marker.CUBE, 'cubos', i, colores.get(color, (1, 1, 1)),
                                    (0.06, 0.06, 0.06), pos, z=0.05))
        x, y, th = self.pose                                       # el robot y su estado
        flecha = self.marcador(Marker.ARROW, 'robot', 0, (1.0, 1.0, 1.0), (0.3, 0.06, 0.06),
                               (x, y), z=0.08)
        flecha.pose.orientation.z, flecha.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
        ms.append(flecha)
        lleva = f' llevando {self.llevando}' if self.llevando else ''
        texto = (f'{self.modo} {self.busca() or "-"}{lleva} | {self.estado}\n'
                 f'ruta: {self.ruta.texto()}')
        if self.modo == 'VOLVER':
            texto += f'\nvolviendo: {self.plan_i}/{len(self.plan)}' + (
                ' (por odometría)' if self.desfase else '')
        ms.append(self.marcador(Marker.TEXT_VIEW_FACING, 'estado', 0, (1.0, 1.0, 0.6),
                                (0, 0, 0.12), (x, y), z=0.5, text=texto))
        self.pub_rviz.publish(MarkerArray(markers=ms))

    def publicar_estado(self):
        d = {'estado': self.estado, 'busca': self.busca(), 'decision': self.ultima,
             'navegador': 'pasillos', 'modo': self.modo, 'llevando': self.llevando}
        self.pub_estado.publish(String(data=json.dumps(d)))

    # ---------- máquina de estados ----------

    def tick(self):
        e = self.estado
        if self.modo == 'VOLVER' and self.inicio and self.pose \
                and e in ('AVANZAR', 'INTERSECCION') and self.canasto_al_llegar():
            self.mover(0.0, 0.0)
            self.get_logger().info(f'Último tramo: veo el canasto a {self.canasto[1]:.2f} m: '
                                   f'llegué, voy a dejar el cubo {self.llevando}')
            self.odo_canasto = self.odometro
            self.volver_canasto = None
            self.cambiar('IR_CANASTO')
            return
        if self.modo == 'VOLVER' and self.inicio and self.pose \
                and e in ('AVANZAR', 'INTERSECCION') and self.llegue():
            self.mover(0.0, 0.0)
            self.volver_canasto = None
            if self.cfg['entregar_en_canasto']:
                self.get_logger().info(f'Llegué al inicio con el cubo {self.llevando}: '
                                       'busco el canasto')
                self.cambiar('BUSCAR_CANASTO')
            else:
                self.entregar_aca()
            return
        if e != 'ESPERA' and self.habilitado is False:
            return                      # robot frenado (/robot/parar): pausa, no decide ni aprende
        if e == 'ESPERA':
            # Espera el /robot/arrancar: el inicio, el rumbo de referencia y la entrada se fijan
            # ACÁ y no al lanzar, porque entre una cosa y otra se acomoda el robot a mano (si no
            # se fijaban con el robot mal puesto y toda la corrida quedaba corrida)
            # (si no llega nunca el estado del puente, p. ej. sin puente, sigue a los 6 s)
            listo = self.habilitado is True or (
                self.habilitado is None and time.time() - self.t_nodo > 6.0)
            if listo and self.pose is not None and all(s.lleno() for s in self.son.values()):
                self.base = self.rumbo_obj = rumbo_objetivo(self.pose[2], self.pose[2], 'frente')
                x, y, th = self.pose
                self.inicio = (x, y)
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
        elif e == 'ENTREGAR':
            self.tick_entregar()
        elif e == 'ASENTAR':
            self.tick_asentar()
        elif e == 'RETRO_GIRO':
            self.tick_retro_giro()
        elif e == 'RETRO_ABERTURA':
            self.tick_retro_abertura()
        elif e == 'FINAL':
            self.tick_final()
        elif e == 'BUSCAR_CANASTO':
            self.tick_buscar_canasto()
        elif e == 'IR_CANASTO':
            self.tick_ir_canasto()
        elif e == 'SALIR_CANASTO':
            self.tick_salir_canasto()
        elif e == 'CARGAR':
            self.mover(0.0, 0.0)
            self.tick_cargar()
        else:
            self.mover(0.0, 0.0)

    def entregar_aca(self):
        self.mover(0.0, 0.0)
        self.entrega_ok = False
        self.get_logger().warn(f'Llegué al inicio: dejo el cubo {self.llevando}. Para seguir: '
                               'ros2 topic pub --once /carga/listo std_msgs/msg/Empty '
                               f"(o solo en {self.cfg['espera_entrega']:.0f} s)")
        self.cambiar('ENTREGAR')

    def canasto_visto(self, vigencia=0.5):
        return self.canasto is not None and time.time() - self.canasto[0] <= vigencia

    def alineado_canasto(self, tolerancia_grados=10.0):
        """Mirando al canasto (para que el sonar de adelante lo mida a él y no a otra cosa)."""
        return self.rumbo_canasto is not None and self.pose is not None and \
            abs(ang_dif(self.rumbo_canasto, self.pose[2])) < math.radians(tolerancia_grados)

    def canasto_al_llegar(self):
        """Volviendo, en el último tramo del camino: la cámara ve el canasto cerca."""
        c = self.cfg
        return c['canasto_llegada'] > 0 and c['entregar_en_canasto'] \
            and c['llegada_por_camino'] and c['volver'] == 'pila' and not self.desfase \
            and not self.perdido and self.tramo_final is not None \
            and self.canasto_visto() and self.canasto[1] <= c['canasto_llegada']

    def tick_buscar_canasto(self):
        """Quieto en el inicio hasta espera_canasto s: si ve el canasto va; si no, como antes."""
        self.mover(0.0, 0.0)
        if self.canasto_visto():
            self.get_logger().info(f'Veo el canasto a {self.canasto[1]:.2f} m: voy a dejar el '
                                   f'cubo {self.llevando}')
            self.odo_canasto = self.odometro
            self.cambiar('IR_CANASTO')
        elif time.time() - self.t_estado >= self.cfg['espera_canasto']:
            frente = self.dist('frente')
            if frente <= self.cfg['canasto_por_sonar']:
                # la cámara no lo ve (¿el brazo la tapa?) pero hay algo enfrente: es el canasto,
                # va derecho y frena con el sonar como con los cubos
                self.get_logger().info(f'No veo el canasto pero hay algo enfrente a '
                                       f'{frente * 100:.0f} cm: voy derecho hasta él')
                self.rumbo_canasto = self.pose[2]
                self.odo_canasto = self.odometro
                self.cambiar('IR_CANASTO')
                return
            self.get_logger().info('No veo el canasto: entrego acá')
            self.entregar_aca()

    def tick_ir_canasto(self):
        """
        Hacia el centro del canasto, frenando como con los cubos; después ENTREGAR.

        El rumbo al centro sale de la cámara (se sigue corrigiendo mientras lo ve; de muy cerca
        se sale de la imagen y sigue con el último). Si está muy girado, primero gira quieto.
        Corta por la predicción (sonar + encoders), o el sonar casi encima, o la cámara.
        """
        c = self.cfg
        ahora = time.time()
        frente = self.dist('frente')
        falta = self.est_cubo.falta(ahora, self.odometro)
        visto = self.canasto_visto()
        if falta is not None:
            cortar = cortar_ante_cubo(falta, self.v_medida, c['objetivo_canasto'],
                                      c['inercia_cubo'])
        else:
            cortar = visto and self.canasto[1] < c['canasto_tope_camara']
        cortar = cortar or frente < c['frente_cubo']
        if cortar or ahora - self.t_estado > 15.0:
            self.mover(0.0, 0.0)
            self.volver_canasto = max(0.0, self.odometro - self.odo_canasto)
            self.rumbo_salida = self.pose[2]
            como = f'faltaban {falta * 100:.0f} cm' if falta is not None else 'por la cámara'
            self.get_logger().info(f'Frente al canasto ({como}, sonar {frente * 100:.0f} cm, '
                                   f'avancé {self.volver_canasto * 100:.0f} cm)')
            self.entregar_aca()
            return
        if self.rumbo_canasto is None:
            self.mover(0.0, 0.0)
            return
        err = ang_dif(self.rumbo_canasto, self.pose[2])
        w = limitar(self.w_rumbo(self.rumbo_canasto), 0.8)
        if abs(err) > math.radians(25):
            self.mover(0.0, math.copysign(max(abs(w), 0.3), w))     # gira quieto hacia él
            return
        if self.dist('izquierda') < c['lado_min_s']:      # nunca contra una pared
            w = min(w, -0.4)
        elif self.dist('derecha') < c['lado_min_s']:
            w = max(w, 0.4)
        self.mover(c['vel_canasto'], w)

    def tick_salir_canasto(self):
        """Marcha atrás derecho lo que avanzó hasta el canasto: vuelve al inicio y sigue."""
        c = self.cfg
        hecho = self.odo_canasto + self.volver_canasto - self.odometro    # m retrocedidos
        if hecho >= self.volver_canasto - c['inercia_llegada'] * abs(self.v_medida) \
                or time.time() - self.t_estado > 10.0:
            self.mover(0.0, 0.0)
            self.get_logger().info(f'Retrocedí {hecho * 100:.0f} cm: estoy en el inicio')
            self.volver_canasto = None
            self.salir_del_inicio()
            return
        # w gira el cuerpo igual yendo para atrás: sostiene el rumbo con que llegó
        self.mover(-c['vel_lenta'], limitar(self.w_rumbo(self.rumbo_salida), 0.5))

    def llegue(self):
        """
        Volviendo: decide si llegó al inicio.

        Por la pila (llegada_por_camino): cuando ya pasó la primera intersección del camino y
        recorrió lo que había de ella al inicio (menos lo que sigue de largo al frenar). Las
        coordenadas solo se usan en ese último tramo recto (corto: la deriva no pesa), así que
        no "llega" pasando cerca por un pasillo vecino. Si la pila se perdió, por radio_llegada.
        """
        c = self.cfg
        if c['llegada_por_camino'] and c['volver'] == 'pila' and not self.desfase \
                and not self.perdido:
            if self.tramo_final is None:
                return False                  # faltan intersecciones del camino
            ref, largo = self.tramo_final
            falta = largo - (self.odometro - ref)
            if self.estado == 'INTERSECCION' and self.parada_por == 'frente' \
                    and falta <= c['llegada_frente_max']:
                self.get_logger().info(f'Algo enfrente a {self.dist("frente") * 100:.0f} cm y '
                                       f'faltaban {max(falta, 0) * 100:.0f} cm al inicio: '
                                       'llegué (el canasto está acá)')
                return True
            return falta <= c['inercia_llegada'] * max(self.v_medida, 0.0)
        return math.dist(self.pose[:2], self.inicio) < c['radio_llegada']

    def tick_avanzar(self):
        c = self.cfg
        frente = self.dist('frente')
        if self.cubo_a_la_vista():
            self.get_logger().info(f'Voy hacia el cubo {self.busca()} '
                                   f'({self.cubo[1]:.2f} m)')
            self.cambiar('ACERCAR')
            return
        if self.modo == 'BUSCAR' and self.entrada and self.recorrido() > 0.10 and va_a_la_entrada(
                self.pose[:2], self.pose[2], self.entrada, c['barrera_entrada']):
            self.mover(0.0, 0.0)
            self.get_logger().info('Llego a la entrada: no salgo, doy media vuelta')
            self.ruta.registrar('atras', 0, self.pose[:2])
            self.rumbo_obj = rumbo_objetivo(self.base, self.pose[2], 'atras')
            self.cambiar('GIRAR')
            return
        if frente < c['parar_frente'] + c['distancia_frenado'] or frente < c['frenar_ya']:
            self.mover(0.0, 0.0)
            self.parada_por = 'frente'
            self.cambiar('INTERSECCION')
            return
        if self.frenar_en is not None and self.recorrido() >= self.frenar_en:
            self.mover(0.0, 0.0)
            self.parada_por = 'lado'
            self.cambiar('INTERSECCION')
            return
        # Cerca de la pared de enfrente, más despacio: frena en menos distancia
        lento = frente <= c['zona_lenta'] or self.cerca_de_junta()
        v = c['vel_lenta'] if lento else c['vel_lineal']
        self.mover(self.velocidad(v), self.w_pasillo())

    def cubo_a_la_vista(self, limite=None):
        """Cubo buscado visto hace menos de perder_cubo s y más cerca que limite (cubo_ver)."""
        limite = self.cfg['cubo_ver'] if limite is None else limite
        return (self.modo == 'BUSCAR' and not self.cubo_ignorado and self.cubo is not None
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
        falta = self.est_cubo.falta(time.time(), self.odometro) \
            if c['frenado_predictivo'] else None
        if falta is not None:
            # dónde está el cubo lo saben el sonar (de más lejos) y los encoders: corta según lo
            # que falta menos lo que va a seguir de largo. Cámara y sonar: solo de seguridad
            cortar = cortar_ante_cubo(falta, self.v_medida, c['objetivo_cubo'],
                                      c['inercia_cubo']) \
                or frente < c['frente_cubo'] \
                or (visto and self.cubo[1] < c['cubo_tope_camara'])
            como = f'predicción: faltaban {falta * 100:.0f} cm a {self.v_medida:.2f} m/s, '
        else:   # sin lecturas del sonar de más lejos: como antes
            muy_cerca = visto and self.cubo[1] < c['cubo_muy_cerca']  # por si el sonar no lo ve
            cortar = frente < c['frente_cubo'] + c['frenado_cubo'] or muy_cerca
            como = ''
        if cortar or time.time() - self.t_estado > 10.0:
            self.mover(0.0, 0.0)
            centro = (f', cámara {self.cubo[1] * 100:.0f} cm, corrido {self.cubo[2] * 100:+.0f} % '
                      'del ancho') if visto else ''
            self.get_logger().info(f'Cubo {self.busca()} enfrente ({como}sonar '
                                   f'{frente * 100:.0f} cm{centro}): lo cargo')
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
        if self.modo == 'VOLVER':
            if me_pase_de_la_abertura(self.parada_por, self.lado_abertura, dist,
                                      c['retro_cerrado'], self.retro_hecho):
                self.retro_hecho = True
                self.get_logger().info(
                    f'Me pasé de la abertura de la {self.lado_abertura} (ahora '
                    f'{dist[self.lado_abertura]:.2f} m): retrocedo hasta verla')
                self.cambiar('RETRO_ABERTURA')
                return
            self.decidir_volver(dist, paso)
            return
        if not any(paso.values()) and self.cubo_visto \
                and time.time() - self.cubo_visto[0] <= c['cubo_en_fondo']:
            lado = self.cubo_visto[1]
            self.cubo_visto = None
            self.get_logger().info(f'Fondo sin salida y vi el cubo {self.busca()} hace poco: '
                                   f'retrocedo y giro a la {lado} a buscarlo')
            self.rumbo_obj = rumbo_objetivo(self.base, self.pose[2], lado)
            self.cambiar('RETRO_GIRO')      # atrás un poco: el cubo queda cerca, no lo roza
            return
        falsa = c['abertura_falsa_frente']
        if not any(paso.values()) and self.parada_por == 'lado' \
                and falsa > 0 and dist['frente'] >= falsa:
            self.get_logger().info(
                f'Frené por la {self.lado_abertura} pero no hay salida (frente '
                f"{dist['frente']:.2f} izq {dist['izquierda']:.2f} der {dist['derecha']:.2f} m): "
                'era una abertura falsa, sigo derecho hasta el cruce')
            self.conservar_votos = True     # la flecha que vio es del cruce de adelante
            self.rumbo_obj = rumbo_objetivo(self.base, self.pose[2], 'frente')
            self.cambiar('AVANZAR')
            return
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
        if vista and c['flecha_bocacalle'] and self.parada_por == 'lado' and paso['frente']:
            # Frenó por una bocacalle lateral con paso libre adelante: la flecha que vio es de la
            # pared del fondo, o sea de la intersección de más adelante. No se usa ni se borra.
            self.get_logger().info('Bocacalle lateral: la flecha es de más adelante, la guardo')
            self.conservar_votos = True
            vista = None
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
        k_ll = round(ang_dif(self.pose[2], self.base) / (math.pi / 2)) % 4
        self.ruta.registrar(hacia, sum(1 for lado in LADOS if paso[lado]), pos, k_ll)
        self.cruces_viz.append((pos, hacia, 'BUSCAR'))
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
        if not self.conservar_votos:      # (bocacalle: la flecha queda para la de más adelante)
            self.votos.borrar()
        self.ultima = hacia
        self.get_logger().info(
            f"Intersección: frente {dist['frente']:.2f} izq {dist['izquierda']:.2f} "
            f"der {dist['derecha']:.2f} m -> {hacia.upper()} ({motivo})  [ruta: "
            f'{self.ruta.texto()}]')
        self.rumbo_obj = rumbo_objetivo(self.base, self.pose[2], hacia)
        self.cambiar('AVANZAR' if hacia == 'frente' else 'GIRAR')

    def decidir_volver(self, dist, paso):
        """Con un cubo: por el camino anotado al revés, o la salida que más acerca al inicio."""
        pos = self.pose[:2]
        if self.cfg['volver'] == 'pila' and not self.desfase:
            k_act = round(ang_dif(self.pose[2], self.base) / (math.pi / 2)) % 4
            hacia, idx, conocida = paso_de_vuelta_pos(
                self.juntas, self.j_idx, pos, k_act, paso, self.cfg['radio_junta'],
                self.cfg['vuelta_sin_atras'])
            if hacia is not None:
                if conocida:
                    self.perdido = False      # reconoció el camino: vuelve la llegada exacta
                if idx < 0 <= self.j_idx and self.tramo_final is None:
                    # pasó la primera intersección del camino: de acá al inicio hay lo mismo
                    # que había a la ida (encoders, tramo recto)
                    largo = math.dist(self.juntas[0][0], self.inicio)
                    self.tramo_final = (self.odometro, largo)
                    self.get_logger().info(f'Última intersección del camino: el inicio está a '
                                           f'{largo * 100:.0f} cm')
                self.j_idx = idx
                self.plan_i = len(self.juntas) - 1 - idx
                donde = ('intersección por el orden del camino' if conocida == 'orden'
                         else 'reconozco la intersección' if conocida
                         else 'parada ajena al camino')
                self.get_logger().info(
                    f'Volviendo ({donde}, {self.plan_i}/{len(self.juntas)}): '
                    f"frente {dist['frente']:.2f} izq {dist['izquierda']:.2f} der "
                    f"{dist['derecha']:.2f} m -> {hacia.upper()}")
                self.cruces_viz.append((pos, hacia, 'VOLVER'))
                self.ultima = hacia
                self.rumbo_obj = rumbo_objetivo(self.base, self.pose[2], hacia)
                self.cambiar('AVANZAR' if hacia == 'frente' else 'GIRAR')
                return
        rumbos = {lado: rumbo_objetivo(self.base, self.pose[2], lado) for lado in LADOS}

        def k_de(lado):         # también 'atras' (callejón sin salida)
            rumbo = rumbos[lado] if lado in rumbos else \
                rumbo_objetivo(self.base, self.pose[2], lado)
            return round(ang_dif(rumbo, self.base) / (math.pi / 2)) % 4
        veces = {lado: self.memoria_volver.veces(pos, k_de(lado)) for lado in LADOS}
        if self.cfg['volver'] == 'pila':
            # perdido o sin camino anotado: mano IZQUIERDA (la ida fue con la derecha, así que
            # recorre el mismo contorno al revés: llega a la entrada sin importar dónde está)
            hacia = decidir(paso, None, 'izquierda', dist, self.cfg['lejos'], veces)
            metodo = 'mano izquierda'
            self.perdido = True               # ya no sabe dónde está en el camino: radio_llegada
        else:
            hacia = elegir_hacia_casa(paso, rumbos, pos, self.inicio, veces)
            metodo = 'odometría'
        self.memoria_volver.registrar(pos, k_de(hacia))
        self.cruces_viz.append((pos, hacia, 'VOLVER'))
        falta = math.dist(pos, self.inicio)
        self.ultima = hacia
        self.get_logger().info(
            f"Volviendo ({metodo}, faltan {falta:.1f} m): frente {dist['frente']:.2f} izq "
            f"{dist['izquierda']:.2f} der {dist['derecha']:.2f} m -> {hacia.upper()}")
        self.rumbo_obj = rumbo_objetivo(self.base, self.pose[2], hacia)
        self.cambiar('AVANZAR' if hacia == 'frente' else 'GIRAR')

    def tick_entregar(self):
        """Quieto dejando el cubo; después se pone mirando hacia adentro y sigue con el próximo."""
        c = self.cfg
        self.mover(0.0, 0.0)
        espera = c['espera_entrega']          # <= 0: solo con /carga/listo
        if not self.entrega_ok and (espera <= 0 or time.time() - self.t_estado < espera):
            return
        self.get_logger().info(f'Cubo {self.llevando} entregado')
        self.llevando = None
        self.modo = 'BUSCAR'
        self.buscando += 1
        self.cubo = None
        self.cubo_cerca = False
        self.votos.borrar()
        self.memoria = MemoriaCruces(c['radio_cruce'])
        self.ruta = RutaPila()                # empieza un camino nuevo
        self.plan, self.plan_i, self.desfase = [], 0, False
        self.juntas, self.j_idx = [], -1
        self.cruces_viz = []
        if self.busca() is None:
            self.get_logger().info('Entregué los tres cubos: MISIÓN COMPLETA')
            self.cambiar('TERMINADO')
            return
        if self.volver_canasto is not None:
            self.odo_canasto = self.odometro - self.volver_canasto   # para medir lo retrocedido
            self.cambiar('SALIR_CANASTO')
            return
        self.salir_del_inicio()

    def salir_del_inicio(self):
        c = self.cfg
        # El inicio se vuelve a tomar donde está: corrige la deriva de la odometría
        self.inicio = self.pose[:2]
        self.entrada = (self.inicio[0] - c['entrada_atras'] * math.cos(self.base),
                        self.inicio[1] - c['entrada_atras'] * math.sin(self.base))
        self.get_logger().info(f'Salgo a buscar el cubo {self.busca()}')
        self.rumbo_obj = self.base               # mirando hacia adentro del laberinto
        self.despues_giro = 'AVANZAR'
        self.cambiar('GIRAR')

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
            if c['anticipo_suave']:
                # Corrige despacio (30 %) y descarta lo raro: el error mide con mucho ruido
                nuevo = c['anticipo_giro_grados']
                if abs(pasado) < 25.0:
                    nuevo = max(8.0, min(25.0, nuevo + 0.3 * pasado))
            else:
                nuevo = max(3.0, min(35.0, c['anticipo_giro_grados'] + 0.5 * pasado))
            self.get_logger().info(f'Giro de {math.degrees(self.giro_total):.0f}°: me pasé '
                                   f'{pasado:+.1f}°. Anticipo {c["anticipo_giro_grados"]:.1f} '
                                   f'-> {nuevo:.1f}°')
            c['anticipo_giro_grados'] = nuevo
        self.sentido_giro = None
        if c['corregir_giro'] and abs(err) > math.radians(6.0) and self.correcciones < 1:
            self.correcciones += 1
            self.get_logger().info(f'Corrijo {math.degrees(err):+.0f}° de rumbo')
            self.cambiar('GIRAR')
            return
        siguiente, self.siguiente_giro = self.siguiente_giro, None
        self.correcciones = 0
        self.retrocesos = 0
        self.cambiar(siguiente)

    def tick_retro_abertura(self):
        """Volviendo: atrás despacio hasta ver otra vez la abertura que pasó (con tope)."""
        c = self.cfg
        lado = self.lado_abertura
        abierta = self.dist(lado) >= c['umbral_pared']
        if abierta or self.recorrido() >= c['retro_abertura_max'] \
                or time.time() - self.t_estado > 6.0:
            self.mover(0.0, 0.0)
            self.get_logger().info(
                f'Retrocedí {self.recorrido() * 100:.0f} cm: la {lado} '
                + ('se ve abierta otra vez' if abierta else 'sigue cerrada'))
            self.parada_por = 'lado'
            self.cambiar('INTERSECCION')
            return
        self.mover(-c['vel_lenta'], 0.0)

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
            self.cubo_cerca = False
            self.cubo = None
            self.cubos_viz.append((col, self.pose[:2]))
            if self.cfg['volver'] == 'no':
                self.buscando += 1
                if self.busca() is None:
                    self.get_logger().info('Busqué los tres colores: TERMINADO')
                    self.cambiar('TERMINADO')
                    return
                self.get_logger().info(f'Ahora busco el cubo {self.busca()}: doy media vuelta')
                self.rumbo_obj = rumbo_objetivo(self.base, self.pose[2], 'atras')
                self.cambiar('GIRAR')
                return
            self.llevando = col
            self.modo = 'VOLVER'
            self.memoria_volver = MemoriaCruces(self.cfg['radio_cruce'])
            self.plan, self.plan_i = self.ruta.para_volver(), 0
            self.juntas = self.ruta.juntas()
            self.j_idx = len(self.juntas) - 1
            self.desfase = self.cfg['volver'] != 'pila'
            self.perdido = False
            # sin intersecciones en el camino: el cubo estaba en el primer pasillo, derecho
            self.tramo_final = None if self.juntas else (
                self.odometro, math.dist(self.pose[:2], self.inicio))
            self.get_logger().info(f'Camino anotado al cubo {col}: {self.ruta.texto()}')
            como = self.cfg['volver']
            self.get_logger().info(
                f'Vuelvo al inicio con el cubo {col} ({como}): doy media vuelta')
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
