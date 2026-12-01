"""
Lógica del navegador por pasillos (sin ROS, para poder probarla sola).

El laberinto de la competencia no es una grilla: son segmentos rectos de largo variable. En
lugar de contar celdas, el robot avanza por el pasillo y reacciona a lo que miden los sonares:
  - DetectorAbertura: un costado que tenía pared y deja de tenerla (se abrió una bocacalle).
  - decidir(): en una intersección, para dónde seguir (flecha de la cámara o regla de la mano).
  - rumbo_objetivo(): los pasillos son rectos y en ángulo recto: los rumbos válidos son el de
    partida + k * 90°. Girar a esos rumbos (y no "90° desde donde estoy") evita que los errores
    de cada giro se acumulen.
"""
from collections import deque
import math

LADOS = ('frente', 'izquierda', 'derecha')
CUARTO = math.pi / 2


def ang_dif(a, b):
    """Devuelve a - b llevado a [-pi, pi)."""
    return (a - b + math.pi) % (2 * math.pi) - math.pi


def rumbo_objetivo(base, rumbo, giro):
    """
    Rumbo al que hay que girar, siempre base + k*90°.

    k es el múltiplo más cercano al rumbo actual más el giro pedido ('izquierda' +1,
    'derecha' -1, 'atras' +2, 'frente' 0).
    """
    k = round(ang_dif(rumbo, base) / CUARTO)
    k += {'izquierda': 1, 'derecha': -1, 'atras': 2, 'frente': 0}[giro]
    return (base + k * CUARTO + math.pi) % (2 * math.pi) - math.pi


def abiertos(dist, umbral):
    """{lado: True si hay paso} con las distancias (m) de los sonares."""
    return {lado: dist[lado] > umbral for lado in LADOS}


def decidir(paso, giro_vision=None, mano='derecha', dist=None, lejos=3.5, veces=None):
    """
    Para dónde seguir en una intersección: 'frente', 'izquierda', 'derecha' o 'atras'.

    paso: {lado: bool}. giro_vision: 'izquierda' / 'derecha' de una flecha del color que se
    busca (si ese lado tiene paso, manda). Si no, la regla de la mano: con 'derecha', la
    primera abertura de la derecha, si no adelante, si no a la izquierda. Sin ninguna: media
    vuelta.
    dist: {lado: m}. Un lado libre sin pared visible (más de 'lejos' o sin eco) suele ser
    AFUERA del laberinto: se prefieren los que tienen una pared al fondo, y esos quedan para
    cuando no hay otro.
    veces: {lado: cuántas veces ya salió por ese lado de esta intersección} (Trémaux): primero
    la salida menos usada; así no da vueltas en círculo y termina recorriendo todo.
    """
    if giro_vision in ('izquierda', 'derecha', 'frente') and paso.get(giro_vision):
        return giro_vision
    otra = 'izquierda' if mano == 'derecha' else 'derecha'
    orden = (mano, 'frente', otra)
    libres = [lado for lado in orden if paso.get(lado)]
    if not libres:
        return 'atras'

    def clave(lado):
        usada = (veces or {}).get(lado, 0)
        afuera = dist is not None and dist.get(lado, math.inf) > lejos
        return (usada, afuera, orden.index(lado))
    return min(libres, key=clave)


class DetectorAbertura:
    """
    Detecta que un costado se abrió: pasó de pared (< umbral) a libre (> umbral).

    Para no confundirse con un eco perdido, el costado tiene que dar libre 'confirmar' lecturas
    seguidas, y antes tiene que haber tenido pared. reiniciar() al salir de una intersección:
    lo que había al costado ahí no cuenta.
    """

    def __init__(self, umbral, confirmar=3):
        self.umbral = umbral
        self.confirmar = confirmar
        self.reiniciar()

    def reiniciar(self):
        self.hubo_pared = {'izquierda': False, 'derecha': False}
        self.libres = {'izquierda': 0, 'derecha': 0}

    def actualizar(self, lado, distancia):
        """Suma una lectura de un costado. Devuelve True la vez que se confirma la abertura."""
        if distancia < self.umbral:
            self.hubo_pared[lado] = True
            self.libres[lado] = 0
            return False
        if not self.hubo_pared[lado]:
            return False
        self.libres[lado] += 1
        if self.libres[lado] == self.confirmar:
            return True
        return False


class Mediana:
    """Mediana de las últimas n lecturas de un sonar (descarta un eco suelto)."""

    def __init__(self, n=3):
        self.datos = deque(maxlen=n)

    def agregar(self, valor):
        self.datos.append(valor)

    def valor(self):
        if not self.datos:
            return math.inf
        return sorted(self.datos)[len(self.datos) // 2]

    def lleno(self):
        return len(self.datos) == self.datos.maxlen


def direccion_flecha(angulo, cono=30.0):
    """
    Ángulo de la flecha en la imagen (0 = derecha, 90 = arriba) -> hacia dónde indica.

    'frente' si apunta hacia arriba (a menos de 'cono' grados de 90°: seguir derecho),
    'derecha' / 'izquierda' según el lado, None si apunta hacia abajo (no se usa).
    """
    a = (angulo + 180.0) % 360.0 - 180.0
    if abs(a - 90.0) <= cono:
        return 'frente'
    if abs(a + 90.0) <= cono:
        return None
    return 'derecha' if math.cos(math.radians(a)) >= 0 else 'izquierda'


class VotosFlecha:
    """
    Direcciones de las flechas del color buscado que la cámara ve cerca, cuadro por cuadro.

    En una intersección vale la mayoría de lo visto en los últimos 'ventana' segundos: así no
    hace falta que la visión ya la haya "fijado" (pasaba que decidía antes de que la fijara).
    """

    def __init__(self, ventana=2.0, minimo=3):
        self.ventana = ventana
        self.minimo = minimo
        self.votos = deque()          # (hora, dirección)

    def agregar(self, t, direccion):
        self.votos.append((t, direccion))
        while self.votos and t - self.votos[0][0] > self.ventana:
            self.votos.popleft()

    def mayoria(self, t):
        """La dirección más votada si hay al menos 'minimo' votos recientes y no hay empate."""
        cuenta = self.conteo(t)
        if sum(cuenta.values()) < self.minimo:
            return None
        orden = sorted(cuenta.items(), key=lambda kv: -kv[1])
        if orden[0][1] == orden[1][1]:
            return None
        return orden[0][0]

    def conteo(self, t):
        """{dirección: votos recientes}, para decidir y para el log."""
        recientes = [d for h, d in self.votos if t - h <= self.ventana]
        return {d: recientes.count(d) for d in ('izquierda', 'frente', 'derecha')}

    def borrar(self):
        self.votos.clear()


def va_a_la_entrada(pos, rumbo, entrada, radio=1.0, cono=0.7):
    """
    Indica si salir desde pos con ese rumbo lleva de vuelta a la entrada del laberinto.

    entrada: (x, y) del hueco de entrada (detrás de donde arrancó). Cuenta solo cerca de ella
    (a menos de 'radio' m) y si el rumbo apunta hacia ella (coseno del ángulo > 'cono').
    """
    dx, dy = entrada[0] - pos[0], entrada[1] - pos[1]
    d = math.hypot(dx, dy)
    if d > radio:
        return False
    if d < 1e-6:
        return True
    return (math.cos(rumbo) * dx + math.sin(rumbo) * dy) / d > cono


class MemoriaCruces:
    """
    Intersecciones ya visitadas y por qué salida se dejó cada una (método de Trémaux).

    Una intersección es un punto de la odometría: dos visitas a menos de 'radio' m son la
    misma. Las salidas se guardan como rumbo absoluto k (base + k*90°, k de 0 a 3), así no
    importa desde dónde se llegue.
    """

    def __init__(self, radio=0.35):
        self.radio = radio
        self.cruces = []              # [((x, y), {k: veces})]

    def _buscar(self, pos):
        for punto, salidas in self.cruces:
            if math.dist(punto, pos) < self.radio:
                return salidas
        return None

    def veces(self, pos, k):
        salidas = self._buscar(pos)
        return salidas.get(k % 4, 0) if salidas else 0

    def registrar(self, pos, k):
        salidas = self._buscar(pos)
        if salidas is None:
            salidas = {}
            self.cruces.append((tuple(pos), salidas))
        salidas[k % 4] = salidas.get(k % 4, 0) + 1


class ControlPared:
    """
    Control PD de la distancia a las paredes con los sonares de los costados.

    Devuelve la velocidad de giro w (rad/s, antihorario +) para mantenerse lejos de las paredes:
      - dos paredes: error = (izq - der) / 2 -> centrado entre las dos;
      - una sola:    error = distancia a esa pared vs 'nominal' (la de ir centrado), así no se
                     pega aunque del otro lado se abra una bocacalle;
      - ninguna:     0 (queda solo el rumbo del IMU).
    Error > 0 = el robot está más cerca de la pared derecha: girar a la izquierda (w > 0).
    P corrige la distancia; D (derivada del error filtrado) mide qué tan rápido se acerca a la
    pared, o sea qué tan torcido va, y frena la corrección antes de pasarse. Sin I: el error
    cambia todo el tiempo (pasillos, bocacalles) y un integral acumularía error viejo.
    Peligro: un costado a menos de 'peligro' m suma un giro fuerte para alejarse, siempre.
    """

    def __init__(self, kp, kd, nominal, umbral, peligro=0.12, k_peligro=6.0, alfa=0.4,
                 d_max=0.3):
        self.kp, self.kd = kp, kd
        self.nominal, self.umbral = nominal, umbral
        self.peligro, self.k_peligro = peligro, k_peligro
        self.alfa, self.d_max = alfa, d_max
        self.reiniciar()

    def reiniciar(self):
        self.filtrado = None
        self.modo = None

    def error(self, izq, der):
        """(error lateral en m, modo): 'dos', 'izq', 'der' o 'ninguna'."""
        hay_izq, hay_der = izq < self.umbral, der < self.umbral
        if hay_izq and hay_der:
            return (izq - der) / 2.0, 'dos'
        if hay_izq:
            return izq - self.nominal, 'izq'
        if hay_der:
            return self.nominal - der, 'der'
        return 0.0, 'ninguna'

    def calcular(self, izq, der, dt):
        """Velocidad de giro (rad/s) para las distancias izq / der (m) de este ciclo."""
        e, modo = self.error(izq, der)
        if modo != self.modo or self.filtrado is None or dt <= 0:
            self.filtrado, self.modo, de = e, modo, 0.0     # cambió de paredes: sin salto en D
        else:
            nuevo = self.alfa * e + (1 - self.alfa) * self.filtrado
            de = max(-self.d_max, min(self.d_max, (nuevo - self.filtrado) / dt))
            self.filtrado = nuevo
        w = self.kp * e + self.kd * de
        if izq < self.peligro:
            w -= self.k_peligro * (self.peligro - izq)     # pegado a la izquierda: a la derecha
        if der < self.peligro:
            w += self.k_peligro * (self.peligro - der)     # pegado a la derecha: a la izquierda
        return w


def lateral_cubo(err, dist, fx, ancho_imagen=640, centro=0.5):
    """
    Cuánto está corrido el cubo al costado del robot (m, izquierda +, como en ROS).

    err: posición horizontal del cubo en la imagen menos 'centro' (fracción del ancho; > 0 =
    a la derecha). dist: distancia al cubo (m). Por semejanza de triángulos:
    corrimiento = (píxeles desde el centro) / fx * distancia.
    """
    px = (err + centro - 0.5) * ancho_imagen
    return -px / fx * dist


class MemoriaPared:
    """
    Última distancia buena a una pared lateral, para cuando el sonar pierde el eco.

    Con el robot un poco torcido, el eco rebota en ángulo y no vuelve: el sonar marca "sin
    pared" justo cuando está más cerca. Si hubo pared a menos de 'umbral' hace menos de
    'retencion' s, se sigue usando esa distancia (la bocacalle real la detecta igual
    DetectorAbertura, que pide varias lecturas seguidas).
    """

    def __init__(self, umbral, retencion=0.5):
        self.umbral = umbral
        self.retencion = retencion
        self.ultima = None            # (hora, distancia)

    def borrar(self):
        """Olvidar la pared (después de girar ya no es la misma)."""
        self.ultima = None

    def filtrar(self, t, distancia):
        if distancia < self.umbral:
            self.ultima = (t, distancia)
            return distancia
        if self.ultima and t - self.ultima[0] <= self.retencion:
            return self.ultima[1]
        return distancia


def plan_alineacion(lateral, lugar, avance=0.25, ang_max=math.radians(35)):
    """
    Maniobra en S para quedar con el cubo enfrente sin dejar el rumbo del pasillo.

    lateral: cuánto está corrido el cubo (m, izquierda +). lugar: cuánto puede avanzar antes
    de quedar demasiado cerca (m). Gira un ángulo chico hacia el cubo, avanza en diagonal y
    vuelve a enderezarse. Devuelve ('s', ángulo con signo en rad, distancia a recorrer en m) o
    ('atras',) si no hay lugar para hacerla con un ángulo de hasta ang_max (primero retroceder).
    """
    largo = min(avance, lugar)
    if largo <= 0.05:
        return ('atras',)
    ang = math.atan2(abs(lateral), largo)
    if ang > ang_max:
        return ('atras',)
    return ('s', math.copysign(ang, lateral), math.hypot(lateral, largo))
