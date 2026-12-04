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

    def actualizar(self, lado, distancia, cerca=False, abierto=0.9):
        """
        Suma una lectura de un costado. Devuelve True la vez que se confirma la abertura.

        cerca: el robot está cerca de una intersección que ya sabe que va a encontrar (volviendo
        por el camino anotado). Ahí una abertura claramente libre (más de 'abierto' m) vale
        aunque antes no haya visto pared: con la pared algo lejos (más del umbral) la abertura
        no se detectaría nunca.
        """
        if distancia < self.umbral:
            self.hubo_pared[lado] = True
            self.libres[lado] = 0
            return False
        if not self.hubo_pared[lado] and not (cerca and distancia >= abierto):
            self.libres[lado] = 0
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


def elegir_hacia_casa(paso, rumbos, pos, casa, veces=None):
    """
    Volviendo al inicio: la salida libre que más apunta hacia 'casa'.

    paso: {lado: bool}. rumbos: {lado: rumbo absoluto (rad) si sale por ese lado}. pos y casa:
    (x, y) de la odometría. veces: {lado: cuántas veces ya salió por ahí VOLVIENDO} (Trémaux):
    primero la menos usada; así no se mete dos veces en el mismo callejón. Sin ninguna libre:
    'atras'.
    """
    libres = [lado for lado in ('derecha', 'frente', 'izquierda') if paso.get(lado)]
    if not libres:
        return 'atras'
    vx, vy = casa[0] - pos[0], casa[1] - pos[1]
    norma = math.hypot(vx, vy) or 1.0

    def clave(lado):
        hacia = (math.cos(rumbos[lado]) * vx + math.sin(rumbos[lado]) * vy) / norma
        return ((veces or {}).get(lado, 0), -hacia)
    return min(libres, key=clave)


ANGULO = {'frente': 0, 'derecha': 90, 'atras': 180, 'izquierda': 270}
NOMBRE = {v: k for k, v in ANGULO.items()}
INVERSO = {'izquierda': 'derecha', 'derecha': 'izquierda', 'frente': 'frente', 'atras': 'atras'}


class RutaPila:
    """
    Camino de la entrada al cubo, anotado como una pila de decisiones y SIN los callejones.

    En cada intersección con algo que decidir se anota hacia dónde salió: 'frente' (S),
    'derecha' (R), 'izquierda' (L) o 'atras' (B: callejón sin salida, media vuelta). Cada vez
    que quedan tres seguidas x, B, y, se reemplazan por una sola cuyo giro es la suma de los
    ángulos (S 0°, R 90°, B 180°, L 270°; módulo 360): "doblé a la izquierda, entré a un
    callejón, volví y seguí derecho" (L B S) queda como un solo giro a la derecha. Al final
    la pila es el camino directo, y volver es recorrerla al revés cambiando izquierda por
    derecha. No usa coordenadas: la deriva de la odometría no la afecta.
    """

    def __init__(self):
        self.pasos = []               # [(hacia, (x, y))]
        self.llegadas = {}            # (x, y) -> rumbo (k*90°) con que llegó a esa intersección

    def registrar(self, hacia, opciones, pos, k_llegada=None):
        """
        Anota una decisión. opciones: salidas libres en esa intersección (frente / izq / der).

        Una intersección en la que solo se podía seguir derecho no se anota (no hay nada que
        decidir). Devuelve True si se anotó.
        """
        if opciones <= 1 and hacia == 'frente':
            return False
        punto = (float(pos[0]), float(pos[1]))
        self.pasos.append((hacia, punto))
        if k_llegada is not None:
            self.llegadas[punto] = int(k_llegada)
        self._simplificar()
        return True

    def juntas(self):
        """Las intersecciones del camino directo, en orden de ida: [((x, y), k de llegada)]."""
        return [(pos, self.llegadas.get(pos)) for _, pos in self.pasos]

    def _simplificar(self):
        p = self.pasos
        while len(p) >= 3 and p[-2][0] == 'atras':
            a, c = p[-3], p[-1]
            suma = (ANGULO[a[0]] + 180 + ANGULO[c[0]]) % 360
            p[-3:] = [(NOMBRE[suma], a[1])]

    def para_volver(self):
        """Las decisiones para volver: la pila al revés y con izquierda y derecha cambiadas."""
        return [INVERSO[hacia] for hacia, _ in reversed(self.pasos)]

    def texto(self):
        """La pila escrita corto: IZQ DER FRENTE ..."""
        corto = {'izquierda': 'IZQ', 'derecha': 'DER', 'frente': 'FRENTE', 'atras': 'ATRAS'}
        return ' '.join(corto[h] for h, _ in self.pasos) or '(vacía)'


def paso_de_vuelta(plan, i, paso):
    """
    Qué hacer en una intersección volviendo por 'plan' (ya al revés y cambiado).

    Devuelve (hacia, consumio) o (None, False) si el camino se desfasó (la decisión que toca
    no tiene paso libre y tampoco se puede seguir derecho, o no hay más decisiones): hay que
    dejar la pila y usar otro método. Si el lado que toca es pared pero el frente está libre,
    es una bocacalle ajena al camino: sigue derecho sin consumir el paso.
    Las intersecciones donde solo se puede seguir derecho no consumen nada, igual que al ir.
    """
    libres = [lado for lado in ('izquierda', 'frente', 'derecha') if paso.get(lado)]
    if not libres:
        return None, False
    if libres == ['frente']:
        return 'frente', False
    esperado = plan[i] if i < len(plan) else None
    if esperado in ('izquierda', 'derecha', 'frente') and paso.get(esperado):
        return esperado, True
    if esperado is not None and paso.get('frente'):
        return 'frente', False      # bocacalle ajena: sigo derecho, no gasto el paso
    return None, False


def paso_de_vuelta_pos(juntas, idx, pos, k_actual, paso, radio, sin_atras=False):
    """
    Volviendo: qué hacer en una parada, reconociendo DÓNDE está en el camino de ida.

    juntas: [((x, y), k de llegada)] en orden de ida; idx: la próxima a recorrer (de atrás para
    adelante). Busca, entre las que faltan (idx, idx-1, ...), la anotada más cercana a pos, a
    menos de 'radio' m. Si hay una, sale por donde había llegado (su k + 2, o sea mirando
    hacia el inicio). k_actual: rumbo actual en múltiplos de 90° (+ es izquierda).
    Devuelve (hacia, nuevo_idx, reconocida). Si no reconoce ninguna: sigue derecho si se puede,
    la única salida si hay una sola; en una T, la salida que pide la próxima del camino si está
    libre (reconocida = 'orden'); y si no, (None, idx, False): que elija otro método.
    sin_atras: no reconoce una intersección por la que tendría que salir dando media vuelta
    (va en el mismo sentido que a la ida: es la del pasillo de al lado, detrás de una pared).
    """
    libres = [lado for lado in ('izquierda', 'frente', 'derecha') if paso.get(lado)]
    mejor, mejor_d = None, radio
    for j in range(min(idx, len(juntas) - 1), -1, -1):
        (x, y), k = juntas[j]
        d = math.hypot(pos[0] - x, pos[1] - y)
        if sin_atras and k is not None and (k + 2 - k_actual) % 4 == 2:
            continue
        if k is not None and d <= mejor_d:
            mejor, mejor_d = j, d
    if mejor is not None:
        salida = (juntas[mejor][1] + 2 - k_actual) % 4
        hacia = ('frente', 'izquierda', 'atras', 'derecha')[salida]
        if hacia != 'atras' and not paso.get(hacia):
            # la salida que toca es pared: no coincide con lo anotado. Derecho si se puede;
            # si no, que decida otro método (no se gira por una salida que no es la del camino)
            return ('frente', idx, False) if paso.get('frente') else (None, idx, False)
        return hacia, mejor - 1, True
    if not libres:
        return 'atras', idx, False
    if paso.get('frente'):
        return 'frente', idx, False
    if len(libres) == 1:
        return libres[0], idx, False
    # Una T (sin frente, dos salidas) que no se reconoció por posición: si la salida que pide
    # la próxima intersección del camino está libre, se confía en el ORDEN del camino.
    if 0 <= idx < len(juntas) and juntas[idx][1] is not None:
        hacia = ('frente', 'izquierda', 'atras', 'derecha')[(juntas[idx][1] + 2 - k_actual) % 4]
        if hacia != 'atras' and paso.get(hacia):
            return hacia, idx - 1, 'orden'
    return None, idx, False


class EstimaCubo:
    """
    Dónde está el cubo, medido en el odómetro (m recorridos hacia adelante, de los encoders).

    Cada lectura nueva del sonar frontal entre 'minimo' y 'maximo' da una estimación
    odómetro + lectura; con varias se toma la mediana. Así una lectura atrasada o rara (el
    sonar actualiza cada ~150 ms y de muy cerca devuelve basura) no cambia dónde corta, y
    entre lecturas lo que falta baja con los encoders, que se leen 20 veces por segundo.
    """

    def __init__(self, minimo=0.15, maximo=0.45, vigencia=3.0):
        self.minimo, self.maximo, self.vigencia = minimo, maximo, vigencia
        self.muestras = []            # (hora, odómetro + lectura)

    def borrar(self):
        self.muestras = []

    def agregar(self, t, odometro, lectura):
        if self.minimo <= lectura <= self.maximo:
            self.muestras.append((t, odometro + lectura))
            del self.muestras[:-15]

    def falta(self, t, odometro, minimo_muestras=2):
        """Devuelve los m (unidades del sonar) que faltan hasta el cubo, o None si no sabe."""
        vals = sorted(p for h, p in self.muestras if t - h <= self.vigencia)
        if len(vals) < minimo_muestras:
            return None
        return vals[len(vals) // 2] - odometro


def cortar_ante_cubo(falta, v, objetivo, inercia):
    """
    Decide si hay que cortar ya para quedar a 'objetivo' (unidades del sonar) del cubo.

    Después de cortar sigue de largo ~inercia * v (medido: 0,15-0,33 s, mediana 0,25 s).
    """
    return falta - inercia * max(v, 0.0) <= objetivo


def me_pase_de_la_abertura(parada_por, lado, dist, umbral, ya_retrocedi):
    """
    Volviendo: decide si el robot se pasó de la abertura que lo hizo frenar.

    Frenó por una abertura a un costado (parada_por 'lado', del lado 'lado'), pero cuando va a
    decidir ese costado ya es pared otra vez: la abertura era angosta y la pasó al frenar. Hay
    que retroceder hasta verla (una sola vez por parada: ya_retrocedi).
    """
    return (parada_por == 'lado' and lado in ('izquierda', 'derecha') and not ya_retrocedi
            and dist.get(lado, math.inf) < umbral)
