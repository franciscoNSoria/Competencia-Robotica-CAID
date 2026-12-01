"""
Lógica del puente con la ESP32-S3 (firmware/s3_remoto), sin ROS, para poder probarla sola.

La S3 habla por UDP (puerto 4210) con líneas de texto (ver el encabezado de main.c):
  - le mandamos órdenes: "hola", "d <izq> <der>" (% de -100 a 100), "x" (frenar), "cap <pct>",
    "pol <rueda> <1|-1>", "ping <n>";
  - nos manda telemetría "T,..." (~20 por segundo) y estado "S,..." (1 por segundo).

Acá están:
  leer_linea   texto de la S3 -> ('T' | 'S' | 'HOLA' | 'PONG' | 'OTRO', datos)
  Odometria    pose (x, y, rumbo) y velocidades a partir de los encoders y el IMU
  Mezclador    velocidad pedida (m/s, rad/s) -> % de cada lado, con empujón de arranque

Los números de la calibración (pulsos por metro, potencia mínima, empujón, corrección de cada
lado) entran como parámetros: se escriben antes de calibrar y se ajustan después.
"""
import math

PUERTO = 4210
COLS_T = ['ms', 'e_FL', 'e_FR', 'e_RL', 'e_RR', 'r_FL', 'r_FR', 'r_RL', 'r_RR',
          'p_FL', 'p_FR', 'p_RL', 'p_RR', 'son_F', 'son_D', 'son_I', 'ax', 'ay', 'az',
          'gx', 'gy', 'gz', 'yaw', 'yaw_rate', 'temp', 'imu_err']
COLS_S = ['ms', 'rssi', 'cap', 'wd', 'vel_servo', 'imu_ok', 'activos', 'sv_base', 'sv_hombro',
          'sv_codo', 'sv_pinza', 'lmin_base', 'lmax_base', 'lmin_hombro', 'lmax_hombro',
          'lmin_codo', 'lmax_codo', 'lmin_pinza', 'lmax_pinza',
          'pol_FL', 'pol_FR', 'pol_RL', 'pol_RR']
RUEDAS = ('FL', 'FR', 'RL', 'RR')


def leer_linea(linea):
    """Una línea de la S3 -> (tipo, datos). Las T y S vienen como dict de float."""
    linea = linea.strip()
    for tipo, cols in (('T', COLS_T), ('S', COLS_S)):
        if linea.startswith(tipo + ','):
            try:
                valores = [float(v) for v in linea.split(',')[1:]]
            except ValueError:
                return 'OTRO', linea
            if len(valores) < len(cols):
                return 'OTRO', linea
            return tipo, dict(zip(cols, valores))
    if linea.startswith('HOLA'):
        return 'HOLA', linea[4:].strip()
    if linea.startswith('PONG'):
        return 'PONG', linea[4:].strip()
    return 'OTRO', linea


def sonar_a_metros(valor):
    """La S3 manda -1 si el sonar no tuvo eco: para la navegación eso es "nada cerca" (inf)."""
    return math.inf if valor is None or valor < 0 else float(valor)


def ang_norm(a):
    """Ángulo llevado a [-pi, pi)."""
    return (a + math.pi) % (2 * math.pi) - math.pi


class Odometria:
    """
    Pose en el marco 'odom' (arranca en 0, 0, 0 donde se conecta).

    Avance: promedio de los encoders de cada lado (FL+RL e FR+RR) / pulsos_por_metro.
    Rumbo: el yaw del IMU (más confiable que los encoders en un auto de 4 ruedas que patina al
    girar); si el IMU falla (imu_err != 0) o usar_imu=False, la diferencia de los encoders /
    ancho_via. signo_encoder corrige una rueda que cuente al revés; signo_yaw, un IMU montado
    al revés (en ROS el giro antihorario es positivo).
    Si la S3 se reinicia (ms vuelve para atrás) o se ponen los encoders en 0, se toma la lectura
    nueva como referencia sin mover la pose.
    """

    def __init__(self, pulsos_por_metro, ancho_via, usar_imu=True,
                 signo_encoder=(1, 1, 1, 1), signo_yaw=1):
        self.ppm = float(pulsos_por_metro)
        self.ancho = float(ancho_via)
        self.usar_imu = usar_imu
        self.signo = [float(s) for s in signo_encoder]
        self.signo_yaw = float(signo_yaw)
        self.x = self.y = self.th = 0.0
        self.v = self.w = 0.0
        self.prev = None          # (ms, izq, der, yaw_imu) de la lectura anterior
        self.yaw_ref = None       # yaw del IMU que corresponde a th (se sigue en relativo)

    def _lados(self, T):
        e = [T['e_' + r] * s for r, s in zip(RUEDAS, self.signo)]
        return (e[0] + e[2]) / 2.0, (e[1] + e[3]) / 2.0     # izquierda (FL RL), derecha (FR RR)

    def actualizar(self, T):
        """Suma una telemetría T. Devuelve (x, y, th, v, w)."""
        izq, der = self._lados(T)
        imu_ok = self.usar_imu and T.get('imu_err', 1) == 0
        yaw_imu = math.radians(T['yaw']) * self.signo_yaw if imu_ok else None
        if self.prev is None or T['ms'] < self.prev[0]:
            self.prev = (T['ms'], izq, der, yaw_imu)
            self.yaw_ref = None if yaw_imu is None else yaw_imu - self.th
            self.v = self.w = 0.0
            return self.x, self.y, self.th, self.v, self.w
        ms0, izq0, der0, _ = self.prev
        dt = (T['ms'] - ms0) / 1000.0
        d_izq = (izq - izq0) / self.ppm
        d_der = (der - der0) / self.ppm
        if abs(d_izq) > 1.0 or abs(d_der) > 1.0:   # salto imposible en 50 ms: encoders en 0 ("z")
            d_izq = d_der = 0.0
        d = (d_izq + d_der) / 2.0
        if yaw_imu is not None:
            if self.yaw_ref is None:
                self.yaw_ref = yaw_imu - self.th
            th_nuevo = ang_norm(yaw_imu - self.yaw_ref)
        else:
            self.yaw_ref = None
            th_nuevo = ang_norm(self.th + (d_der - d_izq) / self.ancho)
        dth = ang_norm(th_nuevo - self.th)
        medio = self.th + dth / 2.0
        self.x += d * math.cos(medio)
        self.y += d * math.sin(medio)
        self.th = th_nuevo
        if dt > 0:
            self.v, self.w = d / dt, dth / dt
        self.prev = (T['ms'], izq, der, yaw_imu)
        return self.x, self.y, self.th, self.v, self.w


class Mezclador:
    """
    Velocidad pedida (v en m/s, w en rad/s, antihorario +) -> % de potencia (izquierda, derecha).

    Cada lado: v_lado = v -+ w * ancho_via / 2, por su ganancia (corrige un lado más lento), y
    pasa a %:  pct = pwm_min + (tope - pwm_min) * |v_lado| / v_max  (con su signo).
    pwm_min: donde la recta velocidad-potencia corta el 0 (con el robot andando). Arrancar
    cuesta más: si el lado está quieto (su encoder no cuenta) se le da un empujón de
    pwm_arranque durante t_arranque segundos y después baja a lo que corresponde. Si se traba
    andando (quieto t_reintento s seguidos con orden de moverse), otro empujón.
    Pedidos menores que v_muerta = 0.
    Girar en el lugar (v ~ 0, w != 0) cuesta mucho más que avanzar (las ruedas patinan de
    costado): ahí cada lado va con pwm_giro como mínimo (0 = sin mínimo).
    """

    def __init__(self, ancho_via, v_max, pwm_min, pwm_arranque, t_arranque,
                 ganancia_izq=1.0, ganancia_der=1.0, tope=100.0, v_muerta=0.005,
                 t_reintento=0.3, pwm_giro=0.0):
        self.ancho = float(ancho_via)
        self.v_max = float(v_max)
        self.pwm_min = float(pwm_min)
        self.pwm_arranque = float(pwm_arranque)
        self.t_arranque = float(t_arranque)
        self.ganancia = (float(ganancia_izq), float(ganancia_der))
        self.tope = float(tope)
        self.v_muerta = float(v_muerta)
        self.t_reintento = float(t_reintento)
        self.pwm_giro = float(pwm_giro)
        self.empujon_hasta = [None, None]   # hora hasta la que dura el empujón de cada lado
        self.signo_prev = [0, 0]
        self.quieto_desde = [None, None]    # desde cuándo está quieto con orden de moverse

    def a_pct(self, v):
        """m/s de un lado -> % (sin empujón)."""
        if abs(v) < self.v_muerta:
            return 0.0
        frac = min(1.0, abs(v) / self.v_max)
        return math.copysign(min(self.tope, self.pwm_min + (self.tope - self.pwm_min) * frac), v)

    def porcentajes(self, v, w, t, quieto=(True, True)):
        """
        (izq, der) en % para pedir v, w en el instante t (s).

        quieto: si cada lado está detenido ahora (de los encoders), para saber si necesita
        empujón: al arrancar, al cambiar de sentido o si se trabó andando.
        """
        lados = (v - w * self.ancho / 2.0, v + w * self.ancho / 2.0)
        en_el_lugar = abs(v) < self.v_muerta and abs(w) > 0
        salida = []
        for i, vl in enumerate(lados):
            pct = self.a_pct(vl * self.ganancia[i])
            if en_el_lugar and pct and self.pwm_giro > abs(pct):
                pct = math.copysign(min(self.tope, self.pwm_giro), pct)
            signo = (pct > 0) - (pct < 0)
            empujando = self.empujon_hasta[i] is not None and t < self.empujon_hasta[i]
            if signo == 0:
                self.empujon_hasta[i] = self.quieto_desde[i] = None
            elif quieto[i] and (signo != self.signo_prev[i] or self.empujon_hasta[i] is None):
                self.empujon_hasta[i] = t + self.t_arranque     # arranca: empujón
                self.quieto_desde[i] = None
            elif quieto[i] and not empujando:
                if self.quieto_desde[i] is None:
                    self.quieto_desde[i] = t
                elif t - self.quieto_desde[i] >= self.t_reintento:
                    self.empujon_hasta[i] = t + self.t_arranque     # se trabó andando
                    self.quieto_desde[i] = None
            elif not quieto[i]:
                self.quieto_desde[i] = None
            if signo and self.empujon_hasta[i] is not None and t < self.empujon_hasta[i]:
                pct = math.copysign(max(abs(pct), min(self.tope, self.pwm_arranque)), pct)
            self.signo_prev[i] = signo
            salida.append(round(pct))
        return tuple(salida)
