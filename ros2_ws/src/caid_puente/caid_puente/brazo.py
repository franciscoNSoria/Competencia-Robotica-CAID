"""
Brazo: calibración, comandos permitidos y teclado del panel (sin ROS, para probarlo solo).

La calibración es la que guarda el panel remoto (tools/remoto) y la ventana brazo_sliders:
~/caid/config/brazo_calibracion.json = {servo: {'min', 'max', 'reposo'}} en grados.

Comandos de la S3 para los servos (firmware/s3_remoto):
    sv <base|hombro|codo|pinza|all> <grados|off>     sv off     lim <servo> <min> <max>
    vel <grados/s>
"""
import json
import os
import re

SERVOS = ('base', 'hombro', 'codo', 'pinza')          # el orden del firmware (máscara 'activos')
# Los del firmware al arrancar (min, max, reposo), como el panel remoto
DEFECTO = {'base': (0.0, 180.0, 95.0), 'hombro': (10.0, 125.0, 60.0),
           'codo': (80.0, 200.0, 180.0), 'pinza': (100.0, 180.0, 150.0)}
TOPES = {'base': 180.0, 'hombro': 180.0, 'codo': 200.0, 'pinza': 180.0}
CAL_RUTA = '~/caid/config/brazo_calibracion.json'

PULSO_0_US, PULSO_180_US = 500.0, 2500.0           # como el firmware (servos_brazo.h)
ANCHO_MIN = 1.0                                     # un rango de límites mide al menos 1 grado

# Lo único que el puente le reenvía a la S3 desde /robot/brazo: servos, sus límites y su velocidad
_NUM = r'\d{1,3}(?:\.\d+)?'
COMANDO_OK = re.compile(
    r'^(?:sv (?:off|(?:base|hombro|codo|pinza|all) (?:off|' + _NUM + r'))'
    r'|lim (?:base|hombro|codo|pinza) ' + _NUM + ' ' + _NUM +
    r'|vel \d{1,3})$')
COMANDO_LIM = re.compile(r'^lim (base|hombro|codo|pinza) (' + _NUM + ') (' + _NUM + ')$')

# Pad numérico: tecla -> (servo, sentido). Con Bloq Num apagado llegan los otros nombres.
TECLAS = {
    '7': ('pinza', +1), '1': ('pinza', -1),
    '8': ('codo', +1), '2': ('codo', -1),
    '9': ('hombro', +1), '3': ('hombro', -1),
    '6': ('base', +1), '4': ('base', -1),
}
SIN_BLOQ_NUM = {'KP_Home': '7', 'KP_Up': '8', 'KP_Prior': '9', 'KP_Left': '4',
                'KP_Begin': '5', 'KP_Right': '6', 'KP_End': '1', 'KP_Down': '2',
                'KP_Next': '3', 'KP_Insert': '0', 'KP_Delete': '.'}


def limitar(x, lo, hi):
    return max(lo, min(hi, x))


def cargar_cal(ruta=CAL_RUTA):
    """{servo: [min, max, reposo]}; lo que falte o no sirva queda con el valor del firmware."""
    cal = {n: list(v) for n, v in DEFECTO.items()}
    try:
        with open(os.path.expanduser(ruta)) as fh:
            datos = json.load(fh)
    except (OSError, ValueError):
        return cal
    for n in SERVOS:
        d = datos.get(n) if isinstance(datos, dict) else None
        if not isinstance(d, dict):
            continue
        try:
            lo, hi = float(d['min']), float(d['max'])
            reposo = float(d.get('reposo', d.get('centro', (lo + hi) / 2)))
        except (KeyError, TypeError, ValueError):
            continue
        if 0.0 <= lo and hi <= TOPES[n] and hi - lo >= 1.0:
            cal[n] = [lo, hi, limitar(reposo, lo, hi)]
    return cal


def guardar_cal(cal, ruta=CAL_RUTA):
    """Guarda {servo: [min, max, reposo]} con el formato del panel remoto y brazo_sliders."""
    ruta = os.path.expanduser(ruta)
    os.makedirs(os.path.dirname(ruta), exist_ok=True)
    datos = {n: {'min': float(cal[n][0]), 'max': float(cal[n][1]), 'reposo': float(cal[n][2])}
             for n in SERVOS}
    with open(ruta, 'w') as fh:
        json.dump(datos, fh, indent=2)


def rango_valido(nombre, lo, hi):
    return 0.0 <= lo and hi <= TOPES[nombre] and hi - lo >= ANCHO_MIN


def us_de_grados(deg):
    """Ancho de pulso (us) de un ángulo nominal, como el firmware."""
    return PULSO_0_US + (PULSO_180_US - PULSO_0_US) * deg / 180.0


def leer_lim(texto):
    """'lim codo 10 190' -> ('codo', 10.0, 190.0); None si no es un lim."""
    m = COMANDO_LIM.match(texto.strip())
    return (m.group(1), float(m.group(2)), float(m.group(3))) if m else None


def estado_de_S(S):
    """
    Lo que la S3 informa del brazo en su línea S (dict de protocolo.leer_linea) -> dict común.

    {'activos': [bool]*4, 'obj': [grados]*4, 'lim': [(min, max)]*4, 'vel': gr/s, 'ms': ms}
    None si la línea no trae el brazo. obj es adonde va cada servo (no dónde está).
    """
    try:
        mascara = int(S['activos'])
        return {'activos': [bool((mascara >> i) & 1) for i in range(len(SERVOS))],
                'obj': [float(S['sv_' + n]) for n in SERVOS],
                'lim': [(float(S['lmin_' + n]), float(S['lmax_' + n])) for n in SERVOS],
                'vel': float(S.get('vel_servo') or 0.0), 'ms': float(S.get('ms') or 0.0)}
    except (KeyError, TypeError, ValueError):
        return None


def estado_de_puente(e):
    """El 'brazo' de /robot/estado (JSON del puente) -> el mismo dict que estado_de_S."""
    b = (e or {}).get('brazo') or {}
    S = {'activos': b.get('activos'), 'vel_servo': b.get('vel'), 'ms': b.get('ms')}
    for n in SERVOS:
        S['sv_' + n] = (b.get('objetivo') or {}).get(n)
        lo, hi = ((b.get('lim') or {}).get(n) or [None, None])[:2]
        S['lmin_' + n], S['lmax_' + n] = lo, hi
    return estado_de_S(S)


# ---------- movimiento (lo hace la PC: la S3 queda en "vel 0" y va directo a lo que le piden) ----
# suave: rampa con aceleración y frenado; salto: va directo (más fuerza: el servo ve un error
# grande); 'salto +' / 'salto -': salta solo cuando el ángulo sube / baja, en el otro suave.
MODOS = ('suave', 'salto', 'salto +', 'salto -')
MOV_RUTA = '~/caid/config/brazo_movimiento.json'
# Hombro: número más chico = brazo ARRIBA (banco: 1300 us sube, 1700 us baja; docs/guias/
# brazo-medidas.md). 'salto -': sube de un salto (con fuerza) y baja por la rampa, despacio
MOV_DEFECTO = {'base': [60.0, 'suave'], 'hombro': [30.0, 'salto -'],
               'codo': [60.0, 'suave'], 'pinza': [90.0, 'suave']}
VEL_MOV = (5.0, 360.0)        # grados/s


def cargar_mov(ruta=MOV_RUTA):
    """{servo: [grados/s, modo]} guardado por brazo_sliders; lo que falte, MOV_DEFECTO."""
    mov = {n: list(v) for n, v in MOV_DEFECTO.items()}
    try:
        with open(os.path.expanduser(ruta)) as fh:
            datos = json.load(fh)
    except (OSError, ValueError):
        return mov
    for n in SERVOS:
        d = datos.get(n) if isinstance(datos, dict) else None
        try:
            vel = limitar(float(d['vel']), *VEL_MOV)
            modo = d['modo'] if d['modo'] in MODOS else mov[n][1]
        except (KeyError, TypeError, ValueError):
            continue
        mov[n] = [vel, modo]
    return mov


def guardar_mov(mov, ruta=MOV_RUTA):
    ruta = os.path.expanduser(ruta)
    os.makedirs(os.path.dirname(ruta), exist_ok=True)
    with open(ruta, 'w') as fh:
        json.dump({n: {'vel': float(mov[n][0]), 'modo': mov[n][1]} for n in SERVOS}, fh,
                  indent=2)


def salta(modo, pos, objetivo):
    """Decide si este movimiento va directo (salto) o por la rampa."""
    return modo == 'salto' or (modo == 'salto +' and objetivo > pos) \
        or (modo == 'salto -' and objetivo < pos)


def rampa(pos, v, objetivo, vmax, acel, dt):
    """
    Un paso de dt s hacia objetivo: acelera hasta vmax y frena para llegar sin pasarse.

    pos en grados, v en grados/s (con signo). Devuelve (pos, v) nuevos.
    """
    d = objetivo - pos
    if abs(d) <= 0.2 and abs(v) <= acel * dt * 2:
        return objetivo, 0.0
    s = 1.0 if d > 0 else -1.0
    v_obj = s * min(vmax, (2.0 * acel * abs(d)) ** 0.5)     # lo que permite frenar a tiempo
    v += limitar(v_obj - v, -acel * dt, acel * dt)
    nuevo = pos + v * dt
    if (objetivo - nuevo) * s <= 0:                          # llegó (o se pasaría)
        return objetivo, 0.0
    return nuevo, v


def hay_cal(ruta=CAL_RUTA):
    return os.path.exists(os.path.expanduser(ruta))


def comando_valido(texto):
    return bool(COMANDO_OK.match(texto.strip()))


def tecla(keysym, char=''):
    """El dígito del pad ('0'-'9', '.') o la tecla tal cual ('Return', 'plus', ...)."""
    k = SIN_BLOQ_NUM.get(keysym)
    if k:
        return k
    if keysym.startswith('KP_') and len(keysym) == 4 and keysym[3].isdigit():
        return keysym[3]
    if keysym in ('KP_Enter', 'Return'):
        return 'Return'
    if keysym in ('KP_Add', 'plus'):
        return '+'
    if keysym in ('KP_Subtract', 'minus'):
        return '-'
    if char and char.isdigit():
        return char
    return keysym


def mover(angulo, sentido, paso, lo, hi, invertido=False):
    """Ángulo nuevo de un servo al apretar su tecla, dentro de sus límites."""
    return limitar(angulo + (-sentido if invertido else sentido) * paso, lo, hi)
