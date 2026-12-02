"""Pruebas del modelo del robot: que el xacro se expanda y que el árbol de piezas sea el esperado."""
import math
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from ament_index_python.packages import get_package_share_directory

XACRO = Path(get_package_share_directory('caid_description')) / 'urdf' / 'caid_bot.urdf.xacro'

ENLACES_BASE = {
    'base_footprint', 'base_link',
    'wheel_fl_link', 'wheel_fr_link', 'wheel_rl_link', 'wheel_rr_link',
    'us_front', 'us_left', 'us_right',
    'camera_pan_link', 'camera_link', 'camera_optical_frame',
}
ENLACES_BRAZO = {
    'arm_base_link', 'arm_turret_link', 'arm_upper_link', 'arm_forearm_link',
    'arm_claw_a_link', 'arm_claw_b_link', 'gripper_tcp',
}



def expandir(*argumentos):
    """Corre xacro sobre el modelo y devuelve el URDF (texto)."""
    r = subprocess.run(['xacro', str(XACRO), *argumentos], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    return r.stdout


def leer(urdf):
    """Devuelve (raíz del XML, nombres de los links, {hijo: padre})."""
    raiz = ET.fromstring(urdf.encode())
    enlaces = {l.get('name') for l in raiz.findall('link')}
    padres = {}
    for j in raiz.findall('joint'):
        hijo = j.find('child').get('link')
        assert hijo not in padres, f'{hijo} tiene dos padres'
        padres[hijo] = j.find('parent').get('link')
    return raiz, enlaces, padres



def test_arbol_completo():
    _, enlaces, padres = leer(expandir())
    assert enlaces == ENLACES_BASE | ENLACES_BRAZO
    assert enlaces - set(padres) == {'base_footprint'}   # una sola raíz


def test_sin_brazo():
    _, enlaces, _ = leer(expandir('arm:=none'))
    assert enlaces == ENLACES_BASE


def test_brazo_fijo_no_tiene_articulaciones_moviles():
    raiz, _, _ = leer(expandir('arm:=fixed'))
    for j in raiz.findall('joint'):
        if j.find('child').get('link') in ENLACES_BRAZO:
            assert j.get('type') == 'fixed', j.get('name')


def test_articulaciones_moviles():
    raiz, _, _ = leer(expandir())
    tipos = {j.get('name'): j.get('type') for j in raiz.findall('joint')}
    for rueda in ('wheel_fl_joint', 'wheel_fr_joint', 'wheel_rl_joint', 'wheel_rr_joint'):
        assert tipos[rueda] == 'continuous'
    for nombre in ('camera_pan_joint', 'arm_yaw_joint', 'arm_shoulder_joint', 'arm_elbow_joint',
                   'arm_claw_a_joint', 'arm_claw_b_joint'):
        assert tipos[nombre] == 'revolute', nombre
    assert 'arm_wrist_joint' not in tipos        # el brazo v5 no tiene muñeca ni paralelogramo
    garra_b = [j for j in raiz.findall('joint') if j.get('name') == 'arm_claw_b_joint'][0]
    assert garra_b.find('mimic').get('joint') == 'arm_claw_a_joint'
    assert float(garra_b.find('mimic').get('multiplier')) == -1


def test_limites_del_brazo():
    """Cero = reposo. Base: +-100° (Fusion: reposo -180°, topes -280° y -80°). El resto sale del CAD v5."""
    raiz, _, _ = leer(expandir())
    esperado = {'arm_yaw_joint': (-100, 100), 'arm_shoulder_joint': (-85, 80), 'arm_elbow_joint': (-130, 50),
                'arm_claw_a_joint': (0, 85), 'arm_claw_b_joint': (-85, 0)}
    for j in raiz.findall('joint'):
        if j.get('name') in esperado:
            lim = j.find('limit')
            assert (math.degrees(float(lim.get('lower'))), math.degrees(float(lim.get('upper')))) == \
                   pytest.approx(esperado[j.get('name')]), j.get('name')


# ---- cinemática directa mínima, para comprobar hacia dónde apunta el brazo ----
def _rot(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _eje(eje, q):
    x, y, z = np.array(eje) / np.linalg.norm(eje)
    c, s = math.cos(q), math.sin(q)
    k = 1 - c
    m = np.eye(4)
    m[:3, :3] = [[c + x * x * k, x * y * k - z * s, x * z * k + y * s],
                 [y * x * k + z * s, c + y * y * k, y * z * k - x * s],
                 [z * x * k - y * s, z * y * k + x * s, c + z * z * k]]
    return m


def posicion(link, angulos=None):
    """Posición (x adelante, y izquierda, z arriba) de un link en base_link, con las articulaciones en `angulos` (rad)."""
    raiz, _, _ = leer(expandir())
    por_hijo = {j.find('child').get('link'): j for j in raiz.findall('joint')}

    def mundo(nombre):
        if nombre == 'base_link':
            return np.eye(4)
        j = por_hijo[nombre]
        o = j.find('origin')
        m = np.eye(4)
        m[:3, :3] = _rot([float(v) for v in o.get('rpy').split()])
        m[:3, 3] = [float(v) for v in o.get('xyz').split()]
        m = mundo(j.find('parent').get('link')) @ m
        if j.get('type') != 'fixed' and j.get('name') in (angulos or {}):
            m = m @ _eje([float(v) for v in j.find('axis').get('xyz').split()], angulos[j.get('name')])
        return m
    return mundo(link)[:3, 3]


def test_reposo_el_brazo_mira_al_frente():
    """Con todos los ángulos en 0 la pinza apunta hacia adelante y centrada (en Fusion eso es la base en -180°)."""
    base = posicion('arm_turret_link')
    punta = posicion('gripper_tcp')
    assert punta[0] - base[0] > 0.12            # la punta está bastante más adelante que el eje de giro
    assert abs(punta[1] - base[1]) < 0.02       # y casi sin desvío lateral


def test_signos_de_los_angulos():
    base = posicion('arm_turret_link')
    reposo = posicion('gripper_tcp')
    izq = posicion('gripper_tcp', {'arm_yaw_joint': math.radians(90)})
    der = posicion('gripper_tcp', {'arm_yaw_joint': math.radians(-90)})
    assert izq[1] - base[1] > 0.10 and der[1] - base[1] < -0.10     # base + = izquierda
    assert posicion('gripper_tcp', {'arm_elbow_joint': math.radians(30)})[2] < reposo[2] - 0.05   # codo + = el antebrazo baja
    assert posicion('arm_forearm_link', {'arm_shoulder_joint': math.radians(30)})[0] > \
        posicion('arm_forearm_link')[0] + 0.02                       # hombro + = se inclina hacia adelante


def test_check_urdf(tmp_path):
    archivo = tmp_path / 'caid_bot.urdf'
    archivo.write_text(expandir())
    r = subprocess.run(['check_urdf', str(archivo)], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr