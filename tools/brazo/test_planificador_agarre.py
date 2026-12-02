"""Pruebas del planificador de agarre (sin simulador): cinemática, apuntado y el plan completo."""
import math
import random
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from planificador_agarre import DEG, Brazo   # noqa: E402


@pytest.fixture(scope='module')
def brazo():
    return Brazo()


def test_reposo_coincide_con_el_modelo(brazo):
    """En reposo la punta está a ~143 mm del eje y a 138,6 mm sobre la placa de arriba (el modelo URDF da lo mismo)."""
    r, z, inc = brazo.punta(0.0, 0.0)
    assert r == pytest.approx(143.4, abs=0.5) and z == pytest.approx(138.6, abs=0.5) and inc == 0


def test_ik_ida_y_vuelta(brazo):
    random.seed(0)
    for _ in range(500):
        h = random.uniform(*brazo.lim['hombro'])
        c = random.uniform(*brazo.lim['codo'])
        r, z, _ = brazo.punta(h, c)
        assert any(abs(a - h) < 1e-6 and abs(b - c) < 1e-6 for a, b in brazo.ik_plano(r, z))


def test_las_soluciones_respetan_los_limites(brazo):
    for r in range(60, 260, 10):
        for z in (10, 18, 40):
            for h, c in brazo.ik_plano(r, z):
                assert brazo.dentro(h, c)


def test_alcance_a_la_altura_del_cubo(brazo):
    lo, hi, inc_lo, inc_hi = brazo.alcance(z=18.0)
    assert 60 < lo < 90 and 190 < hi < 215       # llega de ~70 a ~200 mm del eje
    assert inc_lo > inc_hi > 15                   # cuanto más lejos, más horizontal (pero siempre inclinada hacia abajo)


def test_apuntar_y_llegar_al_cubo(brazo):
    """El giro de la base más hombro y codo ponen la punta sobre el cubo (con el corrimiento lateral de la punta)."""
    random.seed(1)
    for _ in range(200):
        dist, lat = random.uniform(100, 190), random.uniform(-60, 60)
        x, y = brazo.eje_x + dist, brazo.eje_y + lat
        plan = brazo.plan_agarre(x, y, avance_mm=0.0)
        if not plan['ok']:
            continue
        p = plan['agarre']
        px, py, pz = brazo.punta_mundo(p['base'], p['hombro'], p['codo'])
        assert math.hypot(px - x, py - y) < 0.5 and pz == pytest.approx(18.0, abs=0.5)


def test_el_signo_del_giro(brazo):
    izq = brazo.plan_agarre(brazo.eje_x + 150, brazo.eje_y + 50)
    der = brazo.plan_agarre(brazo.eje_x + 150, brazo.eje_y - 50)
    assert izq['yaw'] > 0 > der['yaw']


def test_fuera_de_alcance(brazo):
    lejos = brazo.plan_agarre(brazo.eje_x + 260, brazo.eje_y)
    assert not lejos['ok'] and 'no llega' in lejos['motivo']
    atras = brazo.plan_agarre(brazo.eje_x - 150, brazo.eje_y)
    assert not atras['ok'] and 'giro' in atras['motivo']


def test_apertura_de_la_pinza(brazo):
    assert brazo.apertura_punta_mm(0.0) == pytest.approx(3.0, abs=0.5)
    for ancho in (20, 35, 50, 80):
        assert brazo.apertura_punta_mm(brazo.abertura_para(ancho)) == pytest.approx(ancho, abs=0.2)
    plan = brazo.plan_agarre(brazo.eje_x + 150, brazo.eje_y)
    assert plan['agarre']['garra'] > plan['cierre']['garra'] > 0          # abre más que el cubo y cierra apretando


def test_distancia_de_la_camara_al_eje():
    from planificador_agarre import DESFASE_CAMARA_EJE_MM, distancia_cubo_al_eje_mm
    assert distancia_cubo_al_eje_mm(0.10) == pytest.approx(100 + DESFASE_CAMARA_EJE_MM)
    assert 85 < DESFASE_CAMARA_EJE_MM < 100          # de las fotos de perfil del robot real (03 escenas: 103, 82 y 91)


def test_las_poses_reales_de_las_fotos_estan_dentro_del_modelo(brazo):
    """Los ángulos medidos en las fotos de perfil del robot real están dentro de los límites y la punta llega a la altura del cubo."""
    import pose_desde_foto as pf
    for nombre, escena in pf.ESCENAS.items():
        h, c, r, z, inc = pf.pose(brazo, escena)
        assert brazo.dentro(h, c), nombre
        assert 175 < r < 210 and 0 < z < 25, nombre
