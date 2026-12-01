"""Pruebas de protocolo.py: lectura de la telemetría, odometría y mezcla de potencia."""
import math

from caid_puente.protocolo import COLS_T, leer_linea, Mezclador, Odometria, sonar_a_metros
import pytest


def _T(ms, e=(0, 0, 0, 0), r=(0, 0, 0, 0), yaw=0.0, imu_err=0, son=(0.5, 0.3, -1)):
    v = dict.fromkeys(COLS_T, 0.0)
    v.update(ms=ms, yaw=yaw, imu_err=imu_err, son_F=son[0], son_D=son[1], son_I=son[2])
    for i, rueda in enumerate(('FL', 'FR', 'RL', 'RR')):
        v['e_' + rueda], v['r_' + rueda] = e[i], r[i]
    return v


def test_leer_T_y_S():
    linea = 'T,' + ','.join(str(i) for i in range(len(COLS_T)))
    tipo, d = leer_linea(linea)
    assert tipo == 'T' and d['ms'] == 0 and d['imu_err'] == len(COLS_T) - 1
    assert leer_linea('HOLA s3_remoto 0.3.0') == ('HOLA', 's3_remoto 0.3.0')
    assert leer_linea('T,1,2')[0] == 'OTRO'          # cortada: no se usa


def test_sonar_sin_eco_es_inf():
    assert sonar_a_metros(-1) == math.inf and sonar_a_metros(0.42) == 0.42


def test_odometria_avanza_derecho_con_imu():
    o = Odometria(pulsos_por_metro=1000, ancho_via=0.13)
    o.actualizar(_T(0))
    x, y, th, v, w = o.actualizar(_T(1000, e=(500, 500, 500, 500)))
    assert x == pytest.approx(0.5) and y == pytest.approx(0) and v == pytest.approx(0.5)


def test_odometria_rumbo_del_imu_relativo_al_inicio():
    o = Odometria(1000, 0.13)
    o.actualizar(_T(0, yaw=30.0))                     # el IMU arranca en 30°: para la pose es 0
    _, _, th, _, _ = o.actualizar(_T(500, yaw=120.0))
    assert th == pytest.approx(math.radians(90))


def test_odometria_sin_imu_usa_los_encoders():
    o = Odometria(1000, ancho_via=0.2, usar_imu=False)
    o.actualizar(_T(0))
    # derecha 0,1 m más que la izquierda en 0,2 m de vía: 0,5 rad a la izquierda (antihorario +)
    _, _, th, _, _ = o.actualizar(_T(100, e=(0, 100, 0, 100), imu_err=1))
    assert th == pytest.approx(0.5)


def test_odometria_reinicio_de_la_s3_no_mueve_la_pose():
    o = Odometria(1000, 0.13)
    o.actualizar(_T(5000, e=(0, 0, 0, 0)))
    o.actualizar(_T(6000, e=(1000, 1000, 1000, 1000)))
    x, _, _, _, _ = o.actualizar(_T(100, e=(0, 0, 0, 0)))    # ms para atrás: se reinició
    assert x == pytest.approx(1.0)
    x, _, _, _, _ = o.actualizar(_T(1100, e=(200, 200, 200, 200)))
    assert x == pytest.approx(1.2)


def test_mezclador_quieto_y_pwm_minimo():
    m = Mezclador(ancho_via=0.13, v_max=0.5, pwm_min=60, pwm_arranque=90, t_arranque=0.25)
    assert m.porcentajes(0, 0, 0.0) == (0, 0)
    # ya andando (sin empujón): 0,25 m/s = mitad entre 60 y 100
    assert m.porcentajes(0.25, 0, 1.0, quieto=(False, False)) == (80, 80)


def test_mezclador_empujon_al_arrancar_y_despues_baja():
    m = Mezclador(0.13, 0.5, pwm_min=60, pwm_arranque=90, t_arranque=0.25)
    assert m.porcentajes(0.05, 0, 0.0, quieto=(True, True)) == (90, 90)
    assert m.porcentajes(0.05, 0, 0.1, quieto=(True, True)) == (90, 90)
    assert m.porcentajes(0.05, 0, 0.3, quieto=(False, False)) == (64, 64)


def test_mezclador_giro_en_el_lugar():
    m = Mezclador(0.2, 0.5, pwm_min=60, pwm_arranque=90, t_arranque=0.25)
    izq, der = m.porcentajes(0, 1.0, 5.0, quieto=(False, False))
    assert izq < 0 < der and izq == -der           # antihorario: izquierda atrás, derecha adelante


def test_mezclador_ganancia_corrige_un_lado():
    m = Mezclador(0.13, 0.5, 60, 90, 0.25, ganancia_izq=1.2)
    izq, der = m.porcentajes(0.2, 0, 5.0, quieto=(False, False))
    assert izq > der


def test_mezclador_reempuja_si_se_traba_andando():
    m = Mezclador(0.13, 0.4, pwm_min=60, pwm_arranque=95, t_arranque=0.25, t_reintento=0.3)
    assert m.porcentajes(0.04, 0, 0.0, quieto=(True, True)) == (95, 95)     # arranca
    assert m.porcentajes(0.04, 0, 0.5, quieto=(False, False)) == (64, 64)   # anda despacio
    assert m.porcentajes(0.04, 0, 0.6, quieto=(True, True)) == (64, 64)     # quieto: espera
    assert m.porcentajes(0.04, 0, 0.7, quieto=(False, False)) == (64, 64)   # era un instante
    assert m.porcentajes(0.04, 0, 0.8, quieto=(True, True)) == (64, 64)     # se trabó...
    assert m.porcentajes(0.04, 0, 1.0, quieto=(True, True)) == (64, 64)     # ...0,2 s: espera
    assert m.porcentajes(0.04, 0, 1.1, quieto=(True, True)) == (95, 95)     # 0,3 s: empujón


def test_giro_en_el_lugar_con_potencia_minima():
    m = Mezclador(0.32, 0.39, pwm_min=80, pwm_arranque=95, t_arranque=0.25, pwm_giro=95)
    assert m.porcentajes(0.0, 0.3, 5.0, quieto=(False, False)) == (-95, 95)
    # avanzando con una corrección chica de rumbo, no se aplica
    izq, der = m.porcentajes(0.2, 0.05, 5.0, quieto=(False, False))
    assert izq < 95 and der < 95
