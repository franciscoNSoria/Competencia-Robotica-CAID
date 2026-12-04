"""Pruebas de brazo.py: calibración, comandos que reenvía el puente y teclas del panel."""
import json

from caid_puente.brazo import cargar_cal, cargar_mov, comando_valido, DEFECTO, \
    estado_de_puente, estado_de_S, guardar_cal, guardar_mov, leer_lim, MOV_DEFECTO, mover, \
    rampa, salta, tecla, TECLAS, us_de_grados


def test_comandos_que_pasan():
    for t in ('sv codo 120', 'sv pinza 95.0', 'sv base off', 'sv off', 'sv all 90',
              'lim codo 0 200', 'lim pinza 50.5 95', 'vel 90'):
        assert comando_valido(t), t


def test_comandos_que_no_pasan():
    for t in ('d 100 100', 'cap 100', 'sv codo', 'sv rueda 10', 'lim codo 10', 'lim all 0 9',
              'sv codo 120; x', 'sv codo -5', 'vel', 'vel 9999', 'pol fl -1', 'ota', ''):
        assert not comando_valido(t), t


def test_calibracion_del_panel(tmp_path):
    ruta = tmp_path / 'cal.json'
    ruta.write_text(json.dumps({
        'base': {'min': 0, 'max': 180, 'reposo': 85},
        'pinza': {'min': 50, 'max': 95, 'reposo': 120},    # reposo afuera: se limita
        'codo': {'min': 10, 'max': 300, 'reposo': 50},     # pasa el tope: queda el del firmware
    }))
    cal = cargar_cal(str(ruta))
    assert cal['base'] == [0.0, 180.0, 85.0]
    assert cal['pinza'] == [50.0, 95.0, 95.0]
    assert cal['codo'] == list(DEFECTO['codo'])
    assert cal['hombro'] == list(DEFECTO['hombro'])


def test_sin_archivo_quedan_los_del_firmware(tmp_path):
    assert cargar_cal(str(tmp_path / 'no.json')) == {n: list(v) for n, v in DEFECTO.items()}


def test_teclas_del_pad():
    assert tecla('KP_7') == '7' and tecla('KP_Home') == '7'        # con y sin Bloq Num
    assert tecla('KP_Begin') == '5' and tecla('KP_5') == '5'
    assert tecla('KP_Enter') == 'Return' and tecla('Return') == 'Return'
    assert tecla('KP_Add') == '+' and tecla('KP_Subtract') == '-'
    assert tecla('8', '8') == '8'
    assert {TECLAS[k][0] for k in '71'} == {'pinza'}
    assert {TECLAS[k][0] for k in '82'} == {'codo'}
    assert {TECLAS[k][0] for k in '93'} == {'hombro'}
    assert {TECLAS[k][0] for k in '46'} == {'base'}


def test_mover_respeta_limites_e_invertir():
    assert mover(90, +1, 5, 0, 180) == 95
    assert mover(178, +1, 5, 0, 180) == 180
    assert mover(2, -1, 5, 0, 180) == 0
    assert mover(90, +1, 5, 0, 180, invertido=True) == 85


def test_leer_lim():
    assert leer_lim('lim codo 10 190.5') == ('codo', 10.0, 190.5)
    assert leer_lim('sv codo 10') is None


def test_guardar_y_cargar(tmp_path):
    ruta = str(tmp_path / 'sub' / 'cal.json')
    cal = {'base': [0, 180, 90], 'hombro': [10, 125, 40], 'codo': [20, 190, 100],
           'pinza': [50, 95, 95]}
    guardar_cal(cal, ruta)
    assert cargar_cal(ruta) == {n: [float(x) for x in v] for n, v in cal.items()}


def test_estado_de_la_S3_y_del_puente():
    S = {'ms': 1000, 'activos': 5, 'vel_servo': 60, 'sv_base': 90, 'sv_hombro': 50,
         'sv_codo': 120, 'sv_pinza': 80, 'lmin_base': 0, 'lmax_base': 180, 'lmin_hombro': 10,
         'lmax_hombro': 125, 'lmin_codo': 0, 'lmax_codo': 200, 'lmin_pinza': 50,
         'lmax_pinza': 95}
    e = estado_de_S(S)
    assert e['activos'] == [True, False, True, False]
    assert e['obj'] == [90, 50, 120, 80]
    assert e['lim'][3] == (50, 95) and e['vel'] == 60
    puente = {'conectado': True, 'brazo': {
        'activos': 5, 'vel': 60, 'ms': 1000,
        'objetivo': {'base': 90, 'hombro': 50, 'codo': 120, 'pinza': 80},
        'lim': {'base': [0, 180], 'hombro': [10, 125], 'codo': [0, 200], 'pinza': [50, 95]}}}
    assert estado_de_puente(puente) == e
    assert estado_de_S({'ms': 1}) is None
    assert estado_de_puente({'conectado': False}) is None


def test_pulsos():
    assert us_de_grados(0) == 500 and us_de_grados(90) == 1500 and us_de_grados(180) == 2500


def test_rampa_suave_llega_sin_pasarse():
    pos, v, t, maxv, recorrido = 30.0, 0.0, 0.0, 0.0, [30.0]
    while pos != 130.0 and t < 10:
        pos, v = rampa(pos, v, 130.0, 60.0, 180.0, 0.02)
        maxv = max(maxv, v)
        recorrido.append(pos)
        t += 0.02
    assert pos == 130.0 and v == 0.0
    assert all(b >= a for a, b in zip(recorrido, recorrido[1:]))     # nunca vuelve atrás
    assert maxv <= 60.0 + 1e-6
    assert 100 / 60 < t < 100 / 60 + 0.6                     # 100° a 60°/s + acelerar/frenar
    assert max(b - a for a, b in zip(recorrido, recorrido[1:])) <= 60 * 0.02 + 1e-6


def test_rampa_cambia_de_idea():
    pos, v = 50.0, 0.0
    for _ in range(30):
        pos, v = rampa(pos, v, 150.0, 90.0, 270.0, 0.02)
    assert v > 0
    for _ in range(400):
        pos, v = rampa(pos, v, 40.0, 90.0, 270.0, 0.02)
    assert pos == 40.0 and v == 0.0


def test_salta():
    assert salta('salto', 10, 50) and salta('salto', 50, 10)
    assert not salta('suave', 10, 50)
    assert salta('salto +', 10, 50) and not salta('salto +', 50, 10)
    assert salta('salto -', 50, 10) and not salta('salto -', 10, 50)


def test_movimiento_guardado(tmp_path):
    ruta = str(tmp_path / 'mov.json')
    assert cargar_mov(ruta) == {n: list(v) for n, v in MOV_DEFECTO.items()}
    mov = {'base': [40, 'suave'], 'hombro': [180, 'salto +'], 'codo': [999, 'salto'],
           'pinza': [90, 'raro']}
    guardar_mov(mov, ruta)
    m = cargar_mov(ruta)
    assert m['hombro'] == [180.0, 'salto +']
    assert m['codo'] == [360.0, 'salto']                  # velocidad acotada
    assert m['pinza'] == [90.0, MOV_DEFECTO['pinza'][1]]  # modo desconocido: el de defecto
