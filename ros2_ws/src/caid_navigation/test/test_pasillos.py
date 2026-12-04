"""Pruebas de la lógica del navegador por pasillos (pasillos.py)."""
import math

from caid_navigation.pasillos import abiertos, ControlPared, cortar_ante_cubo, decidir, \
    DetectorAbertura, direccion_flecha, elegir_hacia_casa, EstimaCubo, lateral_cubo, \
    me_pase_de_la_abertura, Mediana, MemoriaCruces, MemoriaPared, paso_de_vuelta, \
    paso_de_vuelta_pos, plan_alineacion, rumbo_objetivo, RutaPila, va_a_la_entrada, VotosFlecha
import pytest


def test_decidir_regla_de_la_mano_derecha():
    assert decidir({'frente': True, 'izquierda': True, 'derecha': True}) == 'derecha'
    assert decidir({'frente': True, 'izquierda': True, 'derecha': False}) == 'frente'
    assert decidir({'frente': False, 'izquierda': True, 'derecha': False}) == 'izquierda'
    assert decidir({'frente': False, 'izquierda': False, 'derecha': False}) == 'atras'


def test_decidir_mano_izquierda():
    paso = {'frente': True, 'izquierda': True, 'derecha': True}
    assert decidir(paso, mano='izquierda') == 'izquierda'


def test_la_flecha_manda_si_ese_lado_tiene_paso():
    paso = {'frente': True, 'izquierda': True, 'derecha': True}
    assert decidir(paso, 'izquierda') == 'izquierda'
    # flecha hacia una pared: se ignora y sigue la regla
    assert decidir({'frente': True, 'izquierda': False, 'derecha': True}, 'izquierda') == 'derecha'


def test_rumbo_objetivo_vuelve_a_la_grilla():
    base = 0.0
    # mirando a 5° (se torció un poco): girar a la izquierda va a 90° exactos, no a 95°
    assert rumbo_objetivo(base, math.radians(5), 'izquierda') == pytest.approx(math.pi / 2)
    assert rumbo_objetivo(base, math.radians(88), 'derecha') == pytest.approx(0.0)
    assert abs(rumbo_objetivo(base, 0.0, 'atras')) == pytest.approx(math.pi)
    assert rumbo_objetivo(base, math.radians(-3), 'frente') == pytest.approx(0.0)


def test_abiertos():
    d = {'frente': 0.18, 'izquierda': 0.93, 'derecha': 0.26}
    assert abiertos(d, 0.45) == {'frente': False, 'izquierda': True, 'derecha': False}


def test_abertura_solo_despues_de_pared_y_confirmada():
    a = DetectorAbertura(umbral=0.45, confirmar=3)
    assert not a.actualizar('izquierda', 0.9)        # nunca hubo pared: no es abertura
    assert not a.actualizar('izquierda', 0.9)
    assert not a.actualizar('izquierda', 0.9)
    assert not a.actualizar('izquierda', 0.26)       # pared
    assert not a.actualizar('izquierda', 0.9)        # 1
    assert not a.actualizar('izquierda', 0.9)        # 2
    assert a.actualizar('izquierda', 0.9)            # 3: se abrió
    assert not a.actualizar('izquierda', 0.9)        # una sola vez


def test_un_eco_perdido_no_es_abertura():
    a = DetectorAbertura(umbral=0.45, confirmar=3)
    a.actualizar('derecha', 0.26)
    a.actualizar('derecha', math.inf)
    a.actualizar('derecha', 0.27)                    # volvió la pared
    assert not a.actualizar('derecha', math.inf)
    assert not a.actualizar('derecha', math.inf)


def test_mediana_descarta_un_eco_suelto():
    m = Mediana(3)
    for v in (0.26, 3.0, 0.27):
        m.agregar(v)
    assert m.valor() == 0.27 and m.lleno()


def test_direccion_flecha():
    assert direccion_flecha(3) == 'derecha' and direccion_flecha(178) == 'izquierda'
    assert direccion_flecha(-150) == 'izquierda'
    assert direccion_flecha(90) == 'frente' and direccion_flecha(70) == 'frente'
    assert direccion_flecha(50) == 'derecha' and direccion_flecha(130) == 'izquierda'
    assert direccion_flecha(-90) is None             # para abajo: no se usa


def test_votos_flecha_mayoria_reciente():
    v = VotosFlecha(ventana=2.0, minimo=3)
    for t in (0.0, 0.1, 0.2):
        v.agregar(t, 'izquierda')
    assert v.mayoria(0.3) == 'izquierda'
    v.agregar(0.4, 'derecha')
    assert v.mayoria(0.5) == 'izquierda'          # 3 contra 1
    assert v.mayoria(5.0) is None                 # todo viejo
    v.borrar()
    assert v.mayoria(0.5) is None


def test_prefiere_salidas_con_pared_al_fondo():
    paso = {'frente': True, 'izquierda': True, 'derecha': True}
    dist = {'frente': math.inf, 'izquierda': 0.62, 'derecha': math.inf}
    # antes: derecha (sin eco = afuera). Ahora: la izquierda, que tiene pared al fondo
    assert decidir(paso, None, 'derecha', dist) == 'izquierda'
    # si todas son lejanas, la regla de siempre
    assert decidir(paso, None, 'derecha', dict.fromkeys(dist, math.inf)) == 'derecha'
    # la flecha manda igual
    assert decidir(paso, 'derecha', 'derecha', dist) == 'derecha'


def test_va_a_la_entrada():
    entrada = (-0.35, 0.0)               # arrancó en (0, 0) mirando a +x
    assert va_a_la_entrada((0.3, 0.0), math.pi, entrada)            # media vuelta: hacia allá
    assert not va_a_la_entrada((0.3, 0.0), 0.0, entrada)            # adelante: no
    assert not va_a_la_entrada((0.3, 0.0), math.pi / 2, entrada)    # al costado: no
    assert not va_a_la_entrada((3.0, 0.0), math.pi, entrada)        # lejos: ya no importa


def test_tremaux_elige_la_salida_menos_usada():
    paso = {'frente': True, 'izquierda': True, 'derecha': True}
    assert decidir(paso, veces={'derecha': 1, 'frente': 0, 'izquierda': 0}) == 'frente'
    assert decidir(paso, veces={'derecha': 1, 'frente': 1, 'izquierda': 0}) == 'izquierda'
    # la flecha manda aunque esa salida ya se haya usado
    assert decidir(paso, 'derecha', veces={'derecha': 2}) == 'derecha'


def test_memoria_de_cruces():
    m = MemoriaCruces(radio=0.35)
    assert m.veces((1.0, 2.0), 0) == 0
    m.registrar((1.0, 2.0), 0)
    assert m.veces((1.2, 2.1), 0) == 1          # mismo cruce (a 22 cm)
    assert m.veces((1.2, 2.1), 4) == 1          # k módulo 4
    assert m.veces((2.0, 2.0), 0) == 0          # otro cruce


def _control():
    return ControlPared(kp=3.5, kd=2.0, nominal=0.256, umbral=0.50)


def test_pd_centrado_no_gira():
    assert _control().calcular(0.26, 0.26, 0.05) == pytest.approx(0.0)


def test_pd_cerca_de_la_pared_derecha_gira_a_la_izquierda():
    c = _control()
    assert c.calcular(0.36, 0.16, 0.05) > 0          # dos paredes
    c.reiniciar()
    assert c.calcular(9.0, 0.16, 0.05) > 0           # solo la derecha (a la izq. una bocacalle)


def test_pd_cerca_de_la_pared_izquierda_gira_a_la_derecha():
    c = _control()
    assert c.calcular(0.16, 0.36, 0.05) < 0
    c.reiniciar()
    assert c.calcular(0.16, 9.0, 0.05) < 0           # solo la izquierda


def test_pd_la_derivada_frena_la_correccion():
    # Se acerca a la derecha: P gira a la izquierda. Si ya se está alejando rápido de la
    # derecha (el error baja), la D resta y gira menos: no se pasa al otro lado.
    # (1 cm cada 50 ms = 0,2 m/s de costado: lo que hace el robot torcido unos 30°)
    c = _control()
    c.calcular(0.38, 0.14, 0.05)
    solo_p = 3.5 * c.error(0.37, 0.15)[0]
    w = c.calcular(0.37, 0.15, 0.05)
    assert 0 < w < solo_p


def test_pd_sin_paredes_no_corrige():
    assert _control().calcular(math.inf, math.inf, 0.05) == 0.0


def test_pd_peligro_siempre_aleja():
    c = _control()
    assert c.calcular(0.08, 9.0, 0.05) < -0.5        # pegado a la izquierda: fuerte a la der.


def test_lateral_cubo():
    # cubo centrado: 0. A la derecha de la imagen: corrido a la derecha (negativo, como ROS)
    assert lateral_cubo(0.0, 0.6, 685) == pytest.approx(0.0)
    # 0,25 del ancho = 160 px a 0,6 m con fx 685: 160 / 685 * 0,6 = 0,14 m a la derecha
    assert lateral_cubo(0.25, 0.6, 685) == pytest.approx(-0.140, abs=0.001)
    assert lateral_cubo(-0.1, 0.6, 685) > 0


def test_memoria_pared_sostiene_un_eco_perdido():
    m = MemoriaPared(umbral=0.5, retencion=0.5)
    assert m.filtrar(0.0, 0.20) == 0.20
    assert m.filtrar(0.1, math.inf) == 0.20          # perdió el eco: sigue la pared
    assert m.filtrar(0.7, math.inf) == math.inf      # ya pasó medio segundo: no hay pared


def test_plan_alineacion_s_suave():
    tipo, ang, largo = plan_alineacion(0.10, lugar=0.30)
    assert tipo == 's' and 0 < ang < math.radians(35)          # cubo a la izq.: gira a la izq.
    assert largo * math.sin(abs(ang)) == pytest.approx(0.10)   # se corre justo lo que falta
    assert plan_alineacion(-0.10, 0.30)[1] < 0                 # a la derecha: ángulo negativo


def test_plan_alineacion_sin_lugar_retrocede():
    assert plan_alineacion(0.10, lugar=0.03) == ('atras',)
    assert plan_alineacion(0.25, lugar=0.15) == ('atras',)     # haría falta más de 35°


def test_memoria_pared_se_borra_al_girar():
    m = MemoriaPared(umbral=0.15, retencion=1.0)
    m.filtrar(0.0, 0.10)
    m.borrar()
    assert m.filtrar(0.1, 1.0) == 1.0               # ya no recuerda la pared vieja


def test_votos_flecha_tres_direcciones():
    v = VotosFlecha(ventana=60.0, minimo=3)
    for t, d in ((0.0, 'frente'), (0.1, 'frente'), (0.2, 'derecha'), (0.3, 'frente')):
        v.agregar(t, d)
    assert v.mayoria(0.4) == 'frente'
    assert v.conteo(0.4) == {'izquierda': 0, 'frente': 3, 'derecha': 1}


def test_flecha_hacia_adelante_sigue_derecho():
    paso = {'frente': True, 'izquierda': True, 'derecha': True}
    assert decidir(paso, 'frente') == 'frente'       # antes doblaba por la regla de la mano


def test_volver_elige_la_salida_hacia_el_inicio():
    # En (2, 1) mirando a +x; el inicio está en (0, 0): atrás a la izquierda... la mejor
    # salida libre es la que apunta a -y o a -x.
    rumbos = {'frente': 0.0, 'izquierda': math.pi / 2, 'derecha': -math.pi / 2}
    paso = {'frente': True, 'izquierda': True, 'derecha': True}
    assert elegir_hacia_casa(paso, rumbos, (2.0, 1.0), (0.0, 0.0)) == 'derecha'   # va a -y
    # si la derecha ya se usó volviendo, prueba otra (Trémaux)
    assert elegir_hacia_casa(paso, rumbos, (2.0, 1.0), (0.0, 0.0),
                             {'derecha': 1}) in ('frente', 'izquierda')
    assert elegir_hacia_casa({'frente': False, 'izquierda': False, 'derecha': False},
                             rumbos, (2.0, 1.0), (0.0, 0.0)) == 'atras'


def test_ruta_no_anota_lo_forzado():
    r = RutaPila()
    assert not r.registrar('frente', 1, (0, 0))      # solo se podía seguir derecho
    assert r.registrar('derecha', 1, (1, 0))         # una esquina sí (hay que girar)
    assert r.registrar('frente', 3, (2, 0))          # pasar derecho con alternativas, sí
    assert [h for h, _ in r.pasos] == ['derecha', 'frente']


def test_ruta_elimina_el_callejon():
    # junción: izquierda -> esquina derecha -> callejón (B) -> esquina izquierda al volver ->
    # en la junción sigue derecho. Neto: en la junción, un giro a la derecha.
    r = RutaPila()
    r.registrar('izquierda', 3, (0, 0))
    r.registrar('derecha', 1, (1, 0))
    r.registrar('atras', 0, (2, 0))
    r.registrar('izquierda', 1, (1, 0))
    r.registrar('frente', 2, (0, 0))
    assert [h for h, _ in r.pasos] == ['derecha']


def test_ruta_callejon_simple():
    # derecha, callejón, derecha de vuelta... L B R = B ; S B S = B ; L B L = S
    r = RutaPila()
    r.registrar('izquierda', 2, (0, 0))
    r.registrar('atras', 0, (1, 0))
    r.registrar('izquierda', 2, (0, 0))
    assert [h for h, _ in r.pasos] == ['frente']     # L B L = S


def test_ruta_para_volver_es_al_reves_y_cambiado():
    r = RutaPila()
    r.registrar('derecha', 2, (0, 0))
    r.registrar('frente', 3, (1, 0))
    r.registrar('izquierda', 2, (2, 0))
    assert r.para_volver() == ['derecha', 'frente', 'izquierda']
    assert r.texto() == 'DER FRENTE IZQ'


def test_paso_de_vuelta():
    plan = ['derecha', 'frente']
    todo = {'izquierda': True, 'frente': True, 'derecha': True}
    assert paso_de_vuelta(plan, 0, todo) == ('derecha', True)
    # solo se puede seguir derecho: no consume
    assert paso_de_vuelta(plan, 1, {'izquierda': False, 'frente': True, 'derecha': False}) \
        == ('frente', False)
    # esquina: consume y tiene que coincidir
    assert paso_de_vuelta(['izquierda'], 0, {'izquierda': True, 'frente': False,
                                             'derecha': False}) == ('izquierda', True)
    # bocacalle ajena: el lado que toca es pared pero se puede seguir derecho: sigue, sin consumir
    assert paso_de_vuelta(['derecha'], 0, {'izquierda': True, 'frente': True,
                                           'derecha': False}) == ('frente', False)
    # desfase: la decisión que toca no tiene paso y tampoco se sigue derecho
    assert paso_de_vuelta(['derecha'], 0, {'izquierda': True, 'frente': False,
                                           'derecha': False}) == (None, False)
    assert paso_de_vuelta([], 0, todo) == (None, False)


def test_paso_de_vuelta_pos_reconoce_las_esquinas_por_posicion():
    # ida: al norte hasta (0, 1) [llegó con k=0]; al este hasta (1.5, 1) [llegó con k=3]
    juntas = [((0.0, 1.0), 0), ((1.5, 1.0), 3)]
    todo = {'izquierda': True, 'frente': False, 'derecha': False}
    # vuelve con k=0 (al norte) a la segunda esquina: tiene que salir hacia el oeste (izquierda)
    assert paso_de_vuelta_pos(juntas, 1, (1.5, 1.1), 0, todo, 0.5) == ('izquierda', 0, True)
    # después llega a la primera con k=1 (al oeste): sale al sur = izquierda otra vez
    assert paso_de_vuelta_pos(juntas, 0, (0.1, 1.0), 1, todo, 0.5) == ('izquierda', -1, True)


def test_paso_de_vuelta_pos_parada_ajena_no_pierde_el_plan():
    juntas = [((0.0, 1.0), 0), ((1.5, 1.0), 3)]
    libres = {'izquierda': False, 'frente': True, 'derecha': True}
    assert paso_de_vuelta_pos(juntas, 1, (0.8, 1.0), 1, libres, 0.5) == ('frente', 1, False)
    # esquina cerrada de un solo lado y lejos de todo: la única salida
    solo_der = {'izquierda': False, 'frente': False, 'derecha': True}
    assert paso_de_vuelta_pos(juntas, 1, (0.8, 1.0), 1, solo_der, 0.5) == ('derecha', 1, False)
    # dos salidas y sin reconocer: elige el otro método
    dos = {'izquierda': True, 'frente': False, 'derecha': True}
    assert paso_de_vuelta_pos(juntas, 1, (0.8, 1.0), 1, dos, 0.5) == (None, 1, False)


def test_paso_de_vuelta_pos_salta_las_que_no_vio_y_no_gira_hacia_pared():
    juntas = [((0.0, 1.0), 0), ((1.5, 1.0), 3)]
    # espera la segunda pero está en la primera: la reconoce igual
    todo = {'izquierda': True, 'frente': False, 'derecha': False}
    assert paso_de_vuelta_pos(juntas, 1, (0.0, 1.0), 1, todo, 0.5)[2] is True
    # la salida que toca (izquierda) es pared: sigue derecho si puede, y si no no gira por otra
    frente = {'izquierda': False, 'frente': True, 'derecha': False}
    assert paso_de_vuelta_pos(juntas, 1, (1.5, 1.0), 0, frente, 0.5) == ('frente', 1, False)
    solo_der = {'izquierda': False, 'frente': False, 'derecha': True}
    assert paso_de_vuelta_pos(juntas, 1, (1.5, 1.0), 0, solo_der, 0.5) == (None, 1, False)


def test_rutapila_guarda_el_rumbo_de_llegada():
    r = RutaPila()
    r.registrar('derecha', 2, (0, 1), 0)
    r.registrar('derecha', 2, (1.5, 1), 3)
    assert r.juntas() == [((0.0, 1.0), 0), ((1.5, 1.0), 3)]


def test_detector_abertura_cerca_de_una_junta_conocida_no_exige_pared_previa():
    # lo que midió el sonar izquierdo en la vuelta: 0,6 m (nunca "pared") y después la boca abierta
    lecturas = [0.60, 0.59, 0.68, 0.60, 0.96, 0.98, 1.29, 1.29]
    normal = DetectorAbertura(0.5)
    assert not any(normal.actualizar('izquierda', v) for v in lecturas)       # no la detectaba
    cerca = DetectorAbertura(0.5)
    hechos = [cerca.actualizar('izquierda', v, cerca=True) for v in lecturas]
    assert hechos.index(True) == 6                                            # la confirma
    # un pasillo algo ancho (0,6-0,8) no se confunde con una abertura
    ancho = DetectorAbertura(0.5)
    assert not any(ancho.actualizar('izquierda', v, cerca=True) for v in [0.6, 0.7, 0.8] * 5)
    # lejos de la junta: igual que antes
    assert not DetectorAbertura(0.5).actualizar('izquierda', 1.5, cerca=False)


def test_me_pase_de_la_abertura():
    # lo del log: frenó por la derecha y al decidir la derecha marca 0,20 (pared): se pasó
    dist = {'frente': 0.63, 'izquierda': 0.34, 'derecha': 0.20}
    assert me_pase_de_la_abertura('lado', 'derecha', dist, 0.5, False)
    # una esquina normal: al decidir el costado sigue abierto
    assert not me_pase_de_la_abertura('lado', 'derecha', dict(dist, derecha=0.65), 0.5, False)
    # ya retrocedió una vez en esta parada: no repite
    assert not me_pase_de_la_abertura('lado', 'derecha', dist, 0.5, True)
    # frenó por la pared de enfrente, no por una abertura
    assert not me_pase_de_la_abertura('frente', None, dist, 0.5, False)
    # con el umbral 0,35: el caso real (0,20) sí, un pasillo algo ancho (0,46) no
    assert me_pase_de_la_abertura('lado', 'derecha', dist, 0.35, False)
    assert not me_pase_de_la_abertura('lado', 'izquierda', {'izquierda': 0.46}, 0.35, False)


def test_paso_de_vuelta_pos_en_una_t_confia_en_el_orden_del_camino():
    # lo del log: T (pared adelante, izq 0,91 y der 0,90) lejos de lo anotado; el camino pedía DER
    juntas = [((0.0, 1.0), 0), ((5.0, 5.0), 3)]
    t = {'izquierda': True, 'frente': False, 'derecha': True}
    # la próxima es la 0: llegó con k=0, ahora mira con k=1 -> salir con k=2 = izquierda;
    # probamos con k_actual=3 (mirando al "sur"): salir con k=2 queda a la derecha
    assert paso_de_vuelta_pos(juntas, 0, (3.0, 3.0), 3, t, 0.5) == ('derecha', -1, 'orden')
    # si la salida que pide es pared (acá: al frente), no inventa: que decida otro método
    assert paso_de_vuelta_pos(juntas, 0, (3.0, 3.0), 2, t, 0.5) == (None, 0, False)


def test_paso_de_vuelta_pos_sin_atras_no_toma_la_del_pasillo_de_al_lado():
    # 4/12, cubo azul: parada falsa en el pasillo de arriba, a 43 cm de la junta 3 (pasillo
    # del medio, detrás de una pared). Llegó a ella con k=1 y ahora mira con k=1: daría ATRAS
    juntas = [((1.16, 0.04), 0), ((1.11, 0.42), 1), ((1.82, 0.47), 0),
              ((1.73, 1.40), 1), ((0.36, 1.50), 2), ((0.32, 2.12), 1)]
    izq = {'izquierda': True, 'frente': False, 'derecha': False}
    assert paso_de_vuelta_pos(juntas, 5, (2.07, 1.66), 1, izq, 0.5) == ('atras', 2, True)
    assert paso_de_vuelta_pos(juntas, 5, (2.07, 1.66), 1, izq, 0.5, True) == \
        ('izquierda', 5, False)
    # y no se salta las que faltan: en la esquina de verdad reconoce la 5
    assert paso_de_vuelta_pos(juntas, 5, (0.44, 2.02), 2, izq, 0.5, True) == \
        ('izquierda', 4, True)


def test_estima_cubo_mediana_y_encoders():
    e = EstimaCubo(0.15, 0.45, 3.0)
    assert e.falta(0.0, 0.0) is None                  # sin lecturas: no sabe
    # el robot avanza; cada lectura del sonar + el odómetro dan el mismo lugar (1,30 m)...
    for t, odo, son in ((0.0, 0.90, 0.40), (0.15, 0.93, 0.37), (0.30, 0.96, 0.34),
                        (0.45, 1.00, 0.02),          # ...menos una de basura (fuera de rango)
                        (0.60, 1.03, 0.20),          # ...y una atrasada (da 1,23)
                        (0.75, 1.06, 0.24)):
        e.agregar(t, odo, son)
    assert e.falta(0.8, 1.10) == pytest.approx(0.20)  # mediana 1,30 - 1,10
    assert e.falta(10.0, 1.10) is None                # viejas: no sirven
    e.borrar()
    assert e.falta(0.8, 1.10) is None


def test_cortar_ante_cubo_descuenta_lo_que_sigue_de_largo():
    # a 0,2 m/s sigue ~5 cm: para quedar a 10 cm corta cuando faltan 15
    assert not cortar_ante_cubo(0.16, 0.20, 0.10, 0.25)
    assert cortar_ante_cubo(0.15, 0.20, 0.10, 0.25)
    # despacio corta más tarde
    assert not cortar_ante_cubo(0.12, 0.04, 0.10, 0.25)
    assert cortar_ante_cubo(0.11, 0.04, 0.10, 0.25)
    assert cortar_ante_cubo(0.10, -0.1, 0.10, 0.25)   # marcha atrás no suma
