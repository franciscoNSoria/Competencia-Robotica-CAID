"""Pruebas de la lógica del navegador por pasillos (pasillos.py)."""
import math

from caid_navigation.pasillos import abiertos, ControlPared, decidir, DetectorAbertura, \
    direccion_flecha, lateral_cubo, Mediana, MemoriaCruces, MemoriaPared, plan_alineacion, \
    rumbo_objetivo, va_a_la_entrada, VotosFlecha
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
