#!/usr/bin/env python3
"""Planificador de agarre del brazo v5: dado dónde está el cubo, calcula hacia dónde apuntar, cuánto estirarse y cómo cerrar la pinza.

Todo en milímetros y radianes, en el marco base_link del robot (x adelante, y izquierda, z arriba; z = 0 es la cara superior del
2.º piso, donde apoyan los cubos: el centro del cubo está a z = 10 mm). Las cotas salen de hardware/cad/dimensions.yaml (sección
brazo), las mismas del modelo URDF; los ángulos son los de las articulaciones del modelo (cero = reposo), NO los de los servos.

Cómo se piensa el brazo
  - La base gira (yaw) y apunta el plano vertical del brazo hacia el cubo.
  - Dentro de ese plano el brazo es un 2R: hombro y codo. La pinza no tiene muñeca, así que su inclinación es hombro + codo y
    NO se elige: sale de la geometría (cuanto más lejos el cubo, más horizontal; más cerca, más hacia abajo).
  - Las garras cierran de costado (eje y del antebrazo), así que la inclinación no cambia hacia dónde aprietan.

    from planificador_agarre import Brazo
    b = Brazo()
    plan = b.plan_agarre(x=0.20 * 1000, y=15)      # cubo a 200 mm adelante y 15 mm a la izquierda (centro, z = 10 mm)
"""
import math
import os
from pathlib import Path

import yaml

DEG = math.pi / 180.0
RUTA_DIMENSIONES = Path(__file__).resolve().parents[2] / 'hardware' / 'cad' / 'dimensions.yaml'
LADO_CUBO_MM = 20.0
Z_CENTRO_CUBO_MM = 10.0      # el cubo apoya sobre la placa de arriba (z = 0)
# Distancia que mide la visión (lente -> cara del cubo, con la focal 685 px) -> distancia del centro del cubo al eje del brazo:
#   r = 1000 * D + DESFASE_CAMARA_EJE_MM. El desfase sale de tres fotos de perfil del robot real (02/12, pose_desde_foto.py): 103, 82 y 91 mm
#   (promedio 92, +-11). La lectura de la cámara cambia ~0,01-0,02 m entre cuadros con el robot quieto (el brazo tapa la caja del cubo).
DESFASE_CAMARA_EJE_MM = 92.0
Z_PUNTA_AGARRE_MM = 18.0     # altura a la que se lleva la punta: los dedos miden 24 mm de alto y la columna es más ancha que el cubo,
                             # así que con la punta en el centro del cubo (10 mm) el borde de abajo del dedo roza la columna


def rot(theta, a, b):
    """Gira el vector (a, b) del plano (x, z) un ángulo theta sobre el eje y (+ = hacia adelante y abajo)."""
    return a * math.cos(theta) + b * math.sin(theta), -a * math.sin(theta) + b * math.cos(theta)


def distancia_cubo_al_eje_mm(distancia_camara_m, desfase_mm=DESFASE_CAMARA_EJE_MM):
    """Del número que imprime la visión ("cubo rojo 0.10 m") a la distancia (mm) del centro del cubo al eje de giro del brazo."""
    return distancia_camara_m * 1000.0 + desfase_mm


class Brazo:
    def __init__(self, dimensiones=RUTA_DIMENSIONES):
        d = yaml.safe_load(open(dimensiones))['brazo']
        self.eje_x, self.eje_y = d['base_x'], d['base_y']                        # eje de giro de la base en base_link (mm)
        h, c, p = d['hombro'], d['codo'], d['punta']
        self.hombro = (h['x'], h['z'])                                         # hombro (x, z) en el marco del brazo
        self.l1 = (c['x'] - h['x'], c['z'] - h['z'])                           # hombro -> codo
        self.l2 = (p['x'] - c['x'], p['z'] - c['z'])                           # codo -> punta de la pinza
        self.lateral = p['y']                                                  # la punta está corrida de costado del plano del brazo
        # pivote (x, y) de cada garra y punta de su dedo cerrado, en el plano horizontal y relativos al codo (mm)
        self.garra_a = (d['garra_a']['x'] - c['x'], d['garra_a']['y'] - c['y'])
        self.garra_b = (d['garra_b']['x'] - c['x'], d['garra_b']['y'] - c['y'])
        self._tip_a = (self.TIP_X - c['x'], self.TIP_Y_A - c['y'])
        self._tip_b = (self.TIP_X - c['x'], self.TIP_Y_B - c['y'])
        lim = d['limites_grados']
        self.lim = {k: (v[0] * DEG, v[1] * DEG) for k, v in lim.items()}
        self.long1 = math.hypot(*self.l1)
        self.long2 = math.hypot(*self.l2)

    # ---- cinemática del plano del brazo ----
    def punta(self, hombro, codo):
        """(r, z, inclinación) de la punta de la pinza: r = distancia horizontal al eje de la base (mm), z = altura sobre la placa
        de arriba (mm), inclinación = hombro + codo (+ = la pinza apunta hacia abajo)."""
        ex, ez = rot(hombro, *self.l1)
        fx, fz = rot(hombro + codo, *self.l2)
        return self.hombro[0] + ex + fx, self.hombro[1] + ez + fz, hombro + codo

    def punta_mundo(self, base, hombro, codo):
        """(x, y, z) de la punta en base_link (mm) con los ángulos de las articulaciones (rad). Incluye el corrimiento lateral de la punta."""
        r, z, _ = self.punta(hombro, codo)
        e = self.lateral
        return (self.eje_x + r * math.cos(base) - e * math.sin(base), self.eje_y + r * math.sin(base) + e * math.cos(base), z)

    def ik_plano(self, r, z):
        """Soluciones (hombro, codo) que ponen la punta en (r, z) y respetan los límites. Hasta dos (codo hacia arriba o hacia abajo)."""
        out = []
        dx, dz = r - self.hombro[0], z - self.hombro[1]
        d2 = dx * dx + dz * dz
        # La punta está a long2 del codo y el codo a long1 del hombro (los dos son vectores rígidos: se resuelve por ángulos)
        l1, l2 = self.long1, self.long2
        cos_c = (d2 - l1 * l1 - l2 * l2) / (2 * l1 * l2)
        if abs(cos_c) > 1:
            return out
        for signo in (1, -1):
            gamma = signo * math.acos(cos_c)                                    # ángulo entre los dos eslabones
            # dirección de cada eslabón en el plano (x, z), medida desde +x hacia abajo (+ = abajo)
            ang1 = math.atan2(-dz, dx) - math.atan2(l2 * math.sin(gamma), l1 + l2 * math.cos(gamma))
            ang2 = ang1 + gamma
            # ángulo propio de cada vector rígido en el modelo (en reposo apuntan a 90° / ~-3° respecto de +x)
            reposo1 = math.atan2(-self.l1[1], self.l1[0])
            reposo2 = math.atan2(-self.l2[1], self.l2[0])
            hombro = ang1 - reposo1
            codo = (ang2 - reposo2) - hombro
            hombro, codo = (self._envolver(hombro), self._envolver(codo))
            if self.dentro(hombro, codo):
                out.append((hombro, codo))
        return out

    @staticmethod
    def _envolver(a):
        return (a + math.pi) % (2 * math.pi) - math.pi

    def dentro(self, hombro, codo):
        return (self.lim['hombro'][0] - 1e-9 <= hombro <= self.lim['hombro'][1] + 1e-9 and
                self.lim['codo'][0] - 1e-9 <= codo <= self.lim['codo'][1] + 1e-9)

    # ---- apuntar ----
    def apuntar(self, x, y):
        """Giro de la base y distancia radial de la PUNTA para llegar a un punto (x, y) de base_link (mm).
        La punta está corrida `lateral` mm de costado del plano del brazo, así que se la compensa."""
        dx, dy = x - self.eje_x, y - self.eje_y
        R = math.hypot(dx, dy)
        e = self.lateral
        if R < abs(e):
            return None
        r = math.sqrt(R * R - e * e)
        yaw = math.atan2(dy, dx) - math.atan2(e, r)
        return yaw, r

    # ---- garras ----
    def apertura_punta_mm(self, abertura):
        """Distancia entre las puntas de las dos garras (mm) con la garra a abierta `abertura` rad (la b imita con signo contrario)."""
        def punta(pivote, tip, signo):
            px, py = pivote
            vx, vy = tip[0] - px, tip[1] - py                                       # vector pivote -> punta (cerrada)
            a = signo * abertura
            return (px + vx * math.cos(a) + vy * math.sin(a), py - vx * math.sin(a) + vy * math.cos(a))
        pa, pb = punta(self.garra_a, self._tip_a, 1), punta(self.garra_b, self._tip_b, -1)
        return math.hypot(pa[0] - pb[0], pa[1] - pb[1])

    # Punta de cada dedo cerrado en el marco del brazo (mm), de las cajas de colisión (tools/meshes/colisiones_brazo_v5.py)
    TIP_X, TIP_Y_A, TIP_Y_B = 143.3, -4.4, -1.4

    def abertura_para(self, ancho_mm):
        """Apertura (rad) de la garra a para que las puntas queden a `ancho_mm` una de otra."""
        lo, hi = 0.0, self.lim['garra'][1]
        for _ in range(60):
            m = (lo + hi) / 2
            if self.apertura_punta_mm(m) < ancho_mm:
                lo = m
            else:
                hi = m
        return (lo + hi) / 2

    # ---- plan completo ----
    def plan_agarre(self, x, y, z=Z_PUNTA_AGARRE_MM, holgura_mm=15.0, avance_mm=-3.0):
        """Plan para agarrar un cubo cuyo centro está en (x, y) de base_link (mm), llevando la punta a la altura z. `avance_mm`
        corre la punta respecto del centro del cubo en la dirección del brazo (negativo = un poco antes). Devuelve None si no llega.
        Cada pose es un dict de ángulos de articulación (rad): base, hombro, codo, garra. Secuencia: reposo -> preagarre (garras
        abiertas, la punta 25 mm antes del cubo) -> agarre (punta en el cubo) -> cierre -> levantar."""
        a = self.apuntar(x, y)
        if a is None:
            return None
        yaw, r = a
        r += avance_mm
        if not (self.lim['base'][0] <= yaw <= self.lim['base'][1]):
            return {'ok': False, 'motivo': f'el cubo queda a {math.degrees(yaw):.0f}° de la base: fuera del giro (±{math.degrees(self.lim["base"][1]):.0f}°)'}
        sol = self.ik_plano(r, z)
        if not sol:
            return {'ok': False, 'motivo': f'no llega: a {r:.0f} mm del eje y z = {z:.0f} mm no hay hombro y codo dentro de los límites',
                    'r': r, 'yaw': yaw}
        # La solución con la pinza menos inclinada hacia atrás y el codo más natural: se elige la de menor |inclinación - 45°|
        hombro, codo = min(sol, key=lambda s: abs((s[0] + s[1]) - 45 * DEG))
        # preagarre: la punta antes del cubo (en el plano del brazo), con la misma inclinación aproximada
        pre = self.ik_plano(max(r - 30.0, 40.0), z + 10.0)
        pre = min(pre, key=lambda s: abs((s[0] + s[1]) - (hombro + codo))) if pre else (hombro, codo)
        # levantar: 30 mm hacia arriba
        arriba = self.ik_plano(r, z + 40.0)
        arriba = min(arriba, key=lambda s: abs((s[0] + s[1]) - (hombro + codo))) if arriba else (hombro, codo)
        abierta = self.abertura_para(LADO_CUBO_MM + 2 * holgura_mm)
        cerrada = self.abertura_para(LADO_CUBO_MM - 4.0)                    # se pide más cierre que el cubo: se queda apretando
        def pose(b, s, g):
            return {'base': b, 'hombro': s[0], 'codo': s[1], 'garra': g}
        return {'ok': True, 'r': r, 'yaw': yaw, 'inclinacion': hombro + codo,
                'reposo': {'base': 0.0, 'hombro': 0.0, 'codo': 0.0, 'garra': 0.0},
                'preagarre': pose(yaw, pre, abierta), 'agarre': pose(yaw, (hombro, codo), abierta),
                'cierre': pose(yaw, (hombro, codo), cerrada), 'levantar': pose(yaw, arriba, cerrada)}

    def alcance(self, z=Z_CENTRO_CUBO_MM, paso=1.0):
        """(r mínimo, r máximo, inclinación en cada uno) que alcanza la punta a la altura z."""
        rs = [r for r in (x * paso for x in range(0, 400)) if self.ik_plano(r, z)]
        if not rs:
            return None
        def inc(r):
            s = self.ik_plano(r, z)
            return min(s, key=lambda t: abs(t[0] + t[1] - 45 * DEG))
        a, b = rs[0], rs[-1]
        return a, b, sum(inc(a)) / DEG, sum(inc(b)) / DEG


if __name__ == '__main__':
    b = Brazo()
    lo, hi, i_lo, i_hi = b.alcance()
    print(f'A la altura del centro del cubo (z = {Z_CENTRO_CUBO_MM:.0f} mm) la punta llega de {lo:.0f} a {hi:.0f} mm del eje.')
    print(f'Inclinación de la pinza: {i_lo:.0f}° a {lo:.0f} mm y {i_hi:.0f}° a {hi:.0f} mm (+ = hacia abajo).')
    print(f'Apertura entre puntas: cerrada {b.apertura_punta_mm(0):.1f} mm, a 30° {b.apertura_punta_mm(30 * DEG):.1f} mm, a 85° {b.apertura_punta_mm(85 * DEG):.1f} mm')
