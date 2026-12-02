#!/usr/bin/env python3
"""Estima los ángulos reales del brazo y dónde quedaba la punta, a partir de una foto de PERFIL del robot real.

No depende de la escala de la foto: solo de las direcciones de los dos eslabones, medidas en píxeles (perspectiva aparte), y de las
longitudes del CAD. Para cada escena hay tres puntos de la foto (en píxeles de la imagen original, y hacia abajo):
  codo        el centro de la articulación del codo (el perno redondo arriba de todo)
  brazo       un punto sobre el centro del brazo principal, del lado del hombro
  antebrazo   un punto sobre el centro del antebrazo, del lado de la pinza
El brazo mira hacia la IZQUIERDA de la foto. Con eso: hombro = 89,5° - inclinación del brazo principal sobre la horizontal, y la
inclinación del antebrazo hacia abajo da la de la pinza. La punta sale de la cinemática del planificador (planificador_agarre.py).
Incertidumbre: unos 3° por ángulo (a mano sobre la imagen), o sea ~8 mm en la punta.

    python3 tools/brazo/pose_desde_foto.py
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from planificador_agarre import Brazo, DEG   # noqa: E402

# Puntos marcados a mano sobre las fotos de perfil del 02/12/2026 (~/caid_datos/escenas_reales/*_real_lateral.png)
ESCENAS = {
    'azul':  {'codo': (735, 302), 'brazo': (930, 335), 'antebrazo': (510, 412), 'lectura_camara_m': '0,10'},
    'rojo':  {'codo': (470, 222), 'brazo': (610, 300), 'antebrazo': (300, 340), 'lectura_camara_m': '0,11 -> 0,09'},
    'verde': {'codo': (440, 85), 'brazo': (480 + 120, 115 + 40), 'antebrazo': (140 + 120, 185 + 40), 'lectura_camara_m': '0,09'},
}


def pose(brazo, e):
    cx, cy = e['codo']
    bx, by = e['brazo']
    ax, ay = e['antebrazo']
    sigma = math.atan2(by - cy, abs(bx - cx))                 # el brazo principal sube hacia el codo (del hombro al codo, hacia adelante)
    theta = math.atan2(ay - cy, abs(ax - cx))                 # el antebrazo baja hacia la pinza
    alpha1 = math.atan2(-brazo.l1[1], brazo.l1[0])            # el brazo principal en reposo apunta casi hacia arriba (-89,5°)
    hombro = (-sigma) - alpha1
    codo = theta - hombro
    r, z, inc = brazo.punta(hombro, codo)
    return hombro, codo, r, z, inc


def main():
    b = Brazo()
    print(f"{'cubo':6s} {'cámara dijo':>13s}  {'hombro':>7s} {'codo':>7s} {'pinza':>6s}  {'punta r':>8s} {'z':>5s}   margen del hombro")
    for nombre, e in ESCENAS.items():
        h, c, r, z, inc = pose(b, e)
        margen = b.lim['hombro'][1] / DEG - h / DEG
        print(f"{nombre:6s} {e['lectura_camara_m']:>13s}  {h / DEG:6.1f}° {c / DEG:6.1f}° {inc / DEG:5.0f}°  {r:6.0f} mm {z:4.0f}   {margen:+.0f}° hasta su tope ({b.lim['hombro'][1] / DEG:.0f}°)")


if __name__ == '__main__':
    main()
