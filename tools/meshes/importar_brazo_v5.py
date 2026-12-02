#!/usr/bin/env python3
"""Importa el brazo del CAD v5 (exportado de Fusion como URDF + STL) al modelo del robot.

Uso:  python3 tools/meshes/importar_brazo_v5.py CARPETA_EXPORTADA CARPETA_DE_SALIDA
      (ej.: ~/Descargas/Robot-armadillo-armado_-v5  ros2_ws/src/caid_description/meshes/arm)

Qué hace
  1. Junta las piezas del brazo en 6 eslabones (base, torreta, brazo principal, antebrazo, garra derecha y garra izquierda) y
     escribe una malla STL por eslabón, en el "marco del brazo" (el mismo de dividir_brazo.py): coordenadas del ensamblado con el
     origen en el centro de la base del brazo y z medido desde la cara superior de la placa de arriba. No se gira ni se espeja nada:
     en este marco el brazo apunta hacia +x, y en el robot eso es hacia atrás.
  2. Imprime las cotas de las articulaciones, los límites y las masas, listas para pegar en hardware/cad/dimensions.yaml.

POR QUÉ NO SE USA EL URDF EXPORTADO TAL CUAL
  El exportador de Fusion deja un árbol inválido: 3 raíces sueltas y dos piezas con dos padres (el brazo principal por el servo del codo
  y la garra izquierda por el engranaje), porque Fusion agrupa las piezas rígidas y el exportador no las resuelve. Tampoco son confiables
  las orientaciones de los ejes cuando se encadenan los marcos. Lo que SÍ es confiable: las mallas vienen en coordenadas del mundo del
  ensamblado, y las posiciones de las articulaciones (en esas mismas coordenadas, comprobado contra la geometría de las mallas).
  Los ejes se fijan acá según la geometría: base vertical (z), hombro y codo horizontales (y), garras verticales (z).

Convención de los ángulos del modelo (cero = pose de reposo, brazo mirando al frente):
  base      eje +z, positivo = hacia la izquierda;  límite ±100° (en Fusion: reposo -180°, límites -280° y -80°)
  hombro    eje +y, positivo = el brazo principal se inclina hacia adelante;  límites -85° a +80°
            (el exportador usa el sentido contrario, +85° atrás y -80° adelante: el rango físico es el mismo)
  codo      eje +y, positivo = el antebrazo baja;  límites -130° a +50°
  garra     eje -z; derecha 0° a +85° (abre con positivo), la izquierda imita a la derecha con signo contrario
"""
import re
import struct
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

Z_PLACA_SUPERIOR = 64.0     # mm: cara superior de la placa de arriba del chasis, en el ensamblado
RHO_PLA = 1.24e-6           # kg/mm3: PLA macizo; la masa real depende del relleno, por eso las masas son provisorias
MASA_SERVO = 0.0134         # kg: MG90S (el CAD les pone 59 g porque los modela macizos)

# Qué pieza va con qué eslabón (nombre de la malla sin "_1.stl")
ESLABONES = {
    'arm_base': ['ARM2-CUDAR-0-1-10-Base-1'],
    'arm_turret': ['ARM2-CUDAR-0-1-130-Plato-circular', 'Soporte-Brazo-Princ.', 'Servo-hombro'],
    'arm_upper': ['Brazo-principal---Art.-Hombro', 'Servo-codo'],
    'arm_forearm': ['Brazo-secundario---Art.-Codo', 'Servo-Garra', 'Engranaje-conductor'],
    'arm_claw_a': ['Garra-derecha'],
    'arm_claw_b': ['Garra-izquierda', 'Engranaje-conducido'],
}
SERVOS = {'Servo-hombro', 'Servo-codo', 'Servo-Garra'}
# Articulaciones del URDF exportado: la base (Revolución-15), el hombro (-20), el codo (-21) y las garras (-24 derecha, -25 izquierda)
JOINTS = {'base': 'Revolución-15', 'hombro': 'Revolución-20', 'codo': 'Revolución-21', 'garra_a': 'Revolución-24', 'garra_b': 'Revolución-25'}


def leer_stl(ruta):
    """Triángulos de un STL binario, en mm: arreglo (n, 3, 3)."""
    with open(ruta, 'rb') as f:
        f.read(80)
        n = struct.unpack('<I', f.read(4))[0]
        d = np.frombuffer(f.read(50 * n), dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    return d['v'].reshape(-1, 3, 3).astype(float)


def escribir_stl(ruta, tri):
    n = len(tri)
    d = np.zeros(n, dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    largo = np.linalg.norm(normal, axis=1, keepdims=True)
    d['n'] = normal / np.where(largo == 0, 1, largo)
    d['v'] = tri.reshape(n, 9)
    with open(ruta, 'wb') as f:
        f.write(b'importar_brazo_v5.py'.ljust(80, b' '))
        f.write(struct.pack('<I', n))
        f.write(d.tobytes())


def volumen_mm3(tri):
    """Volumen de una malla cerrada (suma de tetraedros con signo)."""
    return abs(np.einsum('ij,ij->i', tri[:, 0], np.cross(tri[:, 1], tri[:, 2])).sum() / 6.0)


def floats(txt):
    return np.array([float(x) for x in txt.split()])


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    entrada, salida = Path(sys.argv[1]).expanduser(), Path(sys.argv[2]).expanduser()
    urdf = next(entrada.glob('*.urdf'))
    raiz = ET.parse(urdf).getroot()
    j = {}
    for clave, nombre in JOINTS.items():
        e = next(x for x in raiz.findall('joint') if x.get('name') == nombre)
        o = e.find('origin')
        lim = e.find('limit')
        j[clave] = (floats(o.get('xyz')) * 1000.0, floats(o.get('rpy')),
                    (float(lim.get('lower')), float(lim.get('upper'))) if lim is not None else None)

    # Marco del brazo: origen en el eje de giro de la base (x, y) y z desde la cara superior de la placa de arriba
    origen = np.array([j['base'][0][0], j['base'][0][1], Z_PLACA_SUPERIOR])

    # Cotas de las articulaciones en el marco del brazo (mm). Comprobado contra la geometría: el hombro cae en la ménsula, el codo
    # arriba del brazo principal y las garras en el extremo del antebrazo. Los de las garras vienen relativos al codo y con el marco
    # del codo girado 90° sobre x (el exportador intercambia y con z).
    hombro = j['hombro'][0] - origen
    codo = j['codo'][0] - origen
    giro_x90 = lambda v: np.array([v[0], -v[2], v[1]])          # Rx(+90°)
    garra_a = codo + giro_x90(j['garra_a'][0])
    garra_b = codo + giro_x90(j['garra_b'][0])
    salida.mkdir(parents=True, exist_ok=True)

    print(f'Marco del brazo: origen en el chasis = ({origen[0]:.2f}, {origen[1]:.2f}, {origen[2]:.1f}) mm del ensamblado')
    print(f'  -> en base_link (x adelante, y izquierda): base_x = {-origen[0]:.2f}, base_y = {-origen[1]:.2f}   (el marco del brazo va girado 180°)')
    masas, cajas = {}, {}
    print('\nMallas escritas:')
    for eslabon, piezas in ESLABONES.items():
        tris, masa = [], 0.0
        for p in piezas:
            t = leer_stl(entrada / 'meshes' / f'{p}_1.stl')
            masa += MASA_SERVO if p in SERVOS else volumen_mm3(t) * RHO_PLA
            tris.append(t - origen)
        t = np.concatenate(tris)
        escribir_stl(salida / f'{eslabon}.stl', t)
        lo, hi = t.reshape(-1, 3).min(0), t.reshape(-1, 3).max(0)
        masas[eslabon], cajas[eslabon] = masa, (hi - lo) / 1000.0
        print(f'  {eslabon + ".stl":18s} {len(t):6d} triángulos  masa ~{masa * 1000:6.1f} g  caja {hi[0]-lo[0]:5.0f} x {hi[1]-lo[1]:4.0f} x {hi[2]-lo[2]:4.0f} mm')

    # Punta de las garras (punto de agarre): extremo de las dos garras, a mitad de camino entre ellas, cerradas
    puntas = np.concatenate([leer_stl(entrada / 'meshes' / f'{p}_1.stl') - origen for p in ('Garra-derecha', 'Garra-izquierda')]).reshape(-1, 3)
    cerca = puntas[puntas[:, 0] > puntas[:, 0].max() - 5.0]
    punta = np.array([puntas[:, 0].max(), cerca[:, 1].mean(), cerca[:, 2].mean()])

    g = lambda v: f'x: {v[0]:.2f}, y: {v[1]:.2f}, z: {v[2]:.2f}'
    print('\n--- para hardware/cad/dimensions.yaml (sección brazo, mm en el marco del brazo) ---')
    print(f'  base_x: {-origen[0]:.2f}\n  base_y: {-origen[1]:.2f}\n  base_z: 0.0\n  eje_giro_z: 32.0')
    print(f'  hombro: {{{g(hombro)}}}\n  codo: {{{g(codo)}}}\n  garra_a: {{{g(garra_a)}}}\n  garra_b: {{{g(garra_b)}}}\n  punta: {{{g(punta)}}}')
    print('\n--- masas provisorias (kg) y cajas (m) para las inercias ---')
    for e in ESLABONES:
        print(f'  {e}: masa {masas[e]:.4f}, caja {cajas[e][0]:.3f} {cajas[e][1]:.3f} {cajas[e][2]:.3f}')
    print('\n--- límites del exportador (rad) ---')
    for k, v in j.items():
        if v[2]:
            print(f'  {k}: {v[2][0]:.4f} a {v[2][1]:.4f}  ({np.degrees(v[2][0]):.0f}° a {np.degrees(v[2][1]):.0f}°)')


if __name__ == '__main__':
    main()
