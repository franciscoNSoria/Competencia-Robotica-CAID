#!/usr/bin/env python3
"""Genera las cajas de colisión del brazo v5 a partir de las piezas del CAD, y las imprime como líneas de xacro.

Uso:  python3 tools/meshes/colisiones_brazo_v5.py CARPETA_EXPORTADA   (la misma de importar_brazo_v5.py)

Una caja por pieza (la caja envolvente de la pieza) y, para las garras, una serie de tramos a lo largo del dedo (cada TRAMO_MM de
largo) para que sigan su curva y dejen libre el hueco donde entra el cubo. Las cajas quedan en el marco del brazo (mm), el mismo de
las mallas; arm.xacro las pasa al marco de cada eslabón. Pegar la salida en arm.xacro si se vuelve a exportar el CAD.
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from importar_brazo_v5 import ESLABONES, JOINTS, Z_PLACA_SUPERIOR, floats, leer_stl   # noqa: E402
import xml.etree.ElementTree as ET   # noqa: E402

TRAMO_MM = 7.0          # largo de cada tramo de los dedos
X_DEDO_MM = 106.0       # desde acá (en el marco del brazo) la garra es "dedo"; antes es el cuerpo con el engranaje


def cajas_de_pieza(v):
    lo, hi = v.min(0), v.max(0)
    return [((lo + hi) / 2, hi - lo)]


def cajas_de_garra(v):
    """Cuerpo (todo lo que está antes de X_DEDO_MM) en una caja y el dedo en tramos."""
    out = []
    cuerpo = v[v[:, 0] < X_DEDO_MM]
    if len(cuerpo):
        out += cajas_de_pieza(cuerpo)
    dedo = v[v[:, 0] >= X_DEDO_MM]
    if len(dedo):
        x0 = dedo[:, 0].min()
        for i in range(int(np.ceil((dedo[:, 0].max() - x0) / TRAMO_MM))):
            t = dedo[(dedo[:, 0] >= x0 + i * TRAMO_MM) & (dedo[:, 0] <= x0 + (i + 1) * TRAMO_MM)]
            if len(t) > 3:
                out += cajas_de_pieza(t)
    return out


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    entrada = Path(sys.argv[1]).expanduser()
    raiz = ET.parse(next(entrada.glob('*.urdf'))).getroot()
    o = next(x for x in raiz.findall('joint') if x.get('name') == JOINTS['base']).find('origin')
    origen = floats(o.get('xyz')) * 1000.0
    origen = np.array([origen[0], origen[1], Z_PLACA_SUPERIOR])
    for eslabon, piezas in ESLABONES.items():
        print(f'<!-- {eslabon} -->')
        for p in piezas:
            v = leer_stl(entrada / 'meshes' / f'{p}_1.stl').reshape(-1, 3) - origen
            cajas = cajas_de_garra(v) if eslabon.startswith('arm_claw') and p.startswith('Garra') else cajas_de_pieza(v)
            for c, s in cajas:
                print(f'<xacro:caja cx="{c[0]:.1f}" cy="{c[1]:.1f}" cz="{c[2]:.1f}" sx="{max(s[0], 1.0):.1f}" sy="{max(s[1], 1.0):.1f}" '
                      f'sz="{max(s[2], 1.0):.1f}"/>   <!-- {p.replace("-", " ")} -->')      # XML no admite "--" dentro de un comentario


if __name__ == '__main__':
    main()
