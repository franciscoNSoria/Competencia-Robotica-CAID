#!/usr/bin/env python3
"""Genera el mundo de práctica del brazo: un piso, una torre de 108,5 mm de alto y un cubo de 20 mm encima.

    python3 gen_practica_brazo.py                      # torre cilíndrica de 26 mm (la real); escribe ../worlds/practica_brazo.world
    python3 gen_practica_brazo.py --distancia 190 --lateral 20 --giro-cubo 30
    python3 gen_practica_brazo.py --diametro 80        # como las torres de los mundos "_simple" (pedestal_lado_mm: 80)
    python3 gen_practica_brazo.py --cuadrada           # columna cuadrada (la de gen_maze.py por defecto)

El robot se pone en el origen mirando a +x (sim.launch.py: x:=0 y:=0 yaw:=0). La posición del cubo se da respecto del EJE DEL
BRAZO (que está a 8,4 mm del centro del chasis, dimensions.yaml): `distancia` hacia adelante y `lateral` hacia la izquierda, en mm.
El cubo es el del generador de laberintos (gen_maze.py): 20 mm, 9,9 g, fricción 1. La torre sube hasta la cara superior del 2.º piso
(108,5 mm), que es donde apoyan los cubos en la competencia. La torre real es un CILINDRO negro "un chiquito más grande que el cubo"
(5 a 7 mm más, dicho por Francisco el 02/12): unos 26 mm de diámetro; los mundos viejos usan 80 mm. Con la torre más ancha los dedos tienen menos lugar.
Para probar muchas posiciones sin regenerar el mundo, tools/sim/prueba_agarre.py los mueve con el servicio set_pose.
"""
import argparse
import math
from pathlib import Path

import yaml

RAIZ = Path(__file__).resolve().parents[4]
CUBO_M, CUBO_MASA_KG = 0.020, 0.0099
ALTURA_APOYO_M = 0.1085
DIAMETRO_TORRE_M = 0.026
MUNDO = 'ros2_world'


def modelo_caja(nombre, x, y, z, yaw, tam, estatica, masa=None, mu=None, color=(0.7, 0.7, 0.7)):
    inercia = ''
    if masa:
        i = masa * tam[0] * tam[0] / 6.0
        inercia = (f'<inertial><mass>{masa}</mass><inertia><ixx>{i:.4e}</ixx><iyy>{i:.4e}</iyy><izz>{i:.4e}</izz>'
                   f'<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>')
    surf = f'<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface>' if mu else ''
    return f'''    <model name="{nombre}">
      <static>{'true' if estatica else 'false'}</static>
      <pose>{x:.5f} {y:.5f} {z:.5f} 0 0 {yaw:.5f}</pose>
      <link name="link">
        {inercia}
        <collision name="colision"><geometry><box><size>{tam[0]} {tam[1]} {tam[2]}</size></box></geometry>{surf}</collision>
        <visual name="visual"><geometry><box><size>{tam[0]} {tam[1]} {tam[2]}</size></box></geometry>
          <material><ambient>{color[0]} {color[1]} {color[2]} 1</ambient><diffuse>{color[0]} {color[1]} {color[2]} 1</diffuse></material>
        </visual>
      </link>
    </model>
'''


def modelo_cilindro(nombre, x, y, z, radio, alto, color=(0.12, 0.12, 0.12)):
    return f'''    <model name="{nombre}">
      <static>true</static>
      <pose>{x:.5f} {y:.5f} {z:.5f} 0 0 0</pose>
      <link name="link">
        <collision name="colision"><geometry><cylinder><radius>{radio}</radius><length>{alto}</length></cylinder></geometry></collision>
        <visual name="visual"><geometry><cylinder><radius>{radio}</radius><length>{alto}</length></cylinder></geometry>
          <material><ambient>{color[0]} {color[1]} {color[2]} 1</ambient><diffuse>{color[0]} {color[1]} {color[2]} 1</diffuse></material>
        </visual>
      </link>
    </model>
'''


def generar(distancia_mm, lateral_mm, giro_cubo_deg, diametro_mm=DIAMETRO_TORRE_M * 1000, cuadrada=False):
    d = yaml.safe_load(open(RAIZ / 'hardware' / 'cad' / 'dimensions.yaml'))['brazo']
    x = d['base_x'] / 1000.0 + distancia_mm / 1000.0
    y = d['base_y'] / 1000.0 + lateral_mm / 1000.0
    yaw = math.radians(giro_cubo_deg)
    return f'''<?xml version="1.0"?>
<!-- Generado por scripts/gen_practica_brazo.py. No editar a mano. Cubo a {distancia_mm:g} mm adelante y {lateral_mm:g} mm a la izquierda del eje del brazo. -->
<sdf version="1.9">
  <world name="{MUNDO}">

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>

    <light type="directional" name="sun">
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>
          <material><ambient>0.55 0.55 0.55 1</ambient><diffuse>0.55 0.55 0.55 1</diffuse></material>
        </visual>
      </link>
    </model>

{modelo_caja('columna', x, y, ALTURA_APOYO_M / 2, 0.0, (diametro_mm / 1000, diametro_mm / 1000, ALTURA_APOYO_M), True, color=(0.8, 0.8, 0.75)) if cuadrada
 else modelo_cilindro('columna', x, y, ALTURA_APOYO_M / 2, diametro_mm / 2000, ALTURA_APOYO_M)}
{modelo_caja('cubo', x, y, ALTURA_APOYO_M + CUBO_M / 2 + 0.0002, yaw, (CUBO_M, CUBO_M, CUBO_M), False, masa=CUBO_MASA_KG, mu=1.0, color=(0.9, 0.1, 0.1))}
  </world>
</sdf>
'''


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--distancia', type=float, default=180.0, help='mm hacia adelante desde el eje del brazo (por defecto 180)')
    ap.add_argument('--lateral', type=float, default=0.0, help='mm hacia la izquierda (por defecto 0)')
    ap.add_argument('--giro-cubo', type=float, default=0.0, help='giro del cubo sobre su eje vertical, en grados')
    ap.add_argument('--diametro', type=float, default=DIAMETRO_TORRE_M * 1000, help='diámetro de la torre en mm (por defecto 26)')
    ap.add_argument('--cuadrada', action='store_true', help='columna cuadrada en vez de cilindro')
    ap.add_argument('--salida', default=str(Path(__file__).resolve().parents[1] / 'worlds' / 'practica_brazo.world'))
    a = ap.parse_args()
    Path(a.salida).write_text(generar(a.distancia, a.lateral, a.giro_cubo, a.diametro, a.cuadrada), encoding='utf-8')
    print('escrito', a.salida)


if __name__ == '__main__':
    main()
