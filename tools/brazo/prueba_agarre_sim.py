#!/usr/bin/env python3
"""Prueba de agarre en Gazebo: pone el cubo en muchas posiciones y mide, con la física, desde dónde el brazo logra levantarlo.

Antes (en otra terminal, con el entorno de ROS cargado):
    python3 ros2_ws/src/caid_gazebo/scripts/gen_practica_brazo.py          # una vez
    cd ros2_ws && colcon build --packages-select caid_description caid_bringup caid_gazebo && source install/setup.bash
    ros2 launch caid_bringup sim.launch.py world:=$(ros2 pkg prefix caid_gazebo)/share/caid_gazebo/worlds/practica_brazo.world \\
        arm:=actuated gui:=false rviz:=false x:=0 y:=0 yaw:=0

Después:
    python3 tools/brazo/prueba_agarre_sim.py                        # barrido por defecto
    python3 tools/brazo/prueba_agarre_sim.py --uno 190 20 30        # un solo intento: x mm, y mm, giro del cubo en grados
    python3 tools/brazo/prueba_agarre_sim.py --distancias 150 170 190 --laterales -30 0 30 --giros 0 45

Cada intento: pone la columna y el cubo, le pide un plan a planificador_agarre.py, apunta, estira, abre, se acerca, cierra y levanta.
Éxito = el cubo queda al menos 12 mm más arriba que su apoyo, sostenido por las garras, 2 s después de levantar. Las posiciones son
las del centro del cubo en base_link (el robot está en el origen mirando a +x). Guarda un CSV en ~/caid_datos/brazo/.
"""
import argparse
import csv
import math
import os
import re
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from planificador_agarre import Brazo, DEG, Z_CENTRO_CUBO_MM   # noqa: E402

MUNDO = 'ros2_world'
APOYO_Z = 0.1085 + 0.010                      # centro del cubo apoyado sobre la columna (m)
ARTICULACIONES = ('base', 'hombro', 'codo', 'garra')
NOMBRES = {'base': 'arm_yaw_joint', 'hombro': 'arm_shoulder_joint', 'codo': 'arm_elbow_joint', 'garra': 'arm_claw_a_joint'}


def gz_pose(nombre):
    """Posición (x, y, z) del modelo dinámico `nombre`, leída del tópico de poses de Gazebo; None si no aparece."""
    r = subprocess.run(['gz', 'topic', '-e', '-t', f'/world/{MUNDO}/dynamic_pose/info', '-n', '1'], capture_output=True, text=True, timeout=10)
    m = re.search(r'name: "%s"\s+id: \d+\s+position \{\s+x: ([-\d.e]+)\s+(?:y: ([-\d.e]+)\s+)?(?:z: ([-\d.e]+))?' % nombre, r.stdout)
    if not m:
        return None
    return tuple(float(v) if v else 0.0 for v in m.groups())


def gz_pose_robot():
    """(x, y, yaw) del robot en el mundo. Las ruedas son libres: si el brazo empuja algo, el robot se corre, y el cubo hay que
    ponerlo respecto de DONDE ESTÁ el robot, no respecto del origen."""
    r = subprocess.run(['gz', 'topic', '-e', '-t', f'/world/{MUNDO}/dynamic_pose/info', '-n', '1'], capture_output=True, text=True, timeout=10)
    m = re.search(r'name: "caid_bot"\s+id: \d+\s+position \{([^}]*)\}\s+orientation \{([^}]*)\}', r.stdout)
    if not m:
        return 0.0, 0.0, 0.0
    num = lambda bloque, k: float(next(iter(re.findall(k + r': ([-\d.e]+)', bloque)), 0.0))     # noqa: E731
    return num(m.group(1), 'x'), num(m.group(1), 'y'), 2 * math.atan2(num(m.group(2), 'z'), num(m.group(2), 'w'))


def gz_poner(nombre, x, y, z, yaw=0.0):
    req = (f'name: "{nombre}" position: {{x: {x:.5f} y: {y:.5f} z: {z:.5f}}} '
           f'orientation: {{x: 0 y: 0 z: {math.sin(yaw / 2):.6f} w: {math.cos(yaw / 2):.6f}}}')
    r = subprocess.run(['gz', 'service', '-s', f'/world/{MUNDO}/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                        '--timeout', '3000', '--req', req], capture_output=True, text=True, timeout=10)
    return 'true' in r.stdout


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--uno', nargs=3, type=float, metavar=('X', 'Y', 'GIRO'), help='un solo intento')
    ap.add_argument('--distancias', nargs='+', type=float, default=[120, 150, 170, 190, 200], help='mm adelante del eje del brazo')
    ap.add_argument('--laterales', nargs='+', type=float, default=[-40, 0, 40], help='mm a la izquierda del eje')
    ap.add_argument('--giros', nargs='+', type=float, default=[0, 45], help='giro del cubo (grados)')
    ap.add_argument('--seg', type=float, default=1.5, help='segundos por tramo de movimiento')
    ap.add_argument('--verbose', action='store_true', help='muestra los ángulos reales y la altura del cubo tras cada etapa')
    a = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64

    rclpy.init()
    nodo = Node('prueba_agarre')
    pubs = {k: nodo.create_publisher(Float64, f'/sim/arm/{k}/cmd', 10) for k in ('yaw', 'shoulder', 'elbow', 'claw_a', 'claw_b')}
    est = {}
    nodo.create_subscription(JointState, '/sim/joint_states', lambda m: est.update(dict(zip(m.name, m.position))), 10)

    def espera(s):
        t = time.time() + s
        while time.time() < t:
            rclpy.spin_once(nodo, timeout_sec=0.01)

    def publicar(p):
        pubs['yaw'].publish(Float64(data=p['base']))
        pubs['shoulder'].publish(Float64(data=p['hombro']))
        pubs['elbow'].publish(Float64(data=p['codo']))
        pubs['claw_a'].publish(Float64(data=p['garra']))
        pubs['claw_b'].publish(Float64(data=-p['garra']))

    actual = {'base': 0.0, 'hombro': 0.0, 'codo': 0.0, 'garra': 0.0}

    def mover(pose, seg):
        """Interpola en el espacio de las articulaciones y espera a que el brazo llegue."""
        ini, n = dict(actual), max(int(seg * 50), 1)
        for i in range(1, n + 1):
            f = i / n
            publicar({k: ini[k] + (pose[k] - ini[k]) * f for k in ARTICULACIONES})
            espera(0.02)
        actual.update(pose)
        for _ in range(100):                                    # hasta 2 s para asentarse
            publicar(pose)
            espera(0.02)
            if all(abs(est.get(NOMBRES[k], 1e9) - pose[k]) < 0.03 for k in ARTICULACIONES):
                break

    def estado(etapa):
        if a.verbose:
            p = gz_pose('cubo')
            print(f'      [{etapa:10s}] ' + ' '.join(f'{k}={est.get(NOMBRES[k], float("nan")) / DEG:6.1f}' for k in ARTICULACIONES) +
                  f'  cubo z={p[2] * 1000 if p else float("nan"):6.1f} x={p[0] * 1000 if p else float("nan"):6.1f}')

    brazo = Brazo()
    esperar = time.time() + 15
    while 'arm_yaw_joint' not in est and time.time() < esperar:
        rclpy.spin_once(nodo, timeout_sec=0.1)
    if 'arm_yaw_joint' not in est:
        sys.exit('No recibo /sim/joint_states: ¿está corriendo sim.launch.py con arm:=actuated?')

    intentos = [tuple(a.uno)] if a.uno else [(d, l, g) for d in a.distancias for l in a.laterales for g in a.giros]
    carpeta = Path(os.path.expanduser('~/caid_datos/brazo'))
    carpeta.mkdir(parents=True, exist_ok=True)
    archivo = carpeta / time.strftime('agarres_%Y%m%d_%H%M%S.csv')
    cols = ['x_mm', 'y_mm', 'giro_cubo', 'r_mm', 'yaw_deg', 'inclinacion_deg', 'plan', 'exito', 'z_final_mm', 'motivo']
    filas = []
    ex, y0 = brazo.eje_x, brazo.eje_y
    print(f'{len(intentos)} intentos. Eje del brazo en base_link: ({ex:.1f}, {y0:.1f}) mm\n')
    print(' x_mm  y_mm giro |   r   yaw  incl | resultado')
    for (dist, lat, giro) in intentos:
        x, y = ex + dist, y0 + lat                               # centro del cubo en base_link (mm)
        mover({'base': 0.0, 'hombro': 0.0, 'codo': 0.0, 'garra': 0.0}, 1.0)
        # columna y cubo en su lugar, respecto de la pose REAL del robot (puede haberse corrido)
        rx, ry, ryaw = gz_pose_robot()
        wx = rx + (x * math.cos(ryaw) - y * math.sin(ryaw)) / 1000
        wy = ry + (x * math.sin(ryaw) + y * math.cos(ryaw)) / 1000
        gz_poner('columna', wx, wy, 0.1085 / 2, ryaw)
        gz_poner('cubo', wx, wy, APOYO_Z + 0.0002, ryaw + math.radians(giro))
        espera(1.0)
        if a.verbose:
            print(f'      robot en ({rx * 1000:.1f}, {ry * 1000:.1f}) mm, yaw {math.degrees(ryaw):.2f}°')
        plan = brazo.plan_agarre(x, y)
        fila = dict(zip(cols, [round(x, 1), round(y, 1), giro, '', '', '', 'no', 'no', '', '']))
        if not plan or not plan.get('ok'):
            fila['motivo'] = (plan or {}).get('motivo', 'sin plan')
            print(f'{dist:5.0f} {lat:5.0f} {giro:4.0f} | {"-":>4s} {"-":>5s} {"-":>5s} | NO LLEGA ({fila["motivo"][:60]})')
            filas.append(fila)
            continue
        fila.update(r_mm=round(plan['r'], 1), yaw_deg=round(plan['yaw'] / DEG, 1), inclinacion_deg=round(plan['inclinacion'] / DEG, 1), plan='si')
        cerrada0 = dict(plan['reposo'])
        mover({**cerrada0, 'garra': plan['preagarre']['garra']}, 0.8)            # abre las garras en reposo
        estado('abre')
        mover({**plan['preagarre'], 'base': plan['preagarre']['base']}, a.seg * 1.5)  # apunta y se estira hasta antes del cubo
        estado('preagarre')
        mover(plan['agarre'], a.seg)
        estado('agarre')
        mover(plan['cierre'], 1.0)
        espera(0.6)
        estado('cierre')
        mover(plan['levantar'], a.seg)
        espera(2.0)
        estado('levantar')
        p = gz_pose('cubo')
        z = p[2] if p else float('nan')
        fila['motivo'] = ''
        rx2, ry2, _ = gz_pose_robot()
        corrimiento = math.hypot(rx2 - rx, ry2 - ry) * 1000
        sube = (z - APOYO_Z) * 1000
        ok = p is not None and sube >= 12.0
        fila.update(exito='si' if ok else 'no', z_final_mm=round(z * 1000, 1),
                    motivo=(f'el cubo subió {sube:.0f} mm' if p else 'no encuentro el cubo') + f'; el robot se corrió {corrimiento:.0f} mm')
        print(f'{dist:5.0f} {lat:5.0f} {giro:4.0f} | {plan["r"]:4.0f} {plan["yaw"] / DEG:5.0f} {plan["inclinacion"] / DEG:5.0f} | '
              f'{"AGARRA" if ok else "falla"}  ({fila["motivo"]})')
        filas.append(fila)
        mover({**plan['levantar'], 'garra': plan['preagarre']['garra']}, 0.6)    # suelta
        mover({'base': 0.0, 'hombro': 0.0, 'codo': 0.0, 'garra': 0.0}, 1.5)
    with open(archivo, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows(filas)
    hechos = [f for f in filas if f['plan'] == 'si']
    print(f'\n{sum(f["exito"] == "si" for f in hechos)} de {len(hechos)} planes agarraron ({len(filas) - len(hechos)} no llegan). CSV: {archivo}')
    mover({'base': 0.0, 'hombro': 0.0, 'codo': 0.0, 'garra': 0.0}, 1.0)
    nodo.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
