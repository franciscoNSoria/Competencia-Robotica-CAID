#!/usr/bin/env python3
"""
Paso 1 del agarre por visión, solo: el servo de la cámara sigue al cubo. No usa ROS ni mueve las
ruedas ni el brazo. La lógica (y su explicación) está en
ros2_ws/src/caid_puente/caid_puente/agarre_vision.py (la misma que usa Brazo PRO).

Cada corrida se graba en ~/caid_datos/agarre/seguir_<fecha>.mp4 (video con dibujos) y .csv.

Uso:
    python3 tools/agarre/seguir_cubo.py                  # cubo más grande (el más cercano)
    python3 tools/agarre/seguir_cubo.py --color verde    # solo ese color
    python3 tools/agarre/seguir_cubo.py --fijar          # se queda quieto al centrarlo (como en Brazo PRO)
    python3 tools/agarre/seguir_cubo.py --sin-ventana --sin-grabar
q (en la ventana) o Ctrl+C para salir; b = soltar la medición fijada. Deja el servo donde quedó.
"""
import argparse
import os
import sys
import time

import cv2

RAIZ = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
for paquete in ('caid_vision', 'caid_puente'):
    sys.path.insert(0, os.path.join(RAIZ, 'ros2_ws', 'src', paquete))
from caid_puente.agarre_vision import CAM_IP, Seguidor  # noqa: E402


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--cam', default=CAM_IP, help='IP de la ESP32-CAM')
    p.add_argument('--color', choices=('rojo', 'verde', 'azul'))
    p.add_argument('--fijar', action='store_true')
    p.add_argument('--sin-ventana', action='store_true')
    p.add_argument('--sin-grabar', action='store_true')
    a = p.parse_args()

    s = Seguidor(a.cam, a.color, fijar=a.fijar, grabar=not a.sin_grabar)
    s.start()
    print('Ctrl+C (o q en la ventana) para salir')
    visto = None
    try:
        while s.is_alive():
            texto = s.estado['texto']
            if texto != visto:
                print('\r' + texto.ljust(90), end='', flush=True)
                visto = texto
            if a.sin_ventana:
                time.sleep(0.05)
                continue
            if s.cuadro is not None:
                cv2.imshow('seguir cubo', s.cuadro)
            k = cv2.waitKey(30) & 0xFF
            if k == ord('q'):
                break
            if k == ord('b'):
                s.buscar()
    except KeyboardInterrupt:
        pass
    finally:
        s.parar()
        s.join(timeout=3)
        print()
        if s.error:
            print(s.error)
        if getattr(s, 'archivo', None):
            print(f'grabado en {s.archivo}.mp4 / .csv')


if __name__ == '__main__':
    main()
