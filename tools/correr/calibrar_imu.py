#!/usr/bin/env python3
"""
Calibra el IMU de la S3 desde la terminal (lo mismo que el botón del panel remoto).

El robot tiene que estar QUIETO ~2 s. Correrlo ANTES del launch: la S3 atiende a un solo
programa a la vez.

    python3 tools/correr/calibrar_imu.py [--robot 192.168.0.111]
"""
import argparse
import socket
import sys
import time

PUERTO = 4210


def pedir(sock, robot, texto, espera, prefijo):
    """Manda texto y espera una línea que empiece con prefijo."""
    sock.sendto(texto.encode(), (robot, PUERTO))
    fin = time.monotonic() + espera
    while time.monotonic() < fin:
        sock.settimeout(max(0.05, fin - time.monotonic()))
        try:
            datos, _ = sock.recvfrom(2048)
        except socket.timeout:
            break
        for linea in datos.decode(errors='replace').splitlines():
            if linea.startswith(prefijo):
                return linea
    return None


def main():
    p = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    p.add_argument('--robot', default='192.168.0.111', help='IP de la S3')
    a = p.parse_args()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('', 0))
    hola = None
    for _ in range(3):
        hola = pedir(sock, a.robot, 'hola', 1.0, 'HOLA')
        if hola:
            break
    if not hola:
        print(f'La S3 ({a.robot}) no responde: ¿robot prendido? ¿launch o panel abiertos?')
        return 1
    print(f'S3: {hola}')
    ok = pedir(sock, a.robot, 'cal', 2.0, 'OK')
    if not ok:
        print('La S3 no confirmó la calibración: probá de nuevo')
        return 1
    print(f'S3: {ok}')
    for i in range(3, 0, -1):
        print(f'  quieto... {i}', flush=True)
        time.sleep(1.0)
    print('IMU calibrado.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
