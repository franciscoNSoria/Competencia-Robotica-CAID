#!/usr/bin/env python3
"""
Actualiza el firmware de la ESP32-S3 por Wi-Fi (sin sacarla del auto ni conectar el USB).

    cd firmware/s3_remoto && idf.py build          # compila (en una terminal con ESP-IDF, sin ROS)
    python3 tools/remoto/ota.py                    # busca el robot solo y le manda firmware/s3_remoto/build/s3_remoto.bin
    python3 tools/remoto/ota.py --robot 192.168.0.111

El robot recibe el .bin por HTTP (puerto 8032), lo escribe en la copia de la app que NO esta corriendo, verifica el SHA256 y
reinicia. Si el firmware nuevo no logra conectarse al Wi-Fi y vivir 10 s, el bootloader vuelve al anterior en el proximo reinicio
(apagar y prender el robot alcanza). Revisa la imagen ANTES de mandarla: tiene que ser de s3_remoto y de ESP32-S3.

AL REINICIAR LOS SERVOS QUEDAN SUELTOS (sin pulso): sostener el brazo o dejarlo en reposo antes de actualizar.
La clave (X-Token) se lee de OTA_TOKEN en firmware/s3_remoto/main/secrets.h; si no esta definida es "caid".
"""
import argparse
import http.client
import os
import re
import socket
import sys
import time

RAIZ = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
BIN = os.path.join(RAIZ, 'firmware', 's3_remoto', 'build', 's3_remoto.bin')
SECRETS = os.path.join(RAIZ, 'firmware', 's3_remoto', 'main', 'secrets.h')
PUERTO_OTA = 8032
PUERTO_UDP = 4210
PROYECTO = 's3_remoto'
ESP32S3 = 9                      # esp_chip_id_t del ESP32-S3


class OtaError(Exception):
    pass


def token(ruta=SECRETS):
    """OTA_TOKEN de secrets.h (la linea no puede estar comentada); si no, la clave por defecto del firmware."""
    try:
        with open(ruta, encoding='utf-8') as f:
            m = re.search(r'(?m)^\s*#\s*define\s+OTA_TOKEN\s+"([^"\n]*)"', f.read())
        if m:
            return m.group(1)
    except OSError:
        pass
    return 'caid'


def revisar_imagen(datos):
    """Comprueba la cabecera del .bin (la misma que revisa el robot) y devuelve la version del firmware."""
    if len(datos) < 100000:
        raise OtaError('el archivo es muy chico para ser el firmware: tiene que ser build/s3_remoto.bin')
    if datos[0] != 0xE9:
        raise OtaError('eso no es una imagen de ESP32: tiene que ser el .bin que genera idf.py build')
    if int.from_bytes(datos[12:14], 'little') != ESP32S3:
        raise OtaError('la imagen no es para ESP32-S3')
    desc = datos[24 + 8:24 + 8 + 256]                       # esp_image_header_t (24) + esp_image_segment_header_t (8)
    if int.from_bytes(desc[0:4], 'little') != 0xABCD5432:
        raise OtaError('la imagen no trae la descripcion de la app (no es un .bin de la app)')
    nombre = desc[48:80].split(b'\0')[0].decode(errors='replace')
    if nombre != PROYECTO:
        raise OtaError(f'esa imagen es de "{nombre}", no de {PROYECTO}')
    return desc[16:48].split(b'\0')[0].decode(errors='replace')


def subir(ip, ruta=BIN, clave=None, progreso=None, puerto=PUERTO_OTA):
    """Manda el .bin al robot. progreso(fraccion) se llama mientras sube. Devuelve la version enviada.
    Lanza OtaError con un mensaje claro si algo sale mal; el robot no cambia nada si falla antes de terminar."""
    try:
        with open(ruta, 'rb') as f:
            datos = f.read()
    except OSError as e:
        raise OtaError(f'no puedo leer {ruta}: {e}. Compilalo antes con idf.py build')
    version = revisar_imagen(datos)
    c = http.client.HTTPConnection(ip, puerto, timeout=30)
    try:
        c.putrequest('POST', '/ota')
        c.putheader('X-Token', clave if clave is not None else token())
        c.putheader('Content-Type', 'application/octet-stream')
        c.putheader('Content-Length', str(len(datos)))
        c.endheaders()
        enviado = 0
        try:
            while enviado < len(datos):
                trozo = datos[enviado:enviado + 4096]
                c.send(trozo)
                enviado += len(trozo)
                if progreso:
                    progreso(enviado / len(datos))
        except (BrokenPipeError, ConnectionResetError):
            pass                                            # el robot rechazo y corto: abajo se lee el motivo
        r = c.getresponse()
        cuerpo = r.read().decode(errors='replace').strip()
        if r.status != 200:
            raise OtaError(f'el robot rechazo la actualizacion ({r.status}): {cuerpo}')
    except OSError as e:
        raise OtaError(f'no pude hablar con el robot en {ip}:{puerto}: {e}')
    finally:
        c.close()
    return version


def hola(ip, espera=1.0):
    """Le pregunta al robot su version por UDP. Devuelve el texto ("s3_remoto 0.3.0") o None si no contesta."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(espera)
    try:
        s.sendto(b'hola', (ip, PUERTO_UDP))
        while True:
            datos, _ = s.recvfrom(512)
            for linea in datos.decode(errors='replace').splitlines():
                if linea.startswith('HOLA'):
                    return linea[5:].strip()
    except OSError:
        return None
    finally:
        s.close()


def esperar_robot(ip, timeout=60):
    """Despues de actualizar: espera a que el robot vuelva a contestar y devuelve su version."""
    time.sleep(3)                                           # reinicia ~1 s despues de responder
    fin = time.time() + timeout
    while time.time() < fin:
        v = hola(ip)
        if v:
            return v
        time.sleep(1)
    return None


def buscar_robot(espera=4.0):
    """Busca al robot con un "hola" de broadcast por cada interfaz de red. Devuelve su IP o None."""
    from panel_remoto import broadcasts
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    s.settimeout(0.3)
    fin = time.time() + espera
    try:
        while time.time() < fin:
            for d in broadcasts():
                try:
                    s.sendto(b'hola', (d, PUERTO_UDP))
                except OSError:
                    pass
            try:
                datos, de = s.recvfrom(512)
                if datos.startswith(b'HOLA'):
                    return de[0]
            except socket.timeout:
                pass
    finally:
        s.close()
    return None


def main():
    ap = argparse.ArgumentParser(description='Actualiza el firmware de la ESP32-S3 por Wi-Fi')
    ap.add_argument('--robot', help='IP del robot (si no se da, lo busca por la red)')
    ap.add_argument('--bin', default=BIN, help=f'imagen a enviar (por defecto {os.path.relpath(BIN)})')
    ap.add_argument('--clave', default=None, help='clave X-Token (por defecto OTA_TOKEN de secrets.h, o "caid")')
    args = ap.parse_args()

    ip = args.robot or buscar_robot()
    if not ip:
        sys.exit('No encuentro al robot en la red. Prendelo, esperá ~10 s y probá con --robot <IP>')
    antes = hola(ip)
    print(f'Robot en {ip}: {antes or "sin respuesta UDP"}')
    try:
        revisar_imagen(open(args.bin, 'rb').read())
    except (OtaError, OSError) as e:
        sys.exit(f'ERROR: {e}')
    print(f'Enviando {os.path.relpath(args.bin)} ... el brazo va a quedar SUELTO al reiniciar.')

    ultimo = [-1]

    def barra(f):
        if int(f * 100) != ultimo[0]:                       # una vez por cada 1 %
            ultimo[0] = int(f * 100)
            print(f'\r  {f * 100:5.1f} %', end='', flush=True)

    try:
        version = subir(ip, args.bin, args.clave, barra)
    except OtaError as e:
        print()
        sys.exit(f'ERROR: {e}')
    print(f'\nEnviado ({version}). El robot esta reiniciando...')
    despues = esperar_robot(ip)
    if despues:
        print(f'Listo: el robot volvio con {despues}')
        print('Si no se conecta al Wi-Fi en ~10 s vuelve solo al firmware anterior al reiniciarlo.')
    else:
        sys.exit('El robot no volvio a contestar en 60 s. Apagalo y prendelo; si el firmware nuevo no se conecta, vuelve al anterior.')


if __name__ == '__main__':
    main()
