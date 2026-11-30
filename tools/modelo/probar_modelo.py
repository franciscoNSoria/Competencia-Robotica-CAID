#!/usr/bin/env python3
"""Prueba el modelo YOLO11s-pose (flechas y cubos) con el video de la ESP32-CAM.

Clases: azul, roja, verde (flechas) y cubo_azul, cubo_rojo, cubo_verde.
En las flechas el modelo marca 2 keypoints; con ellos se calcula el angulo.

El modelo corre en la PC (la ESP32 no puede correr un .pt): la PC lee el stream
MJPEG de la camara, detecta y muestra el resultado en una ventana.

Instalar (una vez, dentro del .venv):
    pip install ultralytics opencv-python openvino

Usa por defecto best_openvino_model/ (el mismo best.pt exportado a OpenVINO, ~1.6x mas
rapido en CPU Intel). Para volver a generarlo:
    yolo export model=best.pt format=openvino imgsz=640
Para usar el original: --pesos best.pt

Corre en el NPU (Intel AI Boost) si esta disponible: ~20 ms por cuadro contra ~67 ms en
CPU. Para forzar el procesador: --dispositivo cpu

Usar:
    python3 probar_modelo.py --fuente http://172.16.0.57:81/stream    # usa best.pt de esta carpeta
    python3 probar_modelo.py --fuente 0                                # webcam
    python3 probar_modelo.py --fuente foto.jpg                         # una imagen

Teclas: q = salir, s = guardar captura.
Recordatorio: la ESP32-CAM entrega el stream a UN solo cliente; cerra el panel
web o el visor antes de correr esto.
"""
import argparse
import math
import threading
from pathlib import Path
import time
import urllib.request

import cv2
import numpy as np
from ultralytics import YOLO

CACHE_OPENVINO = Path(__file__).with_name('cache_openvino')


def preparar_openvino():
    """Hace que OpenVINO guarde el modelo compilado: compilar para el NPU tarda ~30 s, con cache ~1 s.

    Devuelve 'npu' si el NPU esta disponible, si no 'cpu'.
    """
    try:
        import openvino as ov
    except ImportError:
        return 'cpu'
    base = ov.Core

    class CoreConCache(base):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            self.set_property({'CACHE_DIR': str(CACHE_OPENVINO)})

    ov.Core = CoreConCache  # ultralytics crea su propio ov.Core(); asi tambien usa la cache
    return 'npu' if 'NPU' in base().available_devices else 'cpu'


class LectorStream:
    """Lee el stream en un hilo y se queda solo con el cuadro mas nuevo (evita retraso).

    Para URLs http (ESP32-CAM) lee el MJPEG a mano: busca cada JPEG entre sus marcas
    de inicio (FFD8) y fin (FFD9). El lector de OpenCV/FFmpeg se traba con este stream.
    Si se corta, se reconecta solo.
    """

    def __init__(self, fuente):
        self.fuente = fuente
        self.jpeg = None      # ultimo JPEG crudo (http); se decodifica solo el que se usa
        self.cuadro = None    # ultimo cuadro (webcam / video)
        self.lock = threading.Lock()
        self.es_http = isinstance(fuente, str) and fuente.startswith('http')
        if self.es_http:
            self.cap = None
            self.vivo = self._probar_http()
            destino = self._leer_http
        else:
            self.cap = cv2.VideoCapture(fuente)
            self.vivo = self.cap.isOpened()
            destino = self._leer_cv
        if self.vivo:
            threading.Thread(target=destino, daemon=True).start()

    def _probar_http(self):
        try:
            urllib.request.urlopen(self.fuente, timeout=5).close()
            return True
        except Exception as e:
            print('Error conectando a la camara:', e)
            return False

    def _leer_http(self):
        while self.vivo:
            try:
                with urllib.request.urlopen(self.fuente, timeout=5) as r:
                    buf = b''
                    while self.vivo:
                        trozo = r.read(16384)
                        if not trozo:
                            break
                        buf += trozo
                        fin = buf.rfind(b'\xff\xd9')
                        if fin < 0:
                            continue
                        ini = buf.rfind(b'\xff\xd8', 0, fin)
                        if ini >= 0:
                            with self.lock:
                                self.jpeg = buf[ini:fin + 2]
                        buf = buf[fin + 2:]
            except Exception as e:
                print('Stream cortado, reconectando...', e)
                time.sleep(0.5)

    def _leer_cv(self):
        while self.vivo:
            ok, c = self.cap.read()
            if not ok:
                time.sleep(0.05)
                continue
            with self.lock:
                self.cuadro = c

    def leer(self):
        with self.lock:
            c, self.cuadro = self.cuadro, None
            j, self.jpeg = self.jpeg, None
        if j is not None:
            c = cv2.imdecode(np.frombuffer(j, np.uint8), cv2.IMREAD_COLOR)
        return c

    def cerrar(self):
        self.vivo = False
        if self.cap is not None:
            self.cap.release()


def describir(r):
    """Texto por deteccion: clase, confianza, centro, ancho y (flechas) angulo de los keypoints."""
    kps = r.keypoints.xy.cpu().numpy() if r.keypoints is not None else None
    lineas = []
    for i, b in enumerate(r.boxes):
        clase = r.names[int(b.cls)]
        x1, y1, x2, y2 = (float(v) for v in b.xyxy[0])
        t = f'{clase:>10} {float(b.conf):.2f}  centro_x={(x1 + x2) / 2:.0f}  ancho={x2 - x1:.0f}'
        if kps is not None and not clase.startswith('cubo') and len(kps[i]) >= 2:
            (ax, ay), (bx, by) = kps[i][:2]
            # Del keypoint 0 al 1, en grados: 0 = derecha, 90 = arriba, 180 = izquierda.
            # Confirmar en el dataset cual keypoint es la punta y cual la cola.
            t += f'  angulo={math.degrees(math.atan2(ay - by, bx - ax)):.0f}'
        lineas.append(t)
    return lineas


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    aqui = Path(__file__).parent
    por_defecto = aqui / 'best_openvino_model'          # export OpenVINO: ~1.6x mas rapido en CPU Intel
    if not por_defecto.exists():
        por_defecto = aqui / 'best.pt'
    ap.add_argument('--pesos', default=str(por_defecto),
                    help='best_openvino_model/ (por defecto, mas rapido) o best.pt (el original)')
    ap.add_argument('--fuente', default='http://172.16.0.57:81/stream',
                    help='URL del stream de la ESP32-CAM, indice de webcam (0) o ruta de una imagen')
    ap.add_argument('--conf', type=float, default=0.5, help='confianza minima (0-1)')
    ap.add_argument('--imgsz', type=int, default=640, help='tamano de inferencia (se entreno con 640). El modelo OpenVINO esta exportado a 640: usar 640 con el')
    ap.add_argument('--dispositivo', default=None,
                    help='npu o cpu. Por defecto: npu si esta disponible (solo con el modelo OpenVINO)')
    args = ap.parse_args()

    if 'openvino' in Path(args.pesos).name:
        npu = preparar_openvino()
        if args.dispositivo is None:
            args.dispositivo = npu
    elif args.dispositivo is None:
        args.dispositivo = 'cpu'
    modelo = YOLO(args.pesos, task='pose')
    print('Dispositivo:', args.dispositivo, '(la primera vez en npu tarda ~30 s en compilar)' if args.dispositivo == 'npu' else '')
    print('Modelo:', args.pesos)
    print('Clases del modelo:', modelo.names)

    # Imagen suelta
    if args.fuente.lower().endswith(('.jpg', '.jpeg', '.png', '.bmp')):
        r = modelo.predict(args.fuente, conf=args.conf, imgsz=args.imgsz, device=args.dispositivo, verbose=False)[0]
        print('\n'.join(describir(r)) or 'sin detecciones')
        cv2.imshow('modelo', r.plot())
        cv2.waitKey(0)
        return

    fuente = int(args.fuente) if args.fuente.isdigit() else args.fuente
    lector = LectorStream(fuente)
    if not lector.vivo:
        raise SystemExit(f'No pude abrir {args.fuente}. Revisa la IP y que no haya otro cliente conectado.')

    fps, t0, n = 0.0, time.time(), 0
    try:
        while True:
            cuadro = lector.leer()
            if cuadro is None:
                if cv2.waitKey(10) & 0xFF == ord('q'):
                    break
                continue
            r = modelo.predict(cuadro, conf=args.conf, imgsz=args.imgsz, device=args.dispositivo, verbose=False)[0]
            img = r.plot()
            n += 1
            if time.time() - t0 >= 1.0:
                fps, n, t0 = n / (time.time() - t0), 0, time.time()
            cv2.putText(img, f'{fps:.1f} fps', (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            for linea in describir(r):
                print(linea)
            cv2.imshow('modelo', img)
            k = cv2.waitKey(1) & 0xFF
            if k == ord('q'):
                break
            if k == ord('s'):
                nombre = f'captura_{int(time.time())}.jpg'
                cv2.imwrite(nombre, img)
                print('Guardada', nombre)
    finally:
        lector.cerrar()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
