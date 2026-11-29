#!/usr/bin/env python3
"""
Prueba de punta a punta del panel contra un robot falso (robot_falso.py) y una camara falsa. No necesita el auto ni la red.

    python3 tools/remoto/test_panel.py

Usa el puerto UDP 4210 y el TCP 8032 de esta PC (los del robot real): cerrar antes cualquier robot_falso.py o panel que los tenga.
Si existe firmware/s3_remoto/build/s3_remoto.bin tambien prueba la actualizacion por Wi-Fi; si no, esa parte se omite.
Todo lo que escribe va a una carpeta temporal: no toca ~/caid ni ~/caid_datos.
"""
import http.server
import json
import os
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ota                                    # noqa: E402
import panel_remoto as P                      # noqa: E402
import robot_falso as F                       # noqa: E402

fallos = []


def ok(cond, texto):
    print(('OK    ' if cond else 'FALLA ') + texto)
    if not cond:
        fallos.append(texto)


def esperar(cond, seg=8.0, paso=0.1):
    fin = time.time() + seg
    while time.time() < fin:
        if cond():
            return True
        time.sleep(paso)
    return cond()


class CamaraFalsa:
    """Una ESP32-CAM de mentira: /status y /control con estado, y se puede "reiniciar" (vuelve a los valores de fabrica)."""
    DEF = {'framesize': 8, 'quality': 12, 'brightness': 0, 'contrast': 0, 'saturation': 0, 'vflip': 0, 'hmirror': 0}

    def __init__(self):
        self.st = dict(self.DEF)
        self.t0 = time.time()
        yo = self

        class H(http.server.BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                if self.path == '/status':
                    cuerpo = json.dumps(dict(yo.st, uptime_s=int(time.time() - yo.t0), fps=14.9, rssi_dbm=-52)).encode()
                elif self.path.startswith('/control?'):
                    q = dict(x.split('=') for x in self.path[9:].split('&'))
                    yo.st[q['var']] = int(q['val'])
                    cuerpo = b'OK'
                else:
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header('Content-Length', str(len(cuerpo)))
                self.end_headers()
                self.wfile.write(cuerpo)

        self.srv = http.server.ThreadingHTTPServer(('127.0.0.1', 0), H)
        self.puerto = self.srv.server_address[1]
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()

    def reiniciar(self):
        self.st = dict(self.DEF)
        self.t0 = time.time()


def main():
    tmp = tempfile.mkdtemp(prefix='caid_test_')
    falso = F.Falso()
    threading.Thread(target=falso.run, daemon=True).start()
    cam = CamaraFalsa()
    robot = P.Robot('127.0.0.1', os.path.join(tmp, 'datos'), os.path.join(tmp, 'cal.json'), os.path.join(tmp, 'ruedas.json'),
                    f'127.0.0.1:{cam.puerto}', os.path.join(tmp, 'cam.json'))
    pagina = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'panel_remoto.html')
    srv = http.server.ThreadingHTTPServer(('127.0.0.1', 0), P.handler(robot, pagina))
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f'http://127.0.0.1:{srv.server_address[1]}'

    def post(u, d=None):
        try:
            r = urllib.request.urlopen(urllib.request.Request(base + u, json.dumps(d or {}).encode(), {'Content-Type': 'application/json'}))
            return json.load(r)
        except urllib.error.HTTPError as e:
            return json.load(e)

    est = lambda: json.load(urllib.request.urlopen(base + '/api/estado'))   # noqa: E731

    print('--- conexion')
    ok(esperar(lambda: est()['conectado'] and est()['S']), 'el panel encuentra al robot falso y recibe T y S')
    ok('FALSO' in est()['version'], 'version del robot: ' + est()['version'])
    html = urllib.request.urlopen(base + '/').read().decode()
    ok('Ruedas — sentido y arranque' in html and 'Ajustes de la cámara' in html, 'la pagina trae las tarjetas nuevas')

    print('--- ruedas individuales')
    for _ in range(25):
        post('/api/ruedas', {'activo': True, 'fl': 50, 'fr': 0, 'rl': 0, 'rr': 0})
        time.sleep(0.05)
    T = est()['T']
    ok(T['p_FL'] == 50 and T['p_FR'] == T['p_RL'] == T['p_RR'] == 0, 'solo FL recibe potencia')
    ok(T['e_FL'] == 0, 'a 50 % la rueda FL (que arranca a 60 %) no mueve el encoder')
    ok(esperar(lambda: all(est()['T']['p_' + w] == 0 for w in P.RUEDAS), 2.0), 'si el navegador deja de mandar, las 4 ruedas frenan')
    ok(not post('/api/ruedas', {'activo': True, 'fl': 'x', 'fr': 0, 'rl': 0, 'rr': 0})['ok'], 'valor basura rechazado')

    print('--- sentido de las ruedas')
    ok(est()['pol'] == {w: 1 for w in P.RUEDAS}, 'arrancan todas en +1')
    ok(post('/api/pol', {'rueda': 'FL', 'valor': -1})['ok'] and post('/api/pol', {'rueda': 'RL', 'valor': -1})['ok'], 'invertir FL y RL')
    ok(esperar(lambda: falso.pol == [-1, 1, -1, 1]), 'el robot recibe el sentido: ' + str(falso.pol))
    ok(esperar(lambda: est()['S'].get('pol_FL') == -1 and est()['S'].get('pol_FR') == 1), 'la linea S informa el sentido')
    ok(est()['ruedas_cfg']['sin_guardar'], 'queda "sin guardar"')
    ok(not post('/api/pol', {'rueda': 'XX', 'valor': 1})['ok'] and not post('/api/pol', {'rueda': 'FL', 'valor': 5})['ok'],
       'rueda o valor invalidos rechazados')
    ok(post('/api/guardar_ruedas')['ok'] and not est()['ruedas_cfg']['sin_guardar'], 'guardar sentido')
    ok(json.load(open(os.path.join(tmp, 'ruedas.json')))['pol'] == {'FL': -1, 'FR': 1, 'RL': -1, 'RR': 1}, 'el archivo tiene el sentido')
    falso.reiniciar()                                         # el robot se reinicia: vuelve a +1 y el panel se lo reenvia
    ok(esperar(lambda: falso.pol == [-1, 1, -1, 1], 12.0), 'tras reiniciar el robot, el panel le vuelve a mandar el sentido')

    print('--- prueba de arranque')
    ok(not post('/api/arranque', {'accion': 'iniciar', 'ruedas': 'FL', 'desde': 40, 'hasta': 100, 'paso': 4, 'espera': 0.25})['ok'],
       'sin confirmar "en el aire" se rechaza')
    ok(not post('/api/arranque', {'accion': 'iniciar', 'ruedas': 'FL', 'desde': 90, 'hasta': 50, 'paso': 4, 'espera': 0.25, 'aire': True})['ok'],
       'rangos invalidos rechazados')
    ok(esperar(lambda: est()['S'].get('cap') == 60.0), 'tope del robot en 60 % antes de empezar')
    r = post('/api/arranque', {'accion': 'iniciar', 'ruedas': 'FL', 'desde': 40, 'hasta': 100, 'paso': 4, 'espera': 0.25, 'curva': True, 'aire': True})
    ok(r['ok'], 'iniciar prueba en FL')
    ok(esperar(lambda: est()['S'].get('cap') == 100.0, 4.0), 'sube el tope del robot a 100 % durante la prueba')
    ok(not post('/api/arranque', {'accion': 'iniciar', 'ruedas': 'FR', 'aire': True})['ok'], 'no deja iniciar otra mientras corre')
    post('/api/ruedas', {'activo': True, 'fl': 0, 'fr': 90, 'rl': 0, 'rr': 0})            # el navegador no pisa la prueba
    ok(esperar(lambda: est()['arranque']['estado'] == 'lista', 40.0), 'la prueba termina')
    a = est()['arranque']
    print('   ', a['msg'])
    ok(a['res']['FL']['arranca'] == 60 and a['res']['FL']['frena'] == 52, f'FL: arranca a 60 % y se detiene a 52 % (umbral 60, histeresis 8): {a["res"]["FL"]["arranca"]}/{a["res"]["FL"]["frena"]}')
    ok(len(a['res']['FL']['subida']) == 16 and a['res']['FL']['subida'][-1]['flancos_s'] > 200, 'quedo la curva completa (40 a 100 %)')
    ok(esperar(lambda: not est()['arranque']['activa'], 5.0), 'el hilo de la prueba termina de limpiar')
    ok(esperar(lambda: est()['S'].get('cap') == 60.0, 3.0), 'el tope del robot vuelve a 60 %')
    ok(all(est()['T']['p_' + w] == 0 for w in P.RUEDAS), 'las ruedas quedan frenadas')
    ok(any(f.startswith('arranque_') for f in os.listdir(os.path.join(tmp, 'datos'))), 'la corrida queda guardada en un archivo')
    ok(post('/api/guardar_ruedas')['ok'] and json.load(open(os.path.join(tmp, 'ruedas.json')))['arranque']['FL']['arranca'] == 60, 'guardar deja el resultado en el archivo')
    # cancelar
    post('/api/arranque', {'accion': 'iniciar', 'ruedas': 'todas', 'desde': 40, 'hasta': 100, 'paso': 4, 'espera': 0.25, 'curva': False, 'aire': True})
    time.sleep(1.5)
    post('/api/cmd', {'cmd': 'x'})                            # el boton PARAR corta la prueba
    ok(esperar(lambda: est()['arranque']['estado'] == 'cancelada', 5.0), 'PARAR cancela la prueba')
    ok(esperar(lambda: est()['S'].get('cap') == 60.0, 3.0) and all(est()['T']['p_' + w] == 0 for w in P.RUEDAS), 'al cancelar: tope restaurado y ruedas quietas')

    print('--- camara')
    ok(esperar(lambda: est()['camara']['ok'], 6.0), 'el panel lee /status de la camara')
    ok(est()['camara']['ajustes']['hmirror'] == 0 and 'fps_max' not in est()['camara']['rangos'], 'ajustes leidos (sin fps_max: el firmware no lo informa)')
    ok(post('/api/cam/set', {'var': 'hmirror', 'val': 1})['ok'] and cam.st['hmirror'] == 1, 'espejar: llega a la camara')
    ok(post('/api/cam/set', {'var': 'vflip', 'val': 1})['ok'] and cam.st['vflip'] == 1, 'voltear: llega a la camara')
    ok(post('/api/cam/set', {'var': 'brightness', 'val': 9})['ok'] and cam.st['brightness'] == 2, 'un valor fuera de rango se acota (9 -> 2)')
    ok(not post('/api/cam/set', {'var': 'led', 'val': 1})['ok'] and not post('/api/cam/set', {'var': '../x', 'val': 1})['ok'], 'ajustes que no son de la lista se rechazan')
    ok(est()['camara']['sucio'], 'queda "sin guardar"')
    ok(post('/api/cam/guardar')['ok'] and not est()['camara']['sucio'], 'guardar configuracion')
    ok(json.load(open(os.path.join(tmp, 'cam.json'))) == {'framesize': 8, 'quality': 12, 'brightness': 2, 'contrast': 0, 'saturation': 0, 'vflip': 1, 'hmirror': 1},
       'el archivo guarda los 7 ajustes')
    cam.reiniciar()                                           # la camara se reinicia y olvida todo
    ok(esperar(lambda: cam.st['hmirror'] == 1 and cam.st['vflip'] == 1 and cam.st['brightness'] == 2, 12.0), 'tras reiniciar la camara, el panel le reenvia lo guardado')

    print('--- actualizacion por Wi-Fi')
    if not os.path.exists(ota.BIN):
        print('      (no hay', ota.BIN, ': se omite)')
    else:
        try:
            ota.subir('127.0.0.1', ota.BIN, 'clave-mala')
            ok(False, 'clave mala rechazada')
        except ota.OtaError as e:
            ok('401' in str(e), 'clave incorrecta rechazada: ' + str(e)[:60])
        ok(post('/api/limites', {'nombre': 'hombro', 'min': 20, 'max': 100, 'reposo': 50})['ok'], 'cambiar limites antes de actualizar')
        ok(post('/api/ota')['ok'], 'iniciar actualizacion desde el panel')
        ok(esperar(lambda: est()['ota']['estado'] in ('listo', 'error'), 40.0), 'la actualizacion termina')
        o = est()['ota']
        print('   ', o['estado'], o['msg'])
        ok(o['estado'] == 'listo' and 'OTA' in o['msg'], 'el robot volvio con la version nueva')
        ok(esperar(lambda: falso.lim['hombro'] == [20.0, 100.0] and falso.pol == [-1, 1, -1, 1], 15.0),
           'despues de reiniciar el robot, el panel le repone limites y sentido de ruedas')

    print()
    print('TODO BIEN' if not fallos else f'{len(fallos)} FALLOS:\n  - ' + '\n  - '.join(fallos))
    return 1 if fallos else 0


if __name__ == '__main__':
    code = main()
    sys.stdout.flush()
    os._exit(code)
