# Control remoto del robot por Wi-Fi

Manejás el robot con el teclado desde el navegador, ves todos los sensores en vivo y grabás las pruebas para calibrar.

```
 Navegador (teclado) ──HTTP──► panel_remoto.py (PC) ──UDP 4210──► ESP32-S3 (firmware/s3_remoto)
                                                    ◄── telemetría ──   ruedas, servos, sonares, encoders, IMU
```

| Archivo | Qué es |
|---|---|
| `firmware/s3_remoto/` | Firmware de la ESP32-S3. Se flashea una vez por USB, antes de ponerla en el auto |
| `tools/remoto/panel_remoto.py` + `panel_remoto.html` | El panel (corre en la PC) |
| `tools/remoto/robot_falso.py` | Robot de mentira para probar el panel sin el auto |
| `tools/remoto/ota.py` | Actualiza el firmware de la S3 por Wi-Fi, sin sacarla del auto |
| `tools/remoto/test_panel.py` | Prueba automática del panel contra el robot y la cámara falsos |
| `firmware/s3_remoto/main/placa.h` | Los pines de la placa (una sola fuente de verdad) |

## 1. Flashear la ESP32-S3 (en el banco, FUERA del auto)

**Regla de oro:** mientras esté el USB enchufado, la placa **no** puede estar alimentada por la batería (ni por los 5 V del step-down).

1. Sacá la S3 del shield y enchufala a la PC por el USB-C rotulado **UART**.
2. Mirá en qué puerto quedó: `ls -l /dev/serial/by-id/` y `ls /dev/ttyUSB* /dev/ttyACM*`.
   La S3 de este robot trae un chip **QinHeng `1a86:55d3`** (CH343) y aparece como **`/dev/ttyACM0`**. Otras placas usan CP2102 o CH340 y aparecen
   como `/dev/ttyUSB0`. Usá el puerto que te salga, en vez de `/dev/ttyACM0` en el paso 4.
   Si tenés también la placa programadora de la ESP32-CAM (`CH340`, `1a86:7523`), desenchufala para no confundirte.
3. Cargá tus redes Wi-Fi (solo 2,4 GHz). El archivo **no se sube a git**:
   ```bash
   cd ~/Competencia-Robotica-CAID/firmware/s3_remoto/main
   cp secrets.example.h secrets.h        # si ya existe, no hace falta copiar
   nano secrets.h                        # poné tu(s) red(es): el robot usa la primera que encuentre
   ```
4. Abrí una terminal **limpia de ROS** y compilá y flasheá:
   ```bash
   env -i HOME="$HOME" USER="$USER" TERM="$TERM" PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin bash --noprofile --norc
   . ~/esp/esp-idf-v5.5/export.sh
   cd ~/Competencia-Robotica-CAID/firmware/s3_remoto
   idf.py build
   idf.py -p /dev/ttyACM0 flash monitor
   ```
   Si dice `Failed to connect`, mantené apretado **BOOT**, apretá **RST** y soltá BOOT.
5. En el monitor tiene que aparecer `s3_remoto 0.2.0 listo` y, si encuentra tu red, `WIFI conectado a "..." IP x.x.x.x`.
   Con el robot desconectado el IMU dirá `NO RESPONDE`: es normal en el banco. Salí del monitor con `Ctrl+]`.

## 2. Instalar en el auto

1. Desenchufá el USB. Poné la S3 en su shield.
2. Encendé el interruptor del robot. **Con las ruedas en el aire** para la primera prueba (apoyado sobre un tarro, por ejemplo).
3. Esperá ~10 s: la placa se conecta sola a la red.

## 3. Abrir el panel

La PC tiene que estar en **la misma red Wi-Fi** que el robot.

```bash
cd ~/Competencia-Robotica-CAID
python3 tools/remoto/panel_remoto.py            # busca al robot solo
# si no lo encuentra: python3 tools/remoto/panel_remoto.py --robot 192.168.1.50   (la IP que mostró el monitor)
```
Abrí **http://localhost:8090**. Arriba a la izquierda tiene que decir "robot conectado" con su IP.
Probar sin el auto: en otra terminal `python3 tools/remoto/robot_falso.py` y el panel con `--robot 127.0.0.1`.

## 4. Teclas

| Tecla | Qué hace |
|---|---|
| ▲ ▼ ◀ ▶ | avanzar, retroceder, girar a la izquierda / derecha (combinables) |
| `+` / `−` del teclado numérico | subir / bajar la potencia |
| Espacio | **PARAR** (también el botón rojo) |
| 4 / 6 | base − / + |
| 8 / 2 | hombro + / − |
| 7 / 1 | codo + / − |
| 9 / 3 | pinza + / − |
| 5 | brazo a la pose de reposo |

El teclado numérico necesita **NumLock encendido**. El brazo no se mueve hasta apretar **Activar brazo**: salta a la pose de reposo, así que **sostenelo** con la mano.
Hay un control de velocidad para las ruedas (potencia, giro y tope) y otro para el brazo (°/s).

### Ruedas una por una
En la tarjeta **Ruedas — control individual**, tildá **Activar** y cada deslizador manda su rueda (de −100 a 100 %, adelante es positivo). Con **Al soltar el deslizador vuelve a 0** funciona como una palanca: soltás y la rueda se frena. **1 s ▲** da un pulso corto al 30 %, que es la forma más cómoda de ver el sentido y el encoder de cada rueda. Mientras está activado, las flechas no mueven las ruedas. El tope de potencia del robot sigue valiendo.

### Servos y límites
En la tarjeta **Brazo**, cada servo tiene una casilla **activo**, un deslizador y tres casillas: **mín**, **máx** y **reposo**.
- Al tildar un servo, salta al ángulo del deslizador: sostené el brazo. Cada servo se activa y se suelta por separado.
- Los límites los aplica el propio robot (comando `lim`). Nunca pasan el tope de cada servo (180°, el codo 200°) ni quedan con menos de 1° de ancho. Si escribís algo inválido, el panel lo avisa y no cambia nada.
- El **reposo** lo usan **Activar todos**, **Ir a reposo** y la tecla 5.
- **Guardar límites** los escribe en `~/caid/config/brazo_calibracion.json`, el mismo archivo y formato de la ventana de sliders `brazo_sliders.py` de la rama del brazo. El firmware no los recuerda: el panel se los vuelve a mandar al conectar y cada vez que el robot se reinicia. Sin guardar, valen hasta que cierres el panel. Otro archivo: `--calibracion RUTA`.

## 5. Primera prueba (con las ruedas en el aire)

1. Bajá el **Tope robot** a 30 %. Apretá ▲ un instante: **las 4 ruedas deben girar hacia adelante**.
   Si alguna gira al revés, apretá su botón en "Invertir sentido" (FL, FR, RL o RR). Más cómodo: **Asistente de sentido** (tarjeta
   «Ruedas — sentido y arranque»): pulsa cada rueda 1 s, vos decís si giró hacia adelante y, si no, la invierte. Al final, **Guardar
   configuración de ruedas**.
   Síntoma típico de un lado invertido: con ▲ el auto gira en el lugar y con ◀ / ▶ avanza.
2. Los números de "Ruedas — encoders" deben subir en las 4 ruedas. Si una queda en 0, el encoder de esa rueda no cuenta (cableado).
3. Sonares: poné la mano adelante, a la derecha y a la izquierda: cada barra debe reaccionar.
4. IMU: con el auto quieto apretá **Calibrar IMU**. Girá el auto a mano 90° a la izquierda: el rumbo tiene que marcar cerca de +90°.
5. Brazo: **Activar brazo** y probá una tecla a la vez.
6. Recién ahí, apoyá el auto en el piso, con espacio libre alrededor.

## 6. Seguridad

- Si el panel se cierra, se pierde el Wi-Fi o la pestaña pierde el foco, el robot se frena solo: el panel manda parar y el firmware frena a los 500 ms sin órdenes.
- El tope de potencia lo aplica el propio robot: ningún comando lo pasa.
- Los servos no se mueven hasta activar el brazo, y respetan los límites del banco (hombro 10–125°, codo 80–200°, pinza 100–180°).

## 7. Grabar las pruebas

Elegí el tipo (recta, giro90, giro180, enderezar, frenado, libre), apretá **Grabar**, hacé la prueba y **Parar**.
Cada grabación es un CSV con todos los sensores y lo que mandaste (`cmd_izq`, `cmd_der` y la orden de cada rueda `cmd_FL`…`cmd_RR`, en %), en `~/caid_datos/remoto/` (cambiar con `--datos`).
**Marca** pone una anotación en la fila actual (por ejemplo "empieza el giro"). **★ Guardar como buena** copia esa prueba a `~/caid_datos/remoto/buenas/`.

## 8. Ajustes de la cámara (espejo, volteo, brillo...)
En la tarjeta **Cámara**, bajo el video: **Espejar** (izquierda↔derecha), **Voltear** (arriba↔abajo), brillo, contraste, saturación,
calidad JPEG y resolución. Se aplican al instante en la cámara. **Guardar configuración** los deja en `~/caid/config/camara_ajustes.json`,
y el panel se los vuelve a mandar a la cámara cada vez que ella se reinicia. La IP de la cámara es `192.168.0.50` (la de su
`secrets.h`); otra: `--camara IP`. Ojo: es un archivo aparte del bloque `camara:` de `colores.yaml` del paquete `caid_vision`.

## 9. Prueba de arranque de las ruedas
Tarjeta **Ruedas — sentido y arranque**. Con **las ruedas en el aire** y tildado «Las ruedas están en el aire», **Probar arranque**
sube el PWM de cada rueda de a poco y, con el encoder, mide desde qué % empieza a girar y por debajo de cuál se detiene. Mientras
dura, el tope de potencia del robot sube a 100 % y después se restaura. Con «Curva completa» queda además el gráfico de flancos/s
contra PWM (sirve para calibrar el simulador). PARAR (o la barra espaciadora) la cancela. Cada corrida queda en
`~/caid_datos/remoto/arranque_*.json`, y **Guardar configuración de ruedas** deja el último resultado en
`~/caid/config/ruedas_calibracion.json`.

## 10. Actualizar el firmware por Wi-Fi (OTA)
La **primera vez** hay que flashear por USB (la tabla de particiones tiene dos copias de la app). Después, sin sacar la placa del auto:
```bash
# 1) compilar (terminal con ESP-IDF, sin ROS)
cd ~/Competencia-Robotica-CAID/firmware/s3_remoto && idf.py build
# 2) enviarlo (en cualquier terminal)
cd ~/Competencia-Robotica-CAID && python3 tools/remoto/ota.py          # o el botón «Actualizar por Wi-Fi» del panel
```
- **El brazo queda suelto al reiniciar**: sostenelo o ponelo en reposo antes.
- El robot revisa que la imagen sea de `s3_remoto` y de ESP32-S3 y verifica su SHA256; si algo falla no cambia nada.
- Si el firmware nuevo no logra conectarse al Wi-Fi y vivir 10 s, al reiniciar el robot (apagar y prender) vuelve al anterior.
- La clave es `OTA_TOKEN` de `secrets.h` (por defecto `caid`). Puerto 8032.
- Los límites de los servos y el sentido de las ruedas no se pierden: el panel se los vuelve a mandar.

## Si algo no anda

| Síntoma | Qué mirar |
|---|---|
| El panel dice "buscando al robot…" | ¿La PC y el robot están en la misma red? Probá con `--robot IP`. El robot tarda ~10 s en conectarse |
| El robot no se conecta | El nombre y la clave de `secrets.h` (2,4 GHz). Reflashear con `monitor` en el banco y mirar el mensaje |
| `IMU NO RESPONDE` en el auto | Cableado SDA = GPIO 12, SCL = GPIO 13, VCC a 3V3, AD0 a GND |
| El robot se frena a cada rato | Señal Wi-Fi débil o red congestionada. Apagá el ahorro de energía del Wi-Fi de la notebook: `nmcli connection modify "<red>" 802-11-wireless.powersave 2` |
| Las flechas no hacen nada | Hacé clic en la página (no en un cuadro de texto) para que tenga el foco |
