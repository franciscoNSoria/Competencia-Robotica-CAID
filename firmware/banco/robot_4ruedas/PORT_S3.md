# Port del firmware de movimiento a la ESP32-S3 N16R8 (sin probar en hardware ni compilar con ESP-IDF)

Base: `firmware/banco/robot_4ruedas/main.c` de `feature/laberinto-cuenta-giros` (15f71c551). La ESP32 clasica queda IGUAL (mismos pines, mismo PWM).

## Archivos
| Archivo | Va a | Cambio |
|---|---|---|
| `main.c` | `firmware/banco/robot_4ruedas/main.c` | pines y modo PWM salen de `placa.h` |
| `placa.h` (nuevo) | `firmware/banco/robot_4ruedas/placa.h` | tabla de pines por placa + `_Static_assert` de recursos |
| `servos_brazo.h` | `firmware/brazo_sliders/servos_brazo.h` | en la S3 los servos van por MCPWM; la clasica sigue con LEDC |

## Por que MCPWM para los servos
Hacen falta 12 salidas PWM: 8 de ruedas (IA e IB de cada una) + 4 servos. La clasica tiene 16 canales LEDC (8 high + 8 low). La S3 tiene solo modo low speed
y 8 canales (fuente: docs de ESP-IDF para S3 dicen "low speed only"; los 8 canales los dice una fuente secundaria, por eso hay `_Static_assert` con
`SOC_LEDC_CHANNEL_NUM`). Las ruedas usan los 8; los servos pasan a MCPWM: un temporizador de 1 MHz / 20000 ticks (50 Hz), 2 operadores x 2 servos.
Sin pulso = salida forzada a 0 (el servo se afloja), igual que el duty 0 de antes.

## Pinout S3 (23 pines, todos distintos)
| Funcion | GPIO |
|---|---|
| FL IA / IB / ENC | 4 / 5 / 8 |
| FR IA / IB / ENC | 6 / 7 / 9 |
| RL IA / IB / ENC | 15 / 16 / 10 |
| RR IA / IB / ENC | 17 / 18 / 11 |
| Sonar frontal TRIG / ECHO | 12 / 13 |
| Sonar derecho TRIG / ECHO | 14 / 21 |
| Sonar izquierdo TRIG / ECHO | 47 / 39 |
| Servos base / hombro / codo / pinza | 1 / 2 / 41 / 42 |
| LED de estado (externo, 330 ohm a GND) | 40 |

Evitados: 0, 3, 45, 46 (arranque); 26-32 (flash); 33-37 (PSRAM octal); 19/20 (USB nativo); 43/44 (UART0, el monitor); 48 (RGB de la placa).
Los sensores de los encoders van a 3,3 V (3V3 de la placa). Confirmar con la serigrafia de TU placa que esos pines salen al conector.

## Pendiente de verificar (por mi parte no pude)
1. Que compile: usa `idf.py set-target esp32s3` (`CAID_TARGET=esp32s3 ./compilar.sh`).
2. Cantidad de canales LEDC / unidades PCNT / operadores MCPWM de la S3: los `_Static_assert` lo dicen al compilar.
3. Que `mcpwm_generator_set_force_level(gen, -1, true)` suelte el forzado (lo documenta ESP-IDF; sin probarlo).
4. El ECHO del HC-SR04 sale a 5 V: el GPIO de la S3 no lo tolera. Divisor 1k/2k o modulo de 3,3 V.
5. Flasheo: usar el puerto USB-C rotulado UART (aparece como /dev/ttyUSB0 o ttyACM0); sin monitor (imprime la clave del Wi-Fi).
6. Con el PWM ahora en `LEDC_LOW_SPEED_MODE` en la S3, 5 kHz / 10 bits sigue siendo valido (80 MHz / (5000 x 1024) > 1).
