/* placa.h: pines y recursos de la placa, en un solo lugar. El mismo main.c compila para la ESP32 clasica (38 pines, la que se quemo)
 * y para la ESP32-S3 N16R8 (44 pines). Los pines de la clasica son EXACTAMENTE los de siempre.
 *
 * ESP32-S3 N16R8: evitados a proposito
 *   0, 3, 45, 46   pines de arranque (strapping)      26-32   flash          33-37   PSRAM octal (35-37 seguro; 33 y 34 por prudencia)
 *   19, 20         USB nativo (se dejan libres)       43, 44  UART0 (consola/monitor)        48  LED RGB de la placa
 * Si tu placa rotula distinto, manda la foto de la serigrafia: el unico lugar a tocar es este archivo. */
#ifndef PLACA_H
#define PLACA_H

#include "sdkconfig.h"
#include "soc/soc_caps.h"

#if CONFIG_IDF_TARGET_ESP32S3
/* Ruedas: IA (adelante) / IB (atras) de cada una, y D0 de su encoder */
#define PIN_FL_IA GPIO_NUM_4
#define PIN_FL_IB GPIO_NUM_5
#define PIN_FR_IA GPIO_NUM_6
#define PIN_FR_IB GPIO_NUM_7
#define PIN_RL_IA GPIO_NUM_15
#define PIN_RL_IB GPIO_NUM_16
#define PIN_RR_IA GPIO_NUM_17
#define PIN_RR_IB GPIO_NUM_18
#define PIN_FL_ENC GPIO_NUM_8
#define PIN_FR_ENC GPIO_NUM_9
#define PIN_RL_ENC GPIO_NUM_10
#define PIN_RR_ENC GPIO_NUM_11
/* Sonares (HC-SR04: el ECHO sale a 5 V si el modulo se alimenta con 5 V; el GPIO de la S3 NO es tolerante: divisor 1k/2k o modulo de 3,3 V) */
#define PIN_SON_F_TRIG GPIO_NUM_12
#define PIN_SON_F_ECHO GPIO_NUM_13
#define PIN_SON_D_TRIG GPIO_NUM_14
#define PIN_SON_D_ECHO GPIO_NUM_21
#define PIN_SON_I_TRIG GPIO_NUM_47
#define PIN_SON_I_ECHO GPIO_NUM_39
/* Brazo: base, hombro, codo, pinza */
#define PIN_SERVO_BASE GPIO_NUM_1
#define PIN_SERVO_HOMBRO GPIO_NUM_2
#define PIN_SERVO_CODO GPIO_NUM_41
#define PIN_SERVO_PINZA GPIO_NUM_42
/* LED de estado: la S3 no trae uno comun (el GPIO48 es un RGB direccionable): LED externo con resistencia de 330 ohm a GND */
#define PIN_LED GPIO_NUM_40
/* El LEDC de la S3 solo tiene modo "low speed" (la clasica tambien tiene "high speed") */
#define PWM_MODE LEDC_LOW_SPEED_MODE
#else
#define PIN_FL_IA GPIO_NUM_25
#define PIN_FL_IB GPIO_NUM_26
#define PIN_FR_IA GPIO_NUM_17
#define PIN_FR_IB GPIO_NUM_33
#define PIN_RL_IA GPIO_NUM_27
#define PIN_RL_IB GPIO_NUM_16
#define PIN_RR_IA GPIO_NUM_23
#define PIN_RR_IB GPIO_NUM_32
#define PIN_FL_ENC GPIO_NUM_34
#define PIN_FR_ENC GPIO_NUM_36
#define PIN_RL_ENC GPIO_NUM_35
#define PIN_RR_ENC GPIO_NUM_39
#define PIN_SON_F_TRIG GPIO_NUM_5
#define PIN_SON_F_ECHO GPIO_NUM_13
#define PIN_SON_D_TRIG GPIO_NUM_15
#define PIN_SON_D_ECHO GPIO_NUM_4
#define PIN_SON_I_TRIG GPIO_NUM_14
#define PIN_SON_I_ECHO GPIO_NUM_12
#define PIN_SERVO_BASE GPIO_NUM_18
#define PIN_SERVO_HOMBRO GPIO_NUM_22   /* intercambiados con la pinza: asi quedo el cableado de este robot */
#define PIN_SERVO_CODO GPIO_NUM_21
#define PIN_SERVO_PINZA GPIO_NUM_19
#define PIN_LED GPIO_NUM_2
#define PWM_MODE LEDC_HIGH_SPEED_MODE
#endif

/* Recursos que el firmware necesita: si la placa no los tiene, no compila (mejor que fallar al arrancar) */
_Static_assert(SOC_PCNT_UNITS_PER_GROUP * SOC_PCNT_GROUPS >= 4, "hacen falta 4 unidades PCNT (una por encoder)");
_Static_assert(SOC_LEDC_CHANNEL_NUM >= 8, "hacen falta 8 canales LEDC para los 4 motores (IA e IB de cada uno)");
#if CONFIG_IDF_TARGET_ESP32S3
/* En la S3 los 8 canales LEDC los usan las ruedas: los 4 servos van por MCPWM (servos_brazo.h) */
_Static_assert(SOC_MCPWM_OPERATORS_PER_GROUP >= 2, "hacen falta 2 operadores MCPWM en el grupo 0 (2 servos por operador)");
#endif

#endif /* PLACA_H */
