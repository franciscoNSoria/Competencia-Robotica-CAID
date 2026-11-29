/* Firmware de la ESP32-S3 del robot CAID: control remoto por Wi-Fi + telemetria de todos los sensores.
 *
 * Se conecta a una red Wi-Fi (la primera de secrets.h que encuentre), escucha comandos de texto por UDP en el puerto 4210 y manda
 * la telemetria al que le hable (panel: tools/remoto/panel_remoto.py). Tambien acepta los mismos comandos por USB (UART0, 115200).
 *
 * SEGURIDAD
 *   - Todo arranca en 0: motores parados y servos SIN pulso (sueltos).
 *   - Perro guardian: si pasan WD ms sin una orden de ruedas (por defecto 500), se frenan solas. Sin Wi-Fi, tambien.
 *   - Tope de potencia (por defecto 60 %): ningun comando lo pasa. Se cambia con "cap".
 *   - Los servos no se mueven hasta que se pide con "sv". Limites: los del banco (hombro 10-125, codo 80-200, pinza 100-180).
 *
 * COMANDOS (una linea por paquete UDP, o por Enter en la consola USB)
 *   hola               el panel se presenta; el robot le empieza a mandar telemetria       ping <n>   responde "PONG <n>"
 *   h                  ayuda                       info               configuracion y estado
 *   m <rueda> <pct>    una rueda: fl fr rl rr (-100..100, adelante = positivo, limitado por cap)
 *   d <izq> <der>      las dos del lado izq (fl rl) y del lado der (fr rr)
 *   x                  frenar todo, ya
 *   pol <rueda> <1|-1> invertir el sentido de una rueda (si "adelante" la hace girar para atras)
 *   cap <pct>          tope de potencia          wd <ms>   perro guardian (0 = apagado)
 *   sv <base|hombro|codo|pinza|all> <grados>   mover un servo (lo activa)      sv <nombre|all> off   soltarlo      sv off  soltar todos
 *   lim <servo> <min> <max>   cambia los limites de un servo (entre 0 y su tope, con 1 grado de ancho como minimo)
 *   vel <grados/s>     velocidad de los servos
 *   cal               calibrar el IMU (robot QUIETO ~2 s)          yaw0   poner el rumbo en 0
 *   z                  poner en 0 los contadores de los encoders
 *   tele <hz>          telemetria por Wi-Fi (por defecto 20)        t <hz>   telemetria por USB (por defecto 0)       hdr   columnas
 *
 * TELEMETRIA ("T,..." CSV; "S,..." estado una vez por segundo)
 *   T: ms, e_FL e_FR e_RL e_RR (flancos acumulados CON signo), r_FL..r_RR (flancos/s), p_FL..p_RR (% aplicado),
 *      son_F son_D son_I (m, -1 = sin eco), ax ay az (g), gx gy gz (grados/s, sin sesgo), yaw (grados), yaw_rate (grados/s), temp (C), imu_err
 *   S: ms, rssi (dBm), cap (%), wd (ms), vel_servo, imu_ok, activos (mascara de servos), objetivo base hombro codo pinza (grados),
 *      los limites vigentes: min_base max_base min_hombro max_hombro min_codo max_codo min_pinza max_pinza (grados),
 *      y el sentido de cada rueda: pol_FL pol_FR pol_RL pol_RR (1 o -1)
 *
 * ACTUALIZAR POR WI-FI (OTA): POST /ota en el puerto 8032 con el .bin y la cabecera X-Token (tools/remoto/ota.py o el panel).
 *   Solo acepta imagenes de este proyecto (s3_remoto) y de ESP32-S3. Se escribe en la copia de la app que NO esta corriendo; al terminar
 *   reinicia. Si la copia nueva no se conecta al Wi-Fi y vive 10 s, el bootloader vuelve a la anterior al reiniciar.
 *   El encoder tiene un solo canal: el signo sale del sentido en que se mando la rueda por ultima vez. */
#define VERSION_FW "s3_remoto 0.3.0"
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "driver/pulse_cnt.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_app_format.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_ota_ops.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "lwip/sockets.h"
#include "nvs_flash.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "Falta main/secrets.h: copiar main/secrets.example.h como main/secrets.h y completar las redes Wi-Fi"
#endif
#ifndef OTA_TOKEN
#define OTA_TOKEN "caid"                    /* clave para actualizar por Wi-Fi si secrets.h no define una */
#endif
#include "placa.h"
#include "servos_brazo.h"
#include "sonar.h"

#define PUERTO_UDP 4210
#define PUERTO_OTA 8032
#define N_RUEDAS 4
#define N_SERVOS 4
#define PWM_HZ 5000
#define PWM_MAX 1023
#define VENT 20                             /* velocidad del encoder: ventana de 20 x 10 ms = 0,2 s */
#define PASO_RAMPA 0.02f                    /* duty por ciclo de 10 ms: de 0 a 1 en 0,5 s */

/* ---------------- ruedas ---------------- */
typedef struct {
	const char *nombre;
	gpio_num_t ia, ib, enc;
	ledc_channel_t ca, cb;
	volatile int pol;
	pcnt_unit_handle_t unidad;
	int cuenta_ant;
	volatile long total_con_signo;
	int ventana[VENT];
	int idx, suma;
	volatile float eps;                     /* flancos por segundo (sin signo) */
	volatile float duty_obj;
	float duty;
	int ult_sentido;                        /* +1 / -1: ultimo sentido en que se mando; el encoder no distingue */
} rueda_t;

static rueda_t R[N_RUEDAS] = {
	{.nombre = "FL", .ia = PIN_FL_IA, .ib = PIN_FL_IB, .enc = PIN_FL_ENC, .ca = LEDC_CHANNEL_0, .cb = LEDC_CHANNEL_1, .pol = 1, .ult_sentido = 1},
	{.nombre = "FR", .ia = PIN_FR_IA, .ib = PIN_FR_IB, .enc = PIN_FR_ENC, .ca = LEDC_CHANNEL_2, .cb = LEDC_CHANNEL_3, .pol = 1, .ult_sentido = 1},
	{.nombre = "RL", .ia = PIN_RL_IA, .ib = PIN_RL_IB, .enc = PIN_RL_ENC, .ca = LEDC_CHANNEL_4, .cb = LEDC_CHANNEL_5, .pol = 1, .ult_sentido = 1},
	{.nombre = "RR", .ia = PIN_RR_IA, .ib = PIN_RR_IB, .enc = PIN_RR_ENC, .ca = LEDC_CHANNEL_6, .cb = LEDC_CHANNEL_7, .pol = 1, .ult_sentido = 1},
};
static volatile float cap = 0.60f;          /* tope de potencia (0..1) */
static volatile int wd_ms = 500;
static volatile int64_t t_orden_us = 0;

static void rueda_pwm(ledc_channel_t canal, uint32_t d)
{
	ledc_set_duty(PWM_MODE, canal, d);
	ledc_update_duty(PWM_MODE, canal);
}

/* duty en [-1, 1]; positivo = adelante (con la polaridad de la rueda) */
static void rueda_aplicar(rueda_t *r, float duty)
{
	uint32_t d = (uint32_t)(fabsf(duty) * PWM_MAX + 0.5f);
	int sentido = (duty > 0.0f) ? r->pol : (duty < 0.0f) ? -r->pol : 0;

	rueda_pwm(r->ca, sentido > 0 ? d : 0);
	rueda_pwm(r->cb, sentido < 0 ? d : 0);
}

static void ruedas_init(void)
{
	ledc_timer_config_t timer = {
		.speed_mode = PWM_MODE,
		.duty_resolution = LEDC_TIMER_10_BIT,
		.timer_num = LEDC_TIMER_0,
		.freq_hz = PWM_HZ,
		.clk_cfg = LEDC_AUTO_CLK,
	};
	ESP_ERROR_CHECK(ledc_timer_config(&timer));
	for (int i = 0; i < N_RUEDAS; i++) {
		rueda_t *r = &R[i];
		ledc_channel_config_t canal = {
			.gpio_num = r->ia, .speed_mode = PWM_MODE, .channel = r->ca, .intr_type = LEDC_INTR_DISABLE,
			.timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0,
		};
		ESP_ERROR_CHECK(ledc_channel_config(&canal));
		canal.gpio_num = r->ib;
		canal.channel = r->cb;
		ESP_ERROR_CHECK(ledc_channel_config(&canal));

		pcnt_unit_config_t unidad_cfg = {.low_limit = -32768, .high_limit = 32767};
		ESP_ERROR_CHECK(pcnt_new_unit(&unidad_cfg, &r->unidad));
		pcnt_glitch_filter_config_t filtro = {.max_glitch_ns = 5000};
		ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(r->unidad, &filtro));
		pcnt_chan_config_t canal_cfg = {.edge_gpio_num = r->enc, .level_gpio_num = -1};
		pcnt_channel_handle_t ch = NULL;
		ESP_ERROR_CHECK(pcnt_new_channel(r->unidad, &canal_cfg, &ch));
		ESP_ERROR_CHECK(pcnt_channel_set_edge_action(ch, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
		                                             PCNT_CHANNEL_EDGE_ACTION_INCREASE));
		ESP_ERROR_CHECK(pcnt_unit_enable(r->unidad));
		ESP_ERROR_CHECK(pcnt_unit_clear_count(r->unidad));
		ESP_ERROR_CHECK(pcnt_unit_start(r->unidad));
		rueda_aplicar(r, 0.0f);
	}
}

/* Cada 10 ms: lee el encoder (flancos y velocidad) y aplica la rampa del duty (al invertir pasa por 0) */
static void rueda_ciclo(rueda_t *r)
{
	int cuenta = 0;
	pcnt_unit_get_count(r->unidad, &cuenta);
	int delta = cuenta - r->cuenta_ant;
	if (delta < 0) {
		delta = 0;
	}
	r->cuenta_ant = cuenta;
	if (cuenta > 20000) {
		pcnt_unit_clear_count(r->unidad);
		r->cuenta_ant = 0;
	}
	r->total_con_signo += delta * r->ult_sentido;
	r->suma += delta - r->ventana[r->idx];
	r->ventana[r->idx] = delta;
	r->idx = (r->idx + 1) % VENT;
	r->eps = r->suma / (VENT * 0.010f);

	float obj = r->duty_obj;
	if (r->duty != 0.0f && obj != 0.0f && (r->duty > 0.0f) != (obj > 0.0f)) {
		obj = 0.0f;                         /* inversion: primero a 0 */
	}
	if (obj > r->duty + PASO_RAMPA) {
		r->duty += PASO_RAMPA;
	} else if (obj < r->duty - PASO_RAMPA) {
		r->duty -= PASO_RAMPA;
	} else {
		r->duty = obj;
	}
	if (r->duty > 0.0f) {
		r->ult_sentido = 1;
	} else if (r->duty < 0.0f) {
		r->ult_sentido = -1;
	}
	rueda_aplicar(r, r->duty);
}

static void ruedas_frenar(void)
{
	for (int i = 0; i < N_RUEDAS; i++) {
		R[i].duty_obj = 0.0f;
		R[i].duty = 0.0f;
		rueda_aplicar(&R[i], 0.0f);
	}
}

static void rueda_pedir(rueda_t *r, float pct)
{
	float d = pct / 100.0f;
	if (d > cap) {
		d = cap;
	}
	if (d < -cap) {
		d = -cap;
	}
	r->duty_obj = d;
	t_orden_us = esp_timer_get_time();
}

/* ---------------- servos del brazo (servos_brazo.h) ---------------- */
static servo_t servos[N_SERVOS] = {
	{.nombre = "base", .pin = PIN_SERVO_BASE, .tope_max_deg = 180.0f, .min_deg = 0.0f, .max_deg = 180.0f, .objetivo_deg = 95.0f, .actual_deg = 95.0f},
	{.nombre = "hombro", .pin = PIN_SERVO_HOMBRO, .tope_max_deg = 180.0f, .min_deg = 10.0f, .max_deg = 125.0f, .objetivo_deg = 60.0f, .actual_deg = 60.0f},
	{.nombre = "codo", .pin = PIN_SERVO_CODO, .tope_max_deg = 200.0f, .min_deg = 80.0f, .max_deg = 200.0f, .objetivo_deg = 180.0f, .actual_deg = 180.0f},
	{.nombre = "pinza", .pin = PIN_SERVO_PINZA, .tope_max_deg = 180.0f, .min_deg = 100.0f, .max_deg = 180.0f, .objetivo_deg = 150.0f, .actual_deg = 150.0f},
};
static volatile float vel_servo_dps = 60.0f;

/* ---------------- sonares ---------------- */
static sonar_t S[3] = {
	{.nombre = "frontal", .trig = PIN_SON_F_TRIG, .echo = PIN_SON_F_ECHO},
	{.nombre = "derecho", .trig = PIN_SON_D_TRIG, .echo = PIN_SON_D_ECHO},
	{.nombre = "izquierdo", .trig = PIN_SON_I_TRIG, .echo = PIN_SON_I_ECHO},
};
static volatile float son_m[3] = {NAN, NAN, NAN};   /* ultima distancia valida de cada uno (m), NAN si se perdio */

static void tarea_sonar(void *arg)
{
	for (int i = 0; i < 3; i++) {
		sonar_init(&S[i]);
	}
	for (;;) {
		for (int i = 0; i < 3; i++) {           /* de a uno, separados 50 ms: sin cruce entre sensores */
			sonar_disparar(&S[i]);
			int64_t t0 = esp_timer_get_time();
			while (!sonar_revisar(&S[i]) && esp_timer_get_time() - t0 < 50000) {
				vTaskDelay(1);
			}
			son_m[i] = S[i].dist_m;
			int64_t resto = 50000 - (esp_timer_get_time() - t0);
			if (resto > 1000) {
				vTaskDelay(pdMS_TO_TICKS(resto / 1000));
			}
		}
	}
}

/* ---------------- IMU GY-521 (MPU-6050) ---------------- */
#define MPU_ADDR 0x68
static i2c_master_dev_handle_t mpu;
static volatile bool imu_ok = false;
static volatile uint8_t imu_who = 0;
static volatile uint32_t imu_err = 0;
static volatile float ax, ay, az, gx, gy, gz, temp_c;   /* g, grados/s (ya sin sesgo), C */
static volatile float yaw_deg, yaw_rate;
static float sesgo[3] = {0, 0, 0};          /* sesgo del giroscopio (grados/s), medido en quieto */
static float arriba[3] = {0, 0, 1};         /* eje "hacia arriba" segun la gravedad (el IMU puede estar montado de cualquier modo) */
static volatile bool pedir_cal = false;
static volatile float cal_ruido = NAN;      /* desvio del giroscopio durante la calibracion (grados/s): chico = el robot estaba quieto */

static esp_err_t mpu_leer(uint8_t reg, uint8_t *dato, size_t n)
{
	return i2c_master_transmit_receive(mpu, &reg, 1, dato, n, 20);
}

static esp_err_t mpu_escribir(uint8_t reg, uint8_t valor)
{
	uint8_t b[2] = {reg, valor};
	return i2c_master_transmit(mpu, b, 2, 20);
}

static bool imu_iniciar(void)
{
	i2c_master_bus_handle_t bus = NULL;
	i2c_master_bus_config_t bus_cfg = {
		.i2c_port = I2C_NUM_0,
		.sda_io_num = PIN_IMU_SDA,
		.scl_io_num = PIN_IMU_SCL,
		.clk_source = I2C_CLK_SRC_DEFAULT,
		.glitch_ignore_cnt = 7,
		.flags.enable_internal_pullup = true,   /* ademas de los de 4,7 k de la placa GY-521 */
	};
	if (i2c_new_master_bus(&bus_cfg, &bus) != ESP_OK) {
		return false;
	}
	i2c_device_config_t dev_cfg = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = MPU_ADDR, .scl_speed_hz = 400000};
	if (i2c_master_bus_add_device(bus, &dev_cfg, &mpu) != ESP_OK) {
		return false;
	}
	uint8_t quien = 0;
	if (mpu_leer(0x75, &quien, 1) != ESP_OK) {
		return false;                           /* no contesta: cableado, direccion (AD0) o alimentacion */
	}
	imu_who = quien;                            /* 0x68 en el MPU-6050 original; algunos clones dan 0x70 o 0x72 */
	mpu_escribir(0x6B, 0x80);                   /* reset */
	vTaskDelay(pdMS_TO_TICKS(100));
	mpu_escribir(0x6B, 0x01);                   /* sale del sueno, reloj = PLL del giroscopio X */
	mpu_escribir(0x1A, 0x03);                   /* filtro digital de ~42 Hz */
	mpu_escribir(0x19, 0x04);                   /* 1 kHz / (1+4) = 200 Hz */
	mpu_escribir(0x1B, 0x08);                   /* giroscopio +-500 grados/s: 65,5 LSB por grado/s */
	mpu_escribir(0x1C, 0x08);                   /* acelerometro +-4 g: 8192 LSB por g */
	return true;
}

static bool imu_muestra(float *a, float *g, float *t)
{
	uint8_t b[14];
	if (mpu_leer(0x3B, b, 14) != ESP_OK) {
		return false;
	}
	int16_t v[7];
	for (int i = 0; i < 7; i++) {
		v[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
	}
	for (int i = 0; i < 3; i++) {
		a[i] = v[i] / 8192.0f;
		g[i] = v[4 + i] / 65.5f;
	}
	*t = v[3] / 340.0f + 36.53f;
	return true;
}

/* Robot quieto: promedia ~1,5 s. Saca el sesgo del giroscopio y el eje "arriba" (la gravedad). */
static void imu_calibrar(void)
{
	double sg[3] = {0, 0, 0}, sg2[3] = {0, 0, 0}, sa[3] = {0, 0, 0};
	int n = 0;
	float a[3], g[3], t;
	for (int i = 0; i < 300; i++) {
		if (imu_muestra(a, g, &t)) {
			for (int k = 0; k < 3; k++) {
				sg[k] += g[k];
				sg2[k] += (double)g[k] * g[k];
				sa[k] += a[k];
			}
			n++;
		}
		vTaskDelay(pdMS_TO_TICKS(5));
	}
	if (n < 100) {
		cal_ruido = NAN;
		return;
	}
	double ruido = 0;
	for (int k = 0; k < 3; k++) {
		sesgo[k] = (float)(sg[k] / n);
		double var = sg2[k] / n - (sg[k] / n) * (sg[k] / n);
		ruido += var > 0 ? var : 0;
		arriba[k] = (float)(sa[k] / n);
	}
	cal_ruido = (float)sqrt(ruido);
	float norma = sqrtf(arriba[0] * arriba[0] + arriba[1] * arriba[1] + arriba[2] * arriba[2]);
	if (norma > 0.5f) {
		for (int k = 0; k < 3; k++) {
			arriba[k] /= norma;
		}
	}
	yaw_deg = 0;
}

static void tarea_imu(void *arg)
{
	imu_ok = imu_iniciar();
	if (!imu_ok) {
		vTaskDelete(NULL);
	}
	vTaskDelay(pdMS_TO_TICKS(500));
	imu_calibrar();
	int64_t t_ant = esp_timer_get_time();
	for (;;) {
		vTaskDelay(pdMS_TO_TICKS(5));
		if (pedir_cal) {
			imu_calibrar();
			pedir_cal = false;
			t_ant = esp_timer_get_time();
			continue;
		}
		float a[3], g[3], t;
		if (!imu_muestra(a, g, &t)) {
			imu_err++;
			continue;
		}
		int64_t ahora = esp_timer_get_time();
		float dt = (ahora - t_ant) * 1e-6f;
		t_ant = ahora;
		for (int k = 0; k < 3; k++) {
			g[k] -= sesgo[k];
		}
		float giro = g[0] * arriba[0] + g[1] * arriba[1] + g[2] * arriba[2];   /* giro alrededor de la vertical */
		yaw_rate = giro;
		yaw_deg += giro * dt;                   /* antihorario visto desde arriba = positivo */
		ax = a[0]; ay = a[1]; az = a[2];
		gx = g[0]; gy = g[1]; gz = g[2];
		temp_c = t;
	}
}

/* ---------------- control (10 ms): ruedas, perro guardian y servos ---------------- */
static void tarea_control(void *arg)
{
	TickType_t t = xTaskGetTickCount();
	int64_t ant = esp_timer_get_time();
	for (;;) {
		vTaskDelayUntil(&t, pdMS_TO_TICKS(10));
		int64_t ahora = esp_timer_get_time();
		if (wd_ms > 0 && (ahora - t_orden_us) / 1000 > wd_ms) {
			for (int i = 0; i < N_RUEDAS; i++) {
				R[i].duty_obj = 0.0f;
			}
		}
		for (int i = 0; i < N_RUEDAS; i++) {
			rueda_ciclo(&R[i]);
		}
		servos_ciclo(servos, N_SERVOS, vel_servo_dps, (ahora - ant) * 1e-6f);
		ant = ahora;
	}
}

/* ---------------- Wi-Fi ---------------- */
static const struct { const char *ssid, *pass; } REDES[] = WIFI_REDES;
#define N_REDES (sizeof(REDES) / sizeof(REDES[0]))
static volatile bool wifi_ok = false;
static volatile int wifi_rssi = 0;
static char wifi_ip[16] = "-";
static char wifi_ssid[33] = "-";

static void ev_wifi(void *arg, esp_event_base_t base, int32_t id, void *dato)
{
	if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
		wifi_ok = false;
	} else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
		ip_event_got_ip_t *e = (ip_event_got_ip_t *)dato;
		snprintf(wifi_ip, sizeof(wifi_ip), IPSTR, IP2STR(&e->ip_info.ip));
		wifi_ok = true;
	}
}

static void wifi_iniciar(void)
{
	esp_err_t e = nvs_flash_init();
	if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
		ESP_ERROR_CHECK(nvs_flash_erase());
		e = nvs_flash_init();
	}
	ESP_ERROR_CHECK(e);
	ESP_ERROR_CHECK(esp_netif_init());
	ESP_ERROR_CHECK(esp_event_loop_create_default());
	esp_netif_create_default_wifi_sta();
	wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
	ESP_ERROR_CHECK(esp_wifi_init(&cfg));
	ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, ev_wifi, NULL));
	ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, ev_wifi, NULL));
	ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
	ESP_ERROR_CHECK(esp_wifi_start());
	esp_wifi_set_ps(WIFI_PS_NONE);                          /* sin ahorro de energia: mucha menos latencia */
	esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20);
}

/* Busca las redes de secrets.h en orden y se conecta a la primera que ve. Si se cae, vuelve a empezar. No imprime claves. */
static void tarea_wifi(void *arg)
{
	int seg_ok = 0;
	bool validado = false;
	for (;;) {
		if (wifi_ok) {
			wifi_ap_record_t ap;
			if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
				wifi_rssi = ap.rssi;
			}
			if (!validado && ++seg_ok >= 10) {              /* 10 s conectado: este firmware sirve, no hace falta volver al anterior */
				validado = true;
				if (esp_ota_mark_app_valid_cancel_rollback() == ESP_OK) {
					printf("OTA: firmware validado\n");
				}
			}
			vTaskDelay(pdMS_TO_TICKS(1000));
			continue;
		}
		seg_ok = 0;
		esp_wifi_disconnect();
		wifi_scan_config_t sc = {0};
		uint16_t n = 24;
		static wifi_ap_record_t lista[24];                 /* static: son ~3 KB, en la pila de 4 KB la desbordaban */
		if (esp_wifi_scan_start(&sc, true) != ESP_OK || esp_wifi_scan_get_ap_records(&n, lista) != ESP_OK) {
			vTaskDelay(pdMS_TO_TICKS(2000));
			continue;
		}
		for (int r = 0; r < (int)N_REDES && !wifi_ok; r++) {
			bool vista = false;
			for (int k = 0; k < n; k++) {
				if (strcmp((const char *)lista[k].ssid, REDES[r].ssid) == 0) {
					vista = true;
				}
			}
			if (!vista) {
				continue;
			}
			wifi_config_t wc = {0};
			strlcpy((char *)wc.sta.ssid, REDES[r].ssid, sizeof(wc.sta.ssid));
			strlcpy((char *)wc.sta.password, REDES[r].pass, sizeof(wc.sta.password));
			wc.sta.threshold.authmode = REDES[r].pass[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
			wc.sta.pmf_cfg.capable = true;
			esp_wifi_set_config(WIFI_IF_STA, &wc);
			esp_wifi_connect();
			for (int t = 0; t < 80 && !wifi_ok; t++) {     /* hasta 8 s para obtener IP */
				vTaskDelay(pdMS_TO_TICKS(100));
			}
			if (wifi_ok) {
				strlcpy(wifi_ssid, REDES[r].ssid, sizeof(wifi_ssid));
				printf("WIFI conectado a \"%s\" IP %s\n", wifi_ssid, wifi_ip);
			} else {
				esp_wifi_disconnect();
			}
		}
		if (!wifi_ok) {
			vTaskDelay(pdMS_TO_TICKS(2000));
		}
	}
}

/* ---------------- respuestas: van a la consola USB y, si el comando vino por UDP, tambien al panel ---------------- */
static int udp_fd = -1;
static struct sockaddr_in cliente;
static volatile int64_t t_cliente_us = 0;          /* ultimo paquete recibido del panel */
static volatile bool hay_cliente = false;
static volatile int tele_udp_hz = 20;
static volatile int tele_hz = 0;                    /* telemetria por USB */

static void a_cliente(const char *txt, int len)
{
	if (udp_fd >= 0 && hay_cliente) {
		sendto(udp_fd, txt, len, 0, (struct sockaddr *)&cliente, sizeof(cliente));
	}
}

static void resp(bool udp, const char *fmt, ...)
{
	char b[200];
	va_list ap;
	va_start(ap, fmt);
	int n = vsnprintf(b, sizeof(b), fmt, ap);
	va_end(ap);
	if (n < 0) {
		return;
	}
	if (n >= (int)sizeof(b)) {
		n = sizeof(b) - 1;
	}
	if (!udp) {
		fputs(b, stdout);
	} else {
		a_cliente(b, n);
	}
}

/* ---------------- telemetria ---------------- */
static float o1(float v)
{
	return isnan(v) ? -1.0f : v;
}

static void imprimir_cabecera(bool udp)
{
	resp(udp, "H,ms,e_FL,e_FR,e_RL,e_RR,r_FL,r_FR,r_RL,r_RR,p_FL,p_FR,p_RL,p_RR,son_F,son_D,son_I,"
	          "ax,ay,az,gx,gy,gz,yaw,yaw_rate,temp,imu_err\n");
}

static int linea_T(char *b, size_t n)
{
	return snprintf(b, n, "T,%lld,%ld,%ld,%ld,%ld,%.1f,%.1f,%.1f,%.1f,%.0f,%.0f,%.0f,%.0f,%.3f,%.3f,%.3f,"
	                      "%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.2f,%.3f,%.1f,%lu\n",
	                (long long)(esp_timer_get_time() / 1000),
	                R[0].total_con_signo, R[1].total_con_signo, R[2].total_con_signo, R[3].total_con_signo,
	                R[0].eps, R[1].eps, R[2].eps, R[3].eps,
	                R[0].duty * 100, R[1].duty * 100, R[2].duty * 100, R[3].duty * 100,
	                o1(son_m[0]), o1(son_m[1]), o1(son_m[2]),
	                ax, ay, az, gx, gy, gz, yaw_deg, yaw_rate, temp_c, (unsigned long)imu_err);
}

static int linea_S(char *b, size_t n)
{
	int mask = 0;
	for (int i = 0; i < N_SERVOS; i++) {
		mask |= servos[i].activo ? (1 << i) : 0;
	}
	return snprintf(b, n, "S,%lld,%d,%.0f,%d,%.0f,%d,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%d,%d,%d\n",
	                (long long)(esp_timer_get_time() / 1000), wifi_rssi, cap * 100, wd_ms, vel_servo_dps, imu_ok ? 1 : 0, mask,
	                servos[0].objetivo_deg, servos[1].objetivo_deg, servos[2].objetivo_deg, servos[3].objetivo_deg,
	                servos[0].min_deg, servos[0].max_deg, servos[1].min_deg, servos[1].max_deg,
	                servos[2].min_deg, servos[2].max_deg, servos[3].min_deg, servos[3].max_deg,
	                R[0].pol, R[1].pol, R[2].pol, R[3].pol);
}

static void tarea_telemetria(void *arg)
{
	int64_t t_s = 0, t_u = 0, t_t = 0;
	for (;;) {
		vTaskDelay(pdMS_TO_TICKS(5));
		int64_t ahora = esp_timer_get_time();
		char b[320];
		if (hay_cliente && ahora - t_cliente_us > 3000000) {
			hay_cliente = false;                    /* el panel dejo de hablar: se calla */
		}
		if (hay_cliente && tele_udp_hz > 0 && ahora - t_u >= 1000000 / tele_udp_hz) {
			t_u = ahora;
			int n = linea_T(b, sizeof(b));
			a_cliente(b, n);
		}
		if (hay_cliente && ahora - t_s >= 1000000) {
			t_s = ahora;
			int n = linea_S(b, sizeof(b));
			a_cliente(b, n);
		}
		if (tele_hz > 0 && ahora - t_t >= 1000000 / tele_hz) {
			t_t = ahora;
			linea_T(b, sizeof(b));
			fputs(b, stdout);
		}
	}
}

/* ---------------- comandos ---------------- */
static void ayuda(bool udp)
{
	resp(udp, "Comandos: hola | ping n | h | info | m <fl|fr|rl|rr> <pct> | d <izq> <der> | x | pol <rueda> <1|-1> | cap <pct> | wd <ms>\n");
	resp(udp, "          sv <base|hombro|codo|pinza|all> <grados|off> | sv off | lim <servo> <min> <max> | vel <gr/s> | cal | yaw0 | z | tele <hz> | t <hz> | hdr\n");
}

static void info(bool udp)
{
	resp(udp, "INFO %s wifi=%s ip=%s rssi=%d imu=%s who=0x%02x ruido_cal=%.3f cap=%.0f%% wd=%d ms vel_servo=%.0f\n", VERSION_FW,
	     wifi_ok ? wifi_ssid : "SIN WIFI", wifi_ip, wifi_rssi, imu_ok ? "ok" : "NO RESPONDE", imu_who, cal_ruido, cap * 100,
	     wd_ms, vel_servo_dps);
	const esp_partition_t *corriendo = esp_ota_get_running_partition();
	resp(udp, "INFO particion=%s ota_puerto=%d\n", corriendo ? corriendo->label : "?", PUERTO_OTA);
	for (int i = 0; i < 3; i++) {
		resp(udp, "INFO sonar %s validas=%lu perdidas=%lu\n", S[i].nombre, (unsigned long)S[i].validas, (unsigned long)S[i].perdidas);
	}
}

static int buscar_rueda(const char *s)
{
	for (int i = 0; i < N_RUEDAS; i++) {
		if (strcasecmp(s, R[i].nombre) == 0) {
			return i;
		}
	}
	return -1;
}

static int buscar_servo(const char *s)
{
	for (int i = 0; i < N_SERVOS; i++) {
		if (strcasecmp(s, servos[i].nombre) == 0) {
			return i;
		}
	}
	return -1;
}

static void comando(char *linea, bool udp)
{
	char *p[4] = {NULL, NULL, NULL, NULL};
	int n = 0;
	for (char *tok = strtok(linea, " \t\r\n"); tok && n < 4; tok = strtok(NULL, " \t\r\n")) {
		p[n++] = tok;
	}
	if (n == 0) {
		return;
	}
	const char *c = p[0];
	if (!strcmp(c, "hola")) {
		resp(udp, "HOLA %s\n", VERSION_FW);
	} else if (!strcmp(c, "ping")) {
		resp(udp, "PONG %s\n", n > 1 ? p[1] : "0");
	} else if (!strcmp(c, "h") || !strcmp(c, "?")) {
		ayuda(udp);
	} else if (!strcmp(c, "info")) {
		info(udp);
	} else if (!strcmp(c, "x")) {
		ruedas_frenar();
		resp(udp, "OK frenado\n");
	} else if (!strcmp(c, "m") && n == 3) {
		int i = buscar_rueda(p[1]);
		if (i < 0) {
			resp(udp, "ERR rueda desconocida: %s\n", p[1]);
		} else {
			rueda_pedir(&R[i], atof(p[2]));
		}
	} else if (!strcmp(c, "d") && n == 3) {
		float izq = atof(p[1]), der = atof(p[2]);
		rueda_pedir(&R[0], izq);
		rueda_pedir(&R[2], izq);
		rueda_pedir(&R[1], der);
		rueda_pedir(&R[3], der);
	} else if (!strcmp(c, "pol") && n == 3) {
		int i = buscar_rueda(p[1]);
		int v = atoi(p[2]);
		if (i < 0 || (v != 1 && v != -1)) {
			resp(udp, "ERR uso: pol <rueda> <1|-1>\n");
		} else {
			R[i].pol = v;
			resp(udp, "OK pol %s=%d\n", R[i].nombre, v);
		}
	} else if (!strcmp(c, "cap") && n == 2) {
		float v = atof(p[1]);
		cap = v < 0 ? 0 : (v > 100 ? 1.0f : v / 100.0f);
		resp(udp, "OK cap=%.0f%%\n", cap * 100);
	} else if (!strcmp(c, "wd") && n == 2) {
		wd_ms = atoi(p[1]);
		resp(udp, "OK wd=%d ms\n", wd_ms);
	} else if (!strcmp(c, "vel") && n == 2) {
		vel_servo_dps = atof(p[1]);
		resp(udp, "OK vel=%.0f gr/s\n", vel_servo_dps);
	} else if (!strcmp(c, "sv") && n >= 2) {
		if (!strcmp(p[1], "off")) {
			for (int i = 0; i < N_SERVOS; i++) {
				servos[i].activo = false;
			}
			resp(udp, "OK servos sueltos\n");
			return;
		}
		bool todos = !strcasecmp(p[1], "all");
		int i = todos ? -1 : buscar_servo(p[1]);
		if ((!todos && i < 0) || n < 3) {
			resp(udp, "ERR uso: sv <base|hombro|codo|pinza|all> <grados|off>\n");
			return;
		}
		for (int k = 0; k < N_SERVOS; k++) {
			if (!todos && k != i) {
				continue;
			}
			if (!strcmp(p[2], "off")) {
				servos[k].activo = false;
			} else {
				servo_ir_a(&servos[k], atof(p[2]));
				if (!servos[k].activo) {
					servos[k].meta_deg = servos[k].objetivo_deg;    /* al activarse salta a la meta */
				} else {
					servos[k].meta_deg = servos[k].objetivo_deg;
				}
				servos[k].activo = true;
			}
		}
	} else if (!strcmp(c, "lim") && n == 4) {
		/* Los limites los manda la PC, pero el firmware no confia en ella: siempre entre 0 y el tope de ese servo, y un rango
		 * de menos de 1 grado (o con un NaN) se rechaza y quedan los anteriores. */
		int i = buscar_servo(p[1]);
		if (i < 0) {
			resp(udp, "ERR servo desconocido: %s\n", p[1]);
		} else {
			servo_t *s = &servos[i];
			float lo = atof(p[2]), hi = atof(p[3]);
			if (isnan(lo) || isnan(hi) || hi <= lo) {
				resp(udp, "ERR lim %s: el maximo tiene que ser mayor que el minimo\n", s->nombre);
			} else {
				lo = limitar_deg(lo, SERVO_DEG_MIN, s->tope_max_deg);
				hi = limitar_deg(hi, SERVO_DEG_MIN, s->tope_max_deg);
				if (hi - lo < SERVO_ANCHO_MIN_DEG) {
					resp(udp, "ERR lim %s: rango de menos de %.0f grado o fuera de 0..%.0f\n", s->nombre, SERVO_ANCHO_MIN_DEG,
					     s->tope_max_deg);
				} else {
					servo_poner_limites(s, lo, hi);
					servo_ir_a(s, s->objetivo_deg);              /* si el objetivo quedo afuera, se acota */
					s->meta_deg = s->objetivo_deg;               /* y el servo va (a su velocidad) al limite nuevo */
					resp(udp, "OK lim %s %.1f %.1f\n", s->nombre, s->min_deg, s->max_deg);
				}
			}
		}
	} else if (!strcmp(c, "cal")) {
		pedir_cal = true;
		resp(udp, "OK calibrando el IMU: no mover el robot ~2 s\n");
	} else if (!strcmp(c, "yaw0")) {
		yaw_deg = 0;
		resp(udp, "OK yaw=0\n");
	} else if (!strcmp(c, "z")) {
		for (int i = 0; i < N_RUEDAS; i++) {
			R[i].total_con_signo = 0;
		}
		resp(udp, "OK encoders en 0\n");
	} else if (!strcmp(c, "tele") && n == 2) {
		tele_udp_hz = atoi(p[1]);
		resp(udp, "OK tele=%d Hz\n", tele_udp_hz);
	} else if (!strcmp(c, "t") && n == 2) {
		tele_hz = atoi(p[1]);
		resp(udp, "OK t=%d Hz (USB)\n", tele_hz);
	} else if (!strcmp(c, "hdr")) {
		imprimir_cabecera(udp);
	} else {
		resp(udp, "ERR comando desconocido: %s (h = ayuda)\n", c);
	}
}

/* ---------------- UDP: un comando por paquete; el que habla pasa a ser "el cliente" que recibe la telemetria ---------------- */
static void tarea_udp(void *arg)
{
	for (;;) {
		if (!wifi_ok) {
			vTaskDelay(pdMS_TO_TICKS(500));
			continue;
		}
		int fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
		struct sockaddr_in dir = {.sin_family = AF_INET, .sin_port = htons(PUERTO_UDP), .sin_addr.s_addr = htonl(INADDR_ANY)};
		struct timeval tv = {.tv_sec = 0, .tv_usec = 100000};
		if (fd < 0 || bind(fd, (struct sockaddr *)&dir, sizeof(dir)) < 0) {
			if (fd >= 0) {
				close(fd);
			}
			vTaskDelay(pdMS_TO_TICKS(1000));
			continue;
		}
		setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
		udp_fd = fd;
		printf("UDP escuchando en %s:%d\n", wifi_ip, PUERTO_UDP);
		while (wifi_ok) {
			char buf[128];
			struct sockaddr_in de;
			socklen_t l = sizeof(de);
			int n = recvfrom(fd, buf, sizeof(buf) - 1, 0, (struct sockaddr *)&de, &l);
			if (n <= 0) {
				continue;
			}
			buf[n] = 0;
			cliente = de;
			hay_cliente = true;
			t_cliente_us = esp_timer_get_time();
			comando(buf, true);
		}
		udp_fd = -1;
		close(fd);
	}
}

/* ---------------- actualizacion por Wi-Fi (OTA): POST /ota con el .bin ---------------- */
static esp_err_t ota_error(httpd_req_t *req, httpd_err_code_t codigo, const char *txt)
{
	printf("OTA: rechazado: %s\n", txt);
	httpd_resp_send_err(req, codigo, txt);
	return ESP_FAIL;
}

static esp_err_t ota_post(httpd_req_t *req)
{
	char tok[40] = {0};
	if (httpd_req_get_hdr_value_str(req, "X-Token", tok, sizeof(tok)) != ESP_OK || strcmp(tok, OTA_TOKEN) != 0) {
		return ota_error(req, HTTPD_401_UNAUTHORIZED, "clave (X-Token) incorrecta");
	}
	size_t total = req->content_len;
	if (total < 100000 || total > 0x1F0000) {
		return ota_error(req, HTTPD_400_BAD_REQUEST, "tamano de imagen no valido");
	}
	const esp_partition_t *destino = esp_ota_get_next_update_partition(NULL);
	if (!destino) {
		return ota_error(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no hay particion para actualizar");
	}
	ruedas_frenar();                                         /* el robot tiene que estar quieto */

	/* La primera parte (512 bytes) trae la cabecera: se revisa antes de tocar la flash */
	char buf[1024];
	size_t n_cab = 0;
	int esperas = 0;
	while (n_cab < 512) {
		int n = httpd_req_recv(req, buf + n_cab, 512 - n_cab);
		if (n == HTTPD_SOCK_ERR_TIMEOUT && ++esperas < 5) {
			continue;
		}
		if (n <= 0) {
			return ota_error(req, HTTPD_408_REQ_TIMEOUT, "se corto la transferencia");
		}
		n_cab += n;
	}
	const esp_image_header_t *ih = (const esp_image_header_t *)buf;
	const esp_app_desc_t *ad = (const esp_app_desc_t *)(buf + sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t));
	if (ih->magic != ESP_IMAGE_HEADER_MAGIC || ih->chip_id != ESP_CHIP_ID_ESP32S3 || ad->magic_word != ESP_APP_DESC_MAGIC_WORD ||
	    strcmp(ad->project_name, "s3_remoto") != 0) {
		return ota_error(req, HTTPD_400_BAD_REQUEST, "esa imagen no es del firmware s3_remoto para ESP32-S3");
	}
	printf("OTA: recibiendo %s %s (%u bytes) -> %s\n", ad->project_name, ad->version, (unsigned)total, destino->label);

	esp_ota_handle_t h = 0;
	if (esp_ota_begin(destino, OTA_WITH_SEQUENTIAL_WRITES, &h) != ESP_OK || esp_ota_write(h, buf, n_cab) != ESP_OK) {
		return ota_error(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no se pudo empezar a escribir");
	}
	size_t recibido = n_cab;
	esperas = 0;
	while (recibido < total) {
		int n = httpd_req_recv(req, buf, (total - recibido) < sizeof(buf) ? (total - recibido) : sizeof(buf));
		if (n == HTTPD_SOCK_ERR_TIMEOUT && ++esperas < 5) {
			continue;
		}
		if (n <= 0 || esp_ota_write(h, buf, n) != ESP_OK) {
			esp_ota_abort(h);
			return ota_error(req, HTTPD_500_INTERNAL_SERVER_ERROR, "fallo la escritura: no se cambio nada");
		}
		esperas = 0;
		recibido += n;
	}
	if (esp_ota_end(h) != ESP_OK) {                          /* verifica el SHA256 de la imagen */
		return ota_error(req, HTTPD_400_BAD_REQUEST, "imagen corrupta: no se cambio nada");
	}
	if (esp_ota_set_boot_partition(destino) != ESP_OK) {
		return ota_error(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no se pudo elegir la particion nueva");
	}
	printf("OTA: listo, reiniciando\n");
	httpd_resp_sendstr(req, "OK reiniciando\n");
	vTaskDelay(pdMS_TO_TICKS(800));
	esp_restart();
	return ESP_OK;
}

static void ota_iniciar(void)
{
	httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
	cfg.server_port = PUERTO_OTA;
	cfg.stack_size = 8192;
	cfg.max_open_sockets = 2;
	cfg.lru_purge_enable = true;
	cfg.recv_wait_timeout = 10;
	httpd_handle_t srv = NULL;
	httpd_uri_t uri = {.uri = "/ota", .method = HTTP_POST, .handler = ota_post};
	if (httpd_start(&srv, &cfg) == ESP_OK) {
		httpd_register_uri_handler(srv, &uri);
	} else {
		printf("OTA: no pude abrir el puerto %d\n", PUERTO_OTA);
	}
}

void app_main(void)
{
	ruedas_init();
	ruedas_frenar();
	servos_init(servos, N_SERVOS);              /* sin pulso: sueltos */
	ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 1024, 0, 0, NULL, 0));
	t_orden_us = esp_timer_get_time();
	wifi_iniciar();
	ota_iniciar();

	/* printf/snprintf con floats gasta varios KB de pila: se deja margen (la S3 tiene RAM de sobra) */
	xTaskCreate(tarea_control, "control", 6144, NULL, 6, NULL);
	xTaskCreate(tarea_imu, "imu", 6144, NULL, 5, NULL);
	xTaskCreate(tarea_sonar, "sonar", 4096, NULL, 4, NULL);
	xTaskCreate(tarea_wifi, "wifi", 6144, NULL, 3, NULL);
	xTaskCreate(tarea_udp, "udp", 8192, NULL, 5, NULL);
	xTaskCreate(tarea_telemetria, "tele", 8192, NULL, 3, NULL);

	vTaskDelay(pdMS_TO_TICKS(1500));
	printf("\n%s listo. IMU: %s. h = ayuda.\n", VERSION_FW, imu_ok ? "ok" : "NO RESPONDE (ver cableado SDA=12 SCL=13)");

	char linea[96];
	int len = 0;
	for (;;) {
		uint8_t b;
		if (uart_read_bytes(UART_NUM_0, &b, 1, pdMS_TO_TICKS(50)) == 1) {
			if (b == '\n' || b == '\r') {
				linea[len] = 0;
				if (len > 0) {
					comando(linea, false);
				}
				len = 0;
			} else if (len < (int)sizeof(linea) - 1) {
				linea[len++] = (char)b;
			}
		}
	}
}
