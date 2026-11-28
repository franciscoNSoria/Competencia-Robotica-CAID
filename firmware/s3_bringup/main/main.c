/* Bring-up de la ESP32-S3 del robot CAID: prueba cada sensor y actuador por USB, sin micro-ROS ni Wi-Fi.
 *
 * Es lo PRIMERO que se corre con la placa de potencia nueva: confirma el cableado, la polaridad de las ruedas, que los
 * encoders cuenten, que el IMU responda y que los sonares midan, antes de pasar al firmware con Wi-Fi.
 *
 * Pines: firmware/banco/robot_4ruedas/placa.h (una sola fuente de verdad). Consola: UART0 (el USB-C rotulado UART), 115200.
 *
 * SEGURIDAD
 *   - Todo arranca en 0: motores parados y servos SIN pulso (sueltos).
 *   - Perro guardian: si pasan WD ms sin una orden de motor (por defecto 2000), las ruedas se frenan solas.
 *   - Tope de potencia (por defecto 60 %): ningun comando lo pasa. Subirlo con "cap" cuando se sepa que anda bien.
 *   - Los servos NO se mueven hasta que se pide con "sv". Limites: los del banco (hombro 10-125, codo 80-200, pinza 100-180).
 *
 * COMANDOS (una linea, terminada en Enter)
 *   h                  ayuda                       info               configuracion y estado del IMU
 *   m <rueda> <pct>    una rueda: fl fr rl rr (-100..100, adelante = positivo, limitado por cap)
 *   d <izq> <der>      las dos del lado izq (fl rl) y del lado der (fr rr)
 *   x                  frenar todo, ya
 *   pol <rueda> <1|-1> invertir el sentido de una rueda (si "adelante" la hace girar para atras)
 *   cap <pct>          tope de potencia          wd <ms>   perro guardian (0 = apagado)
 *   sv <base|hombro|codo|pinza|all> <grados>   mover un servo (lo activa)      sv <nombre|all> off   soltarlo
 *   vel <grados/s>     velocidad de los servos
 *   cal                calibrar el IMU (robot QUIETO ~2 s)          yaw0   poner el rumbo en 0
 *   z                  poner en 0 los contadores de los encoders
 *   t <hz>             telemetria por segundo (0 = apagada, por defecto 5)         hdr   imprimir los nombres de columnas
 *
 * TELEMETRIA (una linea "T,..." por muestra, CSV)
 *   ms, e_FL e_FR e_RL e_RR (flancos acumulados CON signo), r_FL..r_RR (flancos/s), p_FL..p_RR (% aplicado),
 *   son_F son_D son_I (m, -1 = sin eco), ax ay az (g), gx gy gz (grados/s, sin sesgo), yaw (grados), yaw_rate (grados/s), temp (C), imu_err
 *   El encoder tiene un solo canal: el signo sale del sentido en que se mando la rueda por ultima vez. */
#include <math.h>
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
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "placa.h"
#include "servos_brazo.h"
#include "sonar.h"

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
static volatile int wd_ms = 2000;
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

/* ---------------- telemetria ---------------- */
static volatile int tele_hz = 5;

static float o1(float v)
{
	return isnan(v) ? -1.0f : v;
}

static void imprimir_cabecera(void)
{
	printf("H,ms,e_FL,e_FR,e_RL,e_RR,r_FL,r_FR,r_RL,r_RR,p_FL,p_FR,p_RL,p_RR,son_F,son_D,son_I,"
	       "ax,ay,az,gx,gy,gz,yaw,yaw_rate,temp,imu_err\n");
}

static void tarea_telemetria(void *arg)
{
	for (;;) {
		int hz = tele_hz;
		if (hz <= 0) {
			vTaskDelay(pdMS_TO_TICKS(200));
			continue;
		}
		vTaskDelay(pdMS_TO_TICKS(1000 / hz));
		printf("T,%lld,%ld,%ld,%ld,%ld,%.1f,%.1f,%.1f,%.1f,%.0f,%.0f,%.0f,%.0f,%.3f,%.3f,%.3f,"
		       "%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.2f,%.3f,%.1f,%lu\n",
		       (long long)(esp_timer_get_time() / 1000),
		       R[0].total_con_signo, R[1].total_con_signo, R[2].total_con_signo, R[3].total_con_signo,
		       R[0].eps, R[1].eps, R[2].eps, R[3].eps,
		       R[0].duty * 100, R[1].duty * 100, R[2].duty * 100, R[3].duty * 100,
		       o1(son_m[0]), o1(son_m[1]), o1(son_m[2]),
		       ax, ay, az, gx, gy, gz, yaw_deg, yaw_rate, temp_c, (unsigned long)imu_err);
	}
}

/* ---------------- comandos ---------------- */
static void ayuda(void)
{
	printf("Comandos: h info | m <fl|fr|rl|rr> <pct> | d <izq> <der> | x | pol <rueda> <1|-1> | cap <pct> | wd <ms>\n"
	       "          sv <base|hombro|codo|pinza|all> <grados|off> | vel <gr/s> | cal | yaw0 | z | t <hz> | hdr\n");
}

static void info(void)
{
	printf("INFO imu=%s who=0x%02x ruido_cal=%.3f gr/s arriba=(%.2f %.2f %.2f) cap=%.0f%% wd=%d ms vel_servo=%.0f gr/s tele=%d Hz\n",
	       imu_ok ? "ok" : "NO RESPONDE", imu_who, cal_ruido, arriba[0], arriba[1], arriba[2], cap * 100, wd_ms,
	       vel_servo_dps, tele_hz);
	for (int i = 0; i < 3; i++) {
		printf("INFO sonar %s validas=%lu perdidas=%lu\n", S[i].nombre, (unsigned long)S[i].validas, (unsigned long)S[i].perdidas);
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

static void comando(char *linea)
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
	if (!strcmp(c, "h") || !strcmp(c, "?")) {
		ayuda();
	} else if (!strcmp(c, "info")) {
		info();
	} else if (!strcmp(c, "x")) {
		ruedas_frenar();
		printf("OK frenado\n");
	} else if (!strcmp(c, "m") && n == 3) {
		int i = buscar_rueda(p[1]);
		if (i < 0) {
			printf("ERR rueda desconocida: %s\n", p[1]);
		} else {
			rueda_pedir(&R[i], atof(p[2]));
			printf("OK %s=%.0f%%\n", R[i].nombre, R[i].duty_obj * 100);
		}
	} else if (!strcmp(c, "d") && n == 3) {
		float izq = atof(p[1]), der = atof(p[2]);
		rueda_pedir(&R[0], izq);
		rueda_pedir(&R[2], izq);
		rueda_pedir(&R[1], der);
		rueda_pedir(&R[3], der);
		printf("OK izq=%.0f%% der=%.0f%%\n", R[0].duty_obj * 100, R[1].duty_obj * 100);
	} else if (!strcmp(c, "pol") && n == 3) {
		int i = buscar_rueda(p[1]);
		int v = atoi(p[2]);
		if (i < 0 || (v != 1 && v != -1)) {
			printf("ERR uso: pol <rueda> <1|-1>\n");
		} else {
			R[i].pol = v;
			printf("OK pol %s=%d\n", R[i].nombre, v);
		}
	} else if (!strcmp(c, "cap") && n == 2) {
		float v = atof(p[1]);
		cap = v < 0 ? 0 : (v > 100 ? 1.0f : v / 100.0f);
		printf("OK cap=%.0f%%\n", cap * 100);
	} else if (!strcmp(c, "wd") && n == 2) {
		wd_ms = atoi(p[1]);
		printf("OK wd=%d ms\n", wd_ms);
	} else if (!strcmp(c, "vel") && n == 2) {
		vel_servo_dps = atof(p[1]);
		printf("OK vel=%.0f gr/s\n", vel_servo_dps);
	} else if (!strcmp(c, "sv") && n >= 2) {
		bool todos = !strcasecmp(p[1], "all");
		if (!strcmp(p[1], "off")) {
			for (int i = 0; i < N_SERVOS; i++) {
				servos[i].activo = false;
			}
			printf("OK servos sueltos\n");
			return;
		}
		int i = todos ? -1 : buscar_servo(p[1]);
		if ((!todos && i < 0) || n < 3) {
			printf("ERR uso: sv <base|hombro|codo|pinza|all> <grados|off>\n");
			return;
		}
		for (int k = 0; k < N_SERVOS; k++) {
			if (!todos && k != i) {
				continue;
			}
			if (!strcmp(p[2], "off")) {
				servos[k].activo = false;
			} else {
				if (!servos[k].activo) {
					servos[k].meta_deg = servos[k].objetivo_deg;
				}
				servo_ir_a(&servos[k], atof(p[2]));
				servos[k].meta_deg = servos[k].objetivo_deg;
				servos[k].activo = true;
			}
			printf("OK %s -> %s %.1f\n", servos[k].nombre, servos[k].activo ? "act" : "off", servos[k].objetivo_deg);
		}
	} else if (!strcmp(c, "cal")) {
		pedir_cal = true;
		printf("OK calibrando el IMU: no mover el robot ~2 s (despues: info)\n");
	} else if (!strcmp(c, "yaw0")) {
		yaw_deg = 0;
		printf("OK yaw=0\n");
	} else if (!strcmp(c, "z")) {
		for (int i = 0; i < N_RUEDAS; i++) {
			R[i].total_con_signo = 0;
		}
		printf("OK encoders en 0\n");
	} else if (!strcmp(c, "t") && n == 2) {
		tele_hz = atoi(p[1]);
		printf("OK telemetria %d Hz\n", tele_hz);
	} else if (!strcmp(c, "hdr")) {
		imprimir_cabecera();
	} else {
		printf("ERR comando desconocido: %s (h = ayuda)\n", c);
	}
}

void app_main(void)
{
	ruedas_init();
	ruedas_frenar();
	servos_init(servos, N_SERVOS);              /* sin pulso: sueltos */
	ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 1024, 0, 0, NULL, 0));
	t_orden_us = esp_timer_get_time();

	xTaskCreate(tarea_control, "control", 4096, NULL, 6, NULL);
	xTaskCreate(tarea_imu, "imu", 4096, NULL, 5, NULL);
	xTaskCreate(tarea_sonar, "sonar", 4096, NULL, 4, NULL);
	xTaskCreate(tarea_telemetria, "tele", 4096, NULL, 3, NULL);

	vTaskDelay(pdMS_TO_TICKS(1500));
	printf("\nCAID s3_bringup listo. IMU: %s. h = ayuda.\n", imu_ok ? "ok" : "NO RESPONDE (ver cableado SDA=12 SCL=13)");
	imprimir_cabecera();

	char linea[96];
	int len = 0;
	for (;;) {
		uint8_t b;
		if (uart_read_bytes(UART_NUM_0, &b, 1, pdMS_TO_TICKS(50)) == 1) {
			if (b == '\n' || b == '\r') {
				linea[len] = 0;
				if (len > 0) {
					comando(linea);
				}
				len = 0;
			} else if (len < (int)sizeof(linea) - 1) {
				linea[len++] = (char)b;
			}
		}
	}
}
