/*
 * Modelo de secrets.h. ESTE archivo se sube al repo; secrets.h NO (esta en .gitignore).
 *
 * Uso: copiar como secrets.h en esta misma carpeta y completar. Solo redes de 2,4 GHz.
 * El robot prueba las redes EN ESTE ORDEN y se conecta a la primera que encuentre. Asi el mismo firmware
 * sirve en tu casa, con el router propio o con el punto de acceso de la camara. Contrasena "" = red abierta.
 */
#pragma once

#define WIFI_REDES { \
	{"nombre_de_tu_router", "clave_del_router"}, \
	{"CAID-ROBOT", "clave_del_punto_de_acceso"}, \
}
