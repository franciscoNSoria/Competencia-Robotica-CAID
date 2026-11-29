# placa.h (pines), sonar.h y servos_brazo.h viven aca mismo: este proyecto no depende de ninguna otra carpeta del repo
idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES driver esp_timer esp_wifi esp_netif esp_event nvs_flash lwip esp_http_server app_update esp_app_format)
