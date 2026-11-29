# sonar.h, servos_brazo.h y placa.h se reusan de las otras carpetas del firmware (una sola fuente de verdad para los pines)
idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "." "../../pruebas/comun" "../../brazo_sliders" "../../banco/robot_4ruedas"
                       PRIV_REQUIRES driver esp_timer esp_wifi esp_netif esp_event nvs_flash lwip esp_http_server app_update esp_app_format)
