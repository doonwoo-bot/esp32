idf_component_register(SRCS "ble_link.c"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_common
                       PRIV_REQUIRES bt nvs_flash)
