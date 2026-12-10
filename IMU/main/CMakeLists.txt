idf_component_register(SRCS "imu_main.c" "hall_sensor.c"
                       PRIV_REQUIRES esp_ble esp_driver_gpio esp_driver_i2c esp_driver_rmt esp_timer
                       INCLUDE_DIRS ".")
