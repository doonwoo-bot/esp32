#pragma once

#include <stdint.h>
#include "esp_err.h"

typedef struct {
    int16_t ax, ay, az;               // Raw accelerometer readings (16384 counts/g)
    int16_t gx, gy, gz;               // Raw gyroscope readings (131 counts/degree/s)
    float temperature_c;
    float roll_deg, pitch_deg, yaw_deg;
} ble_imu_sample_t;

// Start the BLE peripheral and its NimBLE host task. Call once from app_main().
esp_err_t ble_link_start(void);

// Update the readable IMU value and notify subscribed peers; safe from the IMU task.
void ble_link_publish_imu(const ble_imu_sample_t *sample);

// Hall frame: uint32_t falling-edge count (little endian) and GPIO10 level (0/1).
// Safe from a normal FreeRTOS task; never call this from a GPIO ISR.
void ble_link_publish_hall(uint32_t count, uint8_t level);
