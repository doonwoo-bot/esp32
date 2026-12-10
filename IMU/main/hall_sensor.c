#include "hall_sensor.h"

#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>

#include "ble_link.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define HALL_GPIO GPIO_NUM_10
#define HALL_REPORT_INTERVAL_MS 100
#define HALL_HEARTBEAT_INTERVALS 10

static const char *TAG = "hall";
static portMUX_TYPE s_count_lock = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_edge_count;

// Digital Hall output is assumed active-low. Do not use the BLE stack or printf in an ISR.
static void IRAM_ATTR hall_falling_edge(void *arg)
{
    portENTER_CRITICAL_ISR(&s_count_lock);
    s_edge_count++;
    portEXIT_CRITICAL_ISR(&s_count_lock);
}

static void hall_report_task(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t last_reported = UINT32_MAX;
    uint8_t last_level = 2;
    unsigned int heartbeat = 0;

    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(HALL_REPORT_INTERVAL_MS));
        portENTER_CRITICAL(&s_count_lock);
        uint32_t count = s_edge_count;
        portEXIT_CRITICAL(&s_count_lock);
        uint8_t level = (uint8_t)gpio_get_level(HALL_GPIO);

        if (count != last_reported || level != last_level || ++heartbeat >= HALL_HEARTBEAT_INTERVALS) {
            // A 1 s heartbeat lets late serial/BLE subscribers obtain the current count.
            ble_link_publish_hall(count, level);
            printf("HALL COUNT=%" PRIu32 " LEVEL=%u\n", count, (unsigned)level);
            fflush(stdout);
            last_reported = count;
            last_level = level;
            heartbeat = 0;
        }
    }
}

esp_err_t hall_sensor_start(void)
{
    const gpio_config_t input_config = {
        .pin_bit_mask = 1ULL << HALL_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    esp_err_t err = gpio_config(&input_config);
    if (err != ESP_OK) {
        return err;
    }
    err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }
    err = gpio_isr_handler_add(HALL_GPIO, hall_falling_edge, NULL);
    if (err != ESP_OK) {
        return err;
    }
    if (xTaskCreate(hall_report_task, "hall_report", 3072, NULL, 5, NULL) != pdPASS) {
        gpio_isr_handler_remove(HALL_GPIO);
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "Hall input GPIO10 active-low; counting falling edges from boot");
    return ESP_OK;
}
