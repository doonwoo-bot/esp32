#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Common ESP32-C3 SuperMini onboard LED: GPIO8, active low.
#define LED_GPIO GPIO_NUM_8
#define LED_ON_LEVEL 0

static const char *TAG = "led_test";

void app_main(void)
{
    const gpio_config_t led_config = {
        .pin_bit_mask = 1ULL << LED_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&led_config));
    ESP_LOGI(TAG, "Blinking onboard LED on GPIO%d (active %s)",
             LED_GPIO, LED_ON_LEVEL ? "high" : "low");

    while (true) {
        ESP_ERROR_CHECK(gpio_set_level(LED_GPIO, LED_ON_LEVEL));
        vTaskDelay(pdMS_TO_TICKS(500));
        ESP_ERROR_CHECK(gpio_set_level(LED_GPIO, !LED_ON_LEVEL));
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}
