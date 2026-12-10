#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "ble_link.h"
#include "hall_sensor.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define MPU6050_REG_SMPLRT_DIV   0x19
#define MPU6050_REG_CONFIG       0x1A
#define MPU6050_REG_GYRO_CONFIG  0x1B
#define MPU6050_REG_ACCEL_CONFIG 0x1C
#define MPU6050_REG_INT_STATUS   0x3A
#define MPU6050_REG_ACCEL_XOUT_H 0x3B
#define MPU6050_REG_PWR_MGMT_1   0x6B
#define MPU6050_REG_WHO_AM_I     0x75

#define ACCEL_LSB_PER_G 16384.0f
#define GYRO_LSB_PER_DPS 131.0f
#define RAD_TO_DEG 57.2957795f
#define ACCEL_LED_THRESHOLD_G 1.0f
#define ACCEL_LED_DEBOUNCE_SAMPLES 3
#define ONBOARD_RGB_LED_GPIO GPIO_NUM_8
#define RGB_LED_RMT_RESOLUTION_HZ 10000000
#define WS2812_RESET_TICKS 250

static const char *TAG = "mpu6050";
static i2c_master_bus_handle_t s_i2c_bus;
static i2c_master_dev_handle_t s_mpu;
static rmt_channel_handle_t s_led_channel;
static rmt_encoder_handle_t s_led_encoder;
static bool s_is_mpu6500;

static void onboard_rgb_led_init(void)
{
    const rmt_tx_channel_config_t channel_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = ONBOARD_RGB_LED_GPIO,
        .mem_block_symbols = 64,
        .resolution_hz = RGB_LED_RMT_RESOLUTION_HZ,
        .trans_queue_depth = 1,
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&channel_config, &s_led_channel));

    const rmt_copy_encoder_config_t encoder_config = {};
    ESP_ERROR_CHECK(rmt_new_copy_encoder(&encoder_config, &s_led_encoder));
    ESP_ERROR_CHECK(rmt_enable(s_led_channel));
}

static void onboard_rgb_led_set_color(uint8_t red, uint8_t green, uint8_t blue)
{
    // WS2812 sends 24 bits in GRB order, most significant bit first.
    const uint8_t grb[] = {green, red, blue};
    rmt_symbol_word_t symbols[25] = {0};
    for (size_t bit_index = 0; bit_index < 24; bit_index++) {
        const bool bit = (grb[bit_index / 8] & (1U << (7 - (bit_index % 8)))) != 0;
        symbols[bit_index].level0 = 1;
        symbols[bit_index].duration0 = bit ? 9 : 3;
        symbols[bit_index].level1 = 0;
        symbols[bit_index].duration1 = bit ? 3 : 9;
    }
    // 50 us low reset/latch time, split across the two RMT duration fields.
    symbols[24].level0 = 0;
    symbols[24].duration0 = WS2812_RESET_TICKS;
    symbols[24].level1 = 0;
    symbols[24].duration1 = WS2812_RESET_TICKS;

    const rmt_transmit_config_t tx_config = {.loop_count = 0};
    ESP_ERROR_CHECK(rmt_transmit(s_led_channel, s_led_encoder, symbols, sizeof(symbols), &tx_config));
    ESP_ERROR_CHECK(rmt_tx_wait_all_done(s_led_channel, 100));
}

typedef struct {
    int16_t ax, ay, az;
    int16_t temperature;
    int16_t gx, gy, gz;
    uint8_t interrupt_status;
} mpu6050_sample_t;

static esp_err_t write_register(uint8_t reg, uint8_t value)
{
    const uint8_t data[] = {reg, value};
    return i2c_master_transmit(s_mpu, data, sizeof(data), 1000);
}

static esp_err_t read_registers(uint8_t reg, uint8_t *data, size_t length)
{
    return i2c_master_transmit_receive(s_mpu, &reg, 1, data, length, 1000);
}

static int16_t read_i16_be(const uint8_t *data)
{
    return (int16_t)(((uint16_t)data[0] << 8) | data[1]);
}

static esp_err_t read_sample(mpu6050_sample_t *sample)
{
    uint8_t data[14];
    esp_err_t err = read_registers(MPU6050_REG_ACCEL_XOUT_H, data, sizeof(data));
    if (err != ESP_OK) {
        return err;
    }

    sample->ax = read_i16_be(&data[0]);
    sample->ay = read_i16_be(&data[2]);
    sample->az = read_i16_be(&data[4]);
    sample->temperature = read_i16_be(&data[6]);
    sample->gx = read_i16_be(&data[8]);
    sample->gy = read_i16_be(&data[10]);
    sample->gz = read_i16_be(&data[12]);
    return read_registers(MPU6050_REG_INT_STATUS, &sample->interrupt_status, 1);
}

static esp_err_t i2c_bus_init(void)
{
    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = CONFIG_IMU_I2C_SDA_GPIO,
        .scl_io_num = CONFIG_IMU_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_config, &s_i2c_bus), TAG, "I2C bus init failed");

    i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = CONFIG_IMU_I2C_ADDRESS,
        .scl_speed_hz = 400000,
    };
    return i2c_master_bus_add_device(s_i2c_bus, &device_config, &s_mpu);
}

static esp_err_t mpu6050_init(void)
{
    uint8_t who_am_i = 0;
    ESP_RETURN_ON_ERROR(read_registers(MPU6050_REG_WHO_AM_I, &who_am_i, 1), TAG,
                        "Cannot read WHO_AM_I; check wiring/address");
    if (who_am_i != 0x68 && who_am_i != 0x70) {
        ESP_LOGE(TAG, "Unsupported WHO_AM_I: 0x%02X (expected MPU6050 0x68 or MPU6500 0x70)", who_am_i);
        return ESP_ERR_NOT_FOUND;
    }
    s_is_mpu6500 = (who_am_i == 0x70);
    ESP_LOGI(TAG, "%s found, WHO_AM_I=0x%02X", s_is_mpu6500 ? "MPU6500" : "MPU6050", who_am_i);

    // Wake the sensor, select the X gyro PLL, 100 Hz output, and ±2 g / ±250 dps.
    ESP_RETURN_ON_ERROR(write_register(MPU6050_REG_PWR_MGMT_1, 0x01), TAG, "Wake failed");
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_RETURN_ON_ERROR(write_register(MPU6050_REG_CONFIG, 0x03), TAG, "DLPF setup failed");
    ESP_RETURN_ON_ERROR(write_register(MPU6050_REG_SMPLRT_DIV, 0x09), TAG, "Rate setup failed");
    ESP_RETURN_ON_ERROR(write_register(MPU6050_REG_GYRO_CONFIG, 0x00), TAG, "Gyro range setup failed");
    ESP_RETURN_ON_ERROR(write_register(MPU6050_REG_ACCEL_CONFIG, 0x00), TAG, "Accel range setup failed");
    return ESP_OK;
}

void app_main(void)
{
    // NimBLE runs in its own FreeRTOS task while IMU sampling continues here.
    ESP_ERROR_CHECK(ble_link_start());
    // Hall counting stays active even if the IMU is not connected yet.
    ESP_ERROR_CHECK(hall_sensor_start());
    onboard_rgb_led_init();
    onboard_rgb_led_set_color(0, 0, 0);

    esp_err_t err = i2c_bus_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C setup failed: %s", esp_err_to_name(err));
        return;
    }

    while ((err = mpu6050_init()) != ESP_OK) {
        ESP_LOGW(TAG, "MPU6050 not ready (%s); retrying in 2 seconds", esp_err_to_name(err));
        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    ESP_LOGI(TAG, "Reading accel, gyro, temperature and estimated orientation");
    ESP_LOGI(TAG, "Ranges: accel ±2 g, gyro ±250 dps; angles use accel/gyro fusion");

    float roll_deg = 0.0f, pitch_deg = 0.0f, yaw_deg = 0.0f;
    bool led_is_on = false;
    bool pending_led_state = false;
    unsigned int pending_led_samples = 0;
    size_t strobe_step = 0;
    static const uint8_t strobe_colors[][3] = {
        {0x30, 0x00, 0x00}, // red
        {0x00, 0x30, 0x00}, // green
        {0x00, 0x00, 0x30}, // blue
        {0x20, 0x00, 0x20}, // purple
    };
    int64_t previous_us = esp_timer_get_time();
    while (true) {
        mpu6050_sample_t s;
        err = read_sample(&s);
        int64_t now_us = esp_timer_get_time();
        float dt = (float)(now_us - previous_us) / 1000000.0f;
        previous_us = now_us;

        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Sensor read failed: %s", esp_err_to_name(err));
            vTaskDelay(pdMS_TO_TICKS(CONFIG_IMU_OUTPUT_INTERVAL_MS));
            continue;
        }

        const float ax_g = s.ax / ACCEL_LSB_PER_G;
        const float ay_g = s.ay / ACCEL_LSB_PER_G;
        const float az_g = s.az / ACCEL_LSB_PER_G;
        const bool requested_led_state = ax_g > ACCEL_LED_THRESHOLD_G || ax_g < -ACCEL_LED_THRESHOLD_G ||
                                         ay_g > ACCEL_LED_THRESHOLD_G || ay_g < -ACCEL_LED_THRESHOLD_G ||
                                         az_g > ACCEL_LED_THRESHOLD_G || az_g < -ACCEL_LED_THRESHOLD_G;
        if (requested_led_state == led_is_on) {
            pending_led_samples = 0;
        } else {
            if (requested_led_state != pending_led_state) {
                pending_led_state = requested_led_state;
                pending_led_samples = 1;
            } else {
                pending_led_samples++;
            }
            if (pending_led_samples >= ACCEL_LED_DEBOUNCE_SAMPLES) {
                led_is_on = requested_led_state;
                pending_led_samples = 0;
                strobe_step = 0;
            }
        }

        if (led_is_on) {
            if ((strobe_step & 1U) == 0) {
                const size_t color_index = (strobe_step / 2) % (sizeof(strobe_colors) / sizeof(strobe_colors[0]));
                onboard_rgb_led_set_color(strobe_colors[color_index][0],
                                          strobe_colors[color_index][1],
                                          strobe_colors[color_index][2]);
            } else {
                onboard_rgb_led_set_color(0, 0, 0);
            }
            strobe_step++;
        } else {
            strobe_step = 0;
            onboard_rgb_led_set_color(0, 0, 0);
        }

        const float gx_dps = s.gx / GYRO_LSB_PER_DPS;
        const float gy_dps = s.gy / GYRO_LSB_PER_DPS;
        const float gz_dps = s.gz / GYRO_LSB_PER_DPS;
        const float accel_roll = atan2f(ay_g, az_g) * RAD_TO_DEG;
        const float accel_pitch = atan2f(-ax_g, sqrtf(ay_g * ay_g + az_g * az_g)) * RAD_TO_DEG;

        if (dt > 0.0f && dt < 1.0f) {
            const float alpha = 0.98f;
            roll_deg = alpha * (roll_deg + gx_dps * dt) + (1.0f - alpha) * accel_roll;
            pitch_deg = alpha * (pitch_deg + gy_dps * dt) + (1.0f - alpha) * accel_pitch;
            yaw_deg += gz_dps * dt;
        } else {
            roll_deg = accel_roll;
            pitch_deg = accel_pitch;
        }
        // Convert the raw temperature register using the MPU-6050 datasheet formula.
        const float temperature_c = s_is_mpu6500
                                        ? s.temperature / 333.87f + 21.0f
                                        : s.temperature / 340.0f + 36.53f;

        const ble_imu_sample_t ble_sample = {
            .ax = s.ax, .ay = s.ay, .az = s.az,
            .gx = s.gx, .gy = s.gy, .gz = s.gz,
            .temperature_c = temperature_c,
            .roll_deg = roll_deg, .pitch_deg = pitch_deg, .yaw_deg = yaw_deg,
        };
        ble_link_publish_imu(&ble_sample);

        printf("RAW A[%d,%d,%d] T[%d] G[%d,%d,%d] | "
               "ACC[g]=%.3f,%.3f,%.3f GYRO[dps]=%.2f,%.2f,%.2f "
               "TEMP[C]=%.2f ANGLE[deg]=%.2f,%.2f,%.2f INT=0x%02X\n",
               s.ax, s.ay, s.az, s.temperature, s.gx, s.gy, s.gz,
               ax_g, ay_g, az_g, gx_dps, gy_dps, gz_dps, temperature_c,
               roll_deg, pitch_deg, yaw_deg, s.interrupt_status);
        fflush(stdout);
        vTaskDelay(pdMS_TO_TICKS(CONFIG_IMU_OUTPUT_INTERVAL_MS));
    }
}
