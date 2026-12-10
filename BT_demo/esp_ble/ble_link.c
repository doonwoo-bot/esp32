#include "ble_link.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nvs_flash.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#define DEVICE_NAME "C3-BLE-IMU"
#define ECHO_SIZE 20
#define IMU_FRAME_SIZE 20
#define HALL_FRAME_SIZE 5

static const char *TAG = "ble_imu";
static uint8_t s_own_addr_type;
static uint16_t s_echo_handle;
static uint16_t s_imu_handle;
static uint16_t s_hall_handle;
static uint8_t s_echo[ECHO_SIZE] = "ready";
static uint16_t s_echo_len = 5;
static uint8_t s_imu_frame[IMU_FRAME_SIZE];
static uint8_t s_hall_frame[HALL_FRAME_SIZE] = {0, 0, 0, 0, 1};
static SemaphoreHandle_t s_data_mutex;
static bool s_started;

// UUIDs as displayed by BLE clients (BLE_UUID128_INIT takes bytes in reverse order):
// Service:   12345678-1234-5678-1234-56789abcdef0
// Echo:      12345678-1234-5678-1234-56789abcdef1
// IMU:       12345678-1234-5678-1234-56789abcdef2
// Hall:      12345678-1234-5678-1234-56789abcdef3
static const ble_uuid128_t s_service_uuid = BLE_UUID128_INIT(
    0xf0, 0xde, 0xbc, 0x9a, 0x78, 0x56, 0x34, 0x12,
    0x78, 0x56, 0x34, 0x12, 0x78, 0x56, 0x34, 0x12);
static const ble_uuid128_t s_echo_uuid = BLE_UUID128_INIT(
    0xf1, 0xde, 0xbc, 0x9a, 0x78, 0x56, 0x34, 0x12,
    0x78, 0x56, 0x34, 0x12, 0x78, 0x56, 0x34, 0x12);
static const ble_uuid128_t s_imu_uuid = BLE_UUID128_INIT(
    0xf2, 0xde, 0xbc, 0x9a, 0x78, 0x56, 0x34, 0x12,
    0x78, 0x56, 0x34, 0x12, 0x78, 0x56, 0x34, 0x12);
static const ble_uuid128_t s_hall_uuid = BLE_UUID128_INIT(
    0xf3, 0xde, 0xbc, 0x9a, 0x78, 0x56, 0x34, 0x12,
    0x78, 0x56, 0x34, 0x12, 0x78, 0x56, 0x34, 0x12);

static int access_cb(uint16_t conn_handle, uint16_t attr_handle,
                     struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    if (attr_handle == s_echo_handle) {
        if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
            return os_mbuf_append(ctxt->om, s_echo, s_echo_len) == 0
                       ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
            if (OS_MBUF_PKTLEN(ctxt->om) > sizeof(s_echo)) {
                return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
            }
            if (ble_hs_mbuf_to_flat(ctxt->om, s_echo, sizeof(s_echo), &s_echo_len) != 0) {
                return BLE_ATT_ERR_UNLIKELY;
            }
            ESP_LOGI(TAG, "PC wrote %u bytes: %.*s", (unsigned)s_echo_len,
                     (int)s_echo_len, (const char *)s_echo);
            ble_gatts_chr_updated(s_echo_handle);
            return 0;
        }
    } else if (attr_handle == s_imu_handle && ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        uint8_t frame[IMU_FRAME_SIZE];
        xSemaphoreTake(s_data_mutex, portMAX_DELAY);
        memcpy(frame, s_imu_frame, sizeof(frame));
        xSemaphoreGive(s_data_mutex);
        return os_mbuf_append(ctxt->om, frame, sizeof(frame)) == 0
                   ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    } else if (attr_handle == s_hall_handle && ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        uint8_t frame[HALL_FRAME_SIZE];
        xSemaphoreTake(s_data_mutex, portMAX_DELAY);
        memcpy(frame, s_hall_frame, sizeof(frame));
        xSemaphoreGive(s_data_mutex);
        return os_mbuf_append(ctxt->om, frame, sizeof(frame)) == 0
                   ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    return BLE_ATT_ERR_UNLIKELY;
}

static const struct ble_gatt_svc_def s_services[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_service_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &s_echo_uuid.u,
                .access_cb = access_cb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_echo_handle,
            },
            {
                .uuid = &s_imu_uuid.u,
                .access_cb = access_cb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_imu_handle,
            },
            {
                .uuid = &s_hall_uuid.u,
                .access_cb = access_cb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_hall_handle,
            },
            {0},
        },
    },
    {0},
};

static int gap_event(struct ble_gap_event *event, void *arg);

static void advertise(void)
{
    struct ble_hs_adv_fields fields = {0};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.name = (uint8_t *)DEVICE_NAME;
    fields.name_len = sizeof(DEVICE_NAME) - 1;
    fields.name_is_complete = 1;
    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "Advertising data failed: %d", rc);
        return;
    }

    struct ble_gap_adv_params params = {0};
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER, &params, gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "Advertising start failed: %d", rc);
    } else {
        ESP_LOGI(TAG, "Advertising as %s", DEVICE_NAME);
    }
}

static int gap_event(struct ble_gap_event *event, void *arg)
{
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            ESP_LOGI(TAG, "BLE connected");
        } else {
            ESP_LOGW(TAG, "Connection failed: %d", event->connect.status);
            advertise();
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "BLE disconnected: %d", event->disconnect.reason);
        advertise();
        break;
    default:
        break;
    }
    return 0;
}

static void on_sync(void)
{
    int rc = ble_hs_util_ensure_addr(0);
    if (rc == 0) {
        rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    }
    if (rc != 0) {
        ESP_LOGE(TAG, "BLE address setup failed: %d", rc);
        return;
    }
    advertise();
}

static void host_task(void *arg)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

esp_err_t ble_link_start(void)
{
    if (s_started) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = nvs_flash_init();
    if (err != ESP_OK) {
        return err; // Do not erase existing NVS data without explicit permission.
    }
    s_data_mutex = xSemaphoreCreateMutex();
    if (s_data_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }
    err = nimble_port_init();
    if (err != ESP_OK) {
        vSemaphoreDelete(s_data_mutex);
        s_data_mutex = NULL;
        return err;
    }

    ble_hs_cfg.sync_cb = on_sync;
    ble_svc_gap_init();
    ble_svc_gatt_init();
    int rc = ble_svc_gap_device_name_set(DEVICE_NAME);
    if (rc == 0) {
        rc = ble_gatts_count_cfg(s_services);
    }
    if (rc == 0) {
        rc = ble_gatts_add_svcs(s_services);
    }
    if (rc != 0) {
        ESP_LOGE(TAG, "GATT setup failed: %d", rc);
        nimble_port_deinit();
        vSemaphoreDelete(s_data_mutex);
        s_data_mutex = NULL;
        return ESP_FAIL;
    }

    s_started = true;
    nimble_port_freertos_init(host_task);
    return ESP_OK;
}

static void put_i16(uint8_t *dst, int16_t value)
{
    uint16_t bits = (uint16_t)value;
    dst[0] = (uint8_t)bits;
    dst[1] = (uint8_t)(bits >> 8);
}

static int16_t scaled_100(float value)
{
    if (!isfinite(value)) {
        return 0;
    }
    float scaled = value * 100.0f;
    if (scaled > 32767.0f) return 32767;
    if (scaled < -32768.0f) return -32768;
    return (int16_t)lroundf(scaled);
}

void ble_link_publish_imu(const ble_imu_sample_t *sample)
{
    if (!s_started || sample == NULL) {
        return;
    }
    // Fixed 20-byte little-endian frame: 6 raw axes, then temperature,
    // roll, pitch, and wrapped yaw, each in units of 0.01.
    uint8_t frame[IMU_FRAME_SIZE];
    put_i16(&frame[0], sample->ax);
    put_i16(&frame[2], sample->ay);
    put_i16(&frame[4], sample->az);
    put_i16(&frame[6], sample->gx);
    put_i16(&frame[8], sample->gy);
    put_i16(&frame[10], sample->gz);
    put_i16(&frame[12], scaled_100(sample->temperature_c));
    put_i16(&frame[14], scaled_100(sample->roll_deg));
    put_i16(&frame[16], scaled_100(sample->pitch_deg));
    put_i16(&frame[18], scaled_100(remainderf(sample->yaw_deg, 360.0f)));

    xSemaphoreTake(s_data_mutex, portMAX_DELAY);
    memcpy(s_imu_frame, frame, sizeof(frame));
    xSemaphoreGive(s_data_mutex);
    ble_gatts_chr_updated(s_imu_handle);
}

void ble_link_publish_hall(uint32_t count, uint8_t level)
{
    if (!s_started) {
        return;
    }
    uint8_t frame[HALL_FRAME_SIZE] = {
        (uint8_t)count, (uint8_t)(count >> 8),
        (uint8_t)(count >> 16), (uint8_t)(count >> 24),
        (uint8_t)(level != 0),
    };
    xSemaphoreTake(s_data_mutex, portMAX_DELAY);
    memcpy(s_hall_frame, frame, sizeof(frame));
    xSemaphoreGive(s_data_mutex);
    ble_gatts_chr_updated(s_hall_handle);
}
