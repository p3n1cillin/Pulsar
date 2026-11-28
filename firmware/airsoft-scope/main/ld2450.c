// LD2450 UART reader + one-shot module configuration. Frame decoding and
// command framing live in ld2450_parser.c so they can be unit-tested on the
// host; this file owns the UART driver, timing and NVS.
#include <string.h>

#include "driver/uart.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"
#include "sdkconfig.h"

#include "ld2450.h"
#include "ld2450_parser.h"
#include "pins.h"

static const char *TAG = "ld2450";

#define LD2450_UART_BUF_SIZE 2048

static ld2450_parser_t s_parser;
static ld2450_frame_cb_t frame_callback;
static void *callback_context;

// The pure parser delivers decoded frames without a timestamp; stamp the
// receive time here before forwarding to the application callback.
static void stamp_and_forward(const airsoft_radar_frame_t *parsed, void *context) {
    (void)context;
    airsoft_radar_frame_t frame = *parsed;
    frame.updated_us = (uint64_t)esp_timer_get_time();
    frame.has_regions = false;
    if (frame_callback) {
        frame_callback(&frame, callback_context);
    }
}

#if CONFIG_AIRSOFT_LD2450_CONFIGURE
// Last command reply, handed from the UART reader task to the config task.
static SemaphoreHandle_t s_ack_sem;
static volatile uint16_t s_ack_cmd;
static volatile uint16_t s_ack_status;
static uint8_t s_ack_payload[16];
static volatile size_t s_ack_len;

static void on_ack(uint16_t cmd, uint16_t status, const uint8_t *payload, size_t len,
                   void *context) {
    (void)context;
    if (!s_ack_sem) {
        return;
    }
    s_ack_cmd = cmd;
    s_ack_status = status;
    s_ack_len = len < sizeof(s_ack_payload) ? len : sizeof(s_ack_payload);
    memcpy(s_ack_payload, payload, s_ack_len);
    xSemaphoreGive(s_ack_sem);
}

static esp_err_t send_command(uint16_t cmd, const uint8_t *value, size_t value_len) {
    uint8_t frame[24];
    const size_t n = ld2450_build_command(cmd, value, value_len, frame, sizeof(frame));
    ESP_RETURN_ON_FALSE(n > 0, ESP_ERR_INVALID_SIZE, TAG, "command too long");
    xSemaphoreTake(s_ack_sem, 0);  // drop any stale reply
    uart_write_bytes(CONFIG_AIRSOFT_LD2450_UART_NUM, frame, n);
    const int64_t deadline = esp_timer_get_time() + 400000;
    while (esp_timer_get_time() < deadline) {
        if (xSemaphoreTake(s_ack_sem, pdMS_TO_TICKS(50)) == pdTRUE && s_ack_cmd == cmd) {
            return s_ack_status == 0 ? ESP_OK : ESP_FAIL;
        }
    }
    return ESP_ERR_TIMEOUT;
}

static esp_err_t enter_config(void) {
    static const uint8_t enable[2] = {0x01, 0x00};
    esp_err_t err = ESP_FAIL;
    // The module may be mid-frame or still booting; retry a few times.
    for (int attempt = 0; attempt < 4 && err != ESP_OK; ++attempt) {
        err = send_command(LD2450_CMD_ENABLE_CONFIG, enable, sizeof(enable));
        if (err != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(250));
        }
    }
    return err;
}

#if CONFIG_AIRSOFT_LD2450_BLUETOOTH_OFF
#define NVS_NS "pulsar"
#define NVS_KEY_BT_OFF "ld_bt_off"

static bool bluetooth_already_off(void) {
    nvs_handle_t h;
    uint8_t v = 0;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u8(h, NVS_KEY_BT_OFF, &v);
        nvs_close(h);
    }
    return v != 0;
}

static void remember_bluetooth_off(void) {
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, NVS_KEY_BT_OFF, 1);
        nvs_commit(h);
        nvs_close(h);
    }
}
#endif

static void configure_task(void *arg) {
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(600));  // let the module finish booting
    if (enter_config() != ESP_OK) {
        ESP_LOGW(TAG, "no reply to config commands (check the ESP TX -> radar RX wire); "
                      "streaming with the module's saved settings");
        vTaskDelete(NULL);
        return;
    }

    if (send_command(LD2450_CMD_READ_FIRMWARE, NULL, 0) == ESP_OK) {
        char version[24];
        if (ld2450_format_firmware(s_ack_payload, s_ack_len, version, sizeof(version))) {
            ESP_LOGI(TAG, "firmware %s", version);
        }
    }

#if CONFIG_AIRSOFT_LD2450_MULTI_TARGET
    // Several players behind one wall must not merge into one blip.
    if (send_command(LD2450_CMD_MULTI_TARGET, NULL, 0) != ESP_OK) {
        ESP_LOGW(TAG, "could not select multi-target tracking");
    }
#endif

#if CONFIG_AIRSOFT_LD2450_BLUETOOTH_OFF
    if (!bluetooth_already_off()) {
        // The module ships with Bluetooth on: an extra 2.4 GHz emitter that
        // anyone with a phone can see. The change applies after a restart.
        static const uint8_t off[2] = {0x00, 0x00};
        if (send_command(LD2450_CMD_BLUETOOTH, off, sizeof(off)) == ESP_OK) {
            // RESTART leaves config mode by itself; only remember the change
            // once it is confirmed, otherwise fall through to END_CONFIG so
            // the module never stays silent in config mode.
            if (send_command(LD2450_CMD_RESTART, NULL, 0) == ESP_OK) {
                ESP_LOGI(TAG, "Bluetooth disabled; module restarting");
                remember_bluetooth_off();
                vTaskDelete(NULL);
                return;
            }
            ESP_LOGW(TAG, "restart not acknowledged; Bluetooth change applies at next power-up");
        } else {
            ESP_LOGW(TAG, "could not disable Bluetooth");
        }
    }
#endif

    // A lost END_CONFIG would leave the module silent until power-cycled, so
    // retry; a duplicate is harmless.
    esp_err_t end_err = ESP_FAIL;
    for (int attempt = 0; attempt < 3 && end_err != ESP_OK; ++attempt) {
        end_err = send_command(LD2450_CMD_END_CONFIG, NULL, 0);
        if (end_err != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
    if (end_err != ESP_OK) {
        ESP_LOGW(TAG, "end-config not acknowledged");
    }
    vTaskDelete(NULL);
}
#endif  // CONFIG_AIRSOFT_LD2450_CONFIGURE

static void uart_reader_task(void *arg) {
    (void)arg;
    uint8_t chunk[128];
    while (true) {
        const int read = uart_read_bytes(
            CONFIG_AIRSOFT_LD2450_UART_NUM, chunk, sizeof(chunk), pdMS_TO_TICKS(50));
        if (read > 0) {
            ld2450_parser_feed(&s_parser, chunk, (size_t)read);
        }
    }
}

esp_err_t ld2450_init(const ld2450_config_t *config) {
    ESP_RETURN_ON_FALSE(config && config->callback, ESP_ERR_INVALID_ARG, TAG, "callback required");
    frame_callback = config->callback;
    callback_context = config->context;
    ld2450_parser_init(&s_parser, &stamp_and_forward, NULL);
#if CONFIG_AIRSOFT_LD2450_CONFIGURE
    s_ack_sem = xSemaphoreCreateBinary();
    ESP_RETURN_ON_FALSE(s_ack_sem, ESP_ERR_NO_MEM, TAG, "ack semaphore");
    ld2450_parser_set_ack_callback(&s_parser, &on_ack);
#endif

    const uart_config_t uart_cfg = {
        .baud_rate = CONFIG_AIRSOFT_LD2450_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_RETURN_ON_ERROR(
        uart_driver_install(CONFIG_AIRSOFT_LD2450_UART_NUM, LD2450_UART_BUF_SIZE, 0, 0, NULL, 0),
        TAG,
        "uart install failed");
    ESP_RETURN_ON_ERROR(
        uart_param_config(CONFIG_AIRSOFT_LD2450_UART_NUM, &uart_cfg), TAG, "uart config failed");
    ESP_RETURN_ON_ERROR(
        uart_set_pin(
            CONFIG_AIRSOFT_LD2450_UART_NUM,
            AIRSOFT_PIN_LD2450_TX,
            AIRSOFT_PIN_LD2450_RX,
            UART_PIN_NO_CHANGE,
            UART_PIN_NO_CHANGE),
        TAG,
        "uart pins failed");

    if (xTaskCreate(uart_reader_task, "ld2450_rx", 4096, NULL, 5, NULL) != pdPASS) {
        uart_driver_delete(CONFIG_AIRSOFT_LD2450_UART_NUM);
        frame_callback = NULL;
        callback_context = NULL;
        ESP_LOGE(TAG, "unable to create UART reader task");
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(
        TAG,
        "LD2450 UART%d @ %d baud on TX=%d RX=%d",
        CONFIG_AIRSOFT_LD2450_UART_NUM,
        CONFIG_AIRSOFT_LD2450_BAUD,
        AIRSOFT_PIN_LD2450_TX,
        AIRSOFT_PIN_LD2450_RX);
#if CONFIG_AIRSOFT_LD2450_CONFIGURE
    if (xTaskCreate(configure_task, "ld2450_cfg", 4096, NULL, 4, NULL) != pdPASS) {
        ESP_LOGW(TAG, "config task not started; using the module's saved settings");
    }
#endif
    return ESP_OK;
}
