#include <stdatomic.h>
#include <stdint.h>

#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "host/ble_att.h"
#include "host/ble_hs.h"
#include "nimble/nimble_port.h"
#include "os/os_mbuf.h"
#include "nimble/nimble_port_freertos.h"
#include "nvs_flash.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#include "esc_protocol.h"

#define ESC_UART UART_NUM_1
#define DEVICE_NAME "ESC Bridge"

_Static_assert(CONFIG_BRIDGE_UART_RX_GPIO != CONFIG_BRIDGE_UART_TX_GPIO,
               "UART requires distinct pins");
_Static_assert(CONFIG_BRIDGE_UART_RX_GPIO != 18 && CONFIG_BRIDGE_UART_RX_GPIO != 19 &&
               CONFIG_BRIDGE_UART_TX_GPIO != 18 && CONFIG_BRIDGE_UART_TX_GPIO != 19,
               "GPIO18 and GPIO19 are reserved for USB");

static const char *const tag = "esc_bridge";
static uint8_t address_type;
static uint16_t notify_handle;
// Only the host task modifies the subscription. Upper bits distinguish reconnects.
static atomic_uint subscription = BLE_HS_CONN_HANDLE_NONE;
static uint8_t request[ESC_FRAME_MAX];
static size_t request_expected;
static size_t request_size;
static int64_t last_write_us;

static void set_subscription(uint16_t handle)
{
    unsigned previous = atomic_load(&subscription);
    atomic_store(&subscription, ((previous + 0x10000u) & 0xffff0000u) | handle);
}

static int receive_write(uint16_t conn, uint16_t attr,
                         struct ble_gatt_access_ctxt *ctx, void *arg)
{
    (void)attr;
    (void)arg;
    if (ctx->op != BLE_GATT_ACCESS_OP_WRITE_CHR ||
        (uint16_t)atomic_load(&subscription) != conn) {
        return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
    }

    int64_t now = esp_timer_get_time();
    if (now - last_write_us > 1000000) {
        request_size = 0;
    }
    last_write_us = now;

    for (struct os_mbuf *segment = ctx->om; segment; segment = SLIST_NEXT(segment, om_next)) {
        for (size_t index = 0; index < segment->om_len; index++) {
            uint8_t byte = segment->om_data[index];
            if (request_size == 0 && byte != 0x03) {
                return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
            }
            request[request_size++] = byte;
            if (request_size == 3) {
                request_expected = esc_read_be16(request + 1) + 5u;
                if (request_expected < 10 || request_expected > sizeof(request)) {
                    request_size = 0;
                    return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
                }
            }
            if (request_size >= 3 && request_size == request_expected) {
                size_t size = request_size;
                request_size = 0;
                if (!esc_prepare_request(request, size)) {
                    ESP_LOGW(tag, "Rejected request (%u bytes)", (unsigned)size);
                    return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
                }
                if (uart_write_bytes(ESC_UART, request, size) != (int)size) {
                    return BLE_ATT_ERR_UNLIKELY;
                }
                if (request[4] == 0x20) {
                    ESP_LOGD(tag, "Firmware block %u", esc_read_be16(request + 5));
                } else {
                    uint16_t address = esc_read_be16(request + 5) ^ 0x8c2f;
                    if (address != 0x1c00) {
                        ESP_LOGI(tag, "Request command %02x register %04x", request[4] ^ 0x92, address);
                    }
                }
            }
        }
    }
    return 0;
}

static const struct ble_gatt_svc_def services[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(0xfff0),
        .characteristics = (const struct ble_gatt_chr_def[]) {
            {
                .uuid = BLE_UUID16_DECLARE(0xfff1),
                .val_handle = &notify_handle,
                .access_cb = receive_write,
                .flags = BLE_GATT_CHR_F_NOTIFY,
            },
            {
                .uuid = BLE_UUID16_DECLARE(0xfff2),
                .access_cb = receive_write,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {0},
        },
    },
    {0},
};

static void advertise(void);

static int gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status != 0) {
            advertise();
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        set_subscription(BLE_HS_CONN_HANDLE_NONE);
        request_size = 0;
        advertise();
        break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.attr_handle == notify_handle) {
            request_size = 0;
            if (event->subscribe.cur_notify) {
                uart_flush_input(ESC_UART);
                set_subscription(event->subscribe.conn_handle);
            } else {
                set_subscription(BLE_HS_CONN_HANDLE_NONE);
            }
        }
        break;
    case BLE_GAP_EVENT_ADV_COMPLETE:
        advertise();
        break;
    }
    return 0;
}

static void advertise(void)
{
    ble_uuid16_t service = BLE_UUID16_INIT(0xfff0);
    const struct ble_hs_adv_fields fields = {
        .flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP,
        .name = (const uint8_t *)DEVICE_NAME,
        .name_len = sizeof(DEVICE_NAME) - 1,
        .name_is_complete = 1,
        .uuids16 = &service,
        .num_uuids16 = 1,
        .uuids16_is_complete = 1,
    };
    struct ble_gap_adv_params params = {
        .conn_mode = BLE_GAP_CONN_MODE_UND,
        .disc_mode = BLE_GAP_DISC_MODE_GEN,
    };
    int rc = ble_gap_adv_set_fields(&fields);
    if (rc == 0) {
        rc = ble_gap_adv_start(address_type, NULL, BLE_HS_FOREVER, &params, gap_event, NULL);
    }
    if (rc != 0) {
        ESP_LOGE(tag, "Advertising failed: %d", rc);
    }
}

static void host_sync(void)
{
    int rc = ble_hs_id_infer_auto(0, &address_type);
    if (rc == 0) {
        advertise();
    } else {
        ESP_LOGE(tag, "BLE address unavailable: %d", rc);
    }
}

static void host_reset(int reason)
{
    set_subscription(BLE_HS_CONN_HANDLE_NONE);
    request_size = 0;
    ESP_LOGW(tag, "BLE reset: %d", reason);
}

static void host_task(void *arg)
{
    (void)arg;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static bool notify_reply(unsigned session, const uint8_t *bytes, size_t size)
{
    uint16_t conn = (uint16_t)session;
    for (size_t offset = 0; offset < size;) {
        if (atomic_load(&subscription) != session) {
            return false;
        }
        uint16_t mtu = ble_att_mtu(conn);
        if (mtu < 23) {
            return false;
        }
        size_t count = size - offset;
        if (count > (size_t)(mtu - 3)) {
            count = mtu - 3;
        }
        int rc;
        unsigned retries = 0;
        do {
            if (atomic_load(&subscription) != session) {
                return false;
            }
            struct os_mbuf *packet = ble_hs_mbuf_from_flat(bytes + offset, count);
            rc = packet ? ble_gatts_notify_custom(conn, notify_handle, packet) : BLE_HS_ENOMEM;
            if (rc != BLE_HS_ENOMEM && rc != BLE_HS_EBUSY) {
                break;
            }
            vTaskDelay(1);
        } while (++retries < 20);
        if (rc != 0) {
            ESP_LOGW(tag, "Notification failed: %d, frame bytes sent: %u", rc, (unsigned)offset);
            return false;
        }
        offset += count;
    }
    return true;
}

static void uart_to_ble(void *arg)
{
    (void)arg;
    uint8_t bytes[197];
    uint8_t reply[ESC_FRAME_MAX];
    size_t buffered = 0;
    unsigned last_session = BLE_HS_CONN_HANDLE_NONE;

    for (;;) {
        unsigned session = atomic_load(&subscription);
        int size = uart_read_bytes(ESC_UART, bytes, sizeof(bytes), pdMS_TO_TICKS(20));
        if (session != last_session || size <= 0 || (uint16_t)session == BLE_HS_CONN_HANDLE_NONE) {
            buffered = 0;
        }
        last_session = session;
        if ((uint16_t)session == BLE_HS_CONN_HANDLE_NONE ||
            atomic_load(&subscription) != session) {
            continue;
        }
        for (int index = 0; index < size; index++) {
            uint8_t byte = bytes[index];
            if (buffered == 0 && byte != 0xff && byte != 0xdd) {
                continue;
            }
            reply[buffered++] = byte;
            if (buffered < 3) {
                continue;
            }
            size_t expected = reply[0] == 0xdd ? reply[2] : esc_read_be16(reply + 1) + 5u;
            if (expected < 7 || expected > sizeof(reply)) {
                buffered = 0;
            } else if (buffered == expected) {
                if (esc_reply_valid(reply, expected)) {
                    notify_reply(session, reply, expected);
                    if (expected > 32 && reply[0] == 0xff) {
                        ESP_LOGI(tag, "ESC response: %u bytes", (unsigned)expected);
                    }
                } else {
                    ESP_LOGW(tag, "Invalid UART response checksum (%u bytes)", (unsigned)expected);
                }
                buffered = 0;
            }
        }
    }
}

void app_main(void)
{
    const uart_config_t config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(ESC_UART, 4096, 2048, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(ESC_UART, &config));
    ESP_ERROR_CHECK(uart_set_pin(ESC_UART, CONFIG_BRIDGE_UART_TX_GPIO,
                                CONFIG_BRIDGE_UART_RX_GPIO,
                                UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(nimble_port_init());
    ble_svc_gap_init();
    ble_svc_gatt_init();
    ESP_ERROR_CHECK(ble_svc_gap_device_name_set(DEVICE_NAME));
    ESP_ERROR_CHECK(ble_gatts_count_cfg(services));
    ESP_ERROR_CHECK(ble_gatts_add_svcs(services));
    ble_hs_cfg.sync_cb = host_sync;
    ble_hs_cfg.reset_cb = host_reset;
    if (xTaskCreate(uart_to_ble, "uart_to_ble", 4096, NULL, 5, NULL) != pdPASS) {
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }
    nimble_port_freertos_init(host_task);
}
