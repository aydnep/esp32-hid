#include "esp_log.h"
#include "esp_hidd_api.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include "esp_bt.h"
#include "esp_err.h"
#include "esp_system.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_gap_bt_api.h"
#include <string.h>
#include <stdio.h>
#include "HIDTypes.h"
#include "driver/adc.h"
#include "esp_timer.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

// Pairing PIN
#define PAIRING_PIN "164766"

// ADC pins for classic ESP32
#define PIN_SW1 ADC1_CHANNEL_7 // GPIO35
#define PIN_SW2 ADC1_CHANNEL_6 // GPIO34
#define TOLERANCE 100

// SW1 values
#define SW1_VOL_UP 0
#define SW1_VOL_DOWN 590
#define SW1_NEXT 1350
#define SW1_PREV 1950
#define SW1_PLAY 2395

// SW2 values
#define SW2_MUTE 0
#define SW2_SIRI 680

// Reconnect behavior
#define BASE_RETRY_MS 2000        // перша спроба після обриву
#define MAX_RETRY_MS 12000        // верхня межа backoff коли телефон далеко
#define CONNECT_WATCHDOG_MS 15000 // якщо connect() завис без жодної події - аварійний скид

// Connection watchdog (авто-ребут як останній бекстоп)
#define DISCONNECT_REBOOT_MS 90000 // немає CONNECTED довше цього (за наявності пари) -> esp_restart()
#define WATCHDOG_PERIOD_MS 5000

static const char local_device_name[] = CONFIG_EXAMPLE_LOCAL_DEVICE_NAME;
static const char *TAG = "outback_remote";

typedef enum
{
    STATE_DISCOVERABLE_FIRST_PAIRING, // ще немає пари
    STATE_IDLE,                       // connectable+discoverable, чекаємо ретраю / вхідного конекту
    STATE_CONNECTING,                 // connect() видано, чекаємо результату
    STATE_CONNECTED,
} remote_state_t;

typedef struct
{
    esp_hidd_app_param_t app_param;
    esp_hidd_qos_param_t both_qos;
    uint8_t protocol_mode;
    SemaphoreHandle_t mutex;
    TaskHandle_t task_hdl;
    uint8_t buffer[2];
} local_param_t;

static local_param_t s_local_param = {0};
static esp_bd_addr_t s_paired_addr = {0};
static bool s_has_paired = false;

static volatile remote_state_t s_state = STATE_DISCOVERABLE_FIRST_PAIRING;
static esp_timer_handle_t s_reconnect_timer = NULL; // retry в IDLE / watchdog в CONNECTING
static uint32_t s_backoff_ms = BASE_RETRY_MS;

// connection watchdog
static esp_timer_handle_t s_conn_watchdog_timer = NULL;
static volatile int64_t s_disconnected_since_us = 0; // 0 == зараз CONNECTED

// forward declarations
void enter_first_pairing_mode(void);
static void go_idle_and_retry(uint32_t base_ms);
static void start_connect_attempt(void);
static void on_connect_failed(void);
void reconnect_timer_cb(void *arg);
void conn_watchdog_cb(void *arg);

static uint8_t get_pairing_pin_len(void)
{
    size_t pin_len = strlen(PAIRING_PIN);
    if (pin_len > ESP_BT_PIN_CODE_LEN)
        pin_len = ESP_BT_PIN_CODE_LEN;
    return (uint8_t)pin_len;
}

static void fill_pairing_pin(esp_bt_pin_code_t pin_code)
{
    memset(pin_code, 0, ESP_BT_PIN_CODE_LEN);
    memcpy(pin_code, PAIRING_PIN, get_pairing_pin_len());
}

static void timer_arm(uint32_t ms)
{
    if (s_reconnect_timer)
    {
        esp_timer_stop(s_reconnect_timer);
        esp_timer_start_once(s_reconnect_timer, (uint64_t)ms * 1000ULL);
    }
}

static void timer_disarm(void)
{
    if (s_reconnect_timer)
        esp_timer_stop(s_reconnect_timer);
}

static uint32_t retry_with_jitter(uint32_t ms)
{
    uint32_t jitter = (uint32_t)(esp_timer_get_time() % 400); // 0..399 ms
    return ms + jitter;
}

static void mark_disconnected(void)
{
    if (s_disconnected_since_us == 0)
        s_disconnected_since_us = esp_timer_get_time();
}

static void mark_connected(void)
{
    s_disconnected_since_us = 0;
}

uint8_t hid_descriptor[] = {
    USAGE_PAGE(1), 0x0C,
    USAGE(1), 0x01,
    COLLECTION(1), 0x01,
    REPORT_ID(1), 0x02,
    REPORT_SIZE(1), 0x10,
    REPORT_COUNT(1), 0x01,
    LOGICAL_MINIMUM(1), 0x01,
    LOGICAL_MAXIMUM(2), 0x9C, 0x02,
    USAGE_MINIMUM(1), 0x01,
    USAGE_MAXIMUM(2), 0x9C, 0x02,
    HIDINPUT(1), 0x00,
    END_COLLECTION(0)};
const int hid_descriptor_len = sizeof(hid_descriptor);

#define HID_USAGE_NEXT_TRACK 0x00B5
#define HID_USAGE_PREV_TRACK 0x00B6
#define HID_USAGE_PLAY_PAUSE 0x00CD
#define HID_USAGE_MUTE 0x00E2
#define HID_USAGE_VOLUME_UP 0x00E9
#define HID_USAGE_VOLUME_DOWN 0x00EA

void save_paired_addr(esp_bd_addr_t addr)
{
    nvs_handle_t handle;
    if (nvs_open("bt_storage", NVS_READWRITE, &handle) == ESP_OK)
    {
        nvs_set_blob(handle, "paired_addr", addr, ESP_BD_ADDR_LEN);
        nvs_commit(handle);
        nvs_close(handle);
        ESP_LOGI(TAG, "saved paired address: %02x:%02x:%02x:%02x:%02x:%02x",
                 addr[0], addr[1], addr[2], addr[3], addr[4], addr[5]);
    }
}

bool load_paired_addr(esp_bd_addr_t addr)
{
    nvs_handle_t handle;
    size_t len = ESP_BD_ADDR_LEN;
    bool found = false;

    if (nvs_open("bt_storage", NVS_READONLY, &handle) == ESP_OK)
    {
        if (nvs_get_blob(handle, "paired_addr", addr, &len) == ESP_OK && len == ESP_BD_ADDR_LEN)
        {
            found = true;
            ESP_LOGI(TAG, "loaded paired address: %02x:%02x:%02x:%02x:%02x:%02x",
                     addr[0], addr[1], addr[2], addr[3], addr[4], addr[5]);
        }
        nvs_close(handle);
    }
    return found;
}

bool in_range(int val, int target)
{
    if (target == 0)
        return val < 50;
    return val >= (target - TOLERANCE) && val <= (target + TOLERANCE);
}

// ---------------------------------------------------------------------------
// Reconnect state machine
// ---------------------------------------------------------------------------

void enter_first_pairing_mode(void)
{
    s_state = STATE_DISCOVERABLE_FIRST_PAIRING;
    s_backoff_ms = BASE_RETRY_MS;
    timer_disarm();
    ESP_LOGI(TAG, "[state] FIRST_PAIRING_DISCOVERABLE");
    esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
}

// IDLE: чекаємо. Connectable + discoverable, щоб телефон міг і реконектнутись,
// і знову спаритись, якщо пару з нього видалили.
static void go_idle_and_retry(uint32_t base_ms)
{
    if (!s_has_paired)
    {
        enter_first_pairing_mode();
        return;
    }

    s_state = STATE_IDLE;
    mark_disconnected();
    esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);

    uint32_t delay = retry_with_jitter(base_ms);
    ESP_LOGI(TAG, "[state] IDLE, retry in %u ms", (unsigned)delay);
    timer_arm(delay);
}

// Невдала спроба конекту: НЕ викликаємо disconnect (саме він давав 'busy now'),
// лише нарощуємо backoff і чекаємо.
static void on_connect_failed(void)
{
    s_backoff_ms = s_backoff_ms * 2;
    if (s_backoff_ms > MAX_RETRY_MS)
        s_backoff_ms = MAX_RETRY_MS;
    go_idle_and_retry(s_backoff_ms);
}

// Рівно ОДНА спроба конекту. Під час пейджингу - non-discoverable.
static void start_connect_attempt(void)
{
    if (!s_has_paired)
    {
        enter_first_pairing_mode();
        return;
    }

    if (s_state == STATE_CONNECTING || s_state == STATE_CONNECTED)
    {
        ESP_LOGW(TAG, "connect attempt skipped, state=%d", s_state);
        return;
    }

    s_state = STATE_CONNECTING;
    mark_disconnected();
    esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);

    ESP_LOGI(TAG, "[state] CONNECTING -> %02x:%02x:%02x:%02x:%02x:%02x",
             s_paired_addr[0], s_paired_addr[1], s_paired_addr[2],
             s_paired_addr[3], s_paired_addr[4], s_paired_addr[5]);

    esp_err_t err = esp_bt_hid_device_connect(s_paired_addr);
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "connect call failed immediately: %s", esp_err_to_name(err));
        on_connect_failed();
        return;
    }

    // watchdog на випадок, якщо взагалі жодної події не прийде
    timer_arm(CONNECT_WATCHDOG_MS);
}

void reconnect_timer_cb(void *arg)
{
    switch (s_state)
    {
    case STATE_IDLE:
        start_connect_attempt();
        break;
    case STATE_CONNECTING:
        ESP_LOGW(TAG, "[watchdog] connect hung, no event - retry");
        on_connect_failed();
        break;
    default:
        break;
    }
}

void conn_watchdog_cb(void *arg)
{
    if (!s_has_paired || s_state == STATE_DISCOVERABLE_FIRST_PAIRING)
        return;
    if (s_state == STATE_CONNECTED || s_disconnected_since_us == 0)
        return;

    int64_t down_ms = (esp_timer_get_time() - s_disconnected_since_us) / 1000;
    if (down_ms >= DISCONNECT_REBOOT_MS)
    {
        ESP_LOGE(TAG, "[conn-watchdog] no connection for %lld ms -> esp_restart()", down_ms);
        fflush(stdout);
        esp_restart();
    }
}

// ---------------------------------------------------------------------------
// HID send
// ---------------------------------------------------------------------------

void send_media_key(uint16_t usage)
{
    if (s_state != STATE_CONNECTED)
        return;

    xSemaphoreTake(s_local_param.mutex, portMAX_DELAY);

    s_local_param.buffer[0] = usage & 0xFF;
    s_local_param.buffer[1] = (usage >> 8) & 0xFF;

    esp_err_t err1 = esp_bt_hid_device_send_report(
        ESP_HIDD_REPORT_TYPE_INTRDATA, 0x02, 2, s_local_param.buffer);

    vTaskDelay(50 / portTICK_PERIOD_MS);

    s_local_param.buffer[0] = 0x00;
    s_local_param.buffer[1] = 0x00;

    esp_err_t err2 = esp_bt_hid_device_send_report(
        ESP_HIDD_REPORT_TYPE_INTRDATA, 0x02, 2, s_local_param.buffer);

    xSemaphoreGive(s_local_param.mutex);

    if (err1 != ESP_OK || err2 != ESP_OK)
    {
        ESP_LOGW(TAG, "send report failed: %s / %s",
                 esp_err_to_name(err1), esp_err_to_name(err2));
        // лінк, схоже, помер -> розриваємо й чекаємо на CLOSE_EVT
        esp_bt_hid_device_disconnect();
    }
}

void handle_sw1(int val)
{
    if (in_range(val, SW1_VOL_UP))
    {
        send_media_key(HID_USAGE_VOLUME_UP);
        ESP_LOGI(TAG, "VOL+");
    }
    else if (in_range(val, SW1_VOL_DOWN))
    {
        send_media_key(HID_USAGE_VOLUME_DOWN);
        ESP_LOGI(TAG, "VOL-");
    }
    else if (in_range(val, SW1_NEXT))
    {
        send_media_key(HID_USAGE_NEXT_TRACK);
        ESP_LOGI(TAG, "NEXT");
    }
    else if (in_range(val, SW1_PREV))
    {
        send_media_key(HID_USAGE_PREV_TRACK);
        ESP_LOGI(TAG, "PREV");
    }
    else if (in_range(val, SW1_PLAY))
    {
        send_media_key(HID_USAGE_PLAY_PAUSE);
        ESP_LOGI(TAG, "PLAY/PAUSE");
    }
}

void handle_sw2(int val)
{
    if (in_range(val, SW2_MUTE))
    {
        send_media_key(HID_USAGE_MUTE);
        ESP_LOGI(TAG, "MUTE");
    }
    else if (in_range(val, SW2_SIRI))
    {
        if (s_state != STATE_CONNECTED)
            return;
        send_media_key(HID_USAGE_PLAY_PAUSE);
        vTaskDelay(1000 / portTICK_PERIOD_MS);
        ESP_LOGI(TAG, "SIRI");
    }
}

void remote_task(void *pvParameters)
{
    adc1_config_width(ADC_WIDTH_BIT_12);
    adc1_config_channel_atten(PIN_SW1, ADC_ATTEN_DB_11);
    adc1_config_channel_atten(PIN_SW2, ADC_ATTEN_DB_11);

    for (;;)
    {
        if (s_state == STATE_CONNECTED)
        {
            int val1 = adc1_get_raw(PIN_SW1);
            int val2 = adc1_get_raw(PIN_SW2);

            if (val1 < 4000)
            {
                handle_sw1(val1);
                vTaskDelay(50 / portTICK_PERIOD_MS);
            }
            if (val2 < 4000)
            {
                handle_sw2(val2);
                vTaskDelay(50 / portTICK_PERIOD_MS);
            }
        }
        vTaskDelay(50 / portTICK_PERIOD_MS);
    }
}

// ---------------------------------------------------------------------------
// GAP / HIDD callbacks
// ---------------------------------------------------------------------------

void esp_bt_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    switch (event)
    {
    case ESP_BT_GAP_AUTH_CMPL_EVT:
        if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS)
            ESP_LOGI(TAG, "authentication success: %s", param->auth_cmpl.device_name);
        else
            ESP_LOGE(TAG, "authentication failed, status:%d", param->auth_cmpl.stat);
        break;

    case ESP_BT_GAP_PIN_REQ_EVT:
    {
        ESP_LOGI(TAG, "PIN requested, replying with fixed PIN");
        esp_bt_pin_code_t pin_code;
        fill_pairing_pin(pin_code);
        esp_bt_gap_pin_reply(param->pin_req.bda, true, get_pairing_pin_len(), pin_code);
        break;
    }

#if (CONFIG_EXAMPLE_SSP_ENABLED == true)
    case ESP_BT_GAP_CFM_REQ_EVT:
        ESP_LOGI(TAG, "SSP confirm requested, accepting");
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
        break;
#endif

    case ESP_BT_GAP_MODE_CHG_EVT:
        ESP_LOGI(TAG, "mode changed: %d", param->mode_chg.mode);
        break;

    case ESP_BT_GAP_ACL_CONN_CMPL_STAT_EVT:
        ESP_LOGI(TAG, "ACL connected: status=%d handle=0x%x",
                 param->acl_conn_cmpl_stat.stat, param->acl_conn_cmpl_stat.handle);
        break;

    case ESP_BT_GAP_ACL_DISCONN_CMPL_STAT_EVT:
        ESP_LOGW(TAG, "ACL disconnected: reason=0x%x handle=0x%x",
                 param->acl_disconn_cmpl_stat.reason, param->acl_disconn_cmpl_stat.handle);
        // нічого не робимо: реконектом керують HID-події (OPEN fail / CLOSE)
        break;

    default:
        break;
    }
}

void esp_bt_hidd_cb(esp_hidd_cb_event_t event, esp_hidd_cb_param_t *param)
{
    switch (event)
    {
    case ESP_HIDD_INIT_EVT:
        if (param->init.status == ESP_HIDD_SUCCESS)
        {
            ESP_LOGI(TAG, "HID init success");
            esp_bt_hid_device_register_app(&s_local_param.app_param,
                                           &s_local_param.both_qos,
                                           &s_local_param.both_qos);
        }
        else
        {
            ESP_LOGE(TAG, "HID init failed: %d", param->init.status);
        }
        break;

    case ESP_HIDD_REGISTER_APP_EVT:
        if (param->register_app.status == ESP_HIDD_SUCCESS)
        {
            ESP_LOGI(TAG, "registered");

            if (param->register_app.in_use)
            {
                ESP_LOGI(TAG, "HID app in use, saving active address");
                memcpy(s_paired_addr, param->register_app.bd_addr, ESP_BD_ADDR_LEN);
                s_has_paired = true;
                save_paired_addr(s_paired_addr);
            }

            if (s_has_paired)
            {
                s_backoff_ms = BASE_RETRY_MS;
                start_connect_attempt();
            }
            else
            {
                enter_first_pairing_mode();
            }
        }
        else
        {
            ESP_LOGE(TAG, "register app failed: %d", param->register_app.status);
        }
        break;

    case ESP_HIDD_OPEN_EVT:
    {
        int st = param->open.status;
        int cs = param->open.conn_status;

        if (st == ESP_HIDD_SUCCESS && cs == ESP_HIDD_CONN_STATE_CONNECTED)
        {
            ESP_LOGI(TAG, "connected!");
            timer_disarm();
            s_state = STATE_CONNECTED;
            s_backoff_ms = BASE_RETRY_MS;
            mark_connected();

            memcpy(s_paired_addr, param->open.bd_addr, ESP_BD_ADDR_LEN);
            s_has_paired = true;
            save_paired_addr(s_paired_addr);

            // підключені -> ховаємось (не видимі), лишаємось connectable
            esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
        }
        else if (st == ESP_HIDD_SUCCESS && cs == ESP_HIDD_CONN_STATE_CONNECTING)
        {
            // ПРОМІЖНА подія "з'єднання в процесі" - НЕ помилка, просто чекаємо.
            ESP_LOGI(TAG, "connecting in progress...");
        }
        else
        {
            ESP_LOGW(TAG, "open failed: status=%d conn_status=%d", st, cs);
            if (s_has_paired)
                on_connect_failed();
            else
                enter_first_pairing_mode();
        }
        break;
    }

    case ESP_HIDD_CLOSE_EVT:
        ESP_LOGI(TAG, "HID close: status=%d conn_status=%d",
                 param->close.status, param->close.conn_status);
        // Реагуємо лише на розрив ЖИВОГО з'єднання. Якщо ми не CONNECTED,
        // це "хвіст" невдалої спроби - ним уже зайнявся on_connect_failed().
        if (s_state == STATE_CONNECTED)
        {
            s_backoff_ms = BASE_RETRY_MS;
            go_idle_and_retry(BASE_RETRY_MS);
        }
        break;

    default:
        break;
    }
}

void app_main(void)
{
    esp_err_t ret;

    printf("BOOT app_main started\n");
    fflush(stdout);

    ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_BLE));

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT));

    esp_bluedroid_config_t bluedroid_cfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
#if (CONFIG_EXAMPLE_SSP_ENABLED == false)
    bluedroid_cfg.ssp_en = false;
#endif
    ESP_ERROR_CHECK(esp_bluedroid_init_with_cfg(&bluedroid_cfg));
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    ESP_ERROR_CHECK(esp_bt_gap_register_callback(esp_bt_gap_cb));

    esp_bt_gap_set_device_name(local_device_name);

    esp_bt_cod_t cod = {0};
    cod.major = ESP_BT_COD_MAJOR_DEV_PERIPHERAL;
    cod.minor = ESP_BT_COD_MINOR_PERIPHERAL_KEYBOARD;
    esp_bt_gap_set_cod(cod, ESP_BT_SET_COD_MAJOR_MINOR);

    vTaskDelay(2000 / portTICK_PERIOD_MS);

    s_local_param.app_param.name = "Outback Remote";
    s_local_param.app_param.description = "Car Steering Wheel Remote";
    s_local_param.app_param.provider = "DIY";
    s_local_param.app_param.subclass = ESP_HID_CLASS_KBD;
    s_local_param.app_param.desc_list = hid_descriptor;
    s_local_param.app_param.desc_list_len = hid_descriptor_len;
    memset(&s_local_param.both_qos, 0, sizeof(esp_hidd_qos_param_t));

    s_local_param.protocol_mode = ESP_HIDD_REPORT_MODE;
    s_local_param.mutex = xSemaphoreCreateMutex();

    s_has_paired = load_paired_addr(s_paired_addr);
    s_disconnected_since_us = esp_timer_get_time();

    const esp_timer_create_args_t timer_args = {
        .callback = &reconnect_timer_cb,
        .name = "reconnect_timer"};
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &s_reconnect_timer));

    const esp_timer_create_args_t wd_args = {
        .callback = &conn_watchdog_cb,
        .name = "conn_watchdog"};
    ESP_ERROR_CHECK(esp_timer_create(&wd_args, &s_conn_watchdog_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(s_conn_watchdog_timer,
                                             (uint64_t)WATCHDOG_PERIOD_MS * 1000ULL));

    ESP_ERROR_CHECK(esp_bt_hid_device_register_callback(esp_bt_hidd_cb));
    ESP_ERROR_CHECK(esp_bt_hid_device_init());

#if (CONFIG_EXAMPLE_SSP_ENABLED == true)
    esp_bt_sp_param_t param_type = ESP_BT_SP_IOCAP_MODE;
    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_NONE;
    esp_bt_gap_set_security_param(param_type, &iocap, sizeof(uint8_t));
#endif

    esp_bt_pin_type_t pin_type = ESP_BT_PIN_TYPE_FIXED;
    esp_bt_pin_code_t pin_code;
    fill_pairing_pin(pin_code);
    esp_bt_gap_set_pin(pin_type, get_pairing_pin_len(), pin_code);

    xTaskCreate(remote_task, "remote_task", 4096, NULL, configMAX_PRIORITIES - 3, &s_local_param.task_hdl);

    ESP_LOGI(TAG, "Outback Remote started");
}