#include "esp_log.h"
#include "esp_hidd_api.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include "esp_bt.h"
#include "esp_err.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_gap_bt_api.h"
#include <string.h>
#include <inttypes.h>
#include "HIDTypes.h"
#include "driver/adc.h"
#include "esp_timer.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

// ADC pins
#define PIN_SW1 ADC1_CHANNEL_7 // GPIO34
#define PIN_SW2 ADC1_CHANNEL_6 // GPIO35
#define TOLERANCE 100

// SW1 values
#define SW1_VOL_UP 0
#define SW1_VOL_DOWN 590
#define SW1_NEXT 1350
#define SW1_PREV 1990
#define SW1_PLAY 2395

// SW2 values
#define SW2_MUTE 0
#define SW2_SIRI 680

// Timing (ms)
#define CONNECTING_TIMEOUT_MS 8000    // спроба з'єднатись зі збереженим пристроєм
#define DISCOVERABLE_TIMEOUT_MS 45000 // скільки чекати в режимі видимості

static const char local_device_name[] = CONFIG_EXAMPLE_LOCAL_DEVICE_NAME;
static const char *TAG = "outback_remote";

typedef enum
{
    STATE_CONNECTING_SAVED,
    STATE_DISCOVERABLE,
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

static volatile remote_state_t s_state = STATE_DISCOVERABLE;
static esp_timer_handle_t s_state_timer = NULL;

// ---- forward decl ----
void enter_connecting_saved(void);
void enter_discoverable(void);
void state_timeout_cb(void *arg);

void arm_state_timer(uint32_t ms)
{
    if (s_state_timer)
    {
        esp_timer_stop(s_state_timer); // no-op якщо вже зупинений
        esp_timer_start_once(s_state_timer, (uint64_t)ms * 1000ULL);
    }
}

void disarm_state_timer(void)
{
    if (s_state_timer)
    {
        esp_timer_stop(s_state_timer);
    }
}

// HID Consumer Controls descriptor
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
        ESP_LOGI(TAG, "saved paired address");
    }
}

bool load_paired_addr(esp_bd_addr_t addr)
{
    nvs_handle_t handle;
    size_t len = ESP_BD_ADDR_LEN;
    bool found = false;
    if (nvs_open("bt_storage", NVS_READONLY, &handle) == ESP_OK)
    {
        if (nvs_get_blob(handle, "paired_addr", addr, &len) == ESP_OK)
        {
            found = true;
            ESP_LOGI(TAG, "loaded paired address");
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

void send_media_key(uint16_t usage)
{
    if (s_state != STATE_CONNECTED)
        return;
    xSemaphoreTake(s_local_param.mutex, portMAX_DELAY);
    s_local_param.buffer[0] = usage & 0xFF;
    s_local_param.buffer[1] = (usage >> 8) & 0xFF;
    esp_bt_hid_device_send_report(ESP_HIDD_REPORT_TYPE_INTRDATA, 0x02, 2, s_local_param.buffer);
    vTaskDelay(50 / portTICK_PERIOD_MS);
    s_local_param.buffer[0] = 0x00;
    s_local_param.buffer[1] = 0x00;
    esp_bt_hid_device_send_report(ESP_HIDD_REPORT_TYPE_INTRDATA, 0x02, 2, s_local_param.buffer);
    xSemaphoreGive(s_local_param.mutex);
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
        xSemaphoreTake(s_local_param.mutex, portMAX_DELAY);
        s_local_param.buffer[0] = HID_USAGE_PLAY_PAUSE & 0xFF;
        s_local_param.buffer[1] = (HID_USAGE_PLAY_PAUSE >> 8) & 0xFF;
        esp_bt_hid_device_send_report(ESP_HIDD_REPORT_TYPE_INTRDATA, 0x02, 2, s_local_param.buffer);
        xSemaphoreGive(s_local_param.mutex);
        vTaskDelay(1000 / portTICK_PERIOD_MS);
        xSemaphoreTake(s_local_param.mutex, portMAX_DELAY);
        s_local_param.buffer[0] = 0x00;
        s_local_param.buffer[1] = 0x00;
        esp_bt_hid_device_send_report(ESP_HIDD_REPORT_TYPE_INTRDATA, 0x02, 2, s_local_param.buffer);
        xSemaphoreGive(s_local_param.mutex);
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

// ---- стан-машина ----

void enter_connecting_saved(void)
{
    s_state = STATE_CONNECTING_SAVED;
    ESP_LOGI(TAG, "[state] CONNECTING_SAVED");
    esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
    esp_bt_hid_device_connect(s_paired_addr);
    arm_state_timer(CONNECTING_TIMEOUT_MS);
}

void enter_discoverable(void)
{
    s_state = STATE_DISCOVERABLE;
    ESP_LOGI(TAG, "[state] DISCOVERABLE");
    esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
    arm_state_timer(DISCOVERABLE_TIMEOUT_MS);
}

void state_timeout_cb(void *arg)
{
    switch (s_state)
    {
    case STATE_CONNECTING_SAVED:
        // Збережений пристрій не відповів — стаємо видимими для будь-кого
        ESP_LOGI(TAG, "[timeout] connecting saved failed -> discoverable");
        enter_discoverable();
        break;
    case STATE_DISCOVERABLE:
        // Ніхто не підключився за весь час видимості — пробуємо по колу
        ESP_LOGI(TAG, "[timeout] discoverable expired -> restart");
        esp_restart();
        break;
    case STATE_CONNECTED:
        // Не повинно траплятись (таймер вимкнений в CONNECTED), про всяк випадок ігноруємо
        break;
    }
}

void esp_bt_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    switch (event)
    {
    case ESP_BT_GAP_AUTH_CMPL_EVT:
        if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS)
        {
            ESP_LOGI(TAG, "authentication success: %s", param->auth_cmpl.device_name);
        }
        else
        {
            ESP_LOGE(TAG, "authentication failed, status:%d", param->auth_cmpl.stat);
        }
        break;
    case ESP_BT_GAP_PIN_REQ_EVT:
        if (param->pin_req.min_16_digit)
        {
            esp_bt_pin_code_t pin_code = {0};
            esp_bt_gap_pin_reply(param->pin_req.bda, true, 16, pin_code);
        }
        else
        {
            esp_bt_pin_code_t pin_code;
            pin_code[0] = '0';
            pin_code[1] = '0';
            pin_code[2] = '0';
            pin_code[3] = '0';
            esp_bt_gap_pin_reply(param->pin_req.bda, true, 4, pin_code);
        }
        break;
#if (CONFIG_EXAMPLE_SSP_ENABLED == true)
    case ESP_BT_GAP_CFM_REQ_EVT:
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
        break;
#endif
    case ESP_BT_GAP_MODE_CHG_EVT:
        ESP_LOGI(TAG, "mode changed: %d", param->mode_chg.mode);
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
            esp_bt_hid_device_register_app(&s_local_param.app_param, &s_local_param.both_qos, &s_local_param.both_qos);
        }
        break;
    case ESP_HIDD_REGISTER_APP_EVT:
        if (param->register_app.status == ESP_HIDD_SUCCESS)
        {
            ESP_LOGI(TAG, "registered");
            if (param->register_app.in_use)
            {
                // Host вже сам ініціював з'єднання
                s_state = STATE_CONNECTING_SAVED;
                esp_bt_hid_device_connect(param->register_app.bd_addr);
                arm_state_timer(CONNECTING_TIMEOUT_MS);
            }
            else if (s_has_paired)
            {
                enter_connecting_saved();
            }
            else
            {
                enter_discoverable();
            }
        }
        break;
    case ESP_HIDD_OPEN_EVT:
        if (param->open.status == ESP_HIDD_SUCCESS &&
            param->open.conn_status == ESP_HIDD_CONN_STATE_CONNECTED)
        {
            ESP_LOGI(TAG, "connected!");
            disarm_state_timer();
            s_state = STATE_CONNECTED;
            save_paired_addr(param->open.bd_addr);
            memcpy(s_paired_addr, param->open.bd_addr, ESP_BD_ADDR_LEN);
            s_has_paired = true;
            esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
        }
        else
        {
            // Невдала спроба з'єднання
            if (s_state == STATE_CONNECTING_SAVED)
            {
                ESP_LOGI(TAG, "connect attempt failed -> discoverable");
                enter_discoverable();
            }
            // якщо вже DISCOVERABLE — просто чекаємо далі, таймер сам розрулить
        }
        break;
    case ESP_HIDD_CLOSE_EVT:
        if (param->close.status == ESP_HIDD_SUCCESS &&
            param->close.conn_status == ESP_HIDD_CONN_STATE_DISCONNECTED)
        {
            ESP_LOGI(TAG, "disconnected");
            if (s_has_paired)
            {
                enter_connecting_saved();
            }
            else
            {
                enter_discoverable();
            }
        }
        break;
    default:
        break;
    }
}

void app_main(void)
{
    esp_err_t ret;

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

    const esp_timer_create_args_t timer_args = {
        .callback = &state_timeout_cb,
        .name = "state_timeout"};
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &s_state_timer));

    ESP_ERROR_CHECK(esp_bt_hid_device_register_callback(esp_bt_hidd_cb));
    ESP_ERROR_CHECK(esp_bt_hid_device_init());

#if (CONFIG_EXAMPLE_SSP_ENABLED == true)
    esp_bt_sp_param_t param_type = ESP_BT_SP_IOCAP_MODE;
    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_NONE;
    esp_bt_gap_set_security_param(param_type, &iocap, sizeof(uint8_t));
#endif

    esp_bt_pin_type_t pin_type = ESP_BT_PIN_TYPE_VARIABLE;
    esp_bt_pin_code_t pin_code;
    esp_bt_gap_set_pin(pin_type, 0, pin_code);

    xTaskCreate(remote_task, "remote_task", 4096, NULL, configMAX_PRIORITIES - 3, &s_local_param.task_hdl);

    ESP_LOGI(TAG, "Outback Remote started");
}