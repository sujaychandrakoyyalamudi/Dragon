/* Start-up, the housekeeping loop, and the jobs that take time. */
#include "app.h"

#include <stdatomic.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_app_desc.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/semphr.h"

#define BUTTON_HOLD_MS 2000u /* long enough not to happen by accident */

#if CONFIG_DRAGON_LINK_AIRFRAME_L
#define NEW_BOARD_AIRFRAME DL_AIRFRAME_L
#else
#define NEW_BOARD_AIRFRAME DL_AIRFRAME_S
#endif
#if CONFIG_DRAGON_LINK_WIFI
#define WITH_WIFI true
#else
#define WITH_WIFI false
#endif

enum { JOB_SAVE = 1, JOB_WIFI = 2 };

static const char *const TAG = "main";

dl_link_t bridge;
static SemaphoreHandle_t locks[DL_LOCK_COUNT];
static TaskHandle_t jobs_task;
static atomic_bool wifi_wanted;
static atomic_bool servo_pulse; /* the servo's fault line went low since the last look */

uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* ---- tasks -------------------------------------------------------------------------- */

static struct {
    TaskHandle_t handle;
    const char *name;
} tasks[12];
static unsigned task_count;

TaskHandle_t start_task(TaskFunction_t function, const char *name, uint32_t stack, int priority)
{
    TaskHandle_t handle = NULL;
    if (xTaskCreatePinnedToCore(function, name, stack, NULL, (UBaseType_t)priority, &handle, 1) !=
        pdPASS) {
        ESP_LOGE(TAG, "no memory for the task %s", name);
        abort();
    }
    if (task_count < sizeof(tasks) / sizeof(tasks[0])) {
        tasks[task_count].handle = handle;
        tasks[task_count].name = name;
        task_count++;
    }
    return handle;
}

void tasks_print(FILE *out)
{
    fputs("never used bytes of each stack:", out);
    for (unsigned i = 0; i < task_count; i++) {
        fprintf(out, " %s %u", tasks[i].name, (unsigned)uxTaskGetStackHighWaterMark(tasks[i].handle));
    }
    fprintf(out, "\nfree memory %u bytes, at the lowest %u\n",
            (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
            (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
}

static void take_lock(void *ctx, int which)
{
    (void)ctx;
    xSemaphoreTake(locks[which], portMAX_DELAY);
}

static void give_lock(void *ctx, int which)
{
    (void)ctx;
    xSemaphoreGive(locks[which]);
}

/* ---- pins ----------------------------------------------------------------------------- */

static void output_pin(int pin, int level)
{
    if (pin >= 0) {
        const gpio_config_t c = {.pin_bit_mask = 1ULL << pin, .mode = GPIO_MODE_OUTPUT};
        gpio_set_level((gpio_num_t)pin, (uint32_t)level); /* first, so that it does not blink */
        ESP_ERROR_CHECK(gpio_config(&c));
    }
}

static void input_pin(int pin)
{
    if (pin >= 0) {
        const gpio_config_t c = {
            .pin_bit_mask = 1ULL << pin, .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE};
        ESP_ERROR_CHECK(gpio_config(&c));
    }
}

/* The interrupt switches itself off and the housekeeping loop switches it on again, so
 * that a chattering line cannot keep the processor busy. */
static void on_servo_fault(void *arg)
{
    (void)arg;
    servo_pulse = true;
    gpio_intr_disable(PIN_SERVO_FAULT);
}

static bool servo_fault(void)
{
    if (PIN_SERVO_FAULT < 0) {
        return false;
    }
    const bool now = gpio_get_level(PIN_SERVO_FAULT) == 0;
    const bool pulse = atomic_exchange(&servo_pulse, false);
    if (!now) {
        gpio_intr_enable(PIN_SERVO_FAULT);
    }
    return now || pulse;
}

static void show_led(uint32_t now)
{
    dl_status_t s;
    dl_link_get_status(&bridge, &s, now);
#ifdef PIN_LED_SINGLE
    gpio_set_level(PIN_LED_SINGLE, !dl_led_single(s.flags, s.fault_code, now));
#else
    const uint8_t colour = dl_led_rgb(s.flags, s.fault_code, now);
    gpio_set_level(PIN_LED_RED, !(colour & DL_LED_RED));
    gpio_set_level(PIN_LED_GREEN, !(colour & DL_LED_GREEN));
    gpio_set_level(PIN_LED_BLUE, !(colour & DL_LED_BLUE));
#endif
}

/* Holding the button opens the pairing window. */
static void watch_button(uint32_t now)
{
    static uint32_t pressed_ms;
    static bool pressed;
    static bool done;
    if (gpio_get_level(PIN_BUTTON) != 0) {
        pressed = false;
        done = false;
    } else if (!pressed) {
        pressed = true;
        pressed_ms = now;
    } else if (!done && now - pressed_ms >= BUTTON_HOLD_MS) {
        done = true;
        (void)ble_open_pairing();
    }
}

/* ---- jobs that take time ------------------------------------------------------------------- */

static void jobs(void *arg)
{
    (void)arg;
    for (;;) {
        uint32_t todo = 0;
        (void)xTaskNotifyWait(0, UINT32_MAX, &todo, portMAX_DELAY);
        while (dl_link_fc_armed(&bridge)) {
            vTaskDelay(pdMS_TO_TICKS(100)); /* writing to flash stops both cores for a while */
        }
        if (todo & JOB_SAVE) {
            dl_config_t c;
            dl_link_get_config(&bridge, &c);
            if (store_save_config(&c)) {
                dl_link_config_saved(&bridge, &c);
            } else {
                ESP_LOGE(TAG, "the settings could not be stored");
            }
        }
        if (todo & JOB_WIFI) {
            if (wifi_wanted) {
                wifi_start();
            } else {
                wifi_stop();
            }
        }
    }
}

/* ---- housekeeping ------------------------------------------------------------------------------ */

static const char *reset_reason(void)
{
    switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "power on";
    case ESP_RST_SW: return "restart command";
    case ESP_RST_PANIC: return "PROGRAM ERROR";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT: return "HANG";
    case ESP_RST_BROWNOUT: return "LOW VOLTAGE";
    case ESP_RST_USB:
    case ESP_RST_JTAG: return "USB";
    default: return "other";
    }
}

/* One line in the flight controller's log as soon as it listens: a restart in flight
 * must not go unnoticed. */
static void introduce(void)
{
    static bool done;
    dl_status_t s;
    dl_link_get_status(&bridge, &s, now_ms());
    if (!done && (s.flags & DL_FLAG_FC_HEARD)) {
        char text[51];
        const esp_reset_reason_t r = esp_reset_reason();
        snprintf(text, sizeof(text), "Dragon Link %d.%d.%d started: %s", DL_FW_MAJOR, DL_FW_MINOR,
                 DL_FW_PATCH, reset_reason());
        dl_link_log_to_fc(&bridge, r == ESP_RST_POWERON ? 6 : 4, text); /* info, warning */
        done = true;
    }
}

static void housekeeping(void *arg)
{
    (void)arg;
    dl_todo_t todo = {0};
    TickType_t wake = xTaskGetTickCount();
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
    for (;;) {
        esp_task_wdt_reset();
        const uint32_t now = now_ms();
        const bool armed = dl_link_fc_armed(&bridge);
        dl_config_t config;
        dl_link_get_config(&bridge, &config);

        dl_board_state_t state = {0};
        if (armed) {
            ble_close_pairing();
        }
        ble_get_state(&state);
        sensors_tick(&config, todo.restart_sensors, armed, now, &state);
        state.servo_rail_fault = servo_fault();
        state.wifi_on = wifi_running();
        dl_link_set_board(&bridge, &state, now);

        dl_link_poll(&bridge, now);
        introduce();
        fc_uart_kick();
        lidar_uart_set(dl_link_lidar_port(&bridge));

        todo = dl_link_take_todo(&bridge);
        if (todo.save_config) {
            xTaskNotify(jobs_task, JOB_SAVE, eSetBits);
        }
        if (todo.wifi_change) {
            wifi_wanted = todo.wifi_on;
            xTaskNotify(jobs_task, JOB_WIFI, eSetBits);
        }
        watch_button(now);
        show_led(now);
        (void)xTaskDelayUntil(&wake, pdMS_TO_TICKS(DL_POLL_MS));
    }
}

/* ---- start --------------------------------------------------------------------------------------- */

static void start_pins(void)
{
#ifdef PIN_LED_SINGLE
    output_pin(PIN_LED_SINGLE, 1);
#else
    output_pin(PIN_LED_RED, 1);
    output_pin(PIN_LED_GREEN, 1);
    output_pin(PIN_LED_BLUE, 1);
#endif
    output_pin(PIN_SENSOR_POWER, 0);
    output_pin(PIN_LIDAR_POWER, 0);
    input_pin(PIN_SENSOR_FAULT);
    input_pin(PIN_SERVO_FAULT);
    input_pin(PIN_BUTTON);
    if (PIN_SERVO_FAULT >= 0) {
        ESP_ERROR_CHECK(gpio_install_isr_service(0));
        ESP_ERROR_CHECK(gpio_set_intr_type(PIN_SERVO_FAULT, GPIO_INTR_NEGEDGE));
        ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_SERVO_FAULT, on_servo_fault, NULL));
    }
}

void app_main(void)
{
    start_pins();
    store_init();

    dl_config_t config;
    if (!store_load_config(&config)) {
        dl_config_defaults(&config, NEW_BOARD_AIRFRAME);
    }
    dl_identity_t identity = {.board = BOARD_ID,
                              .wifi_supported = WITH_WIFI,
                              .lidar_always_on = PIN_LIDAR_POWER < 0};
    uint8_t mac[6] = {0};
    ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_BT));
    memcpy(identity.device_id, &mac[4], 2);
    snprintf(identity.build, sizeof(identity.build), "%.15s", esp_app_get_description()->version);

    for (int i = 0; i < DL_LOCK_COUNT; i++) {
        locks[i] = xSemaphoreCreateMutex();
        ESP_ERROR_CHECK(locks[i] != NULL ? ESP_OK : ESP_ERR_NO_MEM);
    }
    const dl_lock_t lock = {take_lock, give_lock, NULL};
    dl_link_init(&bridge, &config, &identity, &lock, now_ms());

    fc_uart_start();
    lidar_uart_start();
    sensors_start();
    jobs_task = start_task(jobs, "jobs", 4096, PRIO_JOBS);
    start_task(housekeeping, "housekeeping", 4096, PRIO_HOUSEKEEPING);
    ble_start();
    console_start();
}
