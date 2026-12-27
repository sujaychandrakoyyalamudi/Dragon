/*
 * The time-of-flight sensors: seven VL53L7CX with the same address, each on its own
 * channel of an I2C multiplexer. One task reads all running sensors, another one
 * starts them (core/dl_tof.c decides who does what, when). Transfers are short, at
 * most 324 bytes or 9 ms, and the bus is free in between, so starting one sensor
 * hardly disturbs the others (tests/test_latency.c).
 */
#include "app.h"

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/semphr.h"

#include "dl_sensor.h"

#define BUS_HZ 400000 /* the multiplexer's limit */
#define MUX_ADDRESS 0x70
#define TIMEOUT_MS 50

static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t mux;
static i2c_master_dev_handle_t sensor;
static SemaphoreHandle_t bus_lock;
static int selected = -1; /* the multiplexer's channel, -1 = not known */
static uint32_t bus_errors;

static SemaphoreHandle_t plan_lock;
static dl_tof_t plan;
static dl_sensor_t device[DL_SENSOR_COUNT];

/* ---- the bus ------------------------------------------------------------------- */

static bool select_channel(uint8_t channel)
{
    if (selected == channel) {
        return true;
    }
    const uint8_t mask = (uint8_t)(1u << channel);
    if (i2c_master_transmit(mux, &mask, 1, TIMEOUT_MS) != ESP_OK) {
        return false;
    }
    selected = channel;
    return true;
}

/* After a failure: disconnect all sensors, so that one that holds a line down cannot
 * block the others, and clean up the bus. */
static void recover(void)
{
    bus_errors++;
    selected = -1;
    gpio_set_level(PIN_MUX_RESET, 0);
    esp_rom_delay_us(10);
    gpio_set_level(PIN_MUX_RESET, 1);
    (void)i2c_master_bus_reset(bus);
}

static bool bus_read(uint8_t channel, uint16_t reg, uint8_t *data, uint32_t size)
{
    const uint8_t address[2] = {(uint8_t)(reg >> 8), (uint8_t)reg};
    xSemaphoreTake(bus_lock, portMAX_DELAY);
    const bool ok = select_channel(channel) &&
                    i2c_master_transmit_receive(sensor, address, sizeof(address), data, size,
                                                TIMEOUT_MS) == ESP_OK;
    if (!ok) {
        recover();
    }
    xSemaphoreGive(bus_lock);
    return ok;
}

static bool bus_write(uint8_t channel, uint16_t reg, const uint8_t *data, uint32_t size)
{
    const uint8_t address[2] = {(uint8_t)(reg >> 8), (uint8_t)reg};
    i2c_master_transmit_multi_buffer_info_t parts[2] = {
        {.write_buffer = address, .buffer_size = sizeof(address)},
        {.write_buffer = data, .buffer_size = size}};
    xSemaphoreTake(bus_lock, portMAX_DELAY);
    const bool ok = select_channel(channel) &&
                    i2c_master_multi_buffer_transmit(sensor, parts, 2, TIMEOUT_MS) == ESP_OK;
    if (!ok) {
        recover();
    }
    xSemaphoreGive(bus_lock);
    return ok;
}

static void bus_wait(uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms) + 1); /* + 1: the current tick is already partly over */
}

static const dl_sensor_bus_t sensor_bus = {bus_read, bus_write, bus_wait};

/* ---- the two tasks --------------------------------------------------------------- */

static void read_sensors(void *arg)
{
    (void)arg;
    int16_t mm[DL_ZONE_COUNT];
    uint8_t status[DL_ZONE_COUNT];
    uint8_t targets[DL_ZONE_COUNT];
    for (;;) {
        xSemaphoreTake(plan_lock, portMAX_DELAY);
        const int s = dl_tof_look(&plan, now_ms());
        xSemaphoreGive(plan_lock);
        if (s < 0) {
            vTaskDelay(1);
            continue;
        }
        const dl_tof_result_t result = dl_sensor_read(&device[s], mm, status, targets);
        if (result == DL_TOF_FRAME) {
            dl_link_grid(&bridge, (uint8_t)s, mm, status, targets, now_ms());
        }
        xSemaphoreTake(plan_lock, portMAX_DELAY);
        dl_tof_looked(&plan, s, result, now_ms());
        xSemaphoreGive(plan_lock);
    }
}

static void start_sensors(void *arg)
{
    (void)arg;
    for (;;) {
        xSemaphoreTake(plan_lock, portMAX_DELAY);
        const int s = dl_tof_start(&plan, now_ms());
        const uint8_t rate_hz = plan.rate_hz;
        xSemaphoreGive(plan_lock);
        if (s < 0) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        const bool ok = dl_sensor_start(&device[s], rate_hz);
        xSemaphoreTake(plan_lock, portMAX_DELAY);
        dl_tof_started(&plan, s, ok, now_ms());
        xSemaphoreGive(plan_lock);
    }
}

/* ---- housekeeping ------------------------------------------------------------------ */

void sensors_tick(const dl_config_t *config, uint8_t restart, bool armed, uint32_t now,
                  dl_board_state_t *state)
{
    uint8_t wanted = 0;
    for (unsigned s = 0; s < DL_SENSOR_COUNT && config->ranging_on; s++) {
        if (config->mount[s].flags & DL_MOUNT_ENABLED) {
            wanted |= (uint8_t)(1u << s);
        }
    }
    const bool overload = PIN_SENSOR_FAULT >= 0 && gpio_get_level(PIN_SENSOR_FAULT) == 0;

    xSemaphoreTake(plan_lock, portMAX_DELAY);
    uint8_t lost = restart != 0 ? dl_tof_restart(&plan, restart, now) : 0;
    lost |= dl_tof_tick(&plan, wanted, config->rate_hz, overload, armed, now);
    state->sensor_power = plan.power;
    state->sensor_rail_fault = dl_tof_rail_fault(&plan);
    xSemaphoreGive(plan_lock);

    if (PIN_SENSOR_POWER >= 0) {
        gpio_set_level(PIN_SENSOR_POWER, state->sensor_power);
    }
    for (uint8_t s = 0; s < DL_SENSOR_COUNT; s++) {
        if (lost & (1u << s)) {
            dl_link_sensor_lost(&bridge, s);
        }
    }
}

void sensors_start(void)
{
    gpio_set_level(PIN_MUX_RESET, 1);
    const gpio_config_t reset = {.pin_bit_mask = 1ULL << PIN_MUX_RESET, .mode = GPIO_MODE_OUTPUT};
    ESP_ERROR_CHECK(gpio_config(&reset));

    /* The driver reports every sensor that does not answer; we count them instead. */
    esp_log_level_set("i2c.master", ESP_LOG_NONE);
    const i2c_master_bus_config_t bus_config = {.i2c_port = I2C_NUM_0,
                                                .sda_io_num = PIN_I2C_SDA,
                                                .scl_io_num = PIN_I2C_SCL,
                                                .clk_source = I2C_CLK_SRC_DEFAULT,
                                                .glitch_ignore_cnt = 7,
                                                .flags.enable_internal_pullup = true};
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus));
    i2c_device_config_t device_config = {.dev_addr_length = I2C_ADDR_BIT_LEN_7,
                                         .device_address = MUX_ADDRESS,
                                         .scl_speed_hz = BUS_HZ};
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &device_config, &mux));
    device_config.device_address = VL53L7CX_DEFAULT_I2C_ADDRESS >> 1;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &device_config, &sensor));

    bus_lock = xSemaphoreCreateMutex();
    plan_lock = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(bus_lock != NULL && plan_lock != NULL ? ESP_OK : ESP_ERR_NO_MEM);
    dl_tof_init(&plan, PIN_SENSOR_POWER >= 0, now_ms());
    for (uint8_t s = 0; s < DL_SENSOR_COUNT; s++) {
        dl_sensor_init(&device[s], &sensor_bus, s);
    }
    start_task(read_sensors, "tof_read", 4096, PRIO_SENSOR_READ);
    start_task(start_sensors, "tof_start", 4096, PRIO_SENSOR_START);
}

void sensors_print(FILE *out)
{
    static const char *const names[] = {"off", "waiting", "starting", "running"};
    xSemaphoreTake(plan_lock, portMAX_DELAY);
    const dl_tof_t p = plan;
    xSemaphoreGive(plan_lock);
    fprintf(out, "supply %s; I2C bus: %lu failed transfers\n", p.power ? "on" : "off",
            (unsigned long)bus_errors);
    for (int s = 0; s < DL_SENSOR_COUNT; s++) {
        const dl_tof_sensor_t *t = &p.sensor[s];
        if (t->state != DL_TOF_OFF) {
            fprintf(out, " %d  %-8s %lu frames, %lu errors, %lu damaged frames refused, %lu starts\n", s,
                    names[t->state], (unsigned long)t->frames, (unsigned long)t->errors,
                    (unsigned long)device[s].st.platform.refused, (unsigned long)t->starts);
        }
    }
}
