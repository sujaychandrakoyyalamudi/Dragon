/* The scanning LiDAR: one-way serial data and the switch of its 5 V. When to switch
 * and which data rate to try is decided in core/dl_power.c. */
#include "app.h"

#include "driver/gpio.h"
#include "driver/uart.h"

#define PORT UART_NUM_2

static QueueHandle_t events;
static uint32_t overruns;
static uint32_t received;
static dl_lidar_port_t port = {false, 921600};

static void receive(void *arg)
{
    (void)arg;
    static uint8_t buf[1024];
    for (;;) {
        uart_event_t event;
        if (xQueueReceive(events, &event, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL) {
            overruns++;
        }
        for (int round = 0; round < 16; round++) {
            size_t waiting = 0;
            if (uart_get_buffered_data_len(PORT, &waiting) != ESP_OK || waiting == 0) {
                break;
            }
            const int n = uart_read_bytes(PORT, buf, waiting < sizeof(buf) ? waiting : sizeof(buf), 0);
            if (n <= 0) {
                break;
            }
            received += (uint32_t)n;
            dl_link_from_lidar(&bridge, buf, (size_t)n, now_ms());
        }
    }
}

void lidar_uart_set(dl_lidar_port_t want)
{
    if (want.power != port.power) {
        port.power = want.power;
        if (PIN_LIDAR_POWER >= 0) {
            gpio_set_level(PIN_LIDAR_POWER, want.power);
        }
    }
    if (want.baud != port.baud && want.baud != 0) {
        port.baud = want.baud;
        (void)uart_set_baudrate(PORT, want.baud);
        (void)uart_flush_input(PORT); /* what came at the old rate is junk */
    }
}

void lidar_uart_start(void)
{
    /* The speed input must not float: held low, the LiDAR turns at its own 10 Hz
     * (STL-27L and LD19 manuals). */
    gpio_set_level(PIN_LIDAR_PWM, 0);
    const gpio_config_t pwm = {.pin_bit_mask = 1ULL << PIN_LIDAR_PWM, .mode = GPIO_MODE_OUTPUT};
    ESP_ERROR_CHECK(gpio_config(&pwm));

    const uart_config_t config = {.baud_rate = (int)port.baud,
                                  .data_bits = UART_DATA_8_BITS,
                                  .parity = UART_PARITY_DISABLE,
                                  .stop_bits = UART_STOP_BITS_1,
                                  .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
                                  .source_clk = UART_SCLK_DEFAULT};
    /* The STL-27L sends 85 kB/s: this buffer holds 190 ms of it. */
    ESP_ERROR_CHECK(uart_driver_install(PORT, 16384, 0, 32, &events, 0));
    ESP_ERROR_CHECK(uart_param_config(PORT, &config));
    ESP_ERROR_CHECK(uart_set_pin(PORT, UART_PIN_NO_CHANGE, PIN_LIDAR_RX, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(gpio_pullup_en(PIN_LIDAR_RX)); /* quiet when nothing is connected */
    start_task(receive, "lidar_rx", 4096, PRIO_LIDAR_RX);
}

void lidar_uart_print(FILE *out)
{
    fprintf(out, "  LiDAR port         %lu bytes at %lu baud, %lu overruns\n", (unsigned long)received,
            (unsigned long)port.baud, (unsigned long)overruns);
}
