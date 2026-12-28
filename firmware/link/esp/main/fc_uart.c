/* Serial port to the flight controller: 460800 baud, 8 data bits, no parity, one
 * stop bit, no flow control. */
#include "app.h"

#include "driver/uart.h"
#include "esp_task_wdt.h"

#define PORT UART_NUM_1
#define BAUD 460800

static QueueHandle_t events;
static TaskHandle_t tx_task;
static uint32_t overruns;    /* times that received data were lost here */
static uint32_t line_errors; /* damaged characters: cable, baud rate, noise */

static void receive(void *arg)
{
    (void)arg;
    static uint8_t buf[512];
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
    for (;;) {
        uart_event_t event;
        const bool any = xQueueReceive(events, &event, pdMS_TO_TICKS(200)) == pdTRUE;
        esp_task_wdt_reset();
        if (any && (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL)) {
            overruns++;
        } else if (any && (event.type == UART_FRAME_ERR || event.type == UART_PARITY_ERR)) {
            line_errors++;
        }
        /* An event can stand for several; so take what is there, at most the
         * whole buffer, and then look at the watchdog again. */
        for (int round = 0; round < 16; round++) {
            size_t waiting = 0;
            if (uart_get_buffered_data_len(PORT, &waiting) != ESP_OK || waiting == 0) {
                break;
            }
            const int n = uart_read_bytes(PORT, buf, waiting < sizeof(buf) ? waiting : sizeof(buf), 0);
            if (n <= 0) {
                break;
            }
            dl_link_from_fc(&bridge, buf, (size_t)n, now_ms());
        }
    }
}

/* One frame at a time: the driver has no buffer of its own for sending, so a frame
 * from the phone never waits for more than the one that is on the line. */
static void transmit(void *arg)
{
    (void)arg;
    static uint8_t frame[DL_MAV_MAX_FRAME];
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
    for (;;) {
        esp_task_wdt_reset();
        const size_t n = dl_link_to_fc(&bridge, frame, sizeof(frame));
        if (n == 0) {
            (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
        } else {
            (void)uart_write_bytes(PORT, frame, n);
        }
    }
}

void fc_uart_kick(void)
{
    if (tx_task != NULL) {
        xTaskNotifyGive(tx_task);
    }
}

void fc_uart_start(void)
{
    const uart_config_t config = {.baud_rate = BAUD,
                                  .data_bits = UART_DATA_8_BITS,
                                  .parity = UART_PARITY_DISABLE,
                                  .stop_bits = UART_STOP_BITS_1,
                                  .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
                                  .source_clk = UART_SCLK_DEFAULT};
    ESP_ERROR_CHECK(uart_driver_install(PORT, 8192, 0, 32, &events, 0));
    ESP_ERROR_CHECK(uart_param_config(PORT, &config));
    ESP_ERROR_CHECK(uart_set_pin(PORT, PIN_FC_TX, PIN_FC_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    /* Hand data over after 32 characters or a pause of 3, i.e. within 0.8 ms. */
    ESP_ERROR_CHECK(uart_set_rx_full_threshold(PORT, 32));
    ESP_ERROR_CHECK(uart_set_rx_timeout(PORT, 3));
    start_task(receive, "fc_rx", 4096, PRIO_FC_RX);
    tx_task = start_task(transmit, "fc_tx", 3072, PRIO_FC_TX);
}

void fc_uart_print(FILE *out)
{
    fprintf(out, "  flight ctrl port   %lu overruns, %lu damaged characters\n",
            (unsigned long)overruns, (unsigned long)line_errors);
}
