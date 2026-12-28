/* Stands in for ble.c, wifi.c and console_usb.c in the emulator: a phone that listens
 * to everything from the start and counts what it gets, and a console on UART0. */
#include "app.h"

#include <string.h>

#include "esp_task_wdt.h"

static uint32_t count[4];
static uint32_t bytes;

static void phone(void *arg)
{
    (void)arg;
    static uint8_t buf[244];
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
    for (;;) {
        esp_task_wdt_reset();
        size_t size = 0;
        for (int n = 0; n < 8; n++) {
            const dl_chr_t chr = dl_link_to_phone(&bridge, now_ms(), buf, sizeof(buf), &size);
            if (chr == DL_CHR_NONE) {
                break;
            }
            count[chr == DL_CHR_NUS_TX ? 0 : chr == DL_CHR_STATUS ? 1 : chr == DL_CHR_RANGES ? 2 : 3]++;
            bytes += (uint32_t)size;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

void ble_start(void)
{
    dl_link_phone(&bridge, DL_CHR_NUS_TX | DL_CHR_STATUS | DL_CHR_RANGES | DL_CHR_SCAN);
    start_task(phone, "ble_tx", 4096, PRIO_BLE_TX);
}

void ble_get_state(dl_board_state_t *state)
{
    state->ble_payload = 244;
    state->ble_interval = 12;
    state->ble_phy = 2;
}

void ble_name(char *out, size_t size)
{
    snprintf(out, size, "Dragon-emulator");
}

void ble_print(FILE *out)
{
    fprintf(out, "  phone got          mavlink %lu status %lu ranges %lu scan %lu, %lu bytes\n",
            (unsigned long)count[0], (unsigned long)count[1], (unsigned long)count[2],
            (unsigned long)count[3], (unsigned long)bytes);
}

bool ble_open_pairing(void)
{
    return !dl_link_fc_armed(&bridge);
}
bool ble_clear_bonds(void)
{
    return !dl_link_fc_armed(&bridge);
}
void ble_close_pairing(void) {}
void wifi_start(void) {}
void wifi_stop(void) {}
bool wifi_running(void)
{
    return false;
}
void wifi_print(FILE *out)
{
    (void)out;
}

/* The console is on UART0 here. */
esp_console_repl_t *console_port(const esp_console_repl_config_t *config)
{
    const esp_console_dev_uart_config_t port = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    esp_console_repl_t *repl = NULL;
    ESP_ERROR_CHECK(esp_console_new_repl_uart(&port, config, &repl));
    return repl;
}
