/* The console's port: USB. In a file of its own because the emulator (tests/emulator)
 * has no USB and uses a serial port instead. */
#include "app.h"

esp_console_repl_t *console_port(const esp_console_repl_config_t *config)
{
    const esp_console_dev_usb_serial_jtag_config_t port =
        ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
    esp_console_repl_t *repl = NULL;
    ESP_ERROR_CHECK(esp_console_new_repl_usb_serial_jtag(&port, config, &repl));
    return repl;
}
