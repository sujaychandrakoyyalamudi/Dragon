/* Text commands on USB. The ones that show the state and change settings are in the
 * core (dl_cli.c); here are those that need the hardware. */
#include "app.h"

#include <string.h>

#include "esp_console.h"
#include "esp_system.h"

static const char HARDWARE_HELP[] =
    "passkey                        the six digits for pairing a phone\n"
    "pair                           let a new phone pair during the next two minutes\n"
    "bonds                          the phones that are paired\n"
    "bonds clear                    forget all of them\n"
    "memory                         free memory and unused stack of each task\n"
    "restart                        start the board again\n"
    "help                           this list\n";

static int done(bool ok)
{
    puts(ok ? "ok" : "refused: not while the motors are armed");
    return 0;
}

static int on_core_command(int argc, char **argv)
{
    const dl_cli_result_t r = dl_cli_run(&bridge, argc, argv, now_ms(), stdout);
    if (r == DL_CLI_OK && argc == 1 && strcmp(argv[0], "status") == 0) {
        ble_print(stdout);
        fc_uart_print(stdout);
        lidar_uart_print(stdout);
        wifi_print(stdout);
    }
    if (r == DL_CLI_OK && argc == 1 && strcmp(argv[0], "ranging") == 0) {
        sensors_print(stdout);
    }
    return 0;
}

static int on_hardware_command(int argc, char **argv)
{
    const char *const name = argv[0];
    if (strcmp(name, "passkey") == 0 && argc == 1) {
        printf("%06lu\n", (unsigned long)store_passkey());
    } else if (strcmp(name, "pair") == 0 && argc == 1) {
        done(ble_open_pairing());
    } else if (strcmp(name, "bonds") == 0 && argc == 1) {
        ble_print(stdout);
    } else if (strcmp(name, "bonds") == 0 && argc == 2 && strcmp(argv[1], "clear") == 0) {
        if (done(ble_clear_bonds()) == 0) {
            puts("Now also remove the drone in each iPhone: Settings, Bluetooth, (i), Forget.");
        }
    } else if (strcmp(name, "memory") == 0 && argc == 1) {
        tasks_print(stdout);
    } else if (strcmp(name, "restart") == 0 && argc == 1) {
        if (dl_link_fc_armed(&bridge)) {
            done(false);
        } else {
            esp_restart();
        }
    } else {
        for (const dl_cli_command_t *k = dl_cli_commands; k->name != NULL; k++) {
            fputs(k->help, stdout);
        }
        fputs(HARDWARE_HELP, stdout);
    }
    return 0;
}

void console_start(void)
{
    static const char *const hardware[] = {"passkey", "pair", "bonds", "memory", "restart", "help"};
    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    config.prompt = "dragon>";
    config.task_stack_size = 6144;
    config.task_priority = PRIO_CONSOLE;
    config.max_cmdline_length = 200;
    const esp_console_dev_usb_serial_jtag_config_t port =
        ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_usb_serial_jtag(&port, &config, &repl));
    for (const dl_cli_command_t *k = dl_cli_commands; k->name != NULL; k++) {
        const esp_console_cmd_t c = {.command = k->name, .func = on_core_command};
        ESP_ERROR_CHECK(esp_console_cmd_register(&c));
    }
    for (size_t i = 0; i < sizeof(hardware) / sizeof(hardware[0]); i++) {
        const esp_console_cmd_t c = {.command = hardware[i], .func = on_hardware_command};
        ESP_ERROR_CHECK(esp_console_cmd_register(&c));
    }
    ESP_ERROR_CHECK(esp_console_start_repl(repl));
}
