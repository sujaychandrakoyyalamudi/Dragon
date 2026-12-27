/* Settings and keys in flash. Without working flash the board still does its job
 * with the built-in settings, but forgets them, and the bonds, when it restarts. */
#include "app.h"

#include <string.h>

#include "bootloader_random.h"
#include "esp_log.h"
#include "esp_random.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *const TAG = "store";
static const char *const SPACE = "dragon_link";

static uint32_t passkey;
static char wifi_password[13];

static uint32_t random_below(uint32_t n)
{
    const uint32_t limit = UINT32_MAX - UINT32_MAX % n;
    uint32_t r;
    do {
        r = esp_random();
    } while (r >= limit);
    return r % n;
}

void store_init(void)
{
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "storage has an old format, starting empty");
        (void)nvs_flash_erase();
        e = nvs_flash_init();
    }
    nvs_handle_t h = 0;
    if (e == ESP_OK) {
        e = nvs_open(SPACE, NVS_READWRITE, &h);
    }
    const bool usable = e == ESP_OK;
    if (!usable) {
        ESP_LOGE(TAG, "flash storage does not work (%s): settings and bonds will be lost",
                 esp_err_to_name(e));
    }

    /* The chip's random numbers are only good while the radio or this noise source
     * runs, and the radio is still off. */
    bootloader_random_enable();
    bool changed = false;
    if (!usable || nvs_get_u32(h, "passkey", &passkey) != ESP_OK || passkey > 999999) {
        passkey = random_below(1000000);
        changed = true;
    }
    size_t size = sizeof(wifi_password);
    if (!usable || nvs_get_str(h, "wifi", wifi_password, &size) != ESP_OK || size != 13) {
        static const char letters[] = "abcdefghjkmnpqrstuvwxyz23456789"; /* no look-alikes */
        for (int i = 0; i < 12; i++) {
            wifi_password[i] = letters[random_below(sizeof(letters) - 1)];
        }
        wifi_password[12] = '\0';
        changed = true;
    }
    bootloader_random_disable();
    if (usable) {
        if (changed && (nvs_set_u32(h, "passkey", passkey) != ESP_OK ||
                        nvs_set_str(h, "wifi", wifi_password) != ESP_OK ||
                        nvs_commit(h) != ESP_OK)) {
            ESP_LOGE(TAG, "could not store the passkey: it will change at the next start");
        }
        nvs_close(h);
    }
}

uint32_t store_passkey(void)
{
    return passkey;
}

const char *store_wifi_password(void)
{
    return wifi_password;
}

bool store_load_config(dl_config_t *config)
{
    uint8_t blob[DL_CONFIG_BLOB_SIZE];
    size_t size = sizeof(blob);
    nvs_handle_t h;
    if (nvs_open(SPACE, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    const esp_err_t e = nvs_get_blob(h, "config", blob, &size);
    nvs_close(h);
    if (e == ESP_ERR_NVS_NOT_FOUND) {
        return false; /* a new board */
    }
    if (e != ESP_OK || !dl_config_unpack(config, blob, size)) {
        ESP_LOGW(TAG, "stored settings are damaged or from another version, using the built-in ones");
        return false;
    }
    return true;
}

bool store_save_config(const dl_config_t *config)
{
    uint8_t blob[DL_CONFIG_BLOB_SIZE];
    const size_t size = dl_config_pack(config, blob, sizeof(blob));
    nvs_handle_t h;
    if (size == 0 || nvs_open(SPACE, NVS_READWRITE, &h) != ESP_OK) {
        return false;
    }
    const bool ok = nvs_set_blob(h, "config", blob, size) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    return ok;
}

uint8_t store_gatt_number(void)
{
    uint8_t number = 0;
    nvs_handle_t h;
    if (nvs_open(SPACE, NVS_READONLY, &h) == ESP_OK) {
        (void)nvs_get_u8(h, "gatt", &number);
        nvs_close(h);
    }
    return number;
}

void store_set_gatt_number(uint8_t number)
{
    nvs_handle_t h;
    if (nvs_open(SPACE, NVS_READWRITE, &h) == ESP_OK) {
        if (nvs_set_u8(h, "gatt", number) == ESP_OK) {
            (void)nvs_commit(h);
        }
        nvs_close(h);
    }
}
