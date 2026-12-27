/*
 * Optional link for a laptop during test flights: a small Wi-Fi network and a MAVLink
 * relay on UDP port 14550, where QGroundControl listens by itself. Always off after
 * power-up, because Wi-Fi and Bluetooth share the radio. What a laptop may send to the
 * flight controller is decided in the core (dl_link_from_monitor).
 */
#include "app.h"

#if CONFIG_DRAGON_LINK_WIFI

#include <stdatomic.h>
#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/message_buffer.h"
#include "lwip/sockets.h"

#define UDP_PORT 14550
#define EVERYBODY "192.168.4.255" /* the network's broadcast address */
#define LAPTOP_GONE_MS 5000u      /* silent for so long: send to everybody again */
#define DATAGRAM 1400

static const char *const TAG = "wifi";

static MessageBufferHandle_t frames; /* from the flight controller, for the laptop */
static atomic_bool running;
static atomic_uint skipped; /* frames that did not fit into the buffer */
static TaskHandle_t waiting; /* the task that waits for relay() to end */
static esp_netif_t *network;

/* Called with one of the bridge's locks held, so it must not wait. */
static void on_frame(void *ctx, const uint8_t *frame, uint16_t len)
{
    (void)ctx;
    if (xMessageBufferSend(frames, frame, len, 0) != len) {
        skipped++;
    }
}

static void relay(void *arg)
{
    (void)arg;
    static uint8_t buf[DATAGRAM];
    const struct sockaddr_in here = {
        .sin_family = AF_INET, .sin_port = htons(UDP_PORT), .sin_addr.s_addr = htonl(INADDR_ANY)};
    const struct sockaddr_in everybody = {
        .sin_family = AF_INET, .sin_port = htons(UDP_PORT), .sin_addr.s_addr = inet_addr(EVERYBODY)};
    struct sockaddr_in laptop = everybody;
    uint32_t heard_ms = now_ms();
    const int yes = 1;
    const struct timeval pause = {.tv_sec = 0, .tv_usec = 20000};
    const int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    bool ok = s >= 0 && setsockopt(s, SOL_SOCKET, SO_BROADCAST, &yes, sizeof(yes)) == 0 &&
              setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &pause, sizeof(pause)) == 0 &&
              bind(s, (const struct sockaddr *)&here, sizeof(here)) == 0;
    if (!ok) {
        ESP_LOGE(TAG, "no network socket");
    }
    while (ok && running) {
        struct sockaddr_in from;
        socklen_t from_size = sizeof(from);
        const int n = recvfrom(s, buf, sizeof(buf), 0, (struct sockaddr *)&from, &from_size);
        if (n > 0) {
            laptop = from;
            heard_ms = now_ms();
            dl_link_from_monitor(&bridge, buf, (size_t)n, heard_ms);
            fc_uart_kick();
        } else if (now_ms() - heard_ms > LAPTOP_GONE_MS) {
            laptop = everybody;
        }
        /* everything that came in the meantime, in as few packets as possible */
        size_t size = 0;
        for (;;) {
            const size_t got = xMessageBufferReceive(frames, buf + size, sizeof(buf) - size, 0);
            size += got;
            if (size > 0 && (got == 0 || size > sizeof(buf) - DL_MAV_MAX_FRAME)) {
                (void)sendto(s, buf, size, 0, (const struct sockaddr *)&laptop, sizeof(laptop));
                size = 0;
            }
            if (got == 0) {
                break;
            }
        }
    }
    if (s >= 0) {
        (void)close(s);
    }
    while (running) {
        vTaskDelay(pdMS_TO_TICKS(100)); /* no socket: wait to be switched off */
    }
    xTaskNotifyGive(waiting);
    vTaskDelete(NULL);
}

static esp_err_t start_network(void)
{
    static bool prepared;
    if (!prepared) {
        esp_err_t e = esp_netif_init();
        if (e == ESP_OK) {
            e = esp_event_loop_create_default();
        }
        frames = xMessageBufferCreate(8192);
        if (e != ESP_OK || frames == NULL) {
            return e != ESP_OK ? e : ESP_ERR_NO_MEM;
        }
        prepared = true;
    }
    network = esp_netif_create_default_wifi_ap();
    const wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    esp_err_t e = esp_wifi_init(&init);
    if (e != ESP_OK) {
        return e;
    }
    wifi_config_t c = {.ap = {.channel = 1, .max_connection = 2, .authmode = WIFI_AUTH_WPA2_PSK}};
    char name[16];
    ble_name(name, sizeof(name));
    c.ap.ssid_len = (uint8_t)strlen(name);
    memcpy(c.ap.ssid, name, strlen(name));
    snprintf((char *)c.ap.password, sizeof(c.ap.password), "%s", store_wifi_password());
    if ((e = esp_wifi_set_storage(WIFI_STORAGE_RAM)) != ESP_OK ||
        (e = esp_wifi_set_mode(WIFI_MODE_AP)) != ESP_OK ||
        (e = esp_wifi_set_config(WIFI_IF_AP, &c)) != ESP_OK) {
        return e;
    }
    return esp_wifi_start();
}

static void stop_network(void)
{
    (void)esp_wifi_stop();
    (void)esp_wifi_deinit();
    if (network != NULL) {
        esp_netif_destroy_default_wifi(network);
        network = NULL;
    }
}

void wifi_start(void)
{
    if (running) {
        return;
    }
    const esp_err_t e = start_network();
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi does not start: %s", esp_err_to_name(e));
        stop_network();
        return;
    }
    (void)xMessageBufferReset(frames);
    running = true;
    if (xTaskCreatePinnedToCore(relay, "wifi_relay", 4096, NULL, PRIO_WIFI, NULL, 0) != pdPASS) {
        ESP_LOGE(TAG, "no memory for the relay");
        running = false;
        stop_network();
        return;
    }
    dl_link_set_tap(&bridge, on_frame, NULL);
}

void wifi_stop(void)
{
    if (!running) {
        return;
    }
    dl_link_set_tap(&bridge, NULL, NULL);
    waiting = xTaskGetCurrentTaskHandle();
    running = false;
    (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    stop_network();
}

bool wifi_running(void)
{
    return running;
}

void wifi_print(FILE *out)
{
    char name[16];
    ble_name(name, sizeof(name));
    if (running) {
        fprintf(out, "  Wi-Fi network      %s, password %s; %u frames skipped\n", name,
                store_wifi_password(), (unsigned)skipped);
    } else {
        fprintf(out, "  Wi-Fi              off\n");
    }
}

#else /* a build without Wi-Fi */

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

#endif
