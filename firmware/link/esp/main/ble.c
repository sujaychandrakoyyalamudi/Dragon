/*
 * Bluetooth: the phone.
 *
 * Nothing is taken from a phone, and nothing is sent to it, before the connection is
 * encrypted with a stored key, and such a key exists only after a pairing with this
 * board's passkey. New phones can pair only while the pairing window is open.
 *
 * The NimBLE host has its own task on core 0. It calls the functions marked "host
 * task" below; they never wait. Another task on core 1 sends the notifications and
 * looks after the connection.
 */
#include "app.h"

#include <stdatomic.h>
#include <string.h>

#include "esp_log.h"
#include "esp_mac.h"
#include "esp_task_wdt.h"
#include "host/ble_hs.h"
#include "host/ble_hs_hci.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

/* Add 1 whenever the table of services below changes. iPhones remember the table of
 * a paired device; a new number makes the board tell them to read it again. */
#define GATT_NUMBER 1

#define PAIRING_MS 120000u        /* how long the pairing window stays open */
#define PAIRING_MISTAKES 3u       /* wrong passkeys until it closes */
#define STRANGER_MS 10000u        /* an unauthorised phone is sent away after this time ... */
#define STRANGER_PAIRING_MS 60000u /* ... or this, while somebody may be typing the passkey */
#define INTERVAL_15_MS 12         /* in 1.25 ms; the shortest that Apple allows */
#define MAX_PAYLOAD (CONFIG_BT_NIMBLE_ATT_PREFERRED_MTU - 3)
#define MAX_WAITING 6             /* packets in the radio: more would only add delay */
#define NOBODY BLE_HS_CONN_HANDLE_NONE

void ble_store_config_init(void); /* missing in the stack's header files */

static const char *const TAG = "ble";

static atomic_bool synced;          /* the radio is ready */
static atomic_uint radio_packets;   /* how many packets it can hold */
static atomic_uint conn = NOBODY;   /* connection handle */
static atomic_uint connected_ms;    /* since when */
static atomic_bool authorised;
static atomic_uint payload = 20;    /* bytes that fit into one notification */
static atomic_uint interval;        /* in 1.25 ms */
static atomic_uint phy;
static atomic_bool pairing;         /* the window is open */
static atomic_uint pairing_since;
static atomic_uint mistakes;
static atomic_bool ask;             /* ask the connected phone to pair or encrypt */
static uint32_t lost;               /* notifications the stack refused */
static struct ble_npl_event clear_event;

/* only used in the host task */
static uint8_t listening; /* DL_CHR_ bits: what the phone subscribed to */
static bool typing;       /* this connection is in a pairing with passkey */

/* ---- services ------------------------------------------------------------------------ */

static const ble_uuid128_t nus_service = BLE_UUID128_INIT(DL_UUID_NUS_BYTES(1));
static const ble_uuid128_t nus_rx = BLE_UUID128_INIT(DL_UUID_NUS_BYTES(2));
static const ble_uuid128_t nus_tx = BLE_UUID128_INIT(DL_UUID_NUS_BYTES(3));
static const ble_uuid128_t link_service = BLE_UUID128_INIT(DL_UUID_LINK_BYTES(1));
static const ble_uuid128_t link_status = BLE_UUID128_INIT(DL_UUID_LINK_BYTES(2));
static const ble_uuid128_t link_ranges = BLE_UUID128_INIT(DL_UUID_LINK_BYTES(3));
static const ble_uuid128_t link_config = BLE_UUID128_INIT(DL_UUID_LINK_BYTES(4));
static const ble_uuid128_t link_info = BLE_UUID128_INIT(DL_UUID_LINK_BYTES(5));
static const ble_uuid128_t link_scan = BLE_UUID128_INIT(DL_UUID_LINK_BYTES(6));

static uint16_t rx, tx, status, ranges, config, info, scan; /* attribute handles */

static int append(struct os_mbuf *om, const void *data, size_t size)
{
    return os_mbuf_append(om, data, (uint16_t)size) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

/* Host task: the phone reads or writes a characteristic. */
static int on_access(uint16_t handle, uint16_t attribute, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)handle;
    (void)arg;
    if (!authorised) {
        return BLE_ATT_ERR_INSUFFICIENT_AUTHEN;
    }
    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR && attribute == rx) {
        for (const struct os_mbuf *m = ctxt->om; m != NULL; m = SLIST_NEXT(m, om_next)) {
            dl_link_from_phone(&bridge, m->om_data, m->om_len, now_ms());
        }
        fc_uart_kick();
        return 0;
    }
    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR && attribute == config) {
        uint8_t command[sizeof(dl_config_cmd_t) + 1]; /* + 1: too long stays too long */
        uint16_t size = 0;
        (void)ble_hs_mbuf_to_flat(ctxt->om, command, sizeof(command), &size);
        const uint8_t result = dl_link_config_write(&bridge, command, size, now_ms());
        return result == DL_RESULT_OK ? 0 : DL_ATT_ERROR_BASE + result;
    }
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR && attribute == status) {
        dl_status_t s;
        dl_link_get_status(&bridge, &s, now_ms());
        return append(ctxt->om, &s, sizeof(s));
    }
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR && attribute == info) {
        dl_info_t i;
        dl_link_get_info(&bridge, &i);
        return append(ctxt->om, &i, sizeof(i));
    }
    return BLE_ATT_ERR_UNLIKELY;
}

#define READ (BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_READ_AUTHEN)
#define WRITE (BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_ENC | BLE_GATT_CHR_F_WRITE_AUTHEN)
#define NOTIFY                                                    \
    (BLE_GATT_CHR_F_NOTIFY | BLE_GATT_CHR_F_NOTIFY_INDICATE_ENC | \
     BLE_GATT_CHR_F_NOTIFY_INDICATE_AUTHEN)
#define CHARACTERISTIC(id, handle, properties) \
    {.uuid = &(id).u, .access_cb = on_access, .val_handle = &(handle), .flags = (properties)}

static const struct ble_gatt_chr_def nus_table[] = {
    CHARACTERISTIC(nus_rx, rx, WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP),
    CHARACTERISTIC(nus_tx, tx, NOTIFY),
    {0}};
static const struct ble_gatt_chr_def link_table[] = {
    CHARACTERISTIC(link_status, status, READ | NOTIFY),
    CHARACTERISTIC(link_ranges, ranges, NOTIFY),
    CHARACTERISTIC(link_config, config, WRITE),
    CHARACTERISTIC(link_info, info, READ),
    CHARACTERISTIC(link_scan, scan, NOTIFY),
    {0}};
static const struct ble_gatt_svc_def services[] = {
    {.type = BLE_GATT_SVC_TYPE_PRIMARY, .uuid = &nus_service.u, .characteristics = nus_table},
    {.type = BLE_GATT_SVC_TYPE_PRIMARY, .uuid = &link_service.u, .characteristics = link_table},
    {0}};

static uint8_t chr_of(uint16_t attribute)
{
    return attribute == tx       ? DL_CHR_NUS_TX
           : attribute == status ? DL_CHR_STATUS
           : attribute == ranges ? DL_CHR_RANGES
           : attribute == scan   ? DL_CHR_SCAN
                                 : DL_CHR_NONE;
}

static uint16_t handle_of(dl_chr_t chr)
{
    return chr == DL_CHR_NUS_TX ? tx : chr == DL_CHR_STATUS ? status : chr == DL_CHR_RANGES ? ranges : scan;
}

/* ---- pairing window ------------------------------------------------------------------- */

/* The stack refuses every pairing request at security level 1, while phones that are
 * already paired can still encrypt with their stored key. */
bool ble_open_pairing(void)
{
    if (dl_link_fc_armed(&bridge)) {
        return false;
    }
    pairing_since = now_ms();
    mistakes = 0;
    pairing = true;
    ble_hs_cfg.sm_sec_lvl = 2;
    ask = true;
    return true;
}

void ble_close_pairing(void)
{
    ble_hs_cfg.sm_sec_lvl = 1;
    pairing = false;
}

static int bonds(void)
{
    int n = 0;
    return ble_store_util_count(BLE_STORE_OBJ_TYPE_PEER_SEC, &n) == 0 ? n : 0;
}

/* Host task. */
static void clear_bonds(struct ble_npl_event *event)
{
    (void)event;
    ble_addr_t peers[CONFIG_BT_NIMBLE_MAX_BONDS];
    int n = 0;
    if (ble_store_util_bonded_peers(peers, &n, CONFIG_BT_NIMBLE_MAX_BONDS) == 0) {
        for (int i = 0; i < n; i++) {
            (void)ble_gap_unpair(&peers[i]); /* also ends its connection */
        }
    }
    (void)ble_store_clear();
}

bool ble_clear_bonds(void)
{
    if (dl_link_fc_armed(&bridge) || !synced) {
        return false;
    }
    ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &clear_event);
    return true;
}

/* ---- connection ------------------------------------------------------------------------- */

static int on_gap(struct ble_gap_event *event, void *arg);

void ble_name(char *out, size_t size)
{
    uint8_t mac[6] = {0};
    dl_config_t c;
    (void)esp_read_mac(mac, ESP_MAC_BT);
    dl_link_get_config(&bridge, &c);
    snprintf(out, size, "Dragon-%c-%02X%02X", c.airframe, mac[4], mac[5]);
}

static void advertise(void)
{
    char name[16];
    uint8_t own_address;
    ble_name(name, sizeof(name));
    (void)ble_svc_gap_device_name_set(name);
    const struct ble_hs_adv_fields fields = {.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP,
                                             .uuids128 = &link_service,
                                             .num_uuids128 = 1,
                                             .uuids128_is_complete = 1};
    const struct ble_hs_adv_fields response = {
        .name = (const uint8_t *)name, .name_len = (uint8_t)strlen(name), .name_is_complete = 1};
    const struct ble_gap_adv_params params = {.conn_mode = BLE_GAP_CONN_MODE_UND,
                                              .disc_mode = BLE_GAP_DISC_MODE_GEN,
                                              .itvl_min = BLE_GAP_ADV_ITVL_MS(20),
                                              .itvl_max = BLE_GAP_ADV_ITVL_MS(30)};
    int e = ble_hs_id_infer_auto(0, &own_address);
    if (e == 0) {
        e = ble_gap_adv_set_fields(&fields);
    }
    if (e == 0) {
        e = ble_gap_adv_rsp_set_fields(&response);
    }
    if (e == 0) {
        e = ble_gap_adv_start(own_address, NULL, BLE_HS_FOREVER, &params, on_gap, NULL);
    }
    if (e != 0 && e != BLE_HS_EALREADY) {
        ESP_LOGW(TAG, "cannot advertise (%d), trying again", e);
    }
}

/* Host task: tells the bridge what the phone may get. */
static void tell_bridge(void)
{
    dl_link_phone(&bridge, authorised ? listening : 0);
}

/* Host task. */
static int on_gap(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    struct ble_gap_conn_desc desc;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status != 0) {
            break; /* supervise() starts advertising again */
        }
        listening = 0;
        typing = false;
        payload = 20;
        phy = 1;
        interval = 0;
        connected_ms = now_ms();
        conn = event->connect.conn_handle;
        /* A known phone encrypts on this request, a new one lets its user type the passkey. */
        if (pairing || bonds() > 0) {
            (void)ble_gap_security_initiate(event->connect.conn_handle);
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        authorised = false;
        conn = NOBODY;
        listening = 0;
        tell_bridge();
        advertise();
        break;
    case BLE_GAP_EVENT_ENC_CHANGE:
        authorised = event->enc_change.status == 0 &&
                     ble_gap_conn_find(event->enc_change.conn_handle, &desc) == 0 &&
                     desc.sec_state.encrypted && desc.sec_state.authenticated && desc.sec_state.bonded;
        tell_bridge();
        break;
    case BLE_GAP_EVENT_PASSKEY_ACTION:
        if (event->passkey.params.action == BLE_SM_IOACT_DISP) {
            struct ble_sm_io io = {.action = BLE_SM_IOACT_DISP, .passkey = store_passkey()};
            typing = true;
            (void)ble_sm_inject_io(event->passkey.conn_handle, &io);
        }
        break;
    case BLE_GAP_EVENT_PARING_COMPLETE: /* comes for known phones as well */
        if (typing) {
            typing = false;
            /* Each wrong guess tells an attacker a little about the passkey. */
            if (event->pairing_complete.status == 0 || ++mistakes >= PAIRING_MISTAKES) {
                ble_close_pairing();
            }
        }
        break;
    case BLE_GAP_EVENT_REPEAT_PAIRING:
        /* The phone has forgotten this board: its old key goes, but only if its owner
         * opened the window. */
        if (pairing && ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) == 0) {
            (void)ble_store_util_delete_peer(&desc.peer_id_addr);
            return BLE_GAP_REPEAT_PAIRING_RETRY;
        }
        return BLE_GAP_REPEAT_PAIRING_IGNORE;
    case BLE_GAP_EVENT_SUBSCRIBE: {
        const uint8_t chr = chr_of(event->subscribe.attr_handle);
        listening = event->subscribe.cur_notify ? listening | chr : listening & (uint8_t)~chr;
        tell_bridge();
        break;
    }
    case BLE_GAP_EVENT_MTU:
        payload = event->mtu.value - 3u < MAX_PAYLOAD ? event->mtu.value - 3u : MAX_PAYLOAD;
        break;
    case BLE_GAP_EVENT_PHY_UPDATE_COMPLETE:
        if (event->phy_updated.status == 0) {
            phy = event->phy_updated.tx_phy;
        }
        break;
    default:
        break;
    }
    return 0;
}

/* Asks the phone for the fastest connection that Apple's rules allow: 15 ms, no
 * skipped intervals, 2 s until a silent link counts as lost, 2 Mbit/s, long packets.
 * The phone decides. */
static void tune(uint16_t handle)
{
    const struct ble_gap_upd_params p = {.itvl_min = INTERVAL_15_MS,
                                         .itvl_max = INTERVAL_15_MS,
                                         .latency = 0,
                                         .supervision_timeout = 200};
    (void)ble_gap_update_params(handle, &p);
    (void)ble_gap_set_prefered_le_phy(handle, BLE_GAP_LE_PHY_2M_MASK, BLE_GAP_LE_PHY_2M_MASK,
                                      BLE_GAP_LE_PHY_CODED_ANY);
    (void)ble_gap_set_data_len(handle, 251, 2120);
}

/* Every 100 ms, in the sending task. */
static void supervise(uint32_t now)
{
    static uint32_t known;    /* the connection that the next two belong to */
    static uint32_t tuned_ms;
    static unsigned tunes;
    const uint16_t handle = (uint16_t)conn;
    if (handle == NOBODY) {
        if (synced && !ble_gap_adv_active()) {
            advertise();
        }
        return;
    }
    if (known != connected_ms) {
        known = connected_ms;
        tunes = 0;
    }
    if (!authorised) {
        if (atomic_exchange(&ask, false)) {
            (void)ble_gap_security_initiate(handle);
        }
        /* There is room for one phone: a stranger must not keep ours out. */
        if (now - known > (pairing ? STRANGER_PAIRING_MS : STRANGER_MS)) {
            (void)ble_gap_terminate(handle, BLE_ERR_REM_USER_CONN_TERM);
        }
        return;
    }
    struct ble_gap_conn_desc desc;
    if (ble_gap_conn_find(handle, &desc) == 0) {
        interval = desc.conn_itvl;
    }
    if (tunes == 0 || (tunes < 5 && interval > INTERVAL_15_MS && now - tuned_ms >= 5000)) {
        tunes++;
        tuned_ms = now;
        tune(handle);
    }
}

/* ---- sending ---------------------------------------------------------------------------- */

/* Not more than a few packets wait in the radio, so what is sent is always fresh; the
 * bridge meanwhile keeps the newest of each kind. */
static bool radio_has_room(void)
{
    const unsigned available = ble_hs_hci_get_avail_pkts();
    return available > 0 && radio_packets < available + MAX_WAITING && os_msys_num_free() >= 8;
}

static void transmit(void *arg)
{
    (void)arg;
    static uint8_t buf[MAX_PAYLOAD];
    uint32_t supervised_ms = now_ms();
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
    for (;;) {
        esp_task_wdt_reset();
        if (now_ms() - supervised_ms >= 100) {
            supervised_ms = now_ms();
            supervise(supervised_ms);
        }
        for (int n = 0; n < 8 && authorised && radio_has_room(); n++) {
            size_t size = 0;
            const dl_chr_t chr = dl_link_to_phone(&bridge, now_ms(), buf, payload, &size);
            if (chr == DL_CHR_NONE) {
                break;
            }
            struct os_mbuf *om = ble_hs_mbuf_from_flat(buf, (uint16_t)size);
            if (om == NULL || ble_gatts_notify_custom((uint16_t)conn, handle_of(chr), om) != 0) {
                lost++;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(authorised ? 2 : 20));
    }
}

/* ---- start -------------------------------------------------------------------------------- */

/* Host task: the radio is ready, at the start and after a reset of it. */
static void on_sync(void)
{
    radio_packets = ble_hs_hci_get_avail_pkts();
    if (ble_hs_util_ensure_addr(0) != 0) {
        ESP_LOGE(TAG, "no Bluetooth address");
        return;
    }
    if (store_gatt_number() != GATT_NUMBER) {
        ble_svc_gatt_changed(0x0001, 0xFFFF);
        store_set_gatt_number(GATT_NUMBER);
    }
    synced = true;
    advertise();
}

static void on_reset(int reason)
{
    synced = false;
    ESP_LOGE(TAG, "the Bluetooth radio was reset, reason %d", reason);
}

static void host_task(void *arg)
{
    (void)arg;
    nimble_port_run(); /* returns only when the stack is stopped, which never happens */
    nimble_port_freertos_deinit();
}

void ble_start(void)
{
    ESP_ERROR_CHECK(nimble_port_init());
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr; /* full: the oldest phone goes */
    ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_DISP_ONLY;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 1;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_close_pairing();

    ble_svc_gap_init();
    ble_svc_gatt_init();
    ESP_ERROR_CHECK(ble_gatts_count_cfg(services) == 0 && ble_gatts_add_svcs(services) == 0
                        ? ESP_OK
                        : ESP_FAIL);
    ble_store_config_init();
    ble_npl_event_init(&clear_event, clear_bonds, NULL);
    nimble_port_freertos_init(host_task);
    start_task(transmit, "ble_tx", 4096, PRIO_BLE_TX);
}

void ble_get_state(dl_board_state_t *state)
{
    if (pairing && now_ms() - pairing_since >= PAIRING_MS) {
        ble_close_pairing();
    }
    state->pairing_open = pairing;
    if (conn != NOBODY) {
        state->ble_phy = (uint8_t)phy;
        state->ble_payload = (uint16_t)payload;
        state->ble_interval = (uint16_t)interval;
    }
}

void ble_print(FILE *out)
{
    char name[16];
    ble_name(name, sizeof(name));
    fprintf(out, "  Bluetooth          %s, %d paired phone%s, %lu notifications refused\n", name, bonds(),
            bonds() == 1 ? "" : "s", (unsigned long)lost);
}
