#include "ble_kiss.h"
#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "host/ble_store.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "modem.h"

void ble_store_config_init(void);

#define FEND  0xC0
#define FESC  0xDB
#define TFEND 0xDC
#define TFESC 0xDD

// 00000001-ba2a-46c9-ae49-01b0961f68bb (service), ...02 (phone -> TNC, write), ...03 (TNC -> phone, notify)
static const ble_uuid128_t svc_uuid = BLE_UUID128_INIT(0xbb, 0x68, 0x1f, 0x96, 0xb0, 0x01, 0x49, 0xae, 0xc9, 0x46, 0x2a, 0xba, 0x01, 0x00, 0x00, 0x00);
static const ble_uuid128_t tx_uuid  = BLE_UUID128_INIT(0xbb, 0x68, 0x1f, 0x96, 0xb0, 0x01, 0x49, 0xae, 0xc9, 0x46, 0x2a, 0xba, 0x02, 0x00, 0x00, 0x00);
static const ble_uuid128_t rx_uuid  = BLE_UUID128_INIT(0xbb, 0x68, 0x1f, 0x96, 0xb0, 0x01, 0x49, 0xae, 0xc9, 0x46, 0x2a, 0xba, 0x03, 0x00, 0x00, 0x00);

static uint16_t rx_handle;
static volatile uint16_t conn_handle = BLE_HS_CONN_HANDLE_NONE;
static volatile bool subscribed;
static volatile uint16_t mtu = 23;
static uint8_t own_addr_type;
static kiss_frame_cb_t frame_cb;
static char name[32];
static SemaphoreHandle_t send_lock;
static volatile bool synced;
static volatile bool encrypted;
static volatile uint32_t st_sent, st_errors, st_from_app, st_kiss_in;
static volatile int st_last_rc;

// ---------------------------------------------------------------- KISS decoder (phone -> TNC)
static uint8_t kbuf[AX25_MAX_FRAME + 1];
static int klen;
static bool kesc, kin;

static void kiss_rx_bytes(const uint8_t *p, int n)
{
    for (int i = 0; i < n; i++) {
        uint8_t c = p[i];
        if (c == FEND) {
            if (kin && klen > 0) {
                st_kiss_in++;
                if (frame_cb) frame_cb(kbuf[0], kbuf + 1, klen - 1);
            }
            kin = true;
            klen = 0;
            kesc = false;
            continue;
        }
        if (!kin) continue;
        if (kesc) {
            c = (c == TFEND) ? FEND : (c == TFESC) ? FESC : c;
            kesc = false;
        } else if (c == FESC) {
            kesc = true;
            continue;
        }
        if (klen < (int)sizeof kbuf) kbuf[klen++] = c;
        else kin = false;   // too long: drop until the next FEND
    }
}

// ---------------------------------------------------------------- GATT
static int chr_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        static uint8_t buf[600];
        uint16_t n = 0;
        if (ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof buf, &n) != 0) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        st_from_app += n;
        kiss_rx_bytes(buf, n);
        return 0;
    }
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) return 0;
    return BLE_ATT_ERR_UNLIKELY;
}

static const struct ble_gatt_svc_def svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            { .uuid = &tx_uuid.u, .access_cb = chr_access, .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP },
            { .uuid = &rx_uuid.u, .access_cb = chr_access, .flags = BLE_GATT_CHR_F_NOTIFY | BLE_GATT_CHR_F_READ, .val_handle = &rx_handle },
            { 0 },
        },
    },
    { 0 },
};

// ---------------------------------------------------------------- GAP
static int gap_event(struct ble_gap_event *ev, void *arg);

static void advertise(void)
{
    struct ble_hs_adv_fields f = { 0 };
    f.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    f.uuids128 = (ble_uuid128_t *)&svc_uuid;
    f.num_uuids128 = 1;
    f.uuids128_is_complete = 1;
    int rc = ble_gap_adv_set_fields(&f);
    if (rc) printf("ble: adv fields error %d\n", rc);

    struct ble_hs_adv_fields r = { 0 };
    r.name = (uint8_t *)name;
    r.name_len = (uint8_t)strlen(name);
    r.name_is_complete = 1;
    rc = ble_gap_adv_rsp_set_fields(&r);
    if (rc) printf("ble: scan response error %d\n", rc);

    struct ble_gap_adv_params p = { 0 };
    p.conn_mode = BLE_GAP_CONN_MODE_UND;
    p.disc_mode = BLE_GAP_DISC_MODE_GEN;
    p.itvl_min = BLE_GAP_ADV_ITVL_MS(100);
    p.itvl_max = BLE_GAP_ADV_ITVL_MS(150);
    rc = ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER, &p, gap_event, NULL);
    if (rc && rc != BLE_HS_EALREADY) printf("ble: advertise error %d\n", rc);
}

static int gap_event(struct ble_gap_event *ev, void *arg)
{
    switch (ev->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (ev->connect.status == 0) {
            conn_handle = ev->connect.conn_handle;
            mtu = 23;
            subscribed = false;
            encrypted = false;
            printf("ble: phone connected\n");
        } else {
            advertise();
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        conn_handle = BLE_HS_CONN_HANDLE_NONE;
        subscribed = false;
        encrypted = false;
        kin = false;
        printf("ble: phone disconnected (reason 0x%x)\n", ev->disconnect.reason);
        advertise();
        break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (ev->subscribe.attr_handle == rx_handle) {
            subscribed = ev->subscribe.cur_notify || ev->subscribe.cur_indicate;
            printf("ble: app %s\n", subscribed ? "ready (notifications on)" : "stopped notifications");
        } else {
            printf("ble: subscribe on handle %d (rx is %d)\n", ev->subscribe.attr_handle, rx_handle);
        }
        break;
    case BLE_GAP_EVENT_MTU:
        mtu = ev->mtu.value;
        printf("ble: MTU %d\n", mtu);
        break;
    case BLE_GAP_EVENT_ENC_CHANGE:
        encrypted = (ev->enc_change.status == 0);
        printf("ble: pairing %s (status %d)\n", encrypted ? "done, link encrypted" : "failed", ev->enc_change.status);
        break;
    case BLE_GAP_EVENT_REPEAT_PAIRING: {
        // the phone forgot us but we still have its old keys: drop them and pair again
        struct ble_gap_conn_desc d;
        if (ble_gap_conn_find(ev->repeat_pairing.conn_handle, &d) == 0) ble_store_util_delete_peer(&d.peer_id_addr);
        printf("ble: phone paired again, old pairing replaced\n");
        return BLE_GAP_REPEAT_PAIRING_RETRY;
    }
    case BLE_GAP_EVENT_ADV_COMPLETE:
        advertise();
        break;
    default:
        break;
    }
    return 0;
}

static void on_sync(void)
{
    ble_hs_util_ensure_addr(0);
    ble_hs_id_infer_auto(0, &own_addr_type);
    advertise();
    synced = true;
    printf("ble: advertising as \"%s\"\n", name);
}

static void on_reset(int reason)
{
    printf("ble: host reset, reason %d\n", reason);
}

static void host_task(void *arg)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void ble_kiss_init(const char *device_name, kiss_frame_cb_t cb)
{
    frame_cb = cb;
    snprintf(name, sizeof name, "%s", device_name);
    send_lock = xSemaphoreCreateMutex();

    ESP_ERROR_CHECK(nimble_port_init());
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;
    // Accept "Just Works" pairing (no PIN). Some apps, e.g. APRSdroid, expect the TNC
    // to be paired in the phone's Bluetooth settings first.
    ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_NO_IO;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    ble_store_config_init();
    ble_svc_gap_init();
    ble_svc_gatt_init();
    ESP_ERROR_CHECK(ble_gatts_count_cfg(svcs));
    ESP_ERROR_CHECK(ble_gatts_add_svcs(svcs));
    ble_svc_gap_device_name_set(name);
    ble_att_set_preferred_mtu(517);
    nimble_port_freertos_init(host_task);
}

void ble_kiss_set_name(const char *device_name)
{
    snprintf(name, sizeof name, "%s", device_name);
    ble_svc_gap_device_name_set(name);
    if (synced && conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        ble_gap_adv_stop();
        advertise();
    }
    printf("ble: name is now \"%s\"\n", name);
}

bool ble_kiss_connected(void)
{
    return conn_handle != BLE_HS_CONN_HANDLE_NONE;
}

void ble_kiss_get_stats(ble_kiss_stats_t *s)
{
    s->link = conn_handle != BLE_HS_CONN_HANDLE_NONE;
    s->subscribed = subscribed;
    s->encrypted = encrypted;
    s->mtu = mtu;
    s->sent = st_sent;
    s->errors = st_errors;
    s->last_rc = st_last_rc;
    s->bytes_from_app = st_from_app;
    s->frames_from_app = st_kiss_in;
}

void ble_kiss_forget_all(void)
{
    ble_store_clear();
    printf("ble: all pairings deleted\n");
}

static void notify_chunk(const uint8_t *p, int n)
{
    for (int tries = 0; tries < 100; tries++) {
        if (conn_handle == BLE_HS_CONN_HANDLE_NONE) return;
        struct os_mbuf *om = ble_hs_mbuf_from_flat(p, (uint16_t)n);
        if (!om) { vTaskDelay(pdMS_TO_TICKS(5)); continue; }
        int rc = ble_gatts_notify_custom(conn_handle, rx_handle, om);   // consumes om
        if (rc == 0) return;
        st_last_rc = rc;
        if (rc != BLE_HS_ENOMEM && rc != BLE_HS_EBUSY) { st_errors++; printf("ble: notify failed, rc %d\n", rc); return; }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    st_errors++;
    printf("ble: notify gave up (out of buffers)\n");
}

void ble_kiss_send_frame(const uint8_t *ax25, int len)
{
    if (!ble_kiss_connected()) return;
    static uint8_t out[2 * AX25_MAX_FRAME + 4];
    xSemaphoreTake(send_lock, portMAX_DELAY);
    int n = 0;
    out[n++] = FEND;
    out[n++] = 0x00;                  // port 0, data frame
    for (int i = 0; i < len; i++) {
        uint8_t c = ax25[i];
        if (c == FEND) { out[n++] = FESC; out[n++] = TFEND; }
        else if (c == FESC) { out[n++] = FESC; out[n++] = TFESC; }
        else out[n++] = c;
    }
    out[n++] = FEND;
    int chunk = (mtu > 3 ? mtu : 23) - 3;
    for (int off = 0; off < n; off += chunk)
        notify_chunk(out + off, (n - off) < chunk ? (n - off) : chunk);
    st_sent++;
    xSemaphoreGive(send_lock);
}
