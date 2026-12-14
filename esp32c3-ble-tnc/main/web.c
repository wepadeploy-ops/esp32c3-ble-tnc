// Wi-Fi hotspot + dashboard at http://192.168.4.1
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_http_server.h"
#include "ble_kiss.h"
#include "tnc.h"

extern const char dash_start[] asm("_binary_dashboard_html_start");
extern const char dash_end[]   asm("_binary_dashboard_html_end");

static void wifi_start(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();
    wifi_init_config_t wc = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wc));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));

    wifi_config_t ap = { 0 };
    const char *ssid = tnc_name();
    size_t n = strlen(ssid);
    memcpy(ap.ap.ssid, ssid, n);
    ap.ap.ssid_len = (uint8_t)n;
    ap.ap.channel = 6;
    ap.ap.max_connection = 3;
    if (strlen(cfg.wifi_pass) >= 8) {
        snprintf((char *)ap.ap.password, sizeof ap.ap.password, "%s", cfg.wifi_pass);
        ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
    } else {
        ap.ap.authmode = WIFI_AUTH_OPEN;
    }
    ap.ap.pmf_cfg.required = false;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
    ESP_ERROR_CHECK(esp_wifi_start());
    // Many Super Mini boards have a weak antenna match and drop out at full power;
    // 8.5 dBm is plenty for a phone next to the radio and keeps RF noise down.
    esp_wifi_set_max_tx_power(34);
}

// ---------------------------------------------------------------- helpers
static void url_decode(char *s)
{
    char *o = s;
    for (; *s; s++) {
        if (*s == '+') *o++ = ' ';
        else if (*s == '%' && isxdigit((unsigned char)s[1]) && isxdigit((unsigned char)s[2])) {
            char hex[3] = { s[1], s[2], 0 };
            *o++ = (char)strtol(hex, NULL, 16);
            s += 2;
        } else *o++ = *s;
    }
    *o = 0;
}

static bool form_get(const char *body, const char *key, char *out, size_t outsz)
{
    if (httpd_query_key_value(body, key, out, outsz) != ESP_OK) return false;
    url_decode(out);
    return true;
}

static int read_body(httpd_req_t *req, char *buf, int max)
{
    int total = req->content_len;
    if (total >= max) return -1;
    int got = 0;
    while (got < total) {
        int r = httpd_req_recv(req, buf + got, (size_t)(total - got));
        if (r <= 0) return -1;
        got += r;
    }
    buf[got] = 0;
    return got;
}

static void json_str(char *out, size_t max, const char *s)
{
    size_t o = 0;
    for (; *s && o < max - 3; s++) {
        if (*s == '"' || *s == '\\') { out[o++] = '\\'; out[o++] = *s; }
        else if ((unsigned char)*s >= 32) out[o++] = *s;
    }
    out[o] = 0;
}

static esp_err_t send_msg(httpd_req_t *req, bool ok, const char *msg)
{
    char b[200], m[160];
    json_str(m, sizeof m, msg);
    snprintf(b, sizeof b, "{\"ok\":%s,\"msg\":\"%s\"}", ok ? "true" : "false", m);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, b);
}

// ---------------------------------------------------------------- handlers
static esp_err_t h_index(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req, dash_start, dash_end - dash_start - 1);   // embedded text ends with a NUL
}

static esp_err_t h_status(httpd_req_t *req)
{
    const int max = 6144;
    char *b = malloc((size_t)max);
    if (!b) return httpd_resp_send_500(req);
    char name[64], call[24];
    json_str(name, sizeof name, tnc_name());
    json_str(call, sizeof call, cfg.call);
    int mn = lvl_min, mx = lvl_max, dc = lvl_dc;
    ble_kiss_stats_t bs;
    ble_kiss_get_stats(&bs);
    if (mx < mn) mx = mn;
    int o = snprintf(b, (size_t)max,
        "{\"fw\":\"%s\",\"name\":\"%s\",\"autoname\":%s,\"call\":\"%s\",\"up\":%lld,"
        "\"app\":%s,\"dcd\":%s,\"tx\":%s,\"lvl\":%d,\"clip\":%s,"
        "\"bias_mv\":%d,\"min_mv\":%d,\"max_mv\":%d,\"pp_mv\":%d,\"rate\":%lu.%03lu,"
        "\"rx\":%lu,\"txn\":%lu,"
        "\"ble\":{\"link\":%s,\"sub\":%s,\"enc\":%s,\"mtu\":%u,\"sent\":%lu,\"err\":%lu,\"rc\":%d,\"inb\":%lu,\"inf\":%lu},"
        "\"set\":{\"txlevel\":%d,\"txdelay\":%d,\"persist\":%d,\"slottime\":%d,\"txtail\":%d},\"pk\":",
        FW_VERSION, name, cfg.name[0] ? "false" : "true", call, (long long)(esp_timer_get_time() / 1000000),
        ble_kiss_connected() ? "true" : "false", dcd_now ? "true" : "false", tx_active ? "true" : "false",
        (mx - mn) * 100 / 4095, lvl_clip ? "true" : "false",
        tnc_raw_to_mv(dc), tnc_raw_to_mv(mn), tnc_raw_to_mv(mx), tnc_raw_to_mv(mx) - tnc_raw_to_mv(mn),
        (unsigned long)(adc_rate_mhz / 1000), (unsigned long)(adc_rate_mhz % 1000),
        (unsigned long)frames_rx, (unsigned long)frames_tx,
        bs.link ? "true" : "false", bs.subscribed ? "true" : "false", bs.encrypted ? "true" : "false", bs.mtu,
        (unsigned long)bs.sent, (unsigned long)bs.errors, bs.last_rc, (unsigned long)bs.bytes_from_app, (unsigned long)bs.frames_from_app,
        cfg.txlevel, cfg.txdelay, cfg.persist, cfg.slottime, cfg.txtail);
    o += tnc_packets_json(b + o, max - o - 4);
    o += snprintf(b + o, (size_t)(max - o), "}");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t r = httpd_resp_send(req, b, o);
    free(b);
    return r;
}

static int num_in(const char *body, const char *key, int lo, int hi, int cur, bool *bad)
{
    char v[16];
    if (!form_get(body, key, v, sizeof v) || !v[0]) return cur;
    char *end;
    long n = strtol(v, &end, 10);
    if (*end || n < lo || n > hi) { *bad = true; return cur; }
    return (int)n;
}

static esp_err_t h_settings(httpd_req_t *req)
{
    char body[512], v[64];
    if (read_body(req, body, sizeof body) < 0) return send_msg(req, false, "Request too long.");
    bool bad = false;
    settings_t n = cfg;
    n.txlevel = (uint8_t)num_in(body, "txlevel", 0, 100, n.txlevel, &bad);
    n.txdelay = (uint8_t)num_in(body, "txdelay", 1, 255, n.txdelay, &bad);
    n.persist = (uint8_t)num_in(body, "persist", 0, 255, n.persist, &bad);
    n.slottime = (uint8_t)num_in(body, "slottime", 0, 255, n.slottime, &bad);
    n.txtail = (uint8_t)num_in(body, "txtail", 0, 255, n.txtail, &bad);
    if (bad) return send_msg(req, false, "A number is out of range.");

    if (form_get(body, "call", v, sizeof v) && v[0]) {
        for (char *p = v; *p; p++) *p = (char)toupper((unsigned char)*p);
        if (!tnc_valid_call(v)) return send_msg(req, false, "Callsign looks wrong (e.g. N0CALL or N0CALL-7).");
        strlcpy(n.call, v, sizeof n.call);
    }
    bool name_changed = false;
    if (form_get(body, "name", v, sizeof v)) {
        // trim spaces at the ends
        char *p = v; while (*p == ' ') p++;
        for (int k = (int)strlen(p) - 1; k >= 0 && p[k] == ' '; k--) p[k] = 0;
        if (!tnc_valid_name(p)) return send_msg(req, false, "Name: letters, digits, - _ and spaces only, up to 20.");
        if (strcmp(p, n.name) != 0) { strlcpy(n.name, p, sizeof n.name); name_changed = true; }
    }
    bool pass_changed = false;
    if (form_get(body, "wifipass", v, sizeof v) && v[0]) {
        size_t L = strlen(v);
        if (L < 8 || L > 23) return send_msg(req, false, "Wi-Fi password must be 8-23 characters.");
        if (strcmp(v, n.wifi_pass) != 0) { strlcpy(n.wifi_pass, v, sizeof n.wifi_pass); pass_changed = true; }
    }
    cfg = n;
    bool saved = settings_save();
    if (name_changed) tnc_apply_name();
    const char *msg = !saved ? "Applied, but saving to flash failed."
                    : (name_changed || pass_changed) ? "Saved. Bluetooth uses the new name now; the Wi-Fi name and password change after a restart."
                    : "Saved.";
    return send_msg(req, saved, msg);
}

static void restart_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(800));
    esp_restart();
}

static esp_err_t h_action(httpd_req_t *req)
{
    char body[128], what[16], v[8];
    if (read_body(req, body, sizeof body) < 0 || !form_get(body, "do", what, sizeof what))
        return send_msg(req, false, "Bad request.");
    if (!strcmp(what, "tone")) {
        char mode = 'a';
        if (form_get(body, "mode", v, sizeof v) && (v[0] == 'm' || v[0] == 's' || v[0] == 'a')) mode = v[0];
        int sec = 5;
        if (form_get(body, "sec", v, sizeof v)) sec = atoi(v);
        if (sec < 1) sec = 1;
        if (sec > 10) sec = 10;
        if (tx_active) return send_msg(req, false, "Already transmitting.");
        tnc_queue_tone(mode, sec);
        return send_msg(req, true, "Transmitting test tone.");
    }
    if (!strcmp(what, "beacon")) {
        if (!tnc_beacon()) return send_msg(req, false, "Set and save your callsign first.");
        return send_msg(req, true, "Beacon queued.");
    }
    if (!strcmp(what, "reboot")) {
        send_msg(req, true, "Restarting. Reconnect to the Wi-Fi in a few seconds.");
        xTaskCreate(restart_task, "rst", 2048, NULL, 5, NULL);
        return ESP_OK;
    }
    if (!strcmp(what, "forget")) {
        ble_kiss_forget_all();
        return send_msg(req, true, "Pairings deleted. Also remove the TNC in the phone's Bluetooth settings, then pair again.");
    }
    if (!strcmp(what, "wifioff")) {
        cfg.wifi_on = 0;
        settings_save();
        send_msg(req, true, "Wi-Fi turning off. Hold BOOT for 2 s to turn it back on.");
        xTaskCreate(restart_task, "rst", 2048, NULL, 5, NULL);
        return ESP_OK;
    }
    return send_msg(req, false, "Unknown action.");
}

void web_start(void)
{
    wifi_start();
    httpd_handle_t srv = NULL;
    httpd_config_t c = HTTPD_DEFAULT_CONFIG();
    c.stack_size = 8192;
    c.lru_purge_enable = true;
    c.max_open_sockets = 4;
    if (httpd_start(&srv, &c) != ESP_OK) { printf("web: server failed to start\n"); return; }
    const httpd_uri_t u[] = {
        { .uri = "/", .method = HTTP_GET, .handler = h_index },
        { .uri = "/api/status", .method = HTTP_GET, .handler = h_status },
        { .uri = "/api/settings", .method = HTTP_POST, .handler = h_settings },
        { .uri = "/api/action", .method = HTTP_POST, .handler = h_action },
    };
    for (size_t i = 0; i < sizeof u / sizeof u[0]; i++) httpd_register_uri_handler(srv, &u[i]);
}
