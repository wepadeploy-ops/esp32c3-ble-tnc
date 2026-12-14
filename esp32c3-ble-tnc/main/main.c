// ESP32-C3 Super Mini BLE KISS TNC
//   GPIO3  RX audio in (ADC1 channel 3, biased to about 1.16 V)
//   GPIO5  TX audio out (sigma-delta, filtered by R7/R8/C3)
//   GPIO10 PTT (high = transmit; drives PC817 or transistor)
//   GPIO7  DCD LED (optional), GPIO8 onboard LED (status, active low)
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_random.h"
#include "esp_mac.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "driver/gpio.h"
#include "driver/sdm.h"
#include "driver/gptimer.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_adc/adc_continuous.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "freertos/semphr.h"
#include "modem.h"
#include "ble_kiss.h"
#include "tnc.h"

#define PIN_SDM   5
#define PIN_PTT   10
#define PIN_DCD   7
#define PIN_LED   8
#define PIN_BOOT  9
#define ADC_CH    ADC_CHANNEL_3
#define ADC_FS    (RX_FS * 2)
#define MAX_TX_SECONDS 10

// ---------------------------------------------------------------- settings
typedef struct {          // layout used by v1.0 / v1.1, migrated on load
    uint32_t version;
    uint8_t txlevel, txdelay, persist, slottime, txtail;
    char call[10];
} settings_v1_t;

#define SETTINGS_VERSION 2
settings_t cfg;
static const settings_t defaults = { SETTINGS_VERSION, 50, 30, 63, 10, 3, "NOCALL", "", "aprs-tnc", 1 };

static void settings_load(void)
{
    cfg = defaults;
    nvs_handle_t h;
    if (nvs_open("tnc", NVS_READONLY, &h) == ESP_OK) {
        union { settings_t v2; settings_v1_t v1; } t;
        size_t sz = sizeof t;
        if (nvs_get_blob(h, "cfg", &t, &sz) == ESP_OK) {
            if (sz == sizeof(settings_t) && t.v2.version == SETTINGS_VERSION) {
                cfg = t.v2;
            } else if (sz == sizeof(settings_v1_t) && t.v1.version == 1) {
                cfg.txlevel = t.v1.txlevel; cfg.txdelay = t.v1.txdelay; cfg.persist = t.v1.persist;
                cfg.slottime = t.v1.slottime; cfg.txtail = t.v1.txtail;
                memcpy(cfg.call, t.v1.call, sizeof cfg.call);
            }
        }
        nvs_close(h);
    }
    cfg.call[sizeof cfg.call - 1] = 0;
    cfg.name[sizeof cfg.name - 1] = 0;
    cfg.wifi_pass[sizeof cfg.wifi_pass - 1] = 0;
}

static char auto_name[24];

const char *tnc_name(void)
{
    return cfg.name[0] ? cfg.name : auto_name;
}

bool tnc_valid_name(const char *s)
{
    int n = 0;
    for (; *s; s++, n++)
        if (!isalnum((unsigned char)*s) && *s != '-' && *s != '_' && *s != ' ') return false;
    return n <= 20;   // 0 = automatic
}

void tnc_apply_name(void)
{
    ble_kiss_set_name(tnc_name());
}

bool settings_save(void)
{
    nvs_handle_t h;
    if (nvs_open("tnc", NVS_READWRITE, &h) != ESP_OK) return false;
    bool ok = nvs_set_blob(h, "cfg", &cfg, sizeof cfg) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    return ok;
}

// ---------------------------------------------------------------- shared state
typedef struct { uint16_t len; uint8_t data[AX25_MAX_FRAME]; } frame_t;

static QueueHandle_t rx_q, tx_q;
static demod_t demod;
volatile bool tx_active;
static volatile bool monitor = true;
volatile uint32_t frames_rx, frames_tx;
volatile int lvl_min = 4095, lvl_max = 0, lvl_clip, lvl_dc = 2048;   // last 0.5 s of raw ADC readings
volatile uint32_t adc_rate_mhz;                                       // measured demod rate, milli-Hz
volatile bool dcd_now;
static adc_cali_handle_t cali;

int tnc_raw_to_mv(int raw)
{
    int mv = 0;
    if (cali && adc_cali_raw_to_voltage(cali, raw, &mv) == ESP_OK) return mv;
    return raw * 2500 / 4095;   // rough fallback
}

// ---------------------------------------------------------------- packet log for the dashboard
typedef struct { uint32_t id; int64_t t; char dir; char text[200]; } pktlog_t;
#define PKTLOG_N 15
static pktlog_t pktlog[PKTLOG_N];
static uint32_t pktlog_next = 1;
static SemaphoreHandle_t pktlog_lock;

static void log_packet(char dir, const char *text)
{
    xSemaphoreTake(pktlog_lock, portMAX_DELAY);
    pktlog_t *p = &pktlog[pktlog_next % PKTLOG_N];
    p->id = pktlog_next++;
    p->t = esp_timer_get_time();
    p->dir = dir;
    snprintf(p->text, sizeof p->text, "%s", text);
    xSemaphoreGive(pktlog_lock);
}

int tnc_packets_json(char *out, int max)
{
    int o = 0;
    int64_t now = esp_timer_get_time();
    o += snprintf(out + o, (size_t)(max - o), "[");
    xSemaphoreTake(pktlog_lock, portMAX_DELAY);
    bool first = true;
    for (uint32_t id = pktlog_next - 1; id >= 1 && id + PKTLOG_N >= pktlog_next && o < max - 300; id--) {
        pktlog_t *p = &pktlog[id % PKTLOG_N];
        if (p->id != id) break;
        o += snprintf(out + o, (size_t)(max - o), "%s{\"id\":%lu,\"age\":%lld,\"d\":\"%c\",\"s\":\"",
                      first ? "" : ",", (unsigned long)p->id, (long long)((now - p->t) / 1000000), p->dir);
        first = false;
        for (const char *c = p->text; *c && o < max - 10; c++) {
            if (*c == '"' || *c == '\\') { out[o++] = '\\'; out[o++] = *c; }
            else if ((unsigned char)*c < 32) out[o++] = ' ';
            else out[o++] = *c;
        }
        o += snprintf(out + o, (size_t)(max - o), "\"}");
        if (id == 1) break;
    }
    xSemaphoreGive(pktlog_lock);
    o += snprintf(out + o, (size_t)(max - o), "]");
    return o;
}

// ---------------------------------------------------------------- receive
static void on_frame(const uint8_t *f, int len, void *ctx)
{
    static frame_t fr;
    fr.len = (uint16_t)len;
    memcpy(fr.data, f, (size_t)len);
    xQueueSend(rx_q, &fr, 0);
}

static void adc_task(void *arg)
{
    adc_continuous_handle_t h;
    adc_continuous_handle_cfg_t hc = { .max_store_buf_size = 4096, .conv_frame_size = 1056 };
    ESP_ERROR_CHECK(adc_continuous_new_handle(&hc, &h));
    adc_digi_pattern_config_t pat = {
        .atten = ADC_ATTEN_DB_12, .channel = ADC_CH, .unit = ADC_UNIT_1, .bit_width = SOC_ADC_DIGI_MAX_BITWIDTH,
    };
    adc_continuous_config_t c = {
        .pattern_num = 1, .adc_pattern = &pat, .sample_freq_hz = ADC_FS,
        .conv_mode = ADC_CONV_SINGLE_UNIT_1, .format = ADC_DIGI_OUTPUT_FORMAT_TYPE2,
    };
    ESP_ERROR_CHECK(adc_continuous_config(h, &c));
    ESP_ERROR_CHECK(adc_continuous_start(h));
    adc_cali_curve_fitting_config_t cc = { .unit_id = ADC_UNIT_1, .chan = ADC_CH, .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT };
    if (adc_cali_create_scheme_curve_fitting(&cc, &cali) != ESP_OK) cali = NULL;

    static uint8_t raw[1056];
    static int16_t out[300];
    int32_t dc_q8 = 2048 << 8;
    int pair = 0, acc = 0;
    int wmin = 4095, wmax = 0, wclip = 0, wcount = 0;
    uint64_t count = 0;
    int64_t t0 = 0;
    int64_t start = esp_timer_get_time();

    for (;;) {
        uint32_t n = 0;
        if (adc_continuous_read(h, raw, sizeof raw, &n, 1000) != ESP_OK) continue;
        int no = 0;
        for (uint32_t i = 0; i + 4 <= n; i += 4) {
            adc_digi_output_data_t *r = (adc_digi_output_data_t *)&raw[i];
            if (r->type2.unit != 0 || r->type2.channel != ADC_CH) continue;
            int v = r->type2.data;
            if (v < wmin) wmin = v;
            if (v > wmax) wmax = v;
            if (v <= 8 || v >= 4087) wclip = 1;
            acc += v;
            if (++pair == 2) {
                pair = 0;
                int32_t s2 = acc << 7;           // (acc/2) in Q8
                acc = 0;
                dc_q8 += (s2 - dc_q8) >> 6;
                int32_t o = (s2 - dc_q8) >> 8;
                out[no++] = (int16_t)o;
            }
        }
        count += (uint64_t)no;
        if (!tx_active && no) demod_process(&demod, out, no);

        // level window for the console meter
        wcount += no;
        if (wcount >= RX_FS / 2) {
            lvl_min = wmin; lvl_max = wmax; lvl_clip = wclip; lvl_dc = dc_q8 >> 8;
            wmin = 4095; wmax = 0; wclip = 0; wcount = 0;
        }
        // measure the real sample rate and correct the bit clock (after a 2 s warm-up)
        int64_t now = esp_timer_get_time();
        if (t0 == 0 && now - start > 2000000) { t0 = now; count = 0; }
        else if (t0 && now - t0 > 3000000) {
            adc_rate_mhz = (uint32_t)(count * 1000000000ULL / (uint64_t)(now - t0));
            demod_set_rate(&demod, adc_rate_mhz);
        }
        bool d = !tx_active && demod_dcd(&demod);
        if (d != dcd_now) { dcd_now = d; gpio_set_level(PIN_DCD, d); }
    }
}

// TNC2 text, e.g. N0CALL-7>APZ001,WIDE1-1*:!1234.56N/...
static void ax25_to_text(const uint8_t *f, int len, char *out, int outsz)
{
    int na = 0;
    while (na < 10 && (na + 1) * 7 <= len) { na++; if (f[na * 7 - 1] & 1) break; }
    if (na < 2) { snprintf(out, (size_t)outsz, "(%d byte frame)", len); return; }
    int o = 0;
    for (int a = 0; a < na; a++) {
        int idx = (a == 0) ? 1 : (a == 1) ? 0 : a;   // source first, then destination, then path
        const uint8_t *p = f + idx * 7;
        if (a == 1) o += snprintf(out + o, (size_t)(outsz - o), ">");
        else if (a > 1) o += snprintf(out + o, (size_t)(outsz - o), ",");
        for (int i = 0; i < 6; i++) { char ch = (char)(p[i] >> 1); if (ch != ' ' && o < outsz - 1) out[o++] = ch; }
        int ssid = (p[6] >> 1) & 0x0F;
        if (ssid) o += snprintf(out + o, (size_t)(outsz - o), "-%d", ssid);
        if (a > 1 && (p[6] & 0x80)) o += snprintf(out + o, (size_t)(outsz - o), "*");
        if (o >= outsz - 1) break;
    }
    int i = na * 7;
    if (i + 2 <= len && f[i] == 0x03 && f[i + 1] == 0xF0) {
        if (o < outsz - 1) out[o++] = ':';
        for (i += 2; i < len && o < outsz - 1; i++) out[o++] = isprint(f[i]) ? (char)f[i] : '.';
    } else if (o < outsz - 1) {
        o += snprintf(out + o, (size_t)(outsz - o), " (not UI)");
    }
    out[o < outsz ? o : outsz - 1] = 0;
}

// Status LED (GPIO8, active low):
//   slow blink = waiting for an app, steady = app connected,
//   quick flicker = packet received, fast blink = transmitting
static volatile bool led_flash;

static void led_task(void *arg)
{
    uint32_t t = 0;
    int flash = 0;
    for (;;) {
        if (led_flash) { led_flash = false; flash = 4; }
        bool conn = ble_kiss_connected();
        bool on;
        if (tx_active) on = (t % 6) < 3;                  // 120 ms period
        else if (flash > 0) { flash--; on = !conn; }      // 80 ms inverted
        else if (conn) on = true;
        else on = (t % 100) < 5;                          // 100 ms flash every 2 s
        gpio_set_level(PIN_LED, on ? 0 : 1);
        // hold BOOT for 2 s: turn Wi-Fi on/off and restart
        static int held;
        if (gpio_get_level(PIN_BOOT) == 0) {
            if (++held == 100) {
                cfg.wifi_on = !cfg.wifi_on;
                settings_save();
                printf("\nBOOT held: Wi-Fi %s, restarting\n", cfg.wifi_on ? "on" : "off");
                for (int i = 0; i < 10; i++) { gpio_set_level(PIN_LED, i & 1); vTaskDelay(pdMS_TO_TICKS(60)); }
                esp_restart();
            }
        } else {
            held = 0;
        }
        t++;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static void rx_out_task(void *arg)
{
    static frame_t fr;
    static char text[500];
    for (;;) {
        if (xQueueReceive(rx_q, &fr, portMAX_DELAY) == pdTRUE) {
            frames_rx++;
            led_flash = true;
            ble_kiss_send_frame(fr.data, fr.len);
            ax25_to_text(fr.data, fr.len, text, sizeof text);
            log_packet('R', text);
            if (monitor) printf("RX %s\n", text);
        }
    }
}

// ---------------------------------------------------------------- transmit
static sdm_channel_handle_t sdm;
static gptimer_handle_t txtimer;
static mod_t mod;
static TaskHandle_t tx_task_h;
static DRAM_ATTR uint8_t txbits[2048];

static bool IRAM_ATTR on_tx_tick(gptimer_handle_t t, const gptimer_alarm_event_data_t *e, void *ctx)
{
    int8_t s = mod_next(&mod);
    sdm_channel_set_pulse_density(sdm, s);
    if (mod.done) {
        BaseType_t hp = pdFALSE;
        gptimer_stop(t);
        vTaskNotifyGiveFromISR(tx_task_h, &hp);
        return hp == pdTRUE;
    }
    return false;
}

static void tx_hw_init(void)
{
    sdm_config_t sc = { .clk_src = SDM_CLK_SRC_DEFAULT, .gpio_num = PIN_SDM, .sample_rate_hz = 5 * 1000 * 1000 };
    ESP_ERROR_CHECK(sdm_new_channel(&sc, &sdm));
    ESP_ERROR_CHECK(sdm_channel_enable(sdm));
    sdm_channel_set_pulse_density(sdm, 0);

    gptimer_config_t tc = { .clk_src = GPTIMER_CLK_SRC_DEFAULT, .direction = GPTIMER_COUNT_UP, .resolution_hz = 40 * 1000 * 1000 };
    ESP_ERROR_CHECK(gptimer_new_timer(&tc, &txtimer));
    gptimer_event_callbacks_t cb = { .on_alarm = on_tx_tick };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(txtimer, &cb, NULL));
    gptimer_alarm_config_t ac = { .alarm_count = (40 * 1000 * 1000 + TX_FS / 2) / TX_FS, .reload_count = 0, .flags.auto_reload_on_alarm = true };
    ESP_ERROR_CHECK(gptimer_set_alarm_action(txtimer, &ac));
    ESP_ERROR_CHECK(gptimer_enable(txtimer));
}

// Key the radio and send a prepared bit stream. Runs in the tx task only.
static void transmit_bits(int nbits)
{
    if (nbits <= 0) return;
    if (nbits > MAX_TX_SECONDS * 1200) { printf("tx: refused, longer than %d s\n", MAX_TX_SECONDS); return; }
    tx_active = true;
    gpio_set_level(PIN_PTT, 1);
    ulTaskNotifyTake(pdTRUE, 0);
    mod_start(&mod, txbits, nbits, cfg.txlevel * 127 / 100);
    gptimer_set_raw_count(txtimer, 0);
    gptimer_start(txtimer);
    uint32_t ms = (uint32_t)nbits * 1000 / 1200 + 1000;
    if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(ms)) == 0) {
        gptimer_stop(txtimer);
        printf("tx: timeout, PTT released\n");
    }
    sdm_channel_set_pulse_density(sdm, 0);
    gpio_set_level(PIN_PTT, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    tx_active = false;
}

typedef enum { TXJOB_FRAME, TXJOB_TONE } txjob_kind_t;
typedef struct { txjob_kind_t kind; char tone; uint16_t seconds; frame_t fr; } txjob_t;

static void tx_task(void *arg)
{
    static txjob_t job;
    static char text[500];
    for (;;) {
        if (xQueueReceive(tx_q, &job, portMAX_DELAY) != pdTRUE) continue;
        if (job.kind == TXJOB_TONE) {
            int n = tone_build(txbits, sizeof txbits, job.tone, job.seconds * 1200);
            transmit_bits(n);
            printf("tone done\n");
            continue;
        }
        // CSMA: wait for a clear channel, then p-persistence
        int64_t give_up = esp_timer_get_time() + 30 * 1000000LL;
        for (;;) {
            while (demod_dcd(&demod) && esp_timer_get_time() < give_up) vTaskDelay(pdMS_TO_TICKS(10));
            if ((esp_random() & 0xFF) <= cfg.persist) break;
            vTaskDelay(pdMS_TO_TICKS(cfg.slottime * 10 + 1));
        }
        int pre = cfg.txdelay * 3 / 2; if (pre < 2) pre = 2;
        int post = cfg.txtail * 3 / 2; if (post < 2) post = 2;
        int n = hdlc_build(txbits, sizeof txbits, job.fr.data, job.fr.len, pre, post);
        if (n < 0) { printf("tx: frame too long\n"); continue; }
        transmit_bits(n);
        frames_tx++;
        ax25_to_text(job.fr.data, job.fr.len, text, sizeof text);
        log_packet('T', text);
        if (monitor) printf("TX %s\n", text);
    }
}

// ---------------------------------------------------------------- KISS from the phone
static void on_kiss(uint8_t cmd, const uint8_t *d, int len)
{
    int type = cmd & 0x0F;
    if (cmd == 0xFF) return;
    if (type == 0x00) {
        if (len < 15 || len > AX25_MAX_FRAME - 2) return;
        static txjob_t j;
        j.kind = TXJOB_FRAME;
        j.fr.len = (uint16_t)len;
        memcpy(j.fr.data, d, (size_t)len);
        if (xQueueSend(tx_q, &j, 0) != pdTRUE) printf("tx: queue full, frame dropped\n");
        return;
    }
    if (len < 1) return;
    switch (type) {
    case 1: cfg.txdelay = d[0]; break;
    case 2: cfg.persist = d[0]; break;
    case 3: cfg.slottime = d[0]; break;
    case 4: cfg.txtail = d[0]; break;
    default: break;   // full duplex / set hardware: not used
    }
}

// ---------------------------------------------------------------- console
static int encode_call(uint8_t *p, const char *s, bool last)
{
    char base[7] = "      ";
    int ssid = 0, i = 0;
    for (; *s && *s != '-' && i < 6; s++) base[i++] = (char)toupper((unsigned char)*s);
    if (*s == '-') ssid = atoi(s + 1) & 0x0F;
    for (i = 0; i < 6; i++) p[i] = (uint8_t)(base[i] << 1);
    p[6] = (uint8_t)(0x60 | (ssid << 1) | (last ? 1 : 0));
    return 7;
}

bool tnc_valid_call(const char *s)
{
    int n = 0;
    for (; *s && *s != '-'; s++, n++) if (!isalnum((unsigned char)*s)) return false;
    if (n < 3 || n > 6) return false;
    if (*s == '-') { int v = atoi(s + 1); if (v < 0 || v > 15) return false; }
    return true;
}

static void print_ble(void)
{
    ble_kiss_stats_t b;
    ble_kiss_get_stats(&b);
    printf("  Bluetooth %s%s%s, MTU %u\n", b.link ? "phone connected" : "waiting for a phone",
           b.link ? (b.subscribed ? ", app listening" : ", app NOT listening (notifications off)") : "",
           b.link && b.encrypted ? ", paired" : "", b.mtu);
    printf("            %lu packets sent to the app, %lu send errors (last code %d)\n",
           (unsigned long)b.sent, (unsigned long)b.errors, b.last_rc);
    printf("            %lu bytes / %lu KISS frames received from the app\n",
           (unsigned long)b.bytes_from_app, (unsigned long)b.frames_from_app);
}

static void print_status(void)
{
    printf("\nESP32-C3 BLE TNC %s\n", FW_VERSION);
    printf("  callsign  %s\n", cfg.call);
    printf("  txlevel   %d %%\n", cfg.txlevel);
    printf("  txdelay   %d (%d ms)   persist %d   slottime %d   txtail %d\n", cfg.txdelay, cfg.txdelay * 10, cfg.persist, cfg.slottime, cfg.txtail);
    printf("  name      %s (Bluetooth and Wi-Fi)\n", tnc_name());
    print_ble();
    if (cfg.wifi_on) printf("  Wi-Fi     on: join \"%s\", password \"%s\", open http://192.168.4.1\n", tnc_name(), cfg.wifi_pass);
    else printf("  Wi-Fi     off (hold BOOT 2 s or type 'wifi on')\n");
    printf("  frames    %lu received, %lu sent\n", (unsigned long)frames_rx, (unsigned long)frames_tx);
    printf("  ADC rate  %lu.%03lu Hz (nominal %d)\n", (unsigned long)(adc_rate_mhz / 1000), (unsigned long)(adc_rate_mhz % 1000), RX_FS);
    printf("  RX level  %d %% peak-to-peak%s, bias %d mV\n", (lvl_max - lvl_min) * 100 / 4095, lvl_clip ? "  CLIPPING" : "", tnc_raw_to_mv(lvl_dc));
    printf("  memory    %lu bytes free (lowest %lu)\n\n", (unsigned long)esp_get_free_heap_size(), (unsigned long)esp_get_minimum_free_heap_size());
}

static void help(void)
{
    printf("\nCommands:\n"
           "  status              settings and counters\n"
           "  level               show the RX audio level for 15 s (set the radio volume with this)\n"
           "  txlevel <0-100>     TX audio level in %%\n"
           "  tone <m|s|a> [sec]  transmit a test tone: m=1200 Hz, s=2200 Hz, a=alternating (default 5 s)\n"
           "  call <CALL-SSID>    your callsign, needed for 'beacon'\n"
           "  beacon              transmit one APRS test packet from your callsign\n"
           "  txdelay <n>         key-up delay in 10 ms units (default 30 = 300 ms)\n"
           "  persist <0-255>     slottime <n>   txtail <n>\n"
           "  monitor <on|off>    print packets heard and sent\n"
           "  name <name|auto>    Bluetooth and Wi-Fi name (letters, digits, - _ space; max 20)\n"
           "  wifi <on|off>       dashboard hotspot (restarts)\n"
           "  ble                 Bluetooth connection details\n"
           "  forget              delete all phone pairings\n"
           "  wifipass <8-23 chars>  dashboard hotspot password (applies after restart)\n"
           "  save                store settings      defaults   restore defaults\n"
           "  reboot\n\n");
}

static void show_level(void)
{
    printf("Turn the radio volume until the bar sits around 60-70%% on packets, without CLIP.\n");
    for (int i = 0; i < 30; i++) {
        vTaskDelay(pdMS_TO_TICKS(500));
        int pct = (lvl_max - lvl_min) * 100 / 4095;
        char bar[41];
        int nb = pct * 40 / 100;
        for (int k = 0; k < 40; k++) bar[k] = k < nb ? '#' : '.';
        bar[40] = 0;
        printf("  %3d%% [%s]%s%s\n", pct, bar, lvl_clip ? " CLIP" : "", dcd_now ? " DCD" : "");
    }
}

void tnc_queue_tone(char mode, int sec)
{
    static txjob_t j;
    if (sec < 1) sec = 1;
    if (sec > MAX_TX_SECONDS) sec = MAX_TX_SECONDS;
    j.kind = TXJOB_TONE;
    j.tone = mode;
    j.seconds = (uint16_t)sec;
    printf("transmitting %s tone for %d s at txlevel %d%%\n", mode == 'm' ? "1200 Hz" : mode == 's' ? "2200 Hz" : "alternating", sec, cfg.txlevel);
    xQueueSend(tx_q, &j, 0);
}

bool tnc_beacon(void)
{
    if (!tnc_valid_call(cfg.call) || strncmp(cfg.call, "NOCALL", 6) == 0) { printf("set your callsign first: call <CALL-SSID>\n"); return false; }
    static txjob_t j;
    uint8_t *f = j.fr.data;
    int n = 0;
    n += encode_call(f + n, "APZ001", false);
    n += encode_call(f + n, cfg.call, false);
    n += encode_call(f + n, "WIDE1-1", true);
    f[n++] = 0x03;
    f[n++] = 0xF0;
    n += snprintf((char *)f + n, 80, ">ESP32-C3 BLE TNC test");
    j.kind = TXJOB_FRAME;
    j.fr.len = (uint16_t)n;
    xQueueSend(tx_q, &j, 0);
    printf("beacon queued\n");
    return true;
}

static int set_u8(const char *arg, int lo, int hi, uint8_t *dst, const char *name)
{
    if (!arg || !*arg) { printf("%s is %d\n", name, *dst); return 0; }
    int v = atoi(arg);
    if (v < lo || v > hi) { printf("%s must be %d-%d\n", name, lo, hi); return 0; }
    *dst = (uint8_t)v;
    printf("%s = %d (type 'save' to keep it after a restart)\n", name, v);
    return 1;
}

static void handle_line(char *line)
{
    // everything after the command, kept whole (names may contain spaces)
    char restbuf[64] = "";
    {
        const char *p = line;
        while (*p == ' ' || *p == '\t') p++;
        while (*p && *p != ' ' && *p != '\t') p++;
        while (*p == ' ' || *p == '\t') p++;
        snprintf(restbuf, sizeof restbuf, "%s", p);
        for (int k = (int)strlen(restbuf) - 1; k >= 0 && (restbuf[k] == ' ' || restbuf[k] == '\t'); k--) restbuf[k] = 0;
    }
    char *cmd = strtok(line, " \t");
    if (!cmd) return;
    char *a1 = strtok(NULL, " \t");
    char *a2 = strtok(NULL, " \t");
    for (char *p = cmd; *p; p++) *p = (char)tolower((unsigned char)*p);

    if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) help();
    else if (!strcmp(cmd, "status")) print_status();
    else if (!strcmp(cmd, "level")) show_level();
    else if (!strcmp(cmd, "txlevel")) set_u8(a1, 0, 100, &cfg.txlevel, "txlevel");
    else if (!strcmp(cmd, "txdelay")) set_u8(a1, 1, 255, &cfg.txdelay, "txdelay");
    else if (!strcmp(cmd, "persist")) set_u8(a1, 0, 255, &cfg.persist, "persist");
    else if (!strcmp(cmd, "slottime")) set_u8(a1, 0, 255, &cfg.slottime, "slottime");
    else if (!strcmp(cmd, "txtail")) set_u8(a1, 0, 255, &cfg.txtail, "txtail");
    else if (!strcmp(cmd, "tone")) {
        char m = a1 ? (char)tolower((unsigned char)a1[0]) : 'a';
        if (m != 'm' && m != 's' && m != 'a') { printf("tone m, tone s or tone a\n"); return; }
        tnc_queue_tone(m, a2 ? atoi(a2) : 5);
    } else if (!strcmp(cmd, "call")) {
        if (!a1) { printf("callsign is %s\n", cfg.call); return; }
        if (!tnc_valid_call(a1)) { printf("not a valid callsign (e.g. N0CALL or N0CALL-7)\n"); return; }
        snprintf(cfg.call, sizeof cfg.call, "%s", a1);
        for (char *p = cfg.call; *p; p++) *p = (char)toupper((unsigned char)*p);
        printf("callsign = %s (type 'save' to keep it)\n", cfg.call);
    } else if (!strcmp(cmd, "beacon")) tnc_beacon();
    else if (!strcmp(cmd, "monitor")) { monitor = !(a1 && !strcmp(a1, "off")); printf("monitor %s\n", monitor ? "on" : "off"); }
    else if (!strcmp(cmd, "name")) {
        if (!restbuf[0]) { printf("name is %s\n", tnc_name()); return; }
        if (!strcmp(restbuf, "auto")) cfg.name[0] = 0;
        else if (!tnc_valid_name(restbuf)) { printf("use letters, digits, - _ and spaces, max 20\n"); return; }
        else strlcpy(cfg.name, restbuf, sizeof cfg.name);
        tnc_apply_name();
        printf("name = %s (Bluetooth now, Wi-Fi after restart; type 'save' to keep it)\n", tnc_name());
    } else if (!strcmp(cmd, "wifi")) {
        if (!a1) { printf("Wi-Fi is %s\n", cfg.wifi_on ? "on" : "off"); return; }
        cfg.wifi_on = !strcmp(a1, "on");
        settings_save();
        printf("Wi-Fi %s, restarting\n", cfg.wifi_on ? "on" : "off");
        fflush(stdout); vTaskDelay(pdMS_TO_TICKS(200)); esp_restart();
    } else if (!strcmp(cmd, "wifipass")) {
        if (!a1 || strlen(a1) < 8 || strlen(a1) > 23) { printf("password must be 8-23 characters\n"); return; }
        snprintf(cfg.wifi_pass, sizeof cfg.wifi_pass, "%s", a1);
        printf("Wi-Fi password set (type 'save', then 'reboot' to use it)\n");
    }
    else if (!strcmp(cmd, "ble")) print_ble();
    else if (!strcmp(cmd, "forget")) { ble_kiss_forget_all(); printf("also remove the TNC from the phone's Bluetooth settings\n"); }
    else if (!strcmp(cmd, "save")) printf(settings_save() ? "saved\n" : "save failed\n");
    else if (!strcmp(cmd, "defaults")) { cfg = defaults; printf("defaults restored (type 'save' to keep them)\n"); }
    else if (!strcmp(cmd, "reboot")) { printf("rebooting\n"); fflush(stdout); vTaskDelay(pdMS_TO_TICKS(100)); esp_restart(); }
    else printf("unknown command '%s' - type help\n", cmd);
}

static void console_task(void *arg)
{
    static char line[96];
    int n = 0;
    printf("> "); fflush(stdout);
    for (;;) {
        uint8_t c;
        if (usb_serial_jtag_read_bytes(&c, 1, portMAX_DELAY) != 1) continue;
        if (c == '\r' || c == '\n') {
            if (n == 0 && c == '\n') continue;
            printf("\n");
            line[n] = 0;
            handle_line(line);
            n = 0;
            printf("> "); fflush(stdout);
        } else if (c == 8 || c == 127) {
            if (n > 0) { n--; printf("\b \b"); fflush(stdout); }
        } else if (n < (int)sizeof line - 1 && c >= 32) {
            line[n++] = (char)c;
            putchar(c); fflush(stdout);
        }
    }
}

// ---------------------------------------------------------------- start-up
void app_main(void)
{
    // PTT off before anything else
    gpio_reset_pin(PIN_PTT);
    gpio_set_direction(PIN_PTT, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_PTT, 0);
    gpio_reset_pin(PIN_DCD);
    gpio_set_direction(PIN_DCD, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_DCD, 0);
    gpio_reset_pin(PIN_LED);
    gpio_set_direction(PIN_LED, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_LED, 1);   // off
    gpio_reset_pin(PIN_BOOT);
    gpio_set_direction(PIN_BOOT, GPIO_MODE_INPUT);
    gpio_set_pull_mode(PIN_BOOT, GPIO_PULLUP_ONLY);

    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    settings_load();

    usb_serial_jtag_driver_config_t uc = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    usb_serial_jtag_driver_install(&uc);
    usb_serial_jtag_vfs_use_driver();

    pktlog_lock = xSemaphoreCreateMutex();
    rx_q = xQueueCreate(4, sizeof(frame_t));
    tx_q = xQueueCreate(4, sizeof(txjob_t));
    demod_init(&demod, on_frame, NULL);
    tx_hw_init();

    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_BT);
    snprintf(auto_name, sizeof auto_name, "ESP32-TNC-%02X%02X", mac[4], mac[5]);
    ble_kiss_init(tnc_name(), on_kiss);

    xTaskCreate(adc_task, "adc", 4096, NULL, 10, NULL);
    xTaskCreate(rx_out_task, "rxout", 4096, NULL, 6, NULL);
    xTaskCreate(tx_task, "tx", 4096, NULL, 8, &tx_task_h);
    xTaskCreate(led_task, "led", 2048, NULL, 2, NULL);
    vTaskDelay(pdMS_TO_TICKS(300));
    if (cfg.wifi_on) web_start();
    printf("\nESP32-C3 BLE KISS TNC %s ready. Name: %s. Type 'help'.\n", FW_VERSION, tnc_name());
    if (cfg.wifi_on) printf("Dashboard: join Wi-Fi \"%s\" (password \"%s\") and open http://192.168.4.1\n", tnc_name(), cfg.wifi_pass);
    xTaskCreate(console_task, "console", 4096, NULL, 3, NULL);
}
