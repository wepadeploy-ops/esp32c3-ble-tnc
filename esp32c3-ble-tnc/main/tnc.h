// Shared state between the TNC core (main.c) and the web dashboard (web.c).
#pragma once
#include <stdint.h>
#include <stdbool.h>

#define FW_VERSION "1.3"

typedef struct {
    uint32_t version;
    uint8_t txlevel;    // % of full scale
    uint8_t txdelay;    // 10 ms units
    uint8_t persist;    // 0..255
    uint8_t slottime;   // 10 ms units
    uint8_t txtail;     // 10 ms units
    char call[10];
    char name[24];      // Bluetooth / Wi-Fi name; "" = automatic (ESP32-TNC-xxxx)
    char wifi_pass[24];
    uint8_t wifi_on;
} settings_t;

extern settings_t cfg;
bool settings_save(void);
const char *tnc_name(void);              // effective device name
bool tnc_valid_name(const char *s);
bool tnc_valid_call(const char *s);

// live status
extern volatile bool tx_active;
extern volatile bool dcd_now;
extern volatile uint32_t frames_rx, frames_tx;
extern volatile int lvl_min, lvl_max, lvl_clip, lvl_dc;   // raw 12-bit ADC values
extern volatile uint32_t adc_rate_mhz;
int tnc_raw_to_mv(int raw);

// actions
void tnc_queue_tone(char mode, int seconds);
bool tnc_beacon(void);
void tnc_apply_name(void);

// packet log as a JSON array, newest first; returns length
int tnc_packets_json(char *out, int max);

// web dashboard
void web_start(void);
