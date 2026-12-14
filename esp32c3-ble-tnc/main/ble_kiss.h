// KISS over Bluetooth LE, using the service that Mobilinkd, aprs.fi, RadioMail and others look for.
#pragma once
#include <stdint.h>
#include <stdbool.h>

// Called (from the BLE host task) for each complete KISS frame the phone sends.
// cmd is the KISS command byte (port in the high nibble), data excludes it.
typedef void (*kiss_frame_cb_t)(uint8_t cmd, const uint8_t *data, int len);

void ble_kiss_init(const char *device_name, kiss_frame_cb_t cb);
bool ble_kiss_connected(void);   // a phone is connected (link up)

typedef struct {
    bool link, subscribed, encrypted;
    uint16_t mtu;
    uint32_t sent, errors, bytes_from_app, frames_from_app;
    int last_rc;
} ble_kiss_stats_t;
void ble_kiss_get_stats(ble_kiss_stats_t *s);
void ble_kiss_forget_all(void);   // delete all stored pairings
void ble_kiss_set_name(const char *device_name);           // takes effect now if no phone is connected, else after it disconnects
void ble_kiss_send_frame(const uint8_t *ax25, int len);   // KISS-encode a received frame and notify the phone (whenever a phone is connected)
