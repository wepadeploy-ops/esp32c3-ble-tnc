// AFSK 1200 (Bell 202) modem + HDLC framing for AX.25.
// Portable C, fixed point only (the ESP32-C3 has no FPU), so it can be tested on a PC.
#pragma once
#include <stdint.h>
#include <stdbool.h>

#define RX_FS 13200            // demodulator sample rate: 11 samples per bit
#define RX_SPB 11
#define TX_FS 26400            // modulator sample rate: 22 samples per bit
#define TX_SPB 22
#define AX25_MAX_FRAME 400     // bytes including FCS
#define DEMOD_SLICERS 4        // parallel decoders with different tone balance

typedef void (*frame_cb_t)(const uint8_t *frame, int len, void *ctx); // frame without FCS

typedef struct {
    // HDLC receiver
    uint8_t buf[AX25_MAX_FRAME];
    int len;
    uint8_t cur;
    int nbit;
    int ones;
    bool in_frame;
    // clock recovery
    int32_t pll;
    int level, last_level, last_bit;
    uint32_t good_hist;
    int good_count;
    bool dcd;
} slicer_t;

typedef struct {
    int32_t pmi[RX_SPB], pmq[RX_SPB], psi[RX_SPB], psq[RX_SPB];
    int32_t smi, smq, ssi, ssq;
    int idx;          // position in sliding window
    int ph_m, ph_s;   // table phase for mark (period 11) and space (period 6)
    slicer_t sl[DEMOD_SLICERS];
    frame_cb_t cb;
    void *ctx;
    uint32_t sample_count;
    uint16_t last_crc;
    uint32_t last_crc_at;
    uint32_t frames_ok;
    uint32_t pll_step;
} demod_t;

void demod_init(demod_t *d, frame_cb_t cb, void *ctx);
void demod_process(demod_t *d, const int16_t *x, int n);  // DC-free samples at RX_FS, about +/-2048 full scale
bool demod_dcd(const demod_t *d);
void demod_set_rate(demod_t *d, uint32_t fs_millihz);  // real demod sample rate, to correct the bit clock

typedef struct {
    const uint8_t *bits;   // raw HDLC bits (after stuffing, before NRZI), LSB first
    int nbits;
    int bitpos;
    int sample_in_bit;
    uint32_t phase;
    uint32_t inc;
    int amp;               // 0..127
    volatile bool done;
} mod_t;

void mod_start(mod_t *m, const uint8_t *bits, int nbits, int amp);
int8_t mod_next(mod_t *m);   // one sample at TX_FS, -127..127; sets m->done at the end

// Build the on-air bit stream for one frame (frame excludes FCS; FCS is added here).
// Returns the number of bits written, or -1 if out_bits is too small.
int hdlc_build(uint8_t *out_bits, int out_bytes, const uint8_t *frame, int len, int pre_flags, int post_flags);
// Bit stream for a test tone: mode 'm' = steady 1200 Hz, 's' = steady 2200 Hz, 'a' = alternating every bit.
int tone_build(uint8_t *out_bits, int out_bytes, char mode, int nbits);

uint16_t crc_ccitt(const uint8_t *p, int n);
