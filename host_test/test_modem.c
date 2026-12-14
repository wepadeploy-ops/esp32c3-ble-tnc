// Host test for modem.c: modulate frames, pass them through a simulated radio
// channel, demodulate, and count good frames.
#include "../esp32c3-ble-tnc/main/modem.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

static int got;
static uint8_t last[AX25_MAX_FRAME];
static int last_len;
static void on_frame(const uint8_t *f, int n, void *ctx)
{
    (void)ctx;
    got++;
    memcpy(last, f, (size_t)n);
    last_len = n;
}

static double gauss(void)
{
    double u = (rand() + 1.0) / (RAND_MAX + 2.0), v = (rand() + 1.0) / (RAND_MAX + 2.0);
    return sqrt(-2 * log(u)) * cos(2 * M_PI * v);
}

static int addr(uint8_t *p, const char *call, int ssid, int last)
{
    int i = 0;
    for (; i < 6 && call[i]; i++) p[i] = (uint8_t)(call[i] << 1);
    for (; i < 6; i++) p[i] = ' ' << 1;
    p[6] = (uint8_t)(0x60 | (ssid << 1) | (last ? 1 : 0));
    return 7;
}

static int make_frame(uint8_t *f, int seq)
{
    int n = 0;
    n += addr(f + n, "APZ001", 0, 0);
    n += addr(f + n, "N0CALL", 7, 0);
    n += addr(f + n, "WIDE1", 1, 1);
    f[n++] = 0x03;
    f[n++] = 0xF0;
    n += sprintf((char *)f + n, "!1234.56N/12345.67W-Test packet %d with some extra text to make it longer ~~~~~", seq);
    return n;
}

// one run: returns frames decoded out of npk
static int run(int npk, double snr_db, double rate_err, double deemph_fc, int amp_counts, unsigned seed)
{
    srand(seed);
    static uint8_t bits[4000];
    static float tx[6000000];
    int ntx = 0;
    // leading noise
    for (int i = 0; i < 5000; i++) tx[ntx++] = 0;
    for (int k = 0; k < npk; k++) {
        uint8_t fr[300];
        int len = make_frame(fr, k);
        int nb = hdlc_build(bits, sizeof bits, fr, len, 30, 3);
        mod_t m;
        mod_start(&m, bits, nb, 100);
        while (1) {
            int8_t s = mod_next(&m);
            if (m.done) break;
            tx[ntx++] = s / 100.0f;
        }
        int gap = 3000 + rand() % 5000;
        for (int i = 0; i < gap; i++) tx[ntx++] = 0;
    }
    // channel: de-emphasis (one-pole low-pass), resample with clock error, noise, 12-bit ADC
    double a = exp(-2 * M_PI * deemph_fc / TX_FS), y = 0;
    for (int i = 0; i < ntx; i++) {
        if (deemph_fc > 0) { y = a * y + (1 - a) * tx[i]; tx[i] = (float)(y * (1 + TX_FS / (2 * M_PI * deemph_fc)) / 3); }
    }
    double sig_rms = 0; int cnt = 0;
    for (int i = 0; i < ntx; i++) if (tx[i] != 0) { sig_rms += tx[i] * tx[i]; cnt++; }
    sig_rms = sqrt(sig_rms / (cnt ? cnt : 1));
    double noise_rms = sig_rms * pow(10, -snr_db / 20);

    demod_t d;
    got = 0;
    demod_init(&d, on_frame, NULL);
    if (getenv("COMP")) demod_set_rate(&d, (uint32_t)(RX_FS * (1 + rate_err) * 1000));
    double step = (double)TX_FS / (RX_FS * (1 + rate_err));
    double dc = 2048;
    int16_t buf[64]; int nb = 0;
    for (double pos = 0; pos < ntx - 2; pos += step / 2) {   // ADC runs at 2x RX_FS, firmware averages pairs
        static int pair; static int acc;
        int i0 = (int)pos; double fr = pos - i0;
        double s = tx[i0] * (1 - fr) + tx[i0 + 1] * fr;
        s = s / sig_rms * 0.5 + gauss() * noise_rms / sig_rms * 0.5;
        int adc = (int)lrint(2048 + s * amp_counts);
        if (adc < 0) adc = 0; if (adc > 4095) adc = 4095;
        acc += adc;
        if (++pair == 2) {
            pair = 0;
            double v = acc / 2.0; acc = 0;
            dc += (v - dc) / 64;           // same DC tracking as the firmware
            buf[nb++] = (int16_t)lrint(v - dc);
            if (nb == 64) { demod_process(&d, buf, nb); nb = 0; }
        }
    }
    if (nb) demod_process(&d, buf, nb);
    return got;
}

int main(void)
{
    // sanity: FCS of "123456789" (CRC-16/X.25) must be 0x906E
    printf("crc check: %04X (expect 906E)\n", crc_ccitt((const uint8_t *)"123456789", 9));

    int N = 100;
    struct { const char *name; double snr, err, fc; int amp; } cases[] = {
        {"clean, flat audio", 40, 0, 0, 600},
        {"clean, de-emphasised audio", 40, 0, 600, 600},
        {"SNR 15 dB, flat", 15, 0, 0, 600},
        {"SNR 12 dB, flat", 12, 0, 0, 600},
        {"SNR 12 dB, de-emphasised", 12, 0, 600, 600},
        {"SNR 9 dB, flat", 9, 0, 0, 600},
        {"clock +1.5%", 20, 0.015, 0, 600},
        {"clock -1.5%", 20, -0.015, 0, 600},
        {"clock +3%, SNR 15", 15, 0.03, 0, 600},
        {"clock -3%, SNR 15", 15, -0.03, 0, 600},
        {"clock -6%, SNR 15", 15, -0.06, 0, 600},
        {"SNR 9 dB, de-emph, -1%", 9, -0.01, 600, 600},
        {"weak input (60 counts)", 25, 0, 0, 60},
        {"hot input (clipping)", 25, 0, 0, 3000},
    };
    for (unsigned c = 0; c < sizeof cases / sizeof cases[0]; c++) {
        int ok = run(N, cases[c].snr, cases[c].err, cases[c].fc, cases[c].amp, 1234 + c);
        printf("%-30s %3d/%d decoded\n", cases[c].name, ok, N);
    }
    // check payload integrity of last frame
    printf("last frame info: %.*s\n", last_len - 16, last + 16);
    (void)last;

    // TX bit timing check: number of samples for one frame
    uint8_t fr[300], bits[4000];
    int len = make_frame(fr, 0);
    int nb = hdlc_build(bits, sizeof bits, fr, len, 30, 3);
    mod_t m; mod_start(&m, bits, nb, 100);
    long ns = 0; while (1) { mod_next(&m); if (m.done) break; ns++; }
    printf("tx: %d bits -> %ld samples (%.1f per bit)\n", nb, ns, (double)ns / nb);
    return 0;
}
