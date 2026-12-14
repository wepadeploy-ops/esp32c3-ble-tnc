#include "modem.h"
#include <string.h>
#include <math.h>

#ifdef ESP_PLATFORM
#include "esp_attr.h"
#define MODEM_IRAM IRAM_ATTR
#define MODEM_DRAM DRAM_ATTR
#else
#define MODEM_IRAM
#define MODEM_DRAM
#endif

#define PLL_STEP ((uint32_t)(4294967296.0 / RX_SPB + 0.5))
#define PLL_GOOD 0x30000000          // transition within about +/-0.19 bit of where it should be
#define INC_MARK  ((uint32_t)(1200.0 / TX_FS * 4294967296.0 + 0.5))
#define INC_SPACE ((uint32_t)(2200.0 / TX_FS * 4294967296.0 + 0.5))

static int8_t cos_m[RX_SPB], sin_m[RX_SPB], cos_s[6], sin_s[6];
static MODEM_DRAM int8_t sine_tab[256];
static bool tables_ready;

// Space-tone energy weights (x4): 0.5, 1, 2, 4. Speaker audio is often de-emphasised,
// which makes 2200 Hz weaker than 1200 Hz; one of these slicers will match it.
static const int32_t space_gain_q2[DEMOD_SLICERS] = {2, 4, 8, 16};

static void tables_init(void)
{
    if (tables_ready) return;
    const double pi = 3.14159265358979323846;
    for (int k = 0; k < RX_SPB; k++) {
        cos_m[k] = (int8_t)lrint(127 * cos(2 * pi * k / RX_SPB));
        sin_m[k] = (int8_t)lrint(127 * sin(2 * pi * k / RX_SPB));
    }
    for (int k = 0; k < 6; k++) {
        cos_s[k] = (int8_t)lrint(127 * cos(2 * pi * k / 6));
        sin_s[k] = (int8_t)lrint(127 * sin(2 * pi * k / 6));
    }
    for (int k = 0; k < 256; k++) sine_tab[k] = (int8_t)lrint(127 * sin(2 * pi * k / 256));
    tables_ready = true;
}

uint16_t crc_ccitt(const uint8_t *p, int n)
{
    uint16_t crc = 0xFFFF;
    while (n--) {
        crc ^= *p++;
        for (int i = 0; i < 8; i++) crc = (crc & 1) ? (crc >> 1) ^ 0x8408 : crc >> 1;
    }
    return crc ^ 0xFFFF;
}

// ---------------------------------------------------------------- receive

void demod_init(demod_t *d, frame_cb_t cb, void *ctx)
{
    tables_init();
    memset(d, 0, sizeof(*d));
    d->cb = cb;
    d->ctx = ctx;
    d->pll_step = PLL_STEP;
}

void demod_set_rate(demod_t *d, uint32_t fs_millihz)
{
    // bit clock step for the real sample rate: 2^32 * 1200 / fs
    if (fs_millihz < RX_FS * 900u || fs_millihz > RX_FS * 1100u) return;   // ignore nonsense (>10% off)
    d->pll_step = (uint32_t)(((uint64_t)1200000u << 32) / fs_millihz);
}

bool demod_dcd(const demod_t *d)
{
    for (int i = 0; i < DEMOD_SLICERS; i++)
        if (d->sl[i].dcd) return true;
    return false;
}

static void deliver(demod_t *d, slicer_t *s)
{
    int n = s->len;
    uint16_t fcs = (uint16_t)(s->buf[n - 2] | (s->buf[n - 1] << 8));
    if (crc_ccitt(s->buf, n - 2) != fcs) return;
    // the same frame is usually decoded by several slicers: pass it on once
    if (fcs == d->last_crc && (uint32_t)(d->sample_count - d->last_crc_at) < RX_FS / 2) return;
    d->last_crc = fcs;
    d->last_crc_at = d->sample_count;
    d->frames_ok++;
    if (d->cb) d->cb(s->buf, n - 2, d->ctx);
}

static void hdlc_bit(demod_t *d, slicer_t *s, int raw)
{
    if (raw) {
        if (++s->ones >= 7) {            // abort / idle: drop whatever was in progress
            s->in_frame = false;
            return;
        }
    } else {
        if (s->ones == 6) {              // flag 01111110
            if (s->in_frame && s->nbit == 7 && s->len >= 17) deliver(d, s);
            s->in_frame = true;
            s->len = 0;
            s->nbit = 0;
            s->cur = 0;
            s->ones = 0;
            return;
        }
        if (s->ones == 5) {              // stuffed zero: drop it
            s->ones = 0;
            return;
        }
        s->ones = 0;
    }
    if (!s->in_frame) return;
    s->cur = (uint8_t)((s->cur >> 1) | (raw << 7));
    if (++s->nbit == 8) {
        if (s->len < AX25_MAX_FRAME) s->buf[s->len++] = s->cur;
        else s->in_frame = false;
        s->nbit = 0;
    }
}

static void slicer_step(demod_t *d, slicer_t *s, int level)
{
    int32_t prev = s->pll;
    s->pll = (int32_t)((uint32_t)s->pll + d->pll_step);
    if (prev > 0 && s->pll < 0) {        // middle of a bit: sample it
        int raw = (level == s->last_bit); // NRZI: no change = 1
        s->last_bit = level;
        hdlc_bit(d, s, raw);
    }
    if (level != s->last_level) {        // tone changed: pull the bit clock towards it
        int good = (s->pll > -PLL_GOOD && s->pll < PLL_GOOD);
        s->good_hist = (s->good_hist << 1) | (uint32_t)good;
        int cnt = __builtin_popcount(s->good_hist);
        if (s->dcd && cnt < 20) s->dcd = false;
        else if (!s->dcd && cnt >= 26) s->dcd = true;
        s->pll = s->dcd ? (s->pll >> 1) + (s->pll >> 3) : (s->pll >> 1);
        s->last_level = level;
    }
}

void demod_process(demod_t *d, const int16_t *x, int n)
{
    for (int i = 0; i < n; i++) {
        int32_t v = x[i];
        int k = d->idx;
        int32_t a;
        a = v * cos_m[d->ph_m]; d->smi += a - d->pmi[k]; d->pmi[k] = a;
        a = v * sin_m[d->ph_m]; d->smq += a - d->pmq[k]; d->pmq[k] = a;
        a = v * cos_s[d->ph_s]; d->ssi += a - d->psi[k]; d->psi[k] = a;
        a = v * sin_s[d->ph_s]; d->ssq += a - d->psq[k]; d->psq[k] = a;
        if (++d->idx == RX_SPB) d->idx = 0;
        if (++d->ph_m == RX_SPB) d->ph_m = 0;
        if (++d->ph_s == 6) d->ph_s = 0;

        int32_t mi = d->smi >> 7, mq = d->smq >> 7, si = d->ssi >> 7, sq = d->ssq >> 7;
        int64_t em = (int64_t)mi * mi + (int64_t)mq * mq;
        int64_t es = (int64_t)si * si + (int64_t)sq * sq;
        d->sample_count++;
        for (int j = 0; j < DEMOD_SLICERS; j++) {
            int level = (em * 4 > es * space_gain_q2[j]) ? 1 : 0;
            slicer_step(d, &d->sl[j], level);
        }
    }
}

// ---------------------------------------------------------------- transmit

typedef struct { uint8_t *p; int max_bits; int n; } bitw_t;

static bool putbit(bitw_t *w, int b)
{
    if (w->n >= w->max_bits) return false;
    if (b) w->p[w->n >> 3] |= (uint8_t)(1 << (w->n & 7));
    else w->p[w->n >> 3] &= (uint8_t)~(1 << (w->n & 7));
    w->n++;
    return true;
}

static bool putflag(bitw_t *w)
{
    for (int i = 0; i < 8; i++)
        if (!putbit(w, (0x7E >> i) & 1)) return false;
    return true;
}

static bool putbyte_stuffed(bitw_t *w, uint8_t b, int *ones)
{
    for (int i = 0; i < 8; i++) {
        int bit = (b >> i) & 1;
        if (!putbit(w, bit)) return false;
        if (bit) {
            if (++*ones == 5) {
                if (!putbit(w, 0)) return false;
                *ones = 0;
            }
        } else {
            *ones = 0;
        }
    }
    return true;
}

int hdlc_build(uint8_t *out_bits, int out_bytes, const uint8_t *frame, int len, int pre_flags, int post_flags)
{
    bitw_t w = { out_bits, out_bytes * 8, 0 };
    int ones = 0;
    uint16_t fcs = crc_ccitt(frame, len);
    for (int i = 0; i < pre_flags; i++) if (!putflag(&w)) return -1;
    for (int i = 0; i < len; i++) if (!putbyte_stuffed(&w, frame[i], &ones)) return -1;
    if (!putbyte_stuffed(&w, (uint8_t)(fcs & 0xFF), &ones)) return -1;
    if (!putbyte_stuffed(&w, (uint8_t)(fcs >> 8), &ones)) return -1;
    for (int i = 0; i < post_flags; i++) if (!putflag(&w)) return -1;
    return w.n;
}

int tone_build(uint8_t *out_bits, int out_bytes, char mode, int nbits)
{
    if (nbits > out_bytes * 8) nbits = out_bytes * 8;
    memset(out_bits, mode == 'a' ? 0x00 : 0xFF, (size_t)(nbits + 7) / 8);
    if (mode == 's' && nbits > 0) out_bits[0] &= 0xFE;   // first bit 0: switch to space, then stay
    return nbits;
}

void mod_start(mod_t *m, const uint8_t *bits, int nbits, int amp)
{
    tables_init();
    m->bits = bits;
    m->nbits = nbits;
    m->bitpos = 0;
    m->sample_in_bit = 0;
    m->phase = 0;
    m->inc = INC_MARK;
    m->amp = amp < 0 ? 0 : amp > 127 ? 127 : amp;
    m->done = false;
}

MODEM_IRAM int8_t mod_next(mod_t *m)
{
    if (m->done) return 0;
    if (m->sample_in_bit == 0) {
        if (m->bitpos >= m->nbits) {
            m->done = true;
            return 0;
        }
        int raw = (m->bits[m->bitpos >> 3] >> (m->bitpos & 7)) & 1;
        if (!raw) m->inc = (m->inc == INC_MARK) ? INC_SPACE : INC_MARK;   // NRZI: 0 = change tone
    }
    m->phase += m->inc;
    int s = (sine_tab[m->phase >> 24] * m->amp) >> 7;
    if (++m->sample_in_bit == TX_SPB) {
        m->sample_in_bit = 0;
        m->bitpos++;
    }
    return (int8_t)s;
}
