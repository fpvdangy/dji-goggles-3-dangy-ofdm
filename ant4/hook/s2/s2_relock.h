/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Getting a weak signal back (S2_AP_RELOCK, the Goggles N3's images). Included after s2_auto_fe.h.
 *
 * s2_auto_cp_acquire looks at 16 symbols and wants a share of all four antennas' energy: with the signal on one antenna it
 * needs some 3 dB, while the demodulator holds on down to -2 dB. A signal in between is held, but never found again.
 * This looks on in the background instead, as long as the demodulator is without its signal: a symbol a chunk, added up over
 * some 100 ms (the two clocks differ by about 10 samples a second), and judged by how far one place stands out of all others.
 * The demodulator goes on with what it has until another place is found. And it remembers the carriers' whole shift.
 * PC test: test/s2_relock_test.c. */
#ifndef S2_RELOCK_H
#define S2_RELOCK_H

#define S2_RELOCK_COARSE   132u         /* places, 8 samples apart */
#define S2_RELOCK_LEAK     (1.0f / 96.0f)
#define S2_RELOCK_MIN      24u          /* symbols before the first look */
#define S2_RELOCK_OUT      22.0f        /* power of the best place over the mean of the others */
#define S2_RELOCK_FINE     28u          /* pairs, 2 samples apart */
#define S2_RELOCK_FINE_CK  10u          /* chunks of 4 symbols */
#define S2_RELOCK_SAME     10           /* samples: still the same place */
#define S2_RELOCK_PROVEN   80u          /* chunks (0.1 s) that were good before the shift is remembered */

struct s2_relock {
    uint32_t on;
    uint32_t n;                         /* symbols added up; 0: not looking */
    uint32_t base;                      /* ring index, moves on by whole symbols */
    uint32_t fine;                      /* chunks of the fine look so far + 1; 0: the coarse one */
    int32_t  fine_at;                   /* its first pair, samples from base */
    float    re[S2_RELOCK_COARSE], im[S2_RELOCK_COARSE];
    float    fre[S2_RELOCK_FINE], fim[S2_RELOCK_FINE], fpw;
    uint32_t at;                        /* found: ring index of a symbol's start, near the write pointer */
    int32_t  cfo_hz;
    uint32_t good_run;
    int32_t  total_hz;                  /* the carriers' whole shift when it was last proven */
    uint32_t known;                     /* total_hz counts */
    uint32_t used;                      /* it was the hint for the shift in use, which has not given anything yet */
    uint32_t found, moved, held;        /* counts: places found; gone there; the place in use was right */
};

/* for the log: found, moved, held, 8 bits each; bit 24: the shift is known; bit 31: this is it */
static inline uint32_t s2_relock_counts(const struct s2_relock *r)
{
    return !r->on ? 0u : 0x80000000u | (r->known << 24) | ((r->held & 0xffu) << 16) | ((r->moved & 0xffu) << 8) |
                         (r->found & 0xffu);
}

static inline void s2_relock_stop(struct s2_relock *r)
{
    r->n    = 0u;
    r->fine = 0u;
}

static void s2_relock_pairs(const struct s2_auto_fe *fe, uint32_t ring_base, uint32_t mask, uint32_t from,
                            uint32_t step, uint32_t n, float *re, float *im, float leak, float *pw)
{
    uint32_t na, rms;
    const uint32_t cp_mask = s2_auto_fe_cp_ant_mask(fe, &na, &rms);
    for (uint32_t c = 0u; c < n; c++) {
        int32_t a, b, e;
        const uint32_t i0 = from + c * step;
        s2_auto_cp_sample_pair(ring_base, mask, fe, cp_mask, i0 & mask, (i0 + S2_OFDM_NFFT) & mask, &a, &b, &e);
        const float x = (float)a, y = (float)b;
        re[c] += x - re[c] * leak;
        im[c] += y - im[c] * leak;
        if (pw) *pw += x * x + y * y;
    }
}

/* One chunk on. wr: the ring's write index. 1: a place was found: at, cfo_hz */
static __attribute__((noinline)) int s2_relock_look(struct s2_relock *r, const struct s2_auto_fe *fe, uint32_t ring_base,
                                                    uint32_t mask, uint32_t wr)
{
    if (r->n == 0u) {
        for (uint32_t c = 0u; c < S2_RELOCK_COARSE; c++) r->re[c] = r->im[c] = 0.0f;
        r->base = ((wr - 8u * S2_OFDM_TSYM) & mask) & ~3u;
        r->fine = 0u;
    } else {
        const uint32_t lag = (wr - r->base) & mask;
        if (lag < 7u * S2_OFDM_TSYM) return 0;                      /* not a chunk yet */
        r->base = (r->base + (lag / S2_OFDM_TSYM - 7u) * S2_OFDM_TSYM) & mask;
    }
    if (r->fine) {
        for (uint32_t s = 0u; s < 4u; s++)
            s2_relock_pairs(fe, ring_base, mask, r->base + s * S2_OFDM_TSYM + (uint32_t)r->fine_at, 2u, S2_RELOCK_FINE,
                            r->fre, r->fim, 0.0f, &r->fpw);
        if (r->fine++ < S2_RELOCK_FINE_CK) return 0;
        const uint32_t taps = S2_OFDM_CP / 2u;
        float best = -1.0f, bre = 0.0f, bim = 0.0f;
        uint32_t bi = 0u;
        for (uint32_t i = 0u; i + taps <= S2_RELOCK_FINE; i++) {
            float x = 0.0f, y = 0.0f;
            for (uint32_t t = 0u; t < taps; t++) { x += r->fre[i + t]; y += r->fim[i + t]; }
            if (x * x + y * y > best) { best = x * x + y * y; bre = x; bim = y; bi = i; }
        }
        s2_relock_stop(r);
        if (best < 14.0f * r->fpw * ((float)taps / (float)S2_RELOCK_FINE)) return 0;
        uint32_t at  = (r->base + (uint32_t)r->fine_at + 2u * bi) & mask;
        uint32_t lag = (wr - at) & mask;
        if (lag > 3u * S2_OFDM_TSYM && lag < 32768u) at = (at + (lag / S2_OFDM_TSYM - 2u) * S2_OFDM_TSYM) & mask;
        r->at     = at;
        r->cfo_hz = s2_unwrap_cp_cfo_hz(s2_atan2_cfo_q4_fs((int32_t)bre, (int32_t)bim, fe->fs_hz), fe->dsp_nco_base_hz,
                                        fe->fs_hz);
        r->found++;
        return 1;
    }
    s2_relock_pairs(fe, ring_base, mask, r->base, 8u, S2_RELOCK_COARSE, r->re, r->im, S2_RELOCK_LEAK, (float *)0);
    r->n++;
    if (r->n < S2_RELOCK_MIN || (r->n & 3u)) return 0;
    /* the mean of all places is a steady tone (LO leakage): off with it */
    float mr = 0.0f, mi = 0.0f;
    for (uint32_t c = 0u; c < S2_RELOCK_COARSE; c++) { mr += r->re[c]; mi += r->im[c]; }
    mr *= 4.0f / (float)S2_RELOCK_COARSE;
    mi *= 4.0f / (float)S2_RELOCK_COARSE;
    float pw[S2_RELOCK_COARSE], sum = 0.0f;
    uint32_t top = 0u;
    for (uint32_t c = 0u; c < S2_RELOCK_COARSE; c++) {
        float x = -mr, y = -mi;
        for (uint32_t t = 0u; t < 4u; t++) {
            const uint32_t q = (c + t < S2_RELOCK_COARSE) ? c + t : c + t - S2_RELOCK_COARSE;
            x += r->re[q];
            y += r->im[q];
        }
        pw[c] = x * x + y * y;
        sum  += pw[c];
        if (pw[c] > pw[top]) top = c;
    }
    for (uint32_t t = 0u; t < 11u; t++) sum -= pw[(top + S2_RELOCK_COARSE - 5u + t) % S2_RELOCK_COARSE];
    if (pw[top] * (float)(S2_RELOCK_COARSE - 11u) < S2_RELOCK_OUT * sum) return 0;
    r->fine    = 1u;
    r->fine_at = (int32_t)(top * 8u) - 12;
    r->fpw     = 0.0f;
    for (uint32_t c = 0u; c < S2_RELOCK_FINE; c++) r->fre[c] = r->fim[c] = 0.0f;
    return 0;
}

/* How far a place is from the demodulator's: -528 to 527 samples, whole symbols do not count */
static inline int32_t s2_relock_off(uint32_t at, uint32_t rd, uint32_t mask)
{
    int32_t d = (int32_t)((at - rd) & mask);
    if (d > (int32_t)(mask >> 1)) d -= (int32_t)(mask + 1u);
    d %= (int32_t)S2_OFDM_TSYM;
    if (d >= (int32_t)(S2_OFDM_TSYM / 2u)) d -= (int32_t)S2_OFDM_TSYM;
    if (d < -(int32_t)(S2_OFDM_TSYM / 2u)) d += (int32_t)S2_OFDM_TSYM;
    return d;
}

/* The carrier shift that fits what was proven before, + 100 (g_s2_shift_hint); 0: not known */
static inline int s2_relock_shift(struct s2_relock *r, const struct s2_auto_fe *fe)
{
    r->used = 0u;
    if (!r->on || !r->known) return 0;
    const int32_t sp   = (int32_t)(fe->fs_hz >> 10);
    const int32_t rest = r->total_hz - (fe->nco_init_hz - fe->nco_hz);
    const int32_t sh   = (rest >= 0) ? (rest + sp / 2) / sp : -((-rest + sp / 2) / sp);
    if (sh < -6 || sh > 6) return 0;
    r->used = 1u;
    return (int)sh + 100;
}

/* After every chunk. sure: its symbols come from the right place (the guard intervals agree) and are not all wrong */
static inline void s2_relock_note(struct s2_relock *r, uint32_t good, int sure, int sh, const struct s2_auto_fe *fe)
{
    if (good >= 24u && sure) {
        r->used = 0u;
        if (++r->good_run >= S2_RELOCK_PROVEN) {
            r->good_run = S2_RELOCK_PROVEN;
            r->total_hz = sh * (int32_t)(fe->fs_hz >> 10) + (fe->nco_init_hz - fe->nco_hz);
            r->known    = 1u;
        }
        return;
    }
    r->good_run = 0u;
}

/* The place is right, and still nothing for so long: another transmitter, find the shift out next time */
static inline void s2_relock_failed(struct s2_relock *r)
{
    if (r->used) r->known = 0u;
    r->used = 0u;
}

/* After every chunk: look on, or not. The demodulator is without its signal: for 10 ms no symbol was any good, or the
 * guard intervals do not agree and what comes is mostly wrong (the pilots are the same in every symbol, so they can look
 * good from a wrong place). 1: start anew at r->at. */
static int s2_relock_chunk(struct s2_relock *r, const struct s2_auto_fe *fe, uint32_t ring_base, uint32_t mask, uint32_t wr,
                           uint32_t rd, uint32_t *low_cp, uint32_t no_good, float evm, int locked)
{
    if (!r->on) return 0;
    if (locked && no_good < 8u && !(*low_cp >= 12u && evm > 0.25f)) {
        s2_relock_stop(r);
        return 0;
    }
    if (!s2_relock_look(r, fe, ring_base, mask, wr)) return 0;
    const int32_t d = s2_relock_off(r->at, rd, mask);
    if (d >= -S2_RELOCK_SAME && d <= S2_RELOCK_SAME) {
        r->held++;
        *low_cp = 0u;                   /* the signal is there and the place is right: hold on */
        if (no_good < 40u) return 0;
        s2_relock_failed(r);            /* but nothing comes of it: start anew here */
    }
    r->moved++;
    return 1;
}

#endif /* S2_RELOCK_H */
