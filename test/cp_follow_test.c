/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* 4-antenna weights that follow (fw/ant4/hook/s2/s2_cp_follow.h): made-up pilots through known channels. What the weights
 * make of those channels has to be one and the same real number on every data carrier.
 * cc -std=gnu11 -O1 -fsanitize=address,undefined -o t test/cp_follow_test.c -lm && ./t
 * The same once more with -DS2_CP_FOLLOW_FAST=1: s2_cp_follow2.h, the image of "Faster weights that follow";
 * and with -DS2_CP_FOLLOW_EVERY2=1 as well; and with -DS2_FOLLOW2_LEAD=1u -DS2_FOLLOW2_SPAN=0u: that of "Steadier picture
 * in motion", used three banks nearer. */
#include <assert.h>
#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#ifdef S2_CP_FOLLOW_FAST
#include "../fw/ant4/hook/s2/s2_cp_follow2.h"
enum { FAST = 1, NEARER = (S2_FOLLOW2_LEAD == 1u) ? 3 : 0 };
static struct s2_cp_follow2 t;
static uint32_t count;                  /* the number of a bank need not be the one that the channel is made for */
#define FOLLOW_BANK(...) s2_cp_follow2_bank(&t, count++, __VA_ARGS__)
#ifdef S2_CP_FOLLOW_EVERY2              /* worked out first, written later */
#define s2_cp_follow_weights(t, e, g, clip, noise, w, poll, ctx) do { \
    s2_cp_follow2_weights(t, e, g, clip, noise, (int16_t *)0, poll, ctx); \
    s2_cp_follow2_write(t, e, w, poll, ctx); } while (0)
#else
#define s2_cp_follow_weights(t, ...) s2_cp_follow2_weights(t, __VA_ARGS__)
#endif
#define s2_cp_follow_reset s2_cp_follow2_reset
#define s2_cp_follow_shift s2_cp_follow2_shift
#else
#include "../fw/ant4/hook/s2/s2_cp_follow.h"
enum { FAST = 0, NEARER = 0 };
static struct s2_cp_follow t;
#define FOLLOW_BANK(...) s2_cp_follow_bank(&t, __VA_ARGS__)
#endif

typedef float complex cf;
static struct s2_cp_mrc_engine e;
static int16_t w[4 * 2048];
static uint8_t gpre[4 * 4 * S2_DEM_GPRE_ANT_OFF] __attribute__((aligned(8)));
static unsigned long long rs = 88172645463325252ull;
static unsigned rnd(void) { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (unsigned)(rs >> 20); }
static float uni(void) { return (float)(rnd() & 0xffff) / 65536.0f; }
static float gau(void) { return sqrtf(-2.0f * logf(uni() + 1e-6f)) * cosf(6.2831853f * uni()); }
static int calls;
static int poll_count(void *c) { (void)c; calls++; return 0; }

/* Two paths per antenna; the second one fd Hz off the first, and every antenna with a phase rate of its own */
static float delay = 0.0f, fd = 0.0f, noise = 0.0f, off_g = 0.0f;
static int use_known_signs = 0;
static float amp[4] = { 1.0f, 0.8f, 0.5f, 0.9f };
static cf chan(int a, int k, int sym)
{
    const float T = (float)sym * 1056.0f / 27e6f, p = 6.2831853f;
    cf h = cexpf(I * (1.1f * (float)a + p * fd * 0.5f * (float)(a - 1) * T));
    h += 0.4f * cexpf(I * (2.3f * (float)a + p * fd * T - p * 5.0f * (float)k / 1024.0f));
    return 0.06f * amp[a] * h * cexpf(-I * p * delay * (float)k / 1024.0f);
}

static void bank(int b, uint32_t mask)
{
    uint8_t uf[4], ph[4], good[4];
    float c[4], g[4];
    for (int f = 0; f < 4; f++) {
        const int sym = 4 * b + f;
        uf[f] = (sym & 31) == 0;
        ph[f] = (uint8_t)((4 - (sym & 3)) & 3);
        good[f] = (mask >> f) & 1u;
        c[f] = 6.2831853f * uni() - 3.1415927f;
        g[f] = 0.01f * (uni() - 0.5f) + off_g;
        /* what the antennas hear: channel, the window 8 samples early, this symbol's phase and slope */
        for (int a = 0; a < 4; a++) {
            int16_t *y = (int16_t *)(void *)(gpre + (unsigned)f * s2_dem_gpre_sym_stride(4u) + (unsigned)a * S2_DEM_GPRE_ANT_OFF);
            const int n = uf[f] ? 148 : 64;
            for (int i = 0; i < n; i++) {
                int k;
                float s = 0.0f;
                if (i < 24) { k = k_s2_ofdm_pilots[i]; s = k_s2_ofdm_pilot_signs[i]; }
                else if (i < 35) k = -8 + (i - 24) + (i - 24 >= 8);
                else {
                    const int m = uf[f] ? i - 35 : ph[f] + 4 * (i - 35);
                    k = -444 + 8 * m;
                    s = use_known_signs
                        ? (fo_comb_neg((uint32_t)m) ? -1.3333333f : 1.3333333f)
                        : ((((unsigned)(m * 7919 + sym * 104729) >> 3) & 1u) ? 1.3333333f : -1.3333333f);
                    if (m > 111 || m == 55 || m == 56) s = 0.0f;
                    for (int p = 0; p < 24; p++) if (k_s2_ofdm_pilots[p] == k) s = 1.3333333f * k_s2_ofdm_pilot_signs[p]; /* as strong as a comb pilot (real.bin) */
                }
                cf v = s * chan(a, k, sym) * cexpf(I * (c[f] + g[f] * (float)k + 0.04908738521f * (float)(k + 1)));
                v += noise * (gau() + I * gau());
                y[2 * i] = (int16_t)lrintf(crealf(v) * 32767.0f);
                y[2 * i + 1] = (int16_t)lrintf(cimagf(v) * 32767.0f);
            }
        }
    }
    FOLLOW_BANK(gpre, 4, uf, ph, ph, good, c, g, poll_count, 0);
}

static int any_phase;                   /* a turn of all carriers alike is taken out symbol by symbol, not by the weights */
/* Error in dB of sum(conj(W) * h) against its own mean, over the data carriers, for weights used from bank b on */
static float check(int b, int sh, uint32_t clip)
{
    static const float n[4] = { 1e-6f, 1e-6f, 1e-6f, 1e-6f };
    const float gc = 0.004f;
    e.sh = sh;
    s2_cp_follow_weights(&t, &e, gc, clip, n, w, poll_count, 0);
    cf z[889], m = 0;
    int cnt = 0;
    for (int j = 0; j < 889; j++) {
        const int k = j - 444, f = s2_demod_fft_bin(j, sh);
        z[j] = 0;
        if (k > -12 && k < 12) continue;
        for (int a = 0; a < 4; a++) {
            const cf W = (float)w[a * 2048 + 2 * f] + I * (float)w[a * 2048 + 2 * f + 1];
            if (clip & (1u << a)) assert(W == 0);
            z[j] += conjf(W) * chan(a, k, 4 * b + 2) * cexpf(I * (gc * (float)k + 0.04908738521f * (float)(k + 1)));
        }
        m += z[j];
        cnt++;
    }
    m /= (float)cnt;
    float err = 0.0f;
    for (int j = 0; j < 889; j++) if (j <= 432 || j >= 456) err += cabsf(z[j] - m) * cabsf(z[j] - m);
    for (int a = 0; a < 4; a++) for (int j = 889; j < 1024; j++) {
        const int f = (s2_demod_fft_bin(0, sh) + j) & 1023;
        assert(w[a * 2048 + 2 * f] == 0 && w[a * 2048 + 2 * f + 1] == 0);
    }
    assert(any_phase || (crealf(m) > 0.0f && fabsf(cimagf(m)) < 0.2f * crealf(m)));
    return 10.0f * log10f(err / (float)cnt / (cabsf(m) * cabsf(m)));
}

static void begin(void)
{
    s2_cp_follow_reset(&t);
    s2_cp_mrc_engine_reset(&e, 4u, 0, 12u, 1u, 1u);
}

int main(void)
{
    float worst = -99.0f;
    /* standing still, any delay the reference may have left in, any carrier shift */
    for (int d = -12; d <= 12; d += 3) for (int sh = -6; sh <= 6; sh += 3) {
        begin();
        delay = (float)d;
        for (int b = 0; b < 40; b++) bank(b, 15u);
        const float x = check(40, sh, 0u);
        assert(t.coh > 0.9f);
        if (x > worst) worst = x;
    }
    printf("still: worst %.1f dB\n", worst);
    assert(worst < -26.0f);
    /* moving: used three banks after the last pilots */
    delay = 4.0f;
    for (int hz = 15; hz <= 100; hz += 5) {
        fd = (float)hz;
        begin();
        worst = -99.0f;
        for (int b = 0; b < 400; b++) {
            bank(b, 15u);
            if (b > 30 && b % 3 == 0) { const float x = check(b + 3 - NEARER, -1, 0u); if (x > worst) worst = x; }
        }
        if (hz % 25 == 0 || hz == 15) printf("%3d Hz: worst %.1f dB\n", hz, worst);
        assert(worst < (hz <= 60 ? -20.0f : -14.0f));
    }
    /* fast and clean, then slow and noisy: the forecast fits itself to either, the fixed one to neither */
    static const struct { float hz, noise, fixed, fast; } k_both[4] = {
        { 200.0f, 0.0005f, -12.0f, -22.0f }, { 300.0f, 0.0005f, -6.0f, -15.0f }, { 0.0f, 0.006f, -29.0f, -38.0f }, { 20.0f, 0.006f, -29.0f, -31.0f } };
    any_phase = 1;
    for (int i = 0; i < 4; i++) {
        fd = k_both[i].hz;
        noise = k_both[i].noise;
        begin();
        float sum = 0.0f;
        int n = 0;
        for (int b = 0; b < 600; b++) {
            bank(b, 15u);
            if (b > 200 && b % 3 == 0) { sum += powf(10.0f, 0.1f * check(b + 4 - NEARER, -1, 0u)); n++; }
        }
        const float m = 10.0f * log10f(sum / (float)n);
        printf("%3.0f Hz, noise %.4f: mean %.1f dB\n", fd, noise, m);
        assert(m < (FAST ? k_both[i].fast : k_both[i].fixed));
    }
    any_phase = 0;
    /* noise, an overdriven antenna left out, symbols without a lock */
    fd = 20.0f;
    noise = 0.006f;                                       /* about 17 dB on the strongest antenna */
    begin();
    for (int b = 0; b < 200; b++) bank(b, (b % 7 == 3) ? 5u : (b % 11 == 4) ? 0u : 15u);
    const float x = check(203, 2, 2u);
    printf("noise, gaps, three antennas: %.1f dB\n", x);
    assert(x < -15.0f);
    noise = 0.0f;
    /* the signal is gone and comes back with another channel and another delay: found again within a few banks */
    fd = 0.0f;
    begin();
    for (int b = 0; b < 30; b++) bank(b, 15u);
    delay = -6.0f;
    for (int a = 0; a < 4; a++) amp[a] = 1.3f - amp[a];
    for (int b = 30; b < 42; b++) bank(b, 15u);
    const float y = check(42, 0, 0u);
    printf("another channel, 12 banks on: %.1f dB\n", y);
    assert(y < -20.0f);
    /* the window moved by two samples: the delay moves along, the channel is kept */
    s2_cp_follow_shift(&t, 2);
    delay = -8.0f;
    bank(42, 15u);
    assert(t.coh > 0.95f);
    assert(check(43, 0, 0u) < -20.0f);
    /* a long gap with nothing but noise, which now and then passes for a lock: found again at once afterwards */
    for (int i = 0; i < 8; i++) {
        const float was[4] = { amp[0], amp[1], amp[2], amp[3] };
        for (int a = 0; a < 4; a++) amp[a] = 0.0f;
        noise = 0.02f;
        for (int b = 0; b < 2000; b++) bank(b, 1u << (b & 3));
        for (int a = 0; a < 4; a++) amp[a] = was[a];
        noise = 0.0f;
        delay = (float)(3 * i - 12);
        for (int b = 0; b < 3; b++) bank(b, 15u);
        assert(t.coh > 0.9f && check(3, -1, 0u) < -20.0f);
    }
    /* nothing but zeros must not lead to anything undefined */
    memset(gpre, 0, sizeof gpre);
    const uint8_t u0[4] = { 0 }, g1[4] = { 1, 1, 1, 1 };
    const float z0[4] = { 0 };
    for (int i = 0; i < 20; i++) FOLLOW_BANK(gpre, 4, u0, u0, u0, g1, z0, z0, 0, 0);
    s2_cp_follow_weights(&t, &e, 0.0f, 0u, z0, w, 0, 0);
    /* full scale neither */
    for (unsigned i = 0; i < sizeof gpre / 2; i++) ((int16_t *)(void *)gpre)[i] = (i & 1) ? 32767 : -32768;
    for (int i = 0; i < 20; i++) FOLLOW_BANK(gpre, 4, u0, u0, u0, g1, z0, z0, 0, 0);
    s2_cp_follow_weights(&t, &e, 0.0f, 0u, z0, w, 0, 0);
    assert(calls > 0);
    assert(t.known_mode == 0u);  /* random comb signs must never false-lock 0x2b1u known_mode */

    /* Known 0x2b1u comb-pilot signs (real HDZero VTX): auto-locks within 5 banks, improves low-SNR tracking,
     * and unlocks cleanly if the transmitter switches back to non-0x2b1u signs without a reset. */
    use_known_signs = 1;
    delay = 4.0f;
    fd = 20.0f;
    noise = 0.002f;
    begin();
    for (int b = 0; b < 8; b++) bank(b, 15u);
    assert(t.known_mode == 1u);
    /* Edge-of-range noise (where blind sign voting starts flipping signs): compare known_mode vs blind */
    any_phase = 1;
    noise = 0.065f;
    float sum_k = 0.0f, sum_b = 0.0f;
    int nk = 0, nb = 0;
    for (int b = 8; b < 260; b++) {
        bank(b, 15u);
        if (b > 60 && b % 3 == 0) { sum_k += powf(10.0f, 0.1f * check(b + 3 - NEARER, -1, 0u)); nk++; }
    }
    const float db_k = 10.0f * log10f(sum_k / (float)nk);
    /* Same edge-of-range run with blind random signs */
    use_known_signs = 0;
    begin();
    noise = 0.002f;
    for (int b = 0; b < 8; b++) bank(b, 15u);
    assert(t.known_mode == 0u);
    noise = 0.065f;
    for (int b = 8; b < 260; b++) {
        bank(b, 15u);
        if (b > 60 && b % 3 == 0) { sum_b += powf(10.0f, 0.1f * check(b + 3 - NEARER, -1, 0u)); nb++; }
    }
    const float db_b = 10.0f * log10f(sum_b / (float)nb);
    printf("0x2b1u edge-of-range noise: known %.1f dB vs blind %.1f dB\n", db_k, db_b);
    fflush(stdout);
    assert(db_k < db_b - 0.5f);
    any_phase = 0;

    /* Mid-stream switch from 0x2b1u to non-0x2b1u without reset: must unlock and recover */
    use_known_signs = 1;
    noise = 0.0f;
    fd = 0.0f;
    begin();
    for (int b = 0; b < 10; b++) bank(b, 15u);
    assert(t.known_mode == 1u);
    use_known_signs = 0;
    for (int b = 10; b < 40; b++) bank(b, 15u);
    assert(t.known_mode == 0u);
    assert(t.coh > 0.9f && check(40, -1, 0u) < -20.0f);

    puts("cp_follow_test: ok");
    return 0;
}
