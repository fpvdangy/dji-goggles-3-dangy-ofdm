/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * s2_cp_follow.h: 4-antenna weights that follow a moving aircraft (runs on the CP).
 *
 * The full build in s2_cp_mrc.h squares the comb pilots to lose their unknown sign, averages 32 symbols,
 * takes roots and unwraps them. That takes about 1.6 ms and is done every 128 symbols, so the DSP works
 * with weights that are up to 7 ms old. At walking pace the reflections have already changed by then.
 *
 * Here the channel of every antenna is kept at the 112 comb places and corrected with every bank of four
 * symbols. The continual pilots, whose sign is known, give a coarse channel for the same bank. It only has
 * to tell the sign of each comb pilot, which is the same for all antennas. New weights follow from the 112
 * places with straight lines between them. One build is short enough to be repeated every few banks.
 *
 * Frame: as in the full build, pilots are turned back by the symbol's common phase c and slope g, so the
 * result fits the rotation the AP sends to the DSP. On top a fixed delay is taken out ("turn"), so that
 * neighbouring places have nearly the same phase.
 *
 * Complex values are packed 16-bit pairs {low: real, high: imaginary} for the dual 16-bit instructions.
 */
#ifndef S2_CP_FOLLOW_H
#define S2_CP_FOLLOW_H

#include "s2_cp_mrc.h"

#define S2_CP_MRC_REQ_FOLLOW    0x100u  /* AP: keep following with this bank, publish when due */
#define S2_FOLLOW_N             112
#define S2_FOLLOW_COH_MIN       0.5f    /* below: start again from the continual pilots */
#define S2_FOLLOW_TURN_MAX      0.9f    /* rad over 40 carriers (3.7 samples) the delay may be off */

#if defined(__arm__) && !defined(__linux__)
#include <arm_acle.h>
#define fo_smusd(a, b)      ((int32_t)__smusd((int32_t)(a), (int32_t)(b)))
#define fo_smuadx(a, b)     ((int32_t)__smuadx((int32_t)(a), (int32_t)(b)))
#define fo_smuad(a, b)      ((int32_t)__smuad((int32_t)(a), (int32_t)(b)))
#define fo_smlald(a, b, s)  ((int64_t)__smlald((int32_t)(a), (int32_t)(b), (s)))
#define fo_half(a, b)       ((uint32_t)__shadd16((int32_t)(a), (int32_t)(b)))
#define fo_add(a, b)        ((uint32_t)__qadd16((int32_t)(a), (int32_t)(b)))
#define fo_sub(a, b)        ((uint32_t)__qsub16((int32_t)(a), (int32_t)(b)))
#else
static inline int32_t fo_l(uint32_t a) { return (int16_t)(uint16_t)a; }
static inline int32_t fo_h(uint32_t a) { return (int16_t)(uint16_t)(a >> 16); }
static inline int32_t fo_sat(int32_t v) { return v > 32767 ? 32767 : v < -32768 ? -32768 : v; }
static inline uint32_t fo_mk(int32_t l, int32_t h) { return (uint32_t)(uint16_t)l | ((uint32_t)(uint16_t)h << 16); }
static inline int32_t fo_smusd(uint32_t a, uint32_t b) { return fo_l(a) * fo_l(b) - fo_h(a) * fo_h(b); }
static inline int32_t fo_smuadx(uint32_t a, uint32_t b) { return (int32_t)((uint32_t)(fo_l(a) * fo_h(b)) + (uint32_t)(fo_h(a) * fo_l(b))); }
static inline int32_t fo_smuad(uint32_t a, uint32_t b) { return (int32_t)((uint32_t)(fo_l(a) * fo_l(b)) + (uint32_t)(fo_h(a) * fo_h(b))); }
static inline int64_t fo_smlald(uint32_t a, uint32_t b, int64_t s) { return s + (int64_t)fo_l(a) * fo_l(b) + (int64_t)fo_h(a) * fo_h(b); }
static inline uint32_t fo_half(uint32_t a, uint32_t b) { return fo_mk((fo_l(a) + fo_l(b)) >> 1, (fo_h(a) + fo_h(b)) >> 1); }
static inline uint32_t fo_add(uint32_t a, uint32_t b) { return fo_mk(fo_sat(fo_l(a) + fo_l(b)), fo_sat(fo_h(a) + fo_h(b))); }
static inline uint32_t fo_sub(uint32_t a, uint32_t b) { return fo_mk(fo_sat(fo_l(a) - fo_l(b)), fo_sat(fo_h(a) - fo_h(b))); }
#endif

/* Upper halves of two products: {re >> 16, im >> 16} */
static inline uint32_t fo_top(int32_t re, int32_t im)
{
    return ((uint32_t)re >> 16) | ((uint32_t)im & 0xffff0000u);
}
/* y * p, p a Q15 phasor */
static inline uint32_t fo_turn(uint32_t y, uint32_t p)
{
    return fo_top((int32_t)((uint32_t)fo_smusd(y, p) << 1), (int32_t)((uint32_t)fo_smuadx(y, p) << 1));
}
/* Phasor exp(j*a), clamped to Q15 so tiny minimax magnitude drift never wraps int16_t */
static inline uint32_t fo_q15(float cs, float sn)
{
    return ((uint32_t)(uint16_t)s2_clamp_i16((int32_t)(cs * 32760.0f)))
         | ((uint32_t)(uint16_t)s2_clamp_i16((int32_t)(sn * 32760.0f)) << 16);
}
/* Deterministic OpenOFDM comb-pilot sign mask (LFSR 0x2b1u, matching s2_cp_comb_sign in s2_cp_mrc.h):
 * 0xffffffffu when comb bin n has sign -1, 0u when +1. */
static inline uint32_t fo_comb_neg(uint32_t n)
{
    static const uint32_t k_comb_neg[4] = { 0x8f7655e0u, 0x7217494du, 0xbdc95d85u, 0x0000cb9cu };
    return 0u - ((k_comb_neg[n >> 5] >> (n & 31u)) & 1u);
}

struct s2_cp_follow {
    uint32_t on;                         /* s1, s2 hold a channel */
    uint8_t  known_mode;                 /* 1: exact 0x2b1u comb-pilot signs confirmed */
    uint8_t  known_hits;                 /* consecutive banks agreeing with 0x2b1u (>= 3 locks) */
    uint8_t  known_bad;                  /* consecutive low-coh resets while known_mode == 1 (>= 3 unlocks) */
    uint8_t  known_pad;
    float    coh;                        /* agreement with the continual pilots, 0..1 */
    float    turn;                       /* phase per carrier that the pilot reference left in: a plain delay */
    float    off_r, off_i;               /* what is left of it over 40 carriers */
    uint32_t s1[S2_FOLLOW_N][4];         /* channel, smoothed over banks, weight 1/4 for the new one ... */
    uint32_t s2[S2_FOLLOW_N][4];         /* ... and smoothed again: together they tell where it is going */
    uint32_t p[S2_FOLLOW_N][4];          /* coarse channel of this bank */
    uint32_t h[S2_FOLLOW_N][4];          /* where it will be when the weights are used */
    float    w[S2_FOLLOW_N][8];
    uint32_t q15[4][S2_FOLLOW_N];
    uint32_t mix[S2_FOLLOW_N];           /* shares of the continual pilots below and above, Q15 * 2/3 */
    uint8_t  seg[S2_FOLLOW_N];           /* the one below */
    uint8_t  near[24][2];                /* comb places next to a continual pilot */
    uint32_t tbl;
    struct s2_cp_irc irc;
};

static inline void s2_cp_follow_reset(struct s2_cp_follow *t)
{
    t->on = 0u;
    t->coh = 0.0f;
    t->known_mode = 0u;
    t->known_hits = 0u;
    t->known_bad = 0u;
    s2_cp_irc_reset(&t->irc);
}

static S2_DEMOD_NOINLINE void s2_cp_follow_tables(struct s2_cp_follow *t)
{
    int i = 0;
    for (int n = 0; n < S2_FOLLOW_N; n++) {
        const int k = -444 + 8 * n;
        while (i < 22 && k >= k_s2_ofdm_pilots[i + 1]) i++;
        t->seg[n] = (uint8_t)i;
        const float f = (float)(k - k_s2_ofdm_pilots[i]) / (float)(k_s2_ofdm_pilots[i + 1] - k_s2_ofdm_pilots[i]);
        const uint32_t hi = (uint32_t)(f * 21845.0f);               /* 2/3: pilots go to 4/3 with one doubling */
        t->mix[n] = (21845u - hi) | (hi << 16);
    }
    for (i = 0; i < 24; i++) {
        const int at = k_s2_ofdm_pilots[i] + 444;
        t->near[i][0] = (uint8_t)(at >> 3);
        t->near[i][1] = (uint8_t)((at + 7) >> 3);
    }
    t->tbl = 1u;
}

/*
 * The slope g is counted from the pilot reference, and that holds whatever delay the first symbols had.
 * The continual pilots are too far apart to be joined by lines before this delay is out: the best of
 * -24..+24 samples over all pilot pairs up to 48 carriers apart, then the pairs 40 apart for the rest.
 */
static S2_DEMOD_NOINLINE float s2_cp_follow_find_turn(const uint32_t q[24][4])
{
    float sr[5] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f }, si[5] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };  /* 16, 24 .. 48 */
    for (int i = 0; i < 23; i++) {
        const int d = k_s2_ofdm_pilots[i + 1] - k_s2_ofdm_pilots[i];
        if (d > 48 || (d & 7)) continue;
        const int x = (d >> 3) - 2;
        for (int a = 0; a < 4; a++) {
            const float r0 = (float)(int16_t)q[i][a], i0 = (float)((int32_t)q[i][a] >> 16);
            const float r1 = (float)(int16_t)q[i + 1][a], i1 = (float)((int32_t)q[i + 1][a] >> 16);
            sr[x] += r1 * r0 + i1 * i0;
            si[x] += i1 * r0 - r1 * i0;
        }
    }
    float best = -1e30f, turn = 0.0f;
    for (int m = -24; m <= 24; m++) {
        const float w = (float)m * (6.283185307f / 1024.0f);
        float v = 0.0f, cs, sn;
        for (int x = 0; x < 5; x++) {
            s2_sincosf_fast(w * (float)(16 + 8 * x), &sn, &cs);
            v += sr[x] * cs + si[x] * sn;
        }
        if (v > best) {
            best = v;
            turn = w;
        }
    }
    return turn + s2_wrapf(s2_atan2f(si[3], sr[3]) - 40.0f * turn) * (1.0f / 40.0f);
}

/* The FFT window moved by delta samples (see s2_cp_mrc_engine_shift_ref): only the delay is another one */
static inline void s2_cp_follow_shift(struct s2_cp_follow *t, int32_t delta)
{
    t->turn += (float)delta * (6.283185307f / 1024.0f);
}

/* Continual pilots of a bank, summed and halved often enough to stay in 16 bits; returns the symbols used */
static S2_DEMOD_NOINLINE uint32_t s2_cp_follow_pilots(const uint8_t *gpre, uint32_t n_syms, const uint8_t good[4],
                                                      const float c[4], const float g[4], float turn, uint32_t q[24][4],
                                                      struct s2_cp_irc *irc,
                                                      s2_cp_mrc_poll_fn poll_cb, void *poll_ctx)
{
    static const uint8_t k_step[23] = { 11, 10, 12, 8, 10, 4, 6, 8, 8, 10, 10, 28, 12, 6, 8, 6, 8, 12, 4, 8, 13, 10, 10 };
    const float wph = -0.04908738521234052f;
    const float k_inv = 1.0f / (32760.0f * 32768.0f);
    const uint32_t stride = s2_dem_gpre_sym_stride(4u);
    int32_t re[24][4], im[24][4];
    float zr[4][24][4], zi[4][24][4];
    uint32_t cnt = 0u;
    for (int i = 0; i < 24; i++) for (int a = 0; a < 4; a++) re[i][a] = im[i][a] = 0;
    for (uint32_t f = 0u; f < n_syms; f++) {
        if (!good[f]) continue;
        if (poll_cb) poll_cb(poll_ctx);
        cnt++;
        const float dk = wph - g[f] - turn;
        float cs, sn, uc[29], us[29];                              /* turns for 4, 8 .. carriers */
        s2_sincosf_fast(4.0f * dk, &us[1], &uc[1]);
        for (int m = 2; m < 14; m++) {
            uc[m] = uc[m - 1] * uc[1] - us[m - 1] * us[1];
            us[m] = uc[m - 1] * us[1] + us[m - 1] * uc[1];
        }
        s2_sincosf_fast(112.0f * dk, &us[28], &uc[28]);
        s2_sincosf_fast(dk * -444.0f + wph - c[f], &sn, &cs);
        const uint32_t *s = (const uint32_t *)(const void *)(gpre + f * stride);
        for (int i = 0; i < 24; i++) {
            const float sg = (float)k_s2_ofdm_pilot_signs[i];
            const uint32_t p = fo_q15(cs * sg, sn * sg);
            for (int a = 0; a < 4; a++) {
                const uint32_t y = s[(uint32_t)a * (S2_DEM_GPRE_ANT_OFF / 4u) + (uint32_t)i];
                const int32_t pr = fo_smusd(y, p), pi = fo_smuadx(y, p);
                re[i][a] += pr >> 2;
                im[i][a] += pi >> 2;
                if (irc && f < 4u) {
                    zr[f][i][a] = (float)pr * k_inv;
                    zi[f][i][a] = (float)pi * k_inv;
                }
            }
            if (i < 23) {
                const int m = k_step[i];
                const float nc = cs * uc[m] - sn * us[m];
                sn = cs * us[m] + sn * uc[m];
                cs = nc;
            }
        }
    }
    if (cnt == 0u) return 0u;
    if (irc) s2_cp_irc_ingest_pilots(irc, n_syms, good, zr, zi);
    if (cnt == 4u) {
        for (int i = 0; i < 24; i++) for (int a = 0; a < 4; a++) {
            q[i][a] = fo_top((int32_t)((uint32_t)re[i][a] << 1), (int32_t)((uint32_t)im[i][a] << 1));
        }
    } else {
        const int32_t m = (int32_t)(4u / cnt);                         /* 1: 4, 2: 2, 3: 4/3 */
        for (int i = 0; i < 24; i++) for (int a = 0; a < 4; a++) {
            const int32_t r = (cnt == 3u) ? re[i][a] + re[i][a] / 3 : re[i][a] * m;
            const int32_t j = (cnt == 3u) ? im[i][a] + im[i][a] / 3 : im[i][a] * m;
            q[i][a] = fo_top((int32_t)((uint32_t)r << 1), (int32_t)((uint32_t)j << 1));
        }
    }
    return cnt;
}

/*
 * One bank of 1..4 symbols. Symbols without a lock (good == 0) are left out.
 * poll_cb is called every few us: the AP must not wait for the CP to fetch the next bank.
 */
static S2_DEMOD_NOINLINE void s2_cp_follow_bank(struct s2_cp_follow *t, const uint8_t *gpre, uint32_t n_syms,
                                                const uint8_t use_full[4], const uint8_t pred_ph[4],
                                                const uint8_t ph[4], const uint8_t good[4],
                                                const float c[4], const float g[4],
                                                s2_cp_mrc_poll_fn poll_cb, void *poll_ctx)
{
    const float wph = -0.04908738521234052f;
    const uint32_t stride = s2_dem_gpre_sym_stride(4u);
    uint32_t q[24][4];

    if (!t->tbl) s2_cp_follow_tables(t);
    if (!t->on) t->turn = 0.0f;
    if (s2_cp_follow_pilots(gpre, n_syms, good, c, g, t->turn, q, &t->irc, poll_cb, poll_ctx) == 0u) return;
    if (poll_cb) poll_cb(poll_ctx);

    /* 1. Does the kept channel still fit the continual pilots, and is the delay still right? */
    if (t->on) {
        int64_t dot = 0, hh = 256, qq = 256;
        for (int i = 0; i < 24; i++) {
            const uint32_t *u = t->s1[t->near[i][0]], *v = t->s1[t->near[i][1]];
            for (int a = 0; a < 4; a++) {
                const uint32_t m = fo_half(u[a], v[a]);
                dot = fo_smlald(m, q[i][a], dot);
                hh = fo_smlald(m, m, hh);
                qq = fo_smlald(q[i][a], q[i][a], qq);
            }
        }
        t->coh = (float)(int32_t)(dot >> 8) / s2_sqrtf((float)(int32_t)(hh >> 8) * (float)(int32_t)(qq >> 8));
        static const uint8_t k_40[7] = { 1, 4, 9, 10, 21, 22, 0xffu };  /* pilots with the next one 40 carriers on */
        float r = 0.0f, j = 0.0f;
        for (const uint8_t *x = k_40; *x != 0xffu; x++) for (int a = 0; a < 4; a++) {
            const uint32_t u = q[*x][a], v = q[*x + 1][a], cu = (u & 0xffffu) | ((0u - (u >> 16)) << 16);
            r += (float)fo_smuad(v, u);
            j += (float)fo_smuadx(v, cu);
        }
        t->off_r += 0.1f * (r - t->off_r);
        t->off_i += 0.1f * (j - t->off_i);
        const float lim = 1.2601582f * t->off_r;                       /* tan(S2_FOLLOW_TURN_MAX) */
        if (t->coh < S2_FOLLOW_COH_MIN || t->off_r <= 0.0f || t->off_i > lim || t->off_i < -lim) {
            int keep = 0;
            if (t->irc.ready) {
                uint32_t m_pil[24][4];
                for (int i = 0; i < 24; i++) {
                    const uint32_t *u = t->s1[t->near[i][0]], *v = t->s1[t->near[i][1]];
                    for (int a = 0; a < 4; a++) m_pil[i][a] = fo_half(u[a], v[a]);
                }
                float wcoh = 0.0f, wr = 0.0f, wj = 0.0f;
                if (s2_cp_irc_pilot_coh(&t->irc, m_pil, q, &wcoh, &wr, &wj)) {
                    const float wlim = 1.2601582f * wr;
                    if (wcoh >= S2_FOLLOW_COH_MIN && wr > 0.0f && wj <= wlim && wj >= -wlim) {
                        t->coh = wcoh;
                        t->off_r = 1.0f;
                        t->off_i = 0.0f;
                        keep = 1;
                    }
                }
            }
            if (!keep) {
                /* The search covers +-24 samples from no delay at all, or noise would walk away with it bank by bank */
                if (t->known_mode && ++t->known_bad >= 3u) {
                    t->known_mode = 0u;
                    t->known_hits = 0u;
                    t->known_bad = 0u;
                }
                t->on = 0u;
                t->turn = 0.0f;
                (void)s2_cp_follow_pilots(gpre, n_syms, good, c, g, 0.0f, q, (struct s2_cp_irc *)0, poll_cb, poll_ctx);
            }
        }
    }
    const uint32_t fresh = !t->on;
    if (fresh) {
        /* Anew: find the delay, take it out of the sums, begin with the coarse channel */
        const float more = s2_cp_follow_find_turn(q);
        for (int i = 0; i < 24; i++) {
            float cs, sn;
            s2_sincosf_fast(-more * (float)k_s2_ofdm_pilots[i], &sn, &cs);
            const uint32_t p = fo_q15(cs, sn);
            for (int a = 0; a < 4; a++) q[i][a] = fo_turn(q[i][a], p);
        }
        t->turn += more;
        t->off_r = 1.0f;
        t->off_i = 0.0f;
        t->on = 1u;
    }

    /* 2. Coarse channel at the comb places (a comb pilot is sent 4/3 as strong).
     *    Not needed when already initialized and exact 0x2b1u comb signs are locked. */
    if (fresh || !t->known_mode) {
        for (int n = 0; n < S2_FOLLOW_N; n++) {
            if (poll_cb && (n & 31) == 0) poll_cb(poll_ctx);
            const uint32_t *u = q[t->seg[n]], *v = u + 4, mix = t->mix[n];
            uint32_t *p = t->p[n];
            for (int a = 0; a < 4; a++) {
                const uint32_t rr = (u[a] & 0xffffu) | (v[a] << 16), ii = (u[a] >> 16) | (v[a] & 0xffff0000u);
                p[a] = fo_top((int32_t)((uint32_t)fo_smuad(rr, mix) << 2), (int32_t)((uint32_t)fo_smuad(ii, mix) << 2));
            }
        }
        if (fresh) {
            for (int n = 0; n < S2_FOLLOW_N; n++) for (int a = 0; a < 4; a++) t->s1[n][a] = t->s2[n][a] = t->p[n][a];
        }
    }

    /* 3. Comb pilots: exact 0x2b1u sign once confirmed, otherwise blind vote from all antennas together */
    const uint32_t known = t->known_mode;
    uint32_t k_match = 0u, k_total = 0u;
    for (uint32_t f = 0u; f < n_syms; f++) {
        if (!good[f] || (!use_full[f] && ph[f] != pred_ph[f])) continue;
        if (poll_cb) poll_cb(poll_ctx);
        const uint32_t first = ph[f] & 3u, step = use_full[f] ? 4u : 1u;
        const float dk = wph - g[f] - t->turn;
        float cs, sn, dc, ds;
        s2_sincosf_fast(dk * (float)(-444 + 8 * (int)first) + wph - c[f], &sn, &cs);
        s2_sincosf_fast(32.0f * dk, &ds, &dc);
        const uint32_t *y = (const uint32_t *)(const void *)(gpre + f * stride) + 35u + (use_full[f] ? first : 0u);
        for (uint32_t n = first; n < (uint32_t)S2_FOLLOW_N; n += 4u, y += step) {
            const uint32_t p = fo_q15(cs, sn);
            const float nc = cs * dc - sn * ds;
            sn = cs * ds + sn * dc;
            cs = nc;
            if (poll_cb && n - first == 56u) poll_cb(poll_ctx);
            if (n == 55u || n == 56u) continue;                        /* nothing is sent around the centre */
            uint32_t *s1 = t->s1[n], *s2 = t->s2[n], e[4];
            uint32_t neg;
            if (known) {
                for (uint32_t a = 0u; a < 4u; a++) e[a] = fo_turn(y[a * (S2_DEM_GPRE_ANT_OFF / 4u)], p);
                neg = fo_comb_neg(n);
                if (((n >> 2) & 1u) == 0u) {
                    const uint32_t *u = q[t->seg[n]];
                    if (t->irc.active_irc) {
                        uint32_t xs[4], rf[4];
                        for (uint32_t a = 0u; a < 4u; a++) {
                            xs[a] = fo_sub(e[a] ^ neg, neg);
                            rf[a] = fo_half(u[a], u[4u + a]);
                        }
                        k_total++;
                        if (s2_cp_irc_dot_q15(&t->irc.p[s2_irc_comb_band((int)n)], xs, rf) >= 0.0f) k_match++;
                    } else {
                        int32_t v = 0;
                        for (uint32_t a = 0u; a < 4u; a++) v += fo_smuad(fo_sub(e[a] ^ neg, neg), fo_half(u[a], u[4u + a])) >> 2;
                        k_total++;
                        if (v >= 0) k_match++;
                    }
                }
            } else {
                const uint32_t *pc = t->p[n];
                int64_t d = 0;
                for (uint32_t a = 0u; a < 4u; a++) {
                    e[a] = fo_turn(y[a * (S2_DEM_GPRE_ANT_OFF / 4u)], p);
                    d = fo_smlald(e[a], fo_half(pc[a], fo_half(pc[a], s1[a])), d);
                }
                neg = (uint32_t)((int32_t)(d >> 32) >> 31);
                k_total++;
                if (neg == fo_comb_neg(n)) k_match++;
            }
            /* the continual pilots at 0, 101, 106 and 111 are as strong as the comb pilots (measured in real.bin) */
            for (uint32_t a = 0u; a < 4u; a++) {
                const uint32_t x = fo_sub(e[a] ^ neg, neg);
                const uint32_t u = fo_half(s1[a], fo_half(s1[a], x));
                s1[a] = u;
                s2[a] = fo_half(s2[a], fo_half(s2[a], u));
            }
        }
    }
    if (known) {
        if (k_total >= 32u && t->coh >= 0.5f) {
            if (k_match * 20u < k_total * 13u) {
                if (++t->known_bad >= 4u) {
                    t->known_mode = 0u;
                    t->known_hits = 0u;
                    t->known_bad = 0u;
                }
            } else if (t->known_bad > 0u) {
                t->known_bad--;
            }
        }
    } else if (k_total >= 80u && t->coh >= 0.7f) {
        if (k_match * 10u >= k_total * 8u) {
            if (++t->known_hits >= 3u) {
                t->known_mode = 1u;
                t->known_bad = 0u;
            }
        } else {
            t->known_hits = 0u;
        }
    }
}

/* Eight carriers from a to b: the middle is put back on the arc, quarters are halves of halves */
static inline uint32_t *fo_line(uint32_t *o, uint32_t a, uint32_t b, int32_t sec)
{
    const uint32_t h = fo_half(a, b);
    const uint32_t m = fo_add(h, fo_top((int32_t)(int16_t)h * sec, ((int32_t)h >> 16) * sec));
    const uint32_t l = fo_half(a, m), r = fo_half(m, b);
    o[0] = a;
    o[1] = fo_half(a, l);
    o[2] = l;
    o[3] = fo_half(l, m);
    o[4] = m;
    o[5] = fo_half(m, r);
    o[6] = r;
    o[7] = fo_half(r, b);
    return o + 8;
}

/* Weights from the kept channel, slope g_cur baked in. Same scaling rules and results as the full build. */
static S2_DEMOD_NOINLINE void s2_cp_follow_weights(struct s2_cp_follow *t, struct s2_cp_mrc_engine *e, float g_cur,
                                                   uint32_t clip_mask, const float noise_in[4], int16_t *w_out,
                                                   s2_cp_mrc_poll_fn poll_cb, void *poll_ctx)
{
    const float wph = -0.04908738521234052f;
    const float step = g_cur - wph + t->turn;                       /* phase of the weights from carrier to carrier */
    uint32_t active = 0xfu & ~clip_mask;
    if (active == 0u) active = 0xfu;
    e->used_mask = active;

    float pw[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    s2_cp_irc_prepare(&t->irc, active, noise_in);
    for (int a = 0; a < 4; a++) {
        e->wn[a] = 0.25f * (t->irc.p[0].d[a] + t->irc.p[1].d[a] + t->irc.p[2].d[a] + t->irc.p[3].d[a]);
    }

    /* 1. Three banks on: level 2*s1 - s2 and three times the trend (s1 - s2) / 3. All of t is read here, before
     *    poll_cb can bring a new bank. */
    for (int n = 0; n < S2_FOLLOW_N; n++) for (int a = 0; a < 4; a++) {
        const uint32_t s = t->s1[n][a], d = fo_sub(s, t->s2[n][a]);
        t->h[n][a] = fo_add(s, fo_add(d, d));
    }
    for (int a = 0; a < 4; a++) {                                  /* around the centre: thirds from 54 to 57 */
        const uint32_t u = t->h[54][a], v = t->h[57][a];
        const int32_t r0 = (int16_t)u, r3 = (int16_t)v, i0 = (int32_t)u >> 16, i3 = (int32_t)v >> 16;
        t->h[55][a] = fo_top((r0 * 2 + r3) * 21845, (i0 * 2 + i3) * 21845);
        t->h[56][a] = fo_top((r0 + r3 * 2) * 21845, (i0 + i3 * 2) * 21845);
    }
    if (poll_cb) poll_cb(poll_ctx);

    /* 2. Half of each place and a quarter of each neighbour; sub-band MMSE-IRC (shrinks to MRC); delay & slope back in */
    float cs, sn, dc, ds, mx = 1e-30f, sum = 0.0f;
    s2_sincosf_fast(-444.0f * step - wph, &sn, &cs);
    s2_sincosf_fast(8.0f * step, &ds, &dc);
    for (int n = 0; n < S2_FOLLOW_N; n++) {
        const uint32_t *h0 = t->h[(n > 0) ? n - 1 : 0], *h1 = t->h[n], *h2 = t->h[(n < S2_FOLLOW_N - 1) ? n + 1 : n];
        const uint32_t b = s2_irc_comb_band(n);
        float hr[4], hi[4], ur[4], ui[4], l1 = 0.0f;
        if (poll_cb && (n & 15) == 15) poll_cb(poll_ctx);
        for (int a = 0; a < 4; a++) {
            const uint32_t h = fo_half(h1[a], fo_half(h0[a], h2[a]));
            hr[a] = (float)(int16_t)h;
            hi[a] = (float)((int32_t)h >> 16);
        }
        const float den = s2_fmaxf(s2_cp_irc_apply(&t->irc.p[b], hr, hi, ur, ui), 0.0f) + 1e-9f;
        const float inv = 1.0f / den;
        const float ic = inv * cs, is = inv * sn;
        for (int a = 0; a < 4; a++) {
            const float x = ur[a] * ic - ui[a] * is, y = ur[a] * is + ui[a] * ic;
            const float ax = s2_fabsf(x), ay = s2_fabsf(y), l = ax + ay;
            t->w[n][2 * a] = x;
            t->w[n][2 * a + 1] = y;
            pw[a] += s2_fmaxf(hr[a] * ur[a] + hi[a] * ui[a], 0.0f) * inv;
            if (ax > mx) mx = ax;
            if (ay > mx) mx = ay;
            if (l > l1) l1 = l;
        }
        sum += l1;
        const float nc = cs * dc - sn * ds;
        sn = cs * ds + sn * dc;
        cs = nc;
    }
    {
        float psum = pw[0] + pw[1] + pw[2] + pw[3];
        if (psum > 1e-30f) {
            for (int a = 0; a < 4; a++) e->share[a] = pw[a] / psum;
        } else {
            for (int a = 0; a < 4; a++) e->share[a] = 0.0f;
        }
    }

    /* 3. One scale for all, to 16 bits */
    const float mean = sum * (1.0f / (float)S2_FOLLOW_N);
    const float sc = 28672.0f / s2_fmaxf(s2_fminf(mx, 3.0f * mean), 1e-30f);
    const float lim2 = 32000.0f * 32000.0f;
    for (int n = 0; n < S2_FOLLOW_N; n++) {
        if (poll_cb && (n & 15) == 15) poll_cb(poll_ctx);
        for (int a = 0; a < 4; a++) {
            float x = t->w[n][2 * a] * sc, y = t->w[n][2 * a + 1] * sc;
            const float m2 = x * x + y * y;
            if (m2 > lim2) {
                const float k = 32000.0f / s2_sqrtf(m2);
                x *= k;
                y *= k;
            }
            t->q15[a][n] = ((uint32_t)(int32_t)x & 0xffffu) | ((uint32_t)(int32_t)y << 16);
        }
    }

    /* 4. All carriers. The bins run on and wrap once at 1024, between places 54 and 57. */
    float hs, hc;
    s2_sincosf_fast(4.0f * step, &hs, &hc);
    const int32_t sec = (int32_t)((1.0f / ((hc > 0.7f) ? hc : 0.7f) - 1.0f) * 65536.0f);
    const uint32_t b0 = (uint32_t)s2_demod_fft_bin(0, e->sh);
    for (int a = 0; a < 4; a++) {
        uint32_t *w = (uint32_t *)(void *)(w_out + a * 2048), *o = w + b0, mid[25];
        const uint32_t *v = t->q15[a];
        if (poll_cb) poll_cb(poll_ctx);
        for (int n = 0; n < 54; n++) o = fo_line(o, v[n], v[n + 1], sec);
        uint32_t *m = mid;
        if (poll_cb) poll_cb(poll_ctx);
        for (int n = 54; n < 57; n++) m = fo_line(m, v[n], v[n + 1], sec);
        for (uint32_t j = 0u; j < 24u; j++) w[(b0 + 432u + j) & 1023u] = mid[j];
        o = w + ((b0 + 456u) & 1023u);
        for (int n = 57; n < S2_FOLLOW_N - 1; n++) o = fo_line(o, v[n], v[n + 1], sec);
        *o++ = v[S2_FOLLOW_N - 1];
        while (o < w + b0) *o++ = 0u;
    }

    e->last_w_ratio = (e->last_w_sc > 0.0f) ? (sc / e->last_w_sc) : 1.0f;
    e->last_w_sc = sc;
    e->g_baked = g_cur;
    e->agree_coh = t->coh;
    e->weights_valid = 1u;
}

#endif
