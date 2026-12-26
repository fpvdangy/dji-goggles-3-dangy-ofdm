/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * s2_cp_follow2.h: the weights that follow, for fast motion (runs on the CP; picked by S2_CP_FOLLOW_FAST in cp_ofdm.c).
 *
 * s2_cp_follow.h smooths with a fixed step and looks a fixed way ahead. That is right for one speed and one noise only.
 * Here every comb place keeps three averages of its channel: a quick one, one behind it and a slow one. The forecast is a
 * mix of the three, and the mix is measured: what the averages were three to five banks ago is compared with what is
 * received now, over a few places of every bank, and the mix with the least error is taken (least squares, over the last
 * 64 banks). In noise that comes out as a long average, in motion as a line through the last few banks, and in between as
 * whatever fits.
 *
 * It is also less work, so that the processor has more in hand: sums in 16 bits, the pilots' signs told without a coarse
 * channel at every place, one pass for size and scale.
 *
 * Frame, packing and helpers are those of s2_cp_follow.h.
 */
#ifndef S2_CP_FOLLOW2_H
#define S2_CP_FOLLOW2_H

#include "s2_cp_follow.h"

/* Where the symbols wait for their weights (S2_DEM_DELAY in ap_ofdm.c) the lead is less. */
#ifndef S2_FOLLOW2_LEAD
#define S2_FOLLOW2_LEAD     3u      /* banks from the last pilots to the first use of the weights; odd */
#endif
#ifndef S2_FOLLOW2_SPAN
#define S2_FOLLOW2_SPAN     2u      /* and so many more, every other time: 2 or 0 */
#endif
#define S2_FOLLOW2_TRAIN    14      /* places compared in a bank, every 8th */
#define S2_FOLLOW2_FORGET   (1.0f / 64.0f)
#ifndef S2_FOLLOW2_OWN
#define S2_FOLLOW2_OWN      7282    /* weight of the quick average in a pilot's sign; 21845 for the continual pilots */
#endif
#define S2_FOLLOW2_RIDGE    7e-5f   /* pulls towards the quick average where the three cannot be told apart */

#if defined(__arm__) && !defined(__linux__)
#define fo_smlsd(a, b, s)   ((int32_t)__smlsd((int32_t)(a), (int32_t)(b), (s)))
#define fo_smladx(a, b, s)  ((int32_t)__smladx((int32_t)(a), (int32_t)(b), (s)))
#define fo_smlad(a, b, s)   ((int32_t)__smlad((int32_t)(a), (int32_t)(b), (s)))
#define fo_lo16(v, sh)      ((uint32_t)__ssat((v) >> (sh), 16) & 0xffffu)
#define fo_hi16(v, sh)      ((uint32_t)__ssat((v) >> (sh), 16) << 16)
#else
static inline int32_t fo_smlsd(uint32_t a, uint32_t b, int32_t s) { return (int32_t)((uint32_t)s + (uint32_t)fo_smusd(a, b)); }
static inline int32_t fo_smladx(uint32_t a, uint32_t b, int32_t s) { return (int32_t)((uint32_t)s + (uint32_t)fo_smuadx(a, b)); }
static inline int32_t fo_smlad(uint32_t a, uint32_t b, int32_t s) { return (int32_t)((uint32_t)s + (uint32_t)fo_smuad(a, b)); }
static inline uint32_t fo_lo16(int32_t v, int sh) { return (uint32_t)fo_sat(v >> sh) & 0xffffu; }
static inline uint32_t fo_hi16(int32_t v, int sh) { return (uint32_t)fo_sat(v >> sh) << 16; }
#endif
/* The lower and the upper halves of two words */
static inline uint32_t fo_lows(uint32_t a, uint32_t b) { return (a & 0xffffu) | (b << 16); }
static inline uint32_t fo_highs(uint32_t a, uint32_t b) { return (a >> 16) | (b & 0xffff0000u); }

struct s2_cp_follow2 {
    uint32_t on;                         /* b holds a channel */
    uint8_t  known_mode;                 /* 1: exact 0x2b1u comb-pilot signs confirmed */
    uint8_t  known_hits;                 /* consecutive banks agreeing with 0x2b1u (>= 3 locks) */
    uint8_t  known_bad;                  /* consecutive low-coh resets while known_mode == 1 (>= 3 unlocks) */
    uint8_t  known_pad;
    float    coh;                        /* agreement with the continual pilots, 0..1 */
    float    turn;                       /* phase per carrier that the pilot reference left in: a plain delay */
    float    off_r, off_i;               /* what is left of it over 40 carriers */
    uint32_t b[S2_FOLLOW_N][3][4];       /* averages: 1/2 of the new one; 1/2 of that; 1/4 of that every 2nd bank */
    uint32_t h[4][S2_FOLLOW_N + 2];      /* where it will be when the weights are used, the ends twice */
    uint32_t den[S2_FOLLOW_N];           /* power of all antennas there */
    uint32_t p[S2_FOLLOW_N];             /* phase and factor of the weights */
    uint32_t q15[4][S2_FOLLOW_N];
    struct {                             /* the averages of some places as they were after bank `at` */
        uint32_t at, ok;
        uint32_t b[S2_FOLLOW2_TRAIN][3][4];
    } was[4];
    uint32_t e[28][4];                   /* one symbol's comb pilots */
    uint32_t old[S2_FOLLOW2_TRAIN][4];   /* quick averages before this bank: 2 * new - old is what was received */
    float    xx[6], xy[3];               /* sums of products, forgotten slowly: of the averages (00 01 02 11 12 22); with now */
    float    mix[3];
#ifdef S2_CP_FOLLOW_EVERY2
    float    step, sc, g_cur;            /* of the weights that wait to be written */
#endif
    struct s2_cp_follow t;               /* tables, and the workspace of the start */
    struct s2_cp_irc irc;
};

static inline void s2_cp_follow2_reset(struct s2_cp_follow2 *t)
{
    t->on = 0u;
    t->coh = 0.0f;
    t->known_mode = 0u;
    t->known_hits = 0u;
    t->known_bad = 0u;
    s2_cp_irc_reset(&t->irc);
}

static inline void s2_cp_follow2_shift(struct s2_cp_follow2 *t, int32_t delta)
{
    t->turn += (float)delta * (6.283185307f / 1024.0f);
}

static inline float fo_f64(int64_t v)
{
    return (float)(int32_t)(v >> 32) * 4294967296.0f + (float)(uint32_t)v;
}

/* Mean of the continual pilots over the symbols with a lock; returns how many those are */
static S2_DEMOD_NOINLINE uint32_t s2_cp_follow2_pilots(const uint8_t *gpre, uint32_t n_syms, const uint8_t good[4],
                                                       const float c[4], const float g[4], float turn, uint32_t q[24][4],
                                                       struct s2_cp_irc *irc,
                                                       s2_cp_mrc_poll_fn poll_cb, void *poll_ctx)
{
    /* steps between the pilots in fours of carriers, as far as they are: 16 24 28 32 40 48 52 64 112 */
    static const uint8_t k_step[23] = { 11, 10, 12, 8, 10, 4, 6, 8, 8, 10, 10, 28, 12, 6, 8, 6, 8, 12, 4, 8, 13, 10, 10 };
    const float wph = -0.04908738521234052f;
    const uint32_t words = s2_dem_gpre_sym_stride(4u) / 4u;
    uint32_t ph[24][4], cnt = 0u;
    for (uint32_t f = 0u; f < n_syms; f++) cnt += good[f] ? 1u : 0u;
    if (cnt == 0u) return 0u;
    const float amp = (cnt == 4u) ? 8190.0f : 32760.0f / (float)cnt;
    const float inv_sc = 1.0f / (amp * 32768.0f);
    for (uint32_t f = 0u; f < 4u; f++) {
        if (f >= n_syms || !good[f]) {
            for (int i = 0; i < 24; i++) ph[i][f] = 0u;
            continue;
        }
        if (poll_cb) poll_cb(poll_ctx);
        const float dk = wph - g[f] - turn;
        float cs, sn, uc[29], us[29];
        s2_sincosf_fast(4.0f * dk, &us[1], &uc[1]);
#define FO2_U(to, a, b) do { uc[to] = uc[a] * uc[b] - us[a] * us[b]; us[to] = uc[a] * us[b] + us[a] * uc[b]; } while (0)
        FO2_U(2, 1, 1);
        FO2_U(4, 2, 2);
        FO2_U(6, 4, 2);
        FO2_U(8, 4, 4);
        FO2_U(10, 8, 2);
        FO2_U(11, 10, 1);
        FO2_U(12, 8, 4);
        FO2_U(13, 12, 1);
        FO2_U(16, 8, 8);
        FO2_U(28, 16, 12);
#undef FO2_U
        s2_sincosf_fast(dk * -444.0f + wph - c[f], &sn, &cs);
        cs *= amp;
        sn *= amp;
        for (int i = 0; i < 24; i++) {
            const uint32_t p = ((uint32_t)(uint16_t)s2_clamp_i16((int32_t)cs))
                             | ((uint32_t)(uint16_t)s2_clamp_i16((int32_t)sn) << 16);
            ph[i][f] = (k_s2_ofdm_pilot_signs[i] > 0) ? p : fo_sub(0u, p);
            if (i < 23) {
                const int m = k_step[i];
                const float nc = cs * uc[m] - sn * us[m];
                sn = cs * us[m] + sn * uc[m];
                cs = nc;
            }
        }
    }
    float zr[4][24][4], zi[4][24][4];
    const uint32_t *s = (const uint32_t *)(const void *)gpre;
    for (uint32_t a = 0u; a < 4u; a++, s += S2_DEM_GPRE_ANT_OFF / 4u) {
        if (poll_cb) poll_cb(poll_ctx);
        for (int i = 0; i < 24; i++) {
            const uint32_t y0 = s[i], y1 = s[words + (uint32_t)i], y2 = s[2u * words + (uint32_t)i], y3 = s[3u * words + (uint32_t)i];
            const uint32_t *p = ph[i];
            if (irc) {
                const int32_t r0 = fo_smusd(y0, p[0]), j0 = fo_smuadx(y0, p[0]);
                const int32_t r1 = fo_smusd(y1, p[1]), j1 = fo_smuadx(y1, p[1]);
                const int32_t r2 = fo_smusd(y2, p[2]), j2 = fo_smuadx(y2, p[2]);
                const int32_t r3 = fo_smusd(y3, p[3]), j3 = fo_smuadx(y3, p[3]);
                zr[0][i][a] = (float)r0 * inv_sc; zi[0][i][a] = (float)j0 * inv_sc;
                zr[1][i][a] = (float)r1 * inv_sc; zi[1][i][a] = (float)j1 * inv_sc;
                zr[2][i][a] = (float)r2 * inv_sc; zi[2][i][a] = (float)j2 * inv_sc;
                zr[3][i][a] = (float)r3 * inv_sc; zi[3][i][a] = (float)j3 * inv_sc;
                q[i][a] = fo_lo16(r0 + r1 + r2 + r3, 15) | fo_hi16(j0 + j1 + j2 + j3, 15);
            } else {
                const int32_t r = fo_smlsd(y3, p[3], fo_smlsd(y2, p[2], fo_smlsd(y1, p[1], fo_smusd(y0, p[0]))));
                const int32_t j = fo_smladx(y3, p[3], fo_smladx(y2, p[2], fo_smladx(y1, p[1], fo_smuadx(y0, p[0]))));
                q[i][a] = fo_lo16(r, 15) | fo_hi16(j, 15);
            }
        }
    }
    if (irc) s2_cp_irc_ingest_pilots(irc, n_syms, good, zr, zi);
    return cnt;
}

/* An odd bank is compared with the averages of 3 or 5 banks before, in turn: the weights made after a bank are used from
 * the 3rd to the 5th after it. */
static inline uint32_t s2_cp_follow2_from(uint32_t bank)
{
    return bank - S2_FOLLOW2_LEAD - (bank & S2_FOLLOW2_SPAN);
}

/* The mix of the three averages that would have told this bank best */
static S2_DEMOD_NOINLINE void s2_cp_follow2_learn(struct s2_cp_follow2 *t, uint32_t bank, uint32_t seen)
{
    const uint32_t from = s2_cp_follow2_from(bank), first = (from >> 1) & 7u;
    if (!(seen & (1u << (first & 3u))) || t->was[(from >> 1) & 3u].at != from || !t->was[(from >> 1) & 3u].ok) return;
    const uint32_t (*w)[3][4] = (const uint32_t (*)[3][4])t->was[(from >> 1) & 3u].b;
    int64_t s00 = 0, s01 = 0, s02 = 0, s11 = 0, s12 = 0, s22 = 0, y0 = 0, y1 = 0, y2 = 0;
    for (uint32_t i = 0u; i < (uint32_t)S2_FOLLOW2_TRAIN; i++) {
        const uint32_t n = first + 8u * i;
        if (n == 55u || n == 56u) continue;
        for (uint32_t a = 0u; a < 4u; a++) {
            const uint32_t u0 = w[i][0][a], u1 = w[i][1][a], u2 = w[i][2][a], b = t->b[n][0][a];
            const uint32_t x = fo_add(b, fo_sub(b, t->old[i][a]));
            s00 = fo_smlald(u0, u0, s00);
            s01 = fo_smlald(u0, u1, s01);
            s02 = fo_smlald(u0, u2, s02);
            s11 = fo_smlald(u1, u1, s11);
            s12 = fo_smlald(u1, u2, s12);
            s22 = fo_smlald(u2, u2, s22);
            y0 = fo_smlald(u0, x, y0);
            y1 = fo_smlald(u1, x, y1);
            y2 = fo_smlald(u2, x, y2);
        }
    }
    const float n[9] = { fo_f64(s00), fo_f64(s01), fo_f64(s02), fo_f64(s11), fo_f64(s12), fo_f64(s22),
                         fo_f64(y0), fo_f64(y1), fo_f64(y2) };
    for (int i = 0; i < 6; i++) t->xx[i] += n[i] - S2_FOLLOW2_FORGET * t->xx[i];
    for (int i = 0; i < 3; i++) t->xy[i] += n[6 + i] - S2_FOLLOW2_FORGET * t->xy[i];
}

static S2_DEMOD_NOINLINE void s2_cp_follow2_solve(struct s2_cp_follow2 *t)
{
    const float *m = t->xx, tr = m[0] + m[3] + m[5];
    t->mix[0] = 1.0f;
    t->mix[1] = t->mix[2] = 0.0f;
    if (!(tr > 1.0f)) return;
    float r = S2_FOLLOW2_RIDGE * tr;
    for (int i = 0; i < 4; i++, r *= 10.0f) {
        /* L D L' of the sums with r more on the diagonal */
        const float d0 = m[0] + r, l1 = m[1] / d0, l2 = m[2] / d0;
        const float d1 = m[3] + r - l1 * m[1], e = m[4] - l2 * m[1], l3 = e / d1;
        const float d2 = m[5] + r - l2 * m[2] - l3 * e;
        const float v0 = t->xy[0] + r, v1 = t->xy[1] - l1 * v0, v2 = t->xy[2] - l2 * v0 - l3 * v1;
        const float x2 = v2 / d2, x1 = v1 / d1 - l3 * x2, x0 = v0 / d0 - l1 * x1 - l2 * x2;
        if (d1 > 0.0f && d2 > 0.0f && s2_fabsf(x0) < 12.0f && s2_fabsf(x1) < 12.0f && s2_fabsf(x2) < 12.0f) {
            t->mix[0] = x0;
            t->mix[1] = x1;
            t->mix[2] = x2;
            return;
        }
    }
}

/*
 * One bank of 1..4 symbols, number `bank` (one more with each, also with those left out). Symbols without a lock
 * (good == 0) are left out. poll_cb is called every few us: the AP must not wait for the CP to fetch the next bank.
 */
static S2_DEMOD_NOINLINE void s2_cp_follow2_bank(struct s2_cp_follow2 *t, uint32_t bank, const uint8_t *gpre, uint32_t n_syms,
                                                 const uint8_t use_full[4], const uint8_t pred_ph[4],
                                                 const uint8_t ph[4], const uint8_t good[4],
                                                 const float c[4], const float g[4],
                                                 s2_cp_mrc_poll_fn poll_cb, void *poll_ctx)
{
    const float wph = -0.04908738521234052f;
    const uint32_t stride = s2_dem_gpre_sym_stride(4u);
    uint32_t q[24][4];

    if (!t->t.tbl) s2_cp_follow_tables(&t->t);
    if (!t->on) t->turn = 0.0f;
    if (s2_cp_follow2_pilots(gpre, n_syms, good, c, g, t->turn, q, &t->irc, poll_cb, poll_ctx) == 0u) return;
    if (poll_cb) poll_cb(poll_ctx);

    /* 1. Does the kept channel still fit the continual pilots, and is the delay still right? (as s2_cp_follow_bank) */
    if (t->on) {
        int64_t dot = 0, hh = 256, qq = 256;
        for (int i = 0; i < 24; i++) {
            const uint32_t *u = t->b[t->t.near[i][0]][0], *v = t->b[t->t.near[i][1]][0];
            for (int a = 0; a < 4; a++) {
                const uint32_t m = fo_half(u[a], v[a]);
                dot = fo_smlald(m, q[i][a], dot);
                hh = fo_smlald(m, m, hh);
                qq = fo_smlald(q[i][a], q[i][a], qq);
            }
        }
        t->coh = (float)(int32_t)(dot >> 8) / s2_sqrtf((float)(int32_t)(hh >> 8) * (float)(int32_t)(qq >> 8));
        static const uint8_t k_40[7] = { 1, 4, 9, 10, 21, 22, 0xffu };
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
                    const uint32_t *u = t->b[t->t.near[i][0]][0], *v = t->b[t->t.near[i][1]][0];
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
                if (t->known_mode && ++t->known_bad >= 3u) {
                    t->known_mode = 0u;
                    t->known_hits = 0u;
                    t->known_bad = 0u;
                }
                t->on = 0u;
                t->turn = 0.0f;
                (void)s2_cp_follow2_pilots(gpre, n_syms, good, c, g, 0.0f, q, (struct s2_cp_irc *)0, poll_cb, poll_ctx);
            }
        }
    }
    if (!t->on) {
        /* Anew: find the delay, take it out of the sums, begin with the coarse channel */
        const float more = s2_cp_follow_find_turn(q);
        for (int i = 0; i < 24; i++) {
            float cs, sn;
            s2_sincosf_fast(-more * (float)k_s2_ofdm_pilots[i], &sn, &cs);
            const uint32_t p = fo_q15(cs, sn);
            for (int a = 0; a < 4; a++) q[i][a] = fo_turn(q[i][a], p);
        }
        for (int n = 0; n < S2_FOLLOW_N; n++) {
            if (poll_cb && (n & 31) == 0) poll_cb(poll_ctx);
            const uint32_t *u = q[t->t.seg[n]], *v = u + 4, mix = t->t.mix[n];
            for (int a = 0; a < 4; a++) {
                t->b[n][0][a] = t->b[n][1][a] = t->b[n][2][a] =
                    fo_top((int32_t)((uint32_t)fo_smuad(fo_lows(u[a], v[a]), mix) << 2),
                           (int32_t)((uint32_t)fo_smuad(fo_highs(u[a], v[a]), mix) << 2));
            }
        }
        for (int i = 0; i < 4; i++) t->was[i].ok = 0u;
        for (int i = 0; i < 6; i++) t->xx[i] = 0.0f;
        for (int i = 0; i < 3; i++) t->xy[i] = 0.0f;
        t->turn += more;
        t->off_r = 1.0f;
        t->off_i = 0.0f;
        t->on = 1u;
    }

    if (bank & 1u) {
        const uint32_t *b = t->b[(s2_cp_follow2_from(bank) >> 1) & 7u][0];
        for (uint32_t i = 0u; i < (uint32_t)S2_FOLLOW2_TRAIN; i++, b += 8u * 12u) {
            for (uint32_t a = 0u; a < 4u; a++) t->old[i][a] = b[a];
        }
    }

    /* 2. Comb pilots: exact 0x2b1u sign once confirmed, otherwise blind vote from continual pilots + quick average.
     *    In blind mode, scale q to a quarter of the pilots' size so four products fit without overflow. */
    const uint32_t known = t->known_mode;
    uint32_t k_match = 0u, k_total = 0u;
    if (!known) {
        for (int i = 0; i < 24; i++) for (int a = 0; a < 4; a++) {
            q[i][a] = fo_half(fo_half(q[i][a], 0u), 0u);
        }
    }
    uint32_t seen = 0u;
    for (uint32_t f = 0u; f < n_syms; f++) {
        if (!good[f] || (!use_full[f] && ph[f] != pred_ph[f])) continue;
        if (poll_cb) poll_cb(poll_ctx);
        const uint32_t first = ph[f] & 3u, step = use_full[f] ? 4u : 1u;
        seen |= 1u << first;
        const float dk = wph - g[f] - t->turn;
        float cs, sn, dc, ds;
        s2_sincosf_fast(dk * (float)(-444 + 8 * (int)first) + wph - c[f], &sn, &cs);
        s2_sincosf_fast(32.0f * dk, &ds, &dc);
        cs *= 32760.0f;
        sn *= 32760.0f;
        const uint32_t *y = (const uint32_t *)(const void *)(gpre + f * stride) + 35u + (use_full[f] ? first : 0u);
        uint32_t (*e)[4] = t->e;
        for (uint32_t k = 0u; k < 28u; k++, y += step) {
            const uint32_t p = ((uint32_t)(uint16_t)s2_clamp_i16((int32_t)cs))
                             | ((uint32_t)(uint16_t)s2_clamp_i16((int32_t)sn) << 16);
            const float nc = cs * dc - sn * ds;
            sn = cs * ds + sn * dc;
            cs = nc;
            for (uint32_t a = 0u; a < 4u; a++) e[k][a] = fo_turn(y[a * (S2_DEM_GPRE_ANT_OFF / 4u)], p);
        }
        /* the continual pilots at 0, 101, 106 and 111 are as strong as the comb pilots (measured in real.bin) */
        if (poll_cb) poll_cb(poll_ctx);
        if (known) {
            for (uint32_t k = 0u; k < 28u; k++) {
                const uint32_t n = first + 4u * k;
                if (poll_cb && k == 14u) poll_cb(poll_ctx);
                if (n == 55u || n == 56u) continue;                    /* nothing is sent around the centre */
                const uint32_t *x = e[k], neg = fo_comb_neg(n);
                uint32_t *b = t->b[n][0];
                if ((k & 1u) == 0u) {
                    const uint32_t *u = q[t->t.seg[n]];
                    if (t->irc.active_irc) {
                        uint32_t xs[4], rf[4];
                        for (uint32_t a = 0u; a < 4u; a++) {
                            xs[a] = fo_sub(x[a] ^ neg, neg);
                            rf[a] = fo_half(u[a], u[4u + a]);
                        }
                        k_total++;
                        if (s2_cp_irc_dot_q15(&t->irc.p[s2_irc_comb_band((int)n)], xs, rf) >= 0.0f) k_match++;
                    } else {
                        int32_t v = 0;
                        for (uint32_t a = 0u; a < 4u; a++) v += fo_smuad(fo_sub(x[a] ^ neg, neg), fo_half(u[a], u[4u + a])) >> 2;
                        k_total++;
                        if (v >= 0) k_match++;
                    }
                }
                for (uint32_t a = 0u; a < 4u; a++) {
                    const uint32_t b0 = fo_half(b[a], fo_sub(x[a] ^ neg, neg));
                    b[a] = b0;
                    b[4u + a] = fo_half(b[4u + a], b0);
                }
            }
        } else {
            for (uint32_t k = 0u; k < 28u; k++) {
                const uint32_t n = first + 4u * k;
                if (poll_cb && k == 14u) poll_cb(poll_ctx);
                if (n == 55u || n == 56u) continue;                    /* nothing is sent around the centre */
                const uint32_t *x = e[k], *u = q[t->t.seg[n]], mix = t->t.mix[n];
                uint32_t *b = t->b[n][0];
                const int32_t d0 = fo_smlad(x[3], u[3], fo_smlad(x[2], u[2], fo_smlad(x[1], u[1], fo_smuad(x[0], u[0]))));
                const int32_t d1 = fo_smlad(x[3], u[7], fo_smlad(x[2], u[6], fo_smlad(x[1], u[5], fo_smuad(x[0], u[4]))));
                const uint32_t d2 = (uint32_t)(fo_smuad(x[0], b[0]) >> 2) + (uint32_t)(fo_smuad(x[1], b[1]) >> 2) +
                                    (uint32_t)(fo_smuad(x[2], b[2]) >> 2) + (uint32_t)(fo_smuad(x[3], b[3]) >> 2);
                const int64_t d = (int64_t)d0 * (int32_t)(mix & 0xffffu) + (int64_t)d1 * (int32_t)(mix >> 16) +
                                  (int64_t)(int32_t)d2 * S2_FOLLOW2_OWN;
                const uint32_t neg = (uint32_t)((int32_t)(d >> 32) >> 31);
                k_total++;
                if (neg == fo_comb_neg(n)) k_match++;
                for (uint32_t a = 0u; a < 4u; a++) {
                    const uint32_t b0 = fo_half(b[a], fo_sub(x[a] ^ neg, neg));
                    b[a] = b0;
                    b[4u + a] = fo_half(b[4u + a], b0);
                }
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
    if (poll_cb) poll_cb(poll_ctx);
    for (uint32_t n = bank & 1u; n < (uint32_t)S2_FOLLOW_N; n += 2u) {
        uint32_t *b = t->b[n][1];
        for (uint32_t a = 0u; a < 4u; a++) b[4u + a] = fo_half(b[4u + a], fo_half(b[4u + a], b[a]));
    }

    /* 3. Compare, and keep the averages that a later bank will be compared with */
    if (poll_cb) poll_cb(poll_ctx);
    if (bank & 1u) {
        s2_cp_follow2_learn(t, bank, seen);
    } else {
        const uint32_t i = (bank >> 1) & 3u, *b = t->b[(bank >> 1) & 7u][0];
        uint32_t *o = t->was[i].b[0][0];
        for (uint32_t k = 0u; k < (uint32_t)S2_FOLLOW2_TRAIN; k++, b += 8u * 12u) {
            for (uint32_t x = 0u; x < 12u; x++) *o++ = b[x];
        }
        t->was[i].at = bank;
        t->was[i].ok = 1u;
    }
}

/* Weights from the forecast, slope g_cur baked in. Same scaling rules as the full build, its size taken from every 8th
 * place. */
static S2_DEMOD_NOINLINE void s2_cp_follow2_weights(struct s2_cp_follow2 *t, struct s2_cp_mrc_engine *e, float g_cur,
                                                    uint32_t clip_mask, const float noise_in[4], int16_t *w_out,
                                                    s2_cp_mrc_poll_fn poll_cb, void *poll_ctx)
{
    const float wph = -0.04908738521234052f;
    const float step = g_cur - wph + t->turn;                       /* phase of the weights from carrier to carrier */
    uint32_t active = 0xfu & ~clip_mask;
    if (active == 0u) active = 0xfu;
    e->used_mask = active;

    s2_cp_irc_prepare(&t->irc, active, noise_in);
    for (int a = 0; a < 4; a++) {
        e->wn[a] = 0.25f * (t->irc.p[0].d[a] + t->irc.p[1].d[a] + t->irc.p[2].d[a] + t->irc.p[3].d[a]);
    }

    /* 1. The forecast */
    s2_cp_follow2_solve(t);
    const uint32_t m01 = ((uint32_t)(int32_t)(t->mix[0] * 2048.0f) & 0xffffu) | ((uint32_t)(int32_t)(t->mix[1] * 2048.0f) << 16);
    const uint32_t m2 = (uint32_t)(int32_t)(t->mix[2] * 2048.0f) & 0xffffu;
    for (int a = 0; a < 4; a++) {
        const uint32_t *b = &t->b[0][0][a];
        uint32_t *h = t->h[a] + 1;
        if (poll_cb) poll_cb(poll_ctx);
        for (int n = 0; n < S2_FOLLOW_N; n++, b += 12) {
            const uint32_t b0 = b[0], b1 = b[4], b2 = b[8];
            h[n] = fo_lo16(fo_smlad(b2, m2, fo_smuad(fo_lows(b0, b1), m01)), 11) |
                   fo_hi16(fo_smlad(b2 >> 16, m2, fo_smuad(fo_highs(b0, b1), m01)), 11);
        }
        const uint32_t u = h[54], v = h[57];                       /* around the centre: thirds from 54 to 57 */
        const int32_t r0 = (int16_t)u, r3 = (int16_t)v, i0 = (int32_t)u >> 16, i3 = (int32_t)v >> 16;
        h[55] = fo_top((r0 * 2 + r3) * 21845, (i0 * 2 + i3) * 21845);
        h[56] = fo_top((r0 + r3 * 2) * 21845, (i0 + i3 * 2) * 21845);
        h[-1] = h[0];
        h[S2_FOLLOW_N] = h[S2_FOLLOW_N - 1];
    }
    if (poll_cb) poll_cb(poll_ctx);

    float sc;
    if (t->irc.active_irc) {
        /* 2..4 (IRC active): full 4x4 sub-band MMSE-IRC synthesis across all 112 comb bins into t->q15 */
        float cs, sn, dc, ds, mx = 1e-30f, sum = 0.0f;
        float pw[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
        s2_sincosf_fast(-444.0f * step - wph, &sn, &cs);
        s2_sincosf_fast(8.0f * step, &ds, &dc);
        for (int n = 0; n < S2_FOLLOW_N; n++) {
            const uint32_t b = s2_irc_comb_band(n);
            float hr[4], hi[4], ur[4], ui[4], l1 = 0.0f;
            if (poll_cb && (n & 15) == 15) poll_cb(poll_ctx);
            for (int a = 0; a < 4; a++) {
                const uint32_t *ha = t->h[a] + 1;
                const uint32_t m = fo_half(ha[n], fo_half(ha[n - 1], ha[n + 1]));
                hr[a] = (float)(int16_t)m;
                hi[a] = (float)((int32_t)m >> 16);
            }
            const float den = s2_fmaxf(s2_cp_irc_apply(&t->irc.p[b], hr, hi, ur, ui), 0.0f) + 1e-9f;
            const float inv = 1.0f / den;
            const float ic = inv * cs, is = inv * sn;
            for (int a = 0; a < 4; a++) {
                const float x = ur[a] * ic - ui[a] * is, y = ur[a] * is + ui[a] * ic;
                const float ax = s2_fabsf(x), ay = s2_fabsf(y), l = ax + ay;
                t->t.w[n][2 * a] = x;
                t->t.w[n][2 * a + 1] = y;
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
        const float mean = sum * (1.0f / (float)S2_FOLLOW_N);
        sc = 28672.0f / s2_fmaxf(s2_fminf(mx, 3.0f * mean), 1e-30f);
        const float lim2 = 32000.0f * 32000.0f;
        for (int n = 0; n < S2_FOLLOW_N; n++) {
            if (poll_cb && (n & 15) == 15) poll_cb(poll_ctx);
            for (int a = 0; a < 4; a++) {
                float x = t->t.w[n][2 * a] * sc, y = t->t.w[n][2 * a + 1] * sc;
                const float m2 = x * x + y * y;
                if (m2 > lim2) {
                    const float k = 32000.0f / s2_sqrtf(m2);
                    x *= k;
                    y *= k;
                }
                t->q15[a][n] = ((uint32_t)(int32_t)x & 0xffffu) | ((uint32_t)(int32_t)y << 16);
            }
        }
    } else {
        /* 2..4 (Clean AWGN / MRC fast path): 16-bit integer SIMD with per-sub-band diagonal inverse-noise weights */
        uint32_t wq[S2_IRC_BANDS][4];
        for (uint32_t b = 0u; b < S2_IRC_BANDS; b++) {
            for (int a = 0; a < 4; a++) wq[b][a] = (uint32_t)(t->irc.p[b].d[a] * 32767.0f);
        }
        for (int n = 0; n < S2_FOLLOW_N; n++) t->den[n] = 1u;
        for (int a = 0; a < 4; a++) {
            const uint32_t *h = t->h[a] + 1;
            uint32_t *u = t->q15[a], h0 = h[-1], h1 = h[0];
            if (poll_cb) poll_cb(poll_ctx);
            for (int n = 0; n < S2_FOLLOW_N; n++) {
                const int32_t k = (int32_t)wq[s2_irc_comb_band(n)][a];
                const uint32_t h2 = h[n + 1], m = fo_half(h1, fo_half(h0, h2));
                const uint32_t x = fo_top((int32_t)((uint32_t)((int32_t)(int16_t)m * k) << 1),
                                          (int32_t)((uint32_t)(((int32_t)m >> 16) * k) << 1));
                u[n] = x;
                t->den[n] += (uint32_t)fo_smuad(x, m) >> 2;
                h0 = h1;
                h1 = h2;
            }
        }
        if (poll_cb) poll_cb(poll_ctx);

        /* 3. Size of the weights, and every antenna's share, from every 8th place */
        float pw[4] = { 0.0f, 0.0f, 0.0f, 0.0f }, mx = 1e-30f, sum = 0.0f, amp = 0.0f;
        for (int n = 3; n < S2_FOLLOW_N; n += 8) {
            const float inv = 0.25f / (float)t->den[n];
            int32_t l1 = 0;
            for (int a = 0; a < 4; a++) {
                const uint32_t x = t->q15[a][n], y = t->h[a][n + 1];
                const int32_t r = (int16_t)x, i = (int32_t)x >> 16, l = (r < 0 ? -r : r) + (i < 0 ? -i : i);
                pw[a] += (float)(fo_smuad(x, y) >> 2) * inv;
                if (l > l1) l1 = l;
            }
            const float l = (float)l1 * inv;
            sum += l;
            amp += inv;
            if (l > mx) mx = l;
        }
        for (int a = 0; a < 4; a++) e->share[a] = pw[a] * (4.0f / (float)S2_FOLLOW2_TRAIN);
        sc = 28672.0f / s2_fmaxf(s2_fminf(mx, 3.0f / (float)S2_FOLLOW2_TRAIN * sum), 1e-30f);
        /* The factor of a place is sc / power: 16 bits, with room for 8 times the mean */
        const float mean = sc * amp * (8.0f / (float)S2_FOLLOW2_TRAIN);
        int sh = 15;
        float num = sc * (32768.0f * 0.25f);                           /* den comes in quarters */
        for (float m = mean * 32768.0f; sh > 1 && m > 32000.0f; m *= 0.5f) {
            sh--;
            num *= 0.5f;
        }

        /* 4. Maximum ratio; delay and slope back in */
        float cs, sn, dc, ds;
        s2_sincosf_fast(-444.0f * step - wph, &sn, &cs);
        s2_sincosf_fast(8.0f * step, &ds, &dc);
        for (int n = 0; n < S2_FOLLOW_N; n++) {
            if (poll_cb && (n & 63) == 63) poll_cb(poll_ctx);
            const float k = s2_fminf(num / (float)t->den[n], 32000.0f);
            t->p[n] = ((uint32_t)(int32_t)(cs * k) & 0xffffu) | ((uint32_t)(int32_t)(sn * k) << 16);
            const float nc = cs * dc - sn * ds;
            sn = cs * ds + sn * dc;
            cs = nc;
        }
        for (int a = 0; a < 4; a++) {
            uint32_t *u = t->q15[a];
            if (poll_cb) poll_cb(poll_ctx);
            for (int n = 0; n < S2_FOLLOW_N; n++) {
                const uint32_t x = u[n], y = t->p[n];
                u[n] = fo_lo16(fo_smusd(x, y) >> sh, 0) | fo_hi16(fo_smuadx(x, y) >> sh, 0);
            }
        }
    }

#ifdef S2_CP_FOLLOW_EVERY2
    /* Up to here only the CP's own memory is written, so it can be done while the DSP may still read the buffer. The rest
     * is s2_cp_follow2_write, once the buffer is free; new banks may come in between. */
    (void)w_out;
    t->step = step;
    t->sc = sc;
    t->g_cur = g_cur;
}

static S2_DEMOD_NOINLINE void s2_cp_follow2_write(struct s2_cp_follow2 *t, struct s2_cp_mrc_engine *e, int16_t *w_out,
                                                  s2_cp_mrc_poll_fn poll_cb, void *poll_ctx)
{
    const float step = t->step, sc = t->sc, g_cur = t->g_cur;
#endif
    /* 5. All carriers, as s2_cp_follow_weights */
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
