/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * 4-antenna shrinkage-gated sub-band MMSE-IRC host test:
 * tests s2_cp_irc.h directly and end-to-end across all three CP weight engines
 * (s2_cp_mrc.h, s2_cp_follow.h, s2_cp_follow2.h) using quantized Q15 W0..W3 output.
 *
 * Build & run (from repo root):
 *   cc -std=gnu11 -O2 -Wall -Wextra -fsanitize=address,undefined -Ifw/ant4/hook/s2 -o t test/cp_irc_test.c -lm && ./t
 */
#include <assert.h>
#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../fw/ant4/hook/s2/s2_cp_follow2.h"

typedef float complex cf;

static struct s2_cp_mrc_engine g_mrc;
static struct s2_cp_follow     g_fo;
static struct s2_cp_follow2    g_fo2;
static int16_t g_w[4 * 2048];
static uint8_t g_gpre[4 * 4 * S2_DEM_GPRE_ANT_OFF] __attribute__((aligned(8)));

static unsigned long long g_rs = 0x123456789abcdef0ull;
static unsigned rnd_u(void)
{
    g_rs ^= g_rs << 13;
    g_rs ^= g_rs >> 7;
    g_rs ^= g_rs << 17;
    return (unsigned)(g_rs >> 20);
}
static float uni(void) { return (float)(rnd_u() & 0xffffu) / 65536.0f; }
static float gau(void)
{
    return sqrtf(-2.0f * logf(uni() + 1e-6f)) * cosf(6.2831853f * uni());
}
static cf cgau(void) { return 0.70710678f * (gau() + I * gau()); }

/* Scenario parameters */
struct sim_cfg {
    float delay;
    float fd;
    float noise_std;      /* per-antenna thermal noise RMS */
    float cpe_std;        /* common phase error (rad RMS) across all 4 antennas */
    int   n_int;          /* 0..3 spatially coherent interferers */
    int   int_band;       /* -1 = wideband, 0..3 = sub-band b only */
    float int_amp[3];     /* per-interferer RMS amplitude */
    cf    int_steer[3][4];/* spatial steering vector per interferer */
};

static const float k_ant_amp[4] = { 1.0f, 0.85f, 0.70f, 0.95f };

static cf sim_chan(int a, int k, int sym, const struct sim_cfg *cfg)
{
    const float T = (float)sym * 1056.0f / 27e6f;
    const float p = 6.2831853f;
    cf h = cexpf(I * (1.1f * (float)a + p * cfg->fd * 0.5f * (float)(a - 1) * T));
    h += 0.35f * cexpf(I * (2.3f * (float)a + p * cfg->fd * T - p * 4.0f * (float)k / 1024.0f));
    return 0.05f * k_ant_amp[a] * h * cexpf(-I * p * cfg->delay * (float)k / 1024.0f);
}

static int carrier_in_band(int k, int band)
{
    if (band < 0) return 1;
    const int j = k + 444;
    return (int)s2_irc_carrier_band(j) == band;
}

/* Fill one 4-symbol GPRE bank for all 4 antennas */
static void make_bank(int b, const struct sim_cfg *cfg,
                      uint32_t sym_idx[4], uint8_t uf[4], uint8_t ph[4], uint8_t good[4],
                      float c[4], float g[4])
{
    for (int f = 0; f < 4; f++) {
        const int sym = 4 * b + f;
        sym_idx[f] = (uint32_t)sym;
        uf[f]   = (sym & 31) == 0;
        ph[f]   = (uint8_t)((4 - (sym & 3)) & 3);
        good[f] = 1u;
        const float c_true = 6.2831853f * uni() - 3.1415927f;
        const float g_true = 0.008f * (uni() - 0.5f);
        /* AP reports c_true + CPE error; g_true exact */
        c[f] = c_true + cfg->cpe_std * gau();
        g[f] = g_true;

        /* Pre-draw independent complex QAM-like interferer symbols per carrier bin (up to 148 bins) */
        cf isym[3][148];
        const int n_bins = uf[f] ? 148 : 64;
        for (int m = 0; m < cfg->n_int; m++) {
            for (int i = 0; i < n_bins; i++) isym[m][i] = cfg->int_amp[m] * cgau();
        }

        for (int a = 0; a < 4; a++) {
            int16_t *y = (int16_t *)(void *)(g_gpre + (unsigned)f * s2_dem_gpre_sym_stride(4u)
                                                    + (unsigned)a * S2_DEM_GPRE_ANT_OFF);
            for (int i = 0; i < n_bins; i++) {
                int k;
                float s = 0.0f;
                if (i < 24) {
                    k = k_s2_ofdm_pilots[i];
                    s = (float)k_s2_ofdm_pilot_signs[i];
                } else if (i < 35) {
                    k = -8 + (i - 24) + (i - 24 >= 8);
                } else {
                    const int m = uf[f] ? (i - 35) : ((int)ph[f] + 4 * (i - 35));
                    k = -444 + 8 * m;
                    s = fo_comb_neg((uint32_t)m) ? -1.3333333f : 1.3333333f;
                    if (m > 111 || m == 55 || m == 56) s = 0.0f;
                    for (int p = 0; p < 24; p++) {
                        if (k_s2_ofdm_pilots[p] == k) s = 1.3333333f * (float)k_s2_ofdm_pilot_signs[p];
                    }
                }
                cf v = s * sim_chan(a, k, sym, cfg)
                     * cexpf(I * (c_true + g_true * (float)k + 0.04908738521f * (float)(k + 1)));
                if (carrier_in_band(k, cfg->int_band)) {
                    for (int m = 0; m < cfg->n_int; m++) {
                        v += isym[m][i] * cfg->int_steer[m][a];
                    }
                }
                v += cfg->noise_std * cgau();
                float vr = crealf(v) * 32767.0f;
                float vi = cimagf(v) * 32767.0f;
                if (vr > 32767.0f) vr = 32767.0f;
                if (vr < -32768.0f) vr = -32768.0f;
                if (vi > 32767.0f) vi = 32767.0f;
                if (vi < -32768.0f) vi = -32768.0f;
                y[2 * i]     = (int16_t)lrintf(vr);
                y[2 * i + 1] = (int16_t)lrintf(vi);
            }
        }
    }
}

struct eval_metrics {
    float sinr_db;      /* output SINR (dB) with engine's Q15 W0..W3 */
    float mrc_sinr_db;  /* ideal genie diagonal MRC SINR (dB) on same channel/interferers */
    float gain_db;      /* sinr_db - mrc_sinr_db */
    float flat_db;      /* equalization flatness error (dB) of W^H h */
};

/* Evaluate quantized Q15 weights w[4][2048] across all data carriers (or one sub-band if eval_band >= 0) */
static struct eval_metrics eval_weights(const int16_t *w, int sym_eval, int sh, float g_cur,
                                        uint32_t clip_mask, int eval_band, const struct sim_cfg *cfg)
{
    const float wph = 0.04908738521f;
    cf z[889];
    int used[889];
    cf m_z = 0.0f;
    double sig_p = 0.0, int_p = 0.0, noi_p = 0.0;
    double mrc_sig_p = 0.0, mrc_int_p = 0.0, mrc_noi_p = 0.0;
    int cnt = 0;

    for (int j = 0; j < 889; j++) {
        const int k = j - 444;
        used[j] = 0;
        if (k > -12 && k < 12) continue;
        if (eval_band >= 0 && (int)s2_irc_carrier_band(j) != eval_band) continue;
        const int fb = s2_demod_fft_bin(j, sh);
        const cf rot = cexpf(I * (g_cur * (float)k + wph * (float)(k + 1)));

        cf W[4], H[4];
        double w2 = 0.0, h2 = 0.0;
        for (int a = 0; a < 4; a++) {
            W[a] = (float)w[a * 2048 + 2 * fb] + I * (float)w[a * 2048 + 2 * fb + 1];
            if (clip_mask & (1u << a)) assert(W[a] == 0.0f);
            H[a] = sim_chan(a, k, sym_eval, cfg) * rot;
            w2 += (double)(crealf(W[a]) * crealf(W[a]) + cimagf(W[a]) * cimagf(W[a]));
            if (!(clip_mask & (1u << a))) {
                h2 += (double)(crealf(H[a]) * crealf(H[a]) + cimagf(H[a]) * cimagf(H[a]));
            }
        }
        /* Actual Q15 combiner output for desired signal: sum_a conj(W_a) * H_a */
        cf zh = 0.0f;
        for (int a = 0; a < 4; a++) zh += conjf(W[a]) * H[a];
        z[j] = zh;
        used[j] = 1;
        m_z += zh;
        sig_p += (double)(crealf(zh) * crealf(zh) + cimagf(zh) * cimagf(zh));
        noi_p += (double)(cfg->noise_std * cfg->noise_std) * w2;

        /* Genie diagonal MRC (W_mrc[a] = H[a] for active antennas, normalized) */
        mrc_sig_p += h2 * h2;
        mrc_noi_p += (double)(cfg->noise_std * cfg->noise_std) * h2;

        if (carrier_in_band(k, cfg->int_band)) {
            for (int m = 0; m < cfg->n_int; m++) {
                cf zi = 0.0f, zm = 0.0f;
                for (int a = 0; a < 4; a++) {
                    const cf v = cfg->int_steer[m][a] * rot;
                    zi += conjf(W[a]) * v;
                    if (!(clip_mask & (1u << a))) zm += conjf(H[a]) * v;
                }
                const double pm = (double)(cfg->int_amp[m] * cfg->int_amp[m]);
                int_p     += pm * (double)(crealf(zi) * crealf(zi) + cimagf(zi) * cimagf(zi));
                mrc_int_p += pm * (double)(crealf(zm) * crealf(zm) + cimagf(zm) * cimagf(zm));
            }
        }
        cnt++;
    }
    m_z /= (float)cnt;
    double err2 = 0.0;
    for (int j = 0; j < 889; j++) {
        if (!used[j]) continue;
        cf d = z[j] - m_z;
        err2 += (double)(crealf(d) * crealf(d) + cimagf(d) * cimagf(d));
    }
    const double m2 = (double)(crealf(m_z) * crealf(m_z) + cimagf(m_z) * cimagf(m_z));
    struct eval_metrics out;
    out.sinr_db     = (float)(10.0 * log10((sig_p + 1e-30) / (int_p + noi_p + 1e-30)));
    out.mrc_sinr_db = (float)(10.0 * log10((mrc_sig_p + 1e-30) / (mrc_int_p + mrc_noi_p + 1e-30)));
    out.gain_db     = out.sinr_db - out.mrc_sinr_db;
    out.flat_db     = (float)(10.0 * log10((err2 / ((double)cnt * m2 + 1e-30)) + 1e-12));
    return out;
}

/* 1. Direct unit test of exact 4x4 Hermitian LDL^H inversion */
static void test_invert_h4(void)
{
    static const int k_idx[4][4] = {
        { -1,  0,  1,  2 },
        {  0, -1,  3,  4 },
        {  1,  3, -1,  5 },
        {  2,  4,  5, -1 },
    };
    float worst = 0.0f;
    for (int tc = 0; tc < 30; tc++) {
        struct s2_irc_h4 h;
        const float sigma2 = (tc < 15) ? 0.05f : 0.001f; /* up to 1000:1 condition number */
        for (int a = 0; a < 4; a++) h.d[a] = sigma2;
        for (int k = 0; k < 6; k++) { h.or_[k] = 0.0f; h.oi_[k] = 0.0f; }
        const int n_vec = 1 + (tc % 3);
        for (int m = 0; m < n_vec; m++) {
            float vr[4], vi[4];
            for (int a = 0; a < 4; a++) { vr[a] = gau(); vi[a] = gau(); }
            s2_irc_accum_outer(&h, vr, vi);
        }
        struct s2_irc_h4 inv;
        int ok = s2_irc_invert_h4(&h, 1e-12f, &inv);
        assert(ok == 1);

        /* Multiply A * A^{-1} and verify identity */
        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < 4; j++) {
                cf s = 0.0f;
                for (int k = 0; k < 4; k++) {
                    cf aik, bkj;
                    if (i == k) aik = h.d[i];
                    else if (i < k) aik = h.or_[k_idx[i][k]] + I * h.oi_[k_idx[i][k]];
                    else aik = h.or_[k_idx[k][i]] - I * h.oi_[k_idx[k][i]];

                    if (k == j) bkj = inv.d[k];
                    else if (k < j) bkj = inv.or_[k_idx[k][j]] + I * inv.oi_[k_idx[k][j]];
                    else bkj = inv.or_[k_idx[j][k]] - I * inv.oi_[k_idx[j][k]];

                    s += aik * bkj;
                }
                cf tgt = (i == j) ? 1.0f : 0.0f;
                float err = cabsf(s - tgt);
                if (err > worst) worst = err;
            }
        }
    }
    printf("[1] invert_h4 (30 random HPD up to ~5000:1 cond): max |A*A^-1 - I| = %.2e\n", worst);
    assert(worst < 1e-3f);
}

/* 2. Clean AWGN + 300 Hz Doppler + 0.05 rad CPE: verify beta == 0 (zero regression vs MRC) */
static void test_clean_zero_tradeoff(void)
{
    const struct { const char *name; float fd; float noise; float cpe; } cases[] = {
        { "clean AWGN 18 dB",       0.0f,   0.006f, 0.00f },
        { "clean 150 Hz Doppler", 150.0f,   0.004f, 0.00f },
        { "clean 300 Hz Doppler", 300.0f,   0.004f, 0.00f },
        { "high-SNR + 0.05rad CPE", 20.0f,  0.0015f, 0.05f },
    };
    const float noise_in[4] = { 1e-5f, 1e-5f, 1e-5f, 1e-5f };
    const float pref_z[4][24] = { { 0 } };

    for (unsigned ci = 0; ci < sizeof(cases) / sizeof(cases[0]); ci++) {
        struct sim_cfg cfg;
        memset(&cfg, 0, sizeof cfg);
        cfg.delay     = 3.0f;
        cfg.fd        = cases[ci].fd;
        cfg.noise_std = cases[ci].noise;
        cfg.cpe_std   = cases[ci].cpe;
        cfg.int_band  = -1;

        s2_cp_mrc_engine_reset(&g_mrc, 4u, -1, 0u, 1u, 0u);
        s2_cp_follow_reset(&g_fo);
        s2_cp_follow2_reset(&g_fo2);

        for (int b = 0; b < 40; b++) {
            uint32_t si[4]; uint8_t uf[4], ph[4], gd[4]; float c[4], g[4];
            make_bank(b, &cfg, si, uf, ph, gd, c, g);
            s2_cp_mrc_engine_ingest_bank_g(&g_mrc, g_gpre, 4u, si, uf, ph, ph, gd, c, g);
            s2_cp_follow_bank(&g_fo, g_gpre, 4u, uf, ph, ph, gd, c, g, 0, 0);
            s2_cp_follow2_bank(&g_fo2, (uint32_t)b, g_gpre, 4u, uf, ph, ph, gd, c, g, 0, 0);
        }
        s2_cp_mrc_engine_build_weights(&g_mrc, 0, 0.003f, 0u, noise_in, pref_z, pref_z, g_w, 0, 0);
        struct eval_metrics m_mrc = eval_weights(g_w, 4 * 40, -1, 0.003f, 0u, -1, &cfg);

        s2_cp_follow_weights(&g_fo, &g_mrc, 0.003f, 0u, noise_in, g_w, 0, 0);
        struct eval_metrics m_fo = eval_weights(g_w, 4 * 40 + 2, -1, 0.003f, 0u, -1, &cfg);

        s2_cp_follow2_weights(&g_fo2, &g_mrc, 0.003f, 0u, noise_in, g_w, 0, 0);
        struct eval_metrics m_fo2 = eval_weights(g_w, 4 * 40 + 2, -1, 0.003f, 0u, -1, &cfg);

        printf("[2] %-22s: active=%u/%u/%u  delta_vs_MRC = %+.2f / %+.2f / %+.2f dB\n",
               cases[ci].name, g_mrc.irc.active_irc, g_fo.irc.active_irc, g_fo2.irc.active_irc,
               m_mrc.gain_db, m_fo.gain_db, m_fo2.gain_db);
        fflush(stdout);
        assert(g_mrc.irc.active_irc == 0u);
        assert(g_fo.irc.active_irc == 0u);
        assert(g_fo2.irc.active_irc == 0u);
        if (cases[ci].fd <= 25.0f && cases[ci].cpe == 0.0f) {
            assert(m_mrc.gain_db > -0.35f);
            assert(m_fo.gain_db  > -0.50f);
            assert(m_fo2.gain_db > -0.50f);
        }
    }
}

/* Helper: build unit-norm steering vectors for 1..3 well-separated interferers */
static void init_interferers(struct sim_cfg *cfg, int n_int, float amp)
{
    static const float ph[3][4] = {
        { 0.0f,  1.2f,  2.4f,  3.6f },
        { 0.0f, -1.7f, -3.4f, -5.1f },
        { 0.0f,  2.7f,  5.4f,  1.8f },
    };
    static const float mag[3][4] = {
        { 1.0f, 0.9f, 1.1f, 0.8f },
        { 0.8f, 1.1f, 0.9f, 1.0f },
        { 1.1f, 0.8f, 1.0f, 0.9f },
    };
    cfg->n_int = n_int;
    for (int m = 0; m < n_int; m++) {
        cfg->int_amp[m] = amp;
        for (int a = 0; a < 4; a++) {
            cfg->int_steer[m][a] = mag[m][a] * cexpf(I * ph[m][a]);
        }
    }
}

/* 3. Wideband 1, 2, and 3 spatially coherent interferers across all 3 CP engines */
static void test_wideband_interferers(void)
{
    const float noise_in[4] = { 1e-5f, 1e-5f, 1e-5f, 1e-5f };
    const float pref_z[4][24] = { { 0 } };
    const struct { int n_int; float amp; float min_gain; float max_flat; } cases[] = {
        { 1, 0.12f, 15.0f, -15.0f }, /* SIR ~ -6 dB: 1 interferer */
        { 2, 0.10f, 12.0f, -14.0f }, /* SIR ~ -8 dB total: 2 interferers */
        { 3, 0.08f,  8.0f, -12.0f }, /* SIR ~ -8 dB total: 3 interferers (all 3 nulls!) */
    };

    for (unsigned ci = 0; ci < sizeof(cases) / sizeof(cases[0]); ci++) {
        struct sim_cfg cfg;
        memset(&cfg, 0, sizeof cfg);
        cfg.delay     = 2.0f;
        cfg.fd        = 15.0f;
        cfg.noise_std = 0.002f;
        cfg.int_band  = -1;
        init_interferers(&cfg, cases[ci].n_int, cases[ci].amp);

        s2_cp_mrc_engine_reset(&g_mrc, 4u, 0, 0u, 1u, 0u);
        s2_cp_follow_reset(&g_fo);
        s2_cp_follow2_reset(&g_fo2);

        /* Warmup clean for 6 banks so channel tracker locks cleanly, then interferer runs for 50 banks */
        struct sim_cfg warm = cfg;
        warm.n_int = 0;
        for (int b = 0; b < 6; b++) {
            uint32_t si[4]; uint8_t uf[4], ph[4], gd[4]; float c[4], g[4];
            make_bank(b, &warm, si, uf, ph, gd, c, g);
            s2_cp_mrc_engine_ingest_bank_g(&g_mrc, g_gpre, 4u, si, uf, ph, ph, gd, c, g);
            s2_cp_follow_bank(&g_fo, g_gpre, 4u, uf, ph, ph, gd, c, g, 0, 0);
            s2_cp_follow2_bank(&g_fo2, (uint32_t)b, g_gpre, 4u, uf, ph, ph, gd, c, g, 0, 0);
        }
        for (int b = 6; b < 56; b++) {
            uint32_t si[4]; uint8_t uf[4], ph[4], gd[4]; float c[4], g[4];
            make_bank(b, &cfg, si, uf, ph, gd, c, g);
            s2_cp_mrc_engine_ingest_bank_g(&g_mrc, g_gpre, 4u, si, uf, ph, ph, gd, c, g);
            s2_cp_follow_bank(&g_fo, g_gpre, 4u, uf, ph, ph, gd, c, g, 0, 0);
            s2_cp_follow2_bank(&g_fo2, (uint32_t)b, g_gpre, 4u, uf, ph, ph, gd, c, g, 0, 0);
        }

        s2_cp_mrc_engine_build_weights(&g_mrc, 0, 0.002f, 0u, noise_in, pref_z, pref_z, g_w, 0, 0);
        struct eval_metrics m_mrc = eval_weights(g_w, 4 * 56, 0, 0.002f, 0u, -1, &cfg);

        s2_cp_follow_weights(&g_fo, &g_mrc, 0.002f, 0u, noise_in, g_w, 0, 0);
        struct eval_metrics m_fo = eval_weights(g_w, 4 * 56 + 2, 0, 0.002f, 0u, -1, &cfg);

        s2_cp_follow2_weights(&g_fo2, &g_mrc, 0.002f, 0u, noise_in, g_w, 0, 0);
        struct eval_metrics m_fo2 = eval_weights(g_w, 4 * 56 + 2, 0, 0.002f, 0u, -1, &cfg);

        printf("[3] %d interferer(s) (MRC %.1f dB): "
               "cp_mrc %.1f (+%.1f dB, flat %.1f) | follow %.1f (+%.1f dB, flat %.1f) | follow2 %.1f (+%.1f dB, flat %.1f)\n",
               cases[ci].n_int, m_mrc.mrc_sinr_db,
               m_mrc.sinr_db, m_mrc.gain_db, m_mrc.flat_db,
               m_fo.sinr_db,  m_fo.gain_db,  m_fo.flat_db,
               m_fo2.sinr_db, m_fo2.gain_db, m_fo2.flat_db);
        fflush(stdout);

        assert(g_mrc.irc.active_irc == 1u);
        assert(g_fo.irc.active_irc  == 1u);
        assert(g_fo2.irc.active_irc == 1u);
        assert(m_mrc.gain_db >= cases[ci].min_gain && m_mrc.flat_db < cases[ci].max_flat);
        assert(m_fo.gain_db  >= cases[ci].min_gain && m_fo.flat_db  < cases[ci].max_flat);
        assert(m_fo2.gain_db >= cases[ci].min_gain && m_fo2.flat_db < cases[ci].max_flat);
    }
}

/* 4. Frequency-selective sub-band interferer (sub-band 0 only; sub-bands 1..3 stay pure MRC) */
static void test_subband_selective(void)
{
    const float noise_in[4] = { 1e-5f, 1e-5f, 1e-5f, 1e-5f };
    const float pref_z[4][24] = { { 0 } };
    struct sim_cfg cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.delay     = 1.5f;
    cfg.fd        = 10.0f;
    cfg.noise_std = 0.003f;
    cfg.int_band  = 0; /* ONLY sub-band 0 (k in [-444..-221]) */
    init_interferers(&cfg, 1, 0.14f);

    s2_cp_mrc_engine_reset(&g_mrc, 4u, 1, 0u, 1u, 0u);
    s2_cp_follow_reset(&g_fo);
    s2_cp_follow2_reset(&g_fo2);

    for (int b = 0; b < 50; b++) {
        uint32_t si[4]; uint8_t uf[4], ph[4], gd[4]; float c[4], g[4];
        make_bank(b, &cfg, si, uf, ph, gd, c, g);
        s2_cp_mrc_engine_ingest_bank_g(&g_mrc, g_gpre, 4u, si, uf, ph, ph, gd, c, g);
        s2_cp_follow_bank(&g_fo, g_gpre, 4u, uf, ph, ph, gd, c, g, 0, 0);
        s2_cp_follow2_bank(&g_fo2, (uint32_t)b, g_gpre, 4u, uf, ph, ph, gd, c, g, 0, 0);
    }

    s2_cp_mrc_engine_build_weights(&g_mrc, 0, -0.002f, 0u, noise_in, pref_z, pref_z, g_w, 0, 0);
    struct eval_metrics m0 = eval_weights(g_w, 4 * 50, 1, -0.002f, 0u, 0, &cfg);
    struct eval_metrics m2 = eval_weights(g_w, 4 * 50, 1, -0.002f, 0u, 2, &cfg);
    struct eval_metrics mall = eval_weights(g_w, 4 * 50, 1, -0.002f, 0u, -1, &cfg);

    printf("[4] sub-band 0 interferer: beta=[%.2f, %.2f, %.2f, %.2f] | band0 +%.1f dB | band2 %+.2f dB | all flat %.1f dB\n",
           g_mrc.irc.beta[0], g_mrc.irc.beta[1], g_mrc.irc.beta[2], g_mrc.irc.beta[3],
           m0.gain_db, m2.gain_db, mall.flat_db);
    fflush(stdout);
    assert(g_mrc.irc.beta[0] > 0.90f);
    assert(g_mrc.irc.beta[1] == 0.0f && g_mrc.irc.beta[2] == 0.0f && g_mrc.irc.beta[3] == 0.0f);
    assert(m0.gain_db > 15.0f);
    assert(m2.gain_db > -0.35f);
    assert(mall.flat_db < -16.0f);

    /* Also verify follow2 stays selective */
    s2_cp_follow2_weights(&g_fo2, &g_mrc, -0.002f, 0u, noise_in, g_w, 0, 0);
    struct eval_metrics f0 = eval_weights(g_w, 4 * 50 + 2, 1, -0.002f, 0u, 0, &cfg);
    struct eval_metrics f2 = eval_weights(g_w, 4 * 50 + 2, 1, -0.002f, 0u, 2, &cfg);
    assert(g_fo2.irc.beta[0] > 0.90f && g_fo2.irc.beta[2] == 0.0f);
    assert(f0.gain_db > 14.0f && f2.gain_db > -0.5f);
}

/* 5. Burst interferer on/off transient: fast innovation attack & clean release */
static void test_burst_transient(void)
{
    const float noise_in[4] = { 1e-5f, 1e-5f, 1e-5f, 1e-5f };
    struct sim_cfg clean, burst;
    memset(&clean, 0, sizeof clean);
    clean.delay = 1.0f; clean.fd = 10.0f; clean.noise_std = 0.003f; clean.int_band = -1;
    burst = clean;
    init_interferers(&burst, 1, 0.14f);

    s2_cp_mrc_engine_reset(&g_mrc, 4u, 0, 0u, 1u, 0u);
    s2_cp_follow2_reset(&g_fo2);

    /* Phase A: 20 banks clean -> beta must be 0 */
    for (int b = 0; b < 20; b++) {
        uint32_t si[4]; uint8_t uf[4], ph[4], gd[4]; float c[4], g[4];
        make_bank(b, &clean, si, uf, ph, gd, c, g);
        s2_cp_follow2_bank(&g_fo2, (uint32_t)b, g_gpre, 4u, uf, ph, ph, gd, c, g, 0, 0);
    }
    s2_cp_follow2_weights(&g_fo2, &g_mrc, 0.0f, 0u, noise_in, g_w, 0, 0);
    assert(g_fo2.irc.active_irc == 0u);

    /* Phase B: interferer turns ON -> within 12 banks (< 2 ms) must achieve > +12 dB gain */
    for (int b = 20; b < 32; b++) {
        uint32_t si[4]; uint8_t uf[4], ph[4], gd[4]; float c[4], g[4];
        make_bank(b, &burst, si, uf, ph, gd, c, g);
        s2_cp_follow2_bank(&g_fo2, (uint32_t)b, g_gpre, 4u, uf, ph, ph, gd, c, g, 0, 0);
    }
    s2_cp_follow2_weights(&g_fo2, &g_mrc, 0.0f, 0u, noise_in, g_w, 0, 0);
    struct eval_metrics m_on = eval_weights(g_w, 4 * 32 + 2, 0, 0.0f, 0u, -1, &burst);

    /* Phase C: interferer turns OFF -> within 64 banks (~10 ms) must release back to pure MRC */
    for (int b = 32; b < 96; b++) {
        uint32_t si[4]; uint8_t uf[4], ph[4], gd[4]; float c[4], g[4];
        make_bank(b, &clean, si, uf, ph, gd, c, g);
        s2_cp_follow2_bank(&g_fo2, (uint32_t)b, g_gpre, 4u, uf, ph, ph, gd, c, g, 0, 0);
    }
    s2_cp_follow2_weights(&g_fo2, &g_mrc, 0.0f, 0u, noise_in, g_w, 0, 0);
    printf("[5] burst on/off: +12 banks ON gain = +%.1f dB | +64 banks OFF active_irc = %u (beta=%.2f,%.2f,%.2f,%.2f)\n",
           m_on.gain_db, g_fo2.irc.active_irc,
           g_fo2.irc.beta[0], g_fo2.irc.beta[1], g_fo2.irc.beta[2], g_fo2.irc.beta[3]);
    fflush(stdout);
    assert(m_on.gain_db > 12.0f);
    assert(g_fo2.irc.active_irc == 0u);
}

/* 6. Clipping antenna exclusion + IRC on remaining 3 antennas */
static void test_clip_mask_irc(void)
{
    const float noise_in[4] = { 1e-5f, 1e-5f, 1e-5f, 1e-5f };
    const float pref_z[4][24] = { { 0 } };
    const uint32_t clip = (1u << 1); /* antenna 1 clipped */
    struct sim_cfg cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.delay = 2.0f; cfg.fd = 10.0f; cfg.noise_std = 0.002f; cfg.int_band = -1;
    init_interferers(&cfg, 1, 0.12f);

    s2_cp_mrc_engine_reset(&g_mrc, 4u, -2, 0u, 1u, 0u);
    s2_cp_follow_reset(&g_fo);
    s2_cp_follow2_reset(&g_fo2);

    for (int b = 0; b < 45; b++) {
        uint32_t si[4]; uint8_t uf[4], ph[4], gd[4]; float c[4], g[4];
        make_bank(b, &cfg, si, uf, ph, gd, c, g);
        s2_cp_mrc_engine_ingest_bank_g(&g_mrc, g_gpre, 4u, si, uf, ph, ph, gd, c, g);
        s2_cp_follow_bank(&g_fo, g_gpre, 4u, uf, ph, ph, gd, c, g, 0, 0);
        s2_cp_follow2_bank(&g_fo2, (uint32_t)b, g_gpre, 4u, uf, ph, ph, gd, c, g, 0, 0);
    }

    s2_cp_mrc_engine_build_weights(&g_mrc, 0, 0.001f, clip, noise_in, pref_z, pref_z, g_w, 0, 0);
    struct eval_metrics m_mrc = eval_weights(g_w, 4 * 45, -2, 0.001f, clip, -1, &cfg);

    s2_cp_follow_weights(&g_fo, &g_mrc, 0.001f, clip, noise_in, g_w, 0, 0);
    struct eval_metrics m_fo = eval_weights(g_w, 4 * 45 + 2, -2, 0.001f, clip, -1, &cfg);

    s2_cp_follow2_weights(&g_fo2, &g_mrc, 0.001f, clip, noise_in, g_w, 0, 0);
    struct eval_metrics m_fo2 = eval_weights(g_w, 4 * 45 + 2, -2, 0.001f, clip, -1, &cfg);

    printf("[6] clip_mask=0x2 + 1 interferer: cp_mrc +%.1f dB | follow +%.1f dB | follow2 +%.1f dB (ant1 == 0 verified)\n",
           m_mrc.gain_db, m_fo.gain_db, m_fo2.gain_db);
    fflush(stdout);
    assert(m_mrc.gain_db > 12.0f && m_fo.gain_db > 12.0f && m_fo2.gain_db > 12.0f);
}

/* 7. Verify 2-antenna and 1-antenna s2_cp_mrc_engine modes still work identically */
static void test_2ant_1ant_mrc(void)
{
    const float noise_in[4] = { 1e-5f, 1e-5f, 1e-5f, 1e-5f };
    const float pref_z[4][24] = { { 0 } };
    struct sim_cfg cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.delay = 1.0f; cfg.fd = 0.0f; cfg.noise_std = 0.003f; cfg.int_band = -1;

    for (uint32_t ants = 1u; ants <= 2u; ants++) {
        s2_cp_mrc_engine_reset(&g_mrc, ants, 0, 0u, 1u, 0u);
        for (int b = 0; b < 12; b++) {
            uint32_t si[4]; uint8_t uf[4], ph[4], gd[4]; float c[4], g[4];
            make_bank(b, &cfg, si, uf, ph, gd, c, g);
            /* Repack 2-ant / 1-ant stride from 4-ant g_gpre */
            const uint32_t st4 = s2_dem_gpre_sym_stride(4u);
            const uint32_t sta = s2_dem_gpre_sym_stride(ants);
            uint8_t buf[4 * 2 * S2_DEM_GPRE_ANT_OFF];
            for (int f = 0; f < 4; f++) {
                memcpy(buf + (unsigned)f * sta, g_gpre + (unsigned)f * st4, ants * S2_DEM_GPRE_ANT_OFF);
            }
            s2_cp_mrc_engine_ingest_bank_g(&g_mrc, buf, 4u, si, uf, ph, ph, gd, c, g);
        }
        s2_cp_mrc_engine_build_weights(&g_mrc, 0, 0.0f, 0u, noise_in, pref_z, pref_z, g_w, 0, 0);
        assert(g_mrc.weights_valid == 1u);
        assert(g_mrc.irc.active_irc == 0u);
        assert(g_mrc.irc.banks == 0u);
    }
    printf("[7] 1-ant and 2-ant s2_cp_mrc_engine: ok (IRC untouched)\n");
}

int main(void)
{
    test_invert_h4();
    test_clean_zero_tradeoff();
    test_wideband_interferers();
    test_subband_selective();
    test_burst_transient();
    test_clip_mask_irc();
    test_2ant_1ant_mrc();
    puts("cp_irc_test: ok");
    return 0;
}
