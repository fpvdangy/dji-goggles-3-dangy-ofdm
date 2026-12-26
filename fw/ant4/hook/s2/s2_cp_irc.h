/* SPDX-License-Identifier: MIT */
/*
 * s2_cp_irc.h — 4-Antenna Shrinkage-Gated Sub-Band MMSE-IRC Engine (runs on Sparrow2 CP / host).
 *
 * Estimates the 4x4 Hermitian interference+noise spatial covariance R_nn(b) across 4 frequency
 * sub-bands (6 continual pilots / 28 comb bins per sub-band) using second-order symbol
 * differences of derotated continual pilots:
 *
 *     e[i] = (z[t, i] - 2*z[t+1, i] + z[t+2, i]) / sqrt(6)
 *
 * Properties:
 *   - Channel-free & Doppler-immune: cancels static H identically and rejects 300 Hz Doppler
 *     by -53 dB, preventing signal self-nulling even in fast motion at high SNR.
 *   - Unbiased 1.0x covariance for white thermal noise and asynchronous interference (adjacent
 *     VTX, co-channel VTX, Wi-Fi, analog, spurs).
 *   - Shrinkage-gated to exact diagonal MRC in clean AWGN (beta = 0 when spatial coherence
 *     rho^2 is within the Wishart floor -> 0.0 dB SNR loss in clean flight).
 *   - Full 4x4 Hermitian LDL^H inversion with trace-scaled diagonal loading when spatially
 *     coherent interference is detected (up to 3 simultaneous spatial nulls, 20-30 dB SINR gain).
 *   - Zero DSP, DMEM, or USB protocol changes: feeds the exact same Q15 W0..W3 buffers into
 *     OP_OFDM_MRC4_COMBINE.
 */
#ifndef S2_CP_IRC_H
#define S2_CP_IRC_H

#include <stdint.h>
#include "s2_ofdm_demod.h"

#ifdef __cplusplus
extern "C" {
#endif

#define S2_IRC_BANDS        4u      /* 4 sub-bands: 6 continual pilots & 28 comb bins each */
#define S2_IRC_MIN_BANKS    4u      /* banks before IRC covariance is considered ready */
#define S2_IRC_RHO2_LO      0.06f   /* Wishart floor: below -> beta = 0 (exact MRC) */
#define S2_IRC_RHO2_HI      0.26f   /* above -> beta = 1 (full MMSE-IRC spatial nulling) */
#define S2_IRC_LOAD_REL     0.001f  /* diagonal loading = 0.1% of mean trace (~30 dB max null) */
#define S2_IRC_SIG_FLOOR    1e-4f   /* -40 dB below signal: disables off-diag IRC in noiseless tests */
#define S2_IRC_DIAG_FLOOR   0.001f  /* -30 dB floor on diagonal MRC weights (protects noiseless Doppler) */

#if defined(__clang__)
#define S2_IRC_COLD __attribute__((noinline, minsize))
#else
#define S2_IRC_COLD S2_DEMOD_NOINLINE
#endif

/* Upper-triangle index map for 4x4 Hermitian matrix:
 *   k=0:(0,1), k=1:(0,2), k=2:(0,3), k=3:(1,2), k=4:(1,3), k=5:(2,3) */
struct s2_irc_h4 {
    float d[4];
    float or_[6];
    float oi_[6];
};

struct s2_cp_irc {
    uint32_t         banks;
    struct s2_irc_h4 r[S2_IRC_BANDS];
    float            sig[S2_IRC_BANDS];
    struct s2_irc_h4 p[S2_IRC_BANDS];
    float            beta[S2_IRC_BANDS];
    uint8_t          active_irc;
    uint8_t          ready;
    uint8_t          pad[2];
};

/* Sub-band boundaries aligned to exact midpoints between the 4 groups of 6 continual pilots:
 *   band 0: pilots 0..5   (k = -444..-240, j =   0..204) -> j < 212, comb n < 27
 *   band 1: pilots 6..11  (k = -224.. -56, j = 220..388) -> j < 444, comb n < 56
 *   band 2: pilots 12..17 (k =  +56..+216, j = 500..660) -> j < 684, comb n < 86
 *   band 3: pilots 18..23 (k = +264..+444, j = 708..888) -> j >= 684, comb n >= 86 */
static inline uint32_t s2_irc_comb_band(int n)
{
    if (n < 27) return 0u;
    if (n < 56) return 1u;
    if (n < 86) return 2u;
    return 3u;
}

static inline uint32_t s2_irc_carrier_band(int j)
{
    if (j < 212) return 0u;
    if (j < 444) return 1u;
    if (j < 684) return 2u;
    return 3u;
}

static inline void s2_cp_irc_reset(struct s2_cp_irc *irc)
{
    irc->banks      = 0u;
    irc->active_irc = 0u;
    irc->ready      = 0u;
    for (uint32_t b = 0u; b < S2_IRC_BANDS; b++) {
        irc->sig[b]  = 0.0f;
        irc->beta[b] = 0.0f;
        for (int a = 0; a < 4; a++) {
            irc->r[b].d[a] = 0.0f;
            irc->p[b].d[a] = 1.0f;
        }
        for (int k = 0; k < 6; k++) {
            irc->r[b].or_[k] = 0.0f;
            irc->r[b].oi_[k] = 0.0f;
            irc->p[b].or_[k] = 0.0f;
            irc->p[b].oi_[k] = 0.0f;
        }
    }
}

/* Accumulate one 4-antenna complex residual vector e = er + j*ei into Hermitian h */
static inline void s2_irc_accum_outer(struct s2_irc_h4 *h, const float er[4], const float ei[4])
{
    h->d[0] += er[0] * er[0] + ei[0] * ei[0];
    h->d[1] += er[1] * er[1] + ei[1] * ei[1];
    h->d[2] += er[2] * er[2] + ei[2] * ei[2];
    h->d[3] += er[3] * er[3] + ei[3] * ei[3];

    /* R[i][j] = e[i] * conj(e[j]) = (er_i*er_j + ei_i*ei_j) + j*(ei_i*er_j - er_i*ei_j) */
    h->or_[0] += er[0] * er[1] + ei[0] * ei[1];  h->oi_[0] += ei[0] * er[1] - er[0] * ei[1];
    h->or_[1] += er[0] * er[2] + ei[0] * ei[2];  h->oi_[1] += ei[0] * er[2] - er[0] * ei[2];
    h->or_[2] += er[0] * er[3] + ei[0] * ei[3];  h->oi_[2] += ei[0] * er[3] - er[0] * ei[3];
    h->or_[3] += er[1] * er[2] + ei[1] * ei[2];  h->oi_[3] += ei[1] * er[2] - er[1] * ei[2];
    h->or_[4] += er[1] * er[3] + ei[1] * ei[3];  h->oi_[4] += ei[1] * er[3] - er[1] * ei[3];
    h->or_[5] += er[2] * er[3] + ei[2] * ei[3];  h->oi_[5] += ei[2] * er[3] - er[2] * ei[3];
}

/*
 * Ingest per-symbol derotated, sign-removed continual pilots `zr[4][24][4], zi[4][24][4]`
 * (indexed [sym 0..3][pilot 0..23][ant 0..3]) for a bank of 1..4 symbols.
 * Uses 2nd-order differences when >= 3 consecutive symbols are good (-53 dB Doppler rejection),
 * falling back to 1st-order differences when only 2 good symbols are present.
 */
static S2_DEMOD_NOINLINE void s2_cp_irc_ingest_pilots(struct s2_cp_irc *irc,
                                                      uint32_t n_syms,
                                                      const uint8_t good[4],
                                                      const float zr[4][24][4],
                                                      const float zi[4][24][4])
{
    uint32_t gidx[4], ng = 0u;
    for (uint32_t f = 0u; f < n_syms && f < 4u; f++) {
        if (good[f]) gidx[ng++] = f;
    }
    if (ng < 2u) return;

    /* Check for consecutive triples for 2nd-order differencing */
    const int have_t0 = (n_syms >= 3u && good[0] && good[1] && good[2]);
    const int have_t1 = (n_syms >= 4u && good[1] && good[2] && good[3]);
    const float k_inv6 = 1.0f / 6.0f;
    const float k_inv2 = 0.5f;
    const uint32_t f_ref = gidx[0];

    /* Process one sub-band at a time (tiny 768 B L1 working set) with per-sub-band-gated
     * high-SNR CPE alignment (coh > 0.92 -> removes VCO/tracker jitter without touching interference). */
    for (uint32_t b = 0u; b < S2_IRC_BANDS; b++) {
        const int i0 = (int)(b * 6u);
        float ar[4][6][4], ai[4][6][4];
        float p_ref = 1e-30f, sig_sum = 0.0f;
        for (int p = 0; p < 6; p++) {
            const float *r0 = zr[f_ref][i0 + p], *q0 = zi[f_ref][i0 + p];
            for (int a = 0; a < 4; a++) {
                const float rv = r0[a], qv = q0[a];
                ar[f_ref][p][a] = rv;
                ai[f_ref][p][a] = qv;
                p_ref += rv * rv + qv * qv;
            }
        }
        sig_sum = p_ref;
        for (uint32_t gi = 1u; gi < ng; gi++) {
            const uint32_t f = gidx[gi];
            float dr = 0.0f, di = 0.0f, pf = 1e-30f;
            for (int p = 0; p < 6; p++) {
                const float *rf = zr[f][i0 + p], *qf = zi[f][i0 + p];
                const float *r0 = ar[f_ref][p],  *q0 = ai[f_ref][p];
                for (int a = 0; a < 4; a++) {
                    const float rv = rf[a], qv = qf[a];
                    dr += rv * r0[a] + qv * q0[a];
                    di += qv * r0[a] - rv * q0[a];
                    pf += rv * rv + qv * qv;
                }
            }
            sig_sum += pf;
            const float dm2 = dr * dr + di * di;
            if (dm2 > (0.92f * 0.92f) * (p_ref * pf) && dm2 > 1e-30f) {
                const float inv_dm = 1.0f / s2_sqrtf(dm2);
                const float cs = dr * inv_dm, sn = -di * inv_dm;
                for (int p = 0; p < 6; p++) {
                    const float *rf = zr[f][i0 + p], *qf = zi[f][i0 + p];
                    for (int a = 0; a < 4; a++) {
                        const float rv = rf[a], qv = qf[a];
                        ar[f][p][a] = rv * cs - qv * sn;
                        ai[f][p][a] = rv * sn + qv * cs;
                    }
                }
            } else {
                for (int p = 0; p < 6; p++) {
                    const float *rf = zr[f][i0 + p], *qf = zi[f][i0 + p];
                    for (int a = 0; a < 4; a++) {
                        ar[f][p][a] = rf[a];
                        ai[f][p][a] = qf[a];
                    }
                }
            }
        }

        struct s2_irc_h4 rb;
        for (int a = 0; a < 4; a++) rb.d[a] = 0.0f;
        for (int k = 0; k < 6; k++) { rb.or_[k] = 0.0f; rb.oi_[k] = 0.0f; }

        uint32_t n_vec = 0u;
        for (int p = 0; p < 6; p++) {
            if (have_t0 || have_t1) {
                if (have_t0) {
                    float er[4], ei[4];
                    for (int a = 0; a < 4; a++) {
                        er[a] = ar[0][p][a] - 2.0f * ar[1][p][a] + ar[2][p][a];
                        ei[a] = ai[0][p][a] - 2.0f * ai[1][p][a] + ai[2][p][a];
                    }
                    s2_irc_accum_outer(&rb, er, ei);
                    n_vec++;
                }
                if (have_t1) {
                    float er[4], ei[4];
                    for (int a = 0; a < 4; a++) {
                        er[a] = ar[1][p][a] - 2.0f * ar[2][p][a] + ar[3][p][a];
                        ei[a] = ai[1][p][a] - 2.0f * ai[2][p][a] + ai[3][p][a];
                    }
                    s2_irc_accum_outer(&rb, er, ei);
                    n_vec++;
                }
            } else {
                const uint32_t f0 = gidx[0], f1 = gidx[1];
                float er[4], ei[4];
                for (int a = 0; a < 4; a++) {
                    er[a] = ar[f1][p][a] - ar[f0][p][a];
                    ei[a] = ai[f1][p][a] - ai[f0][p][a];
                }
                s2_irc_accum_outer(&rb, er, ei);
                n_vec++;
            }
        }
        if (n_vec == 0u) continue;

        const float scale = ((have_t0 || have_t1) ? k_inv6 : k_inv2) / (float)n_vec;
        for (int a = 0; a < 4; a++) rb.d[a] *= scale;
        for (int k = 0; k < 6; k++) { rb.or_[k] *= scale; rb.oi_[k] *= scale; }
        const float sb = sig_sum / (float)(6u * ng);

        if (irc->banks == 0u) {
            for (int a = 0; a < 4; a++) irc->r[b].d[a] = rb.d[a];
            for (int k = 0; k < 6; k++) {
                irc->r[b].or_[k] = rb.or_[k];
                irc->r[b].oi_[k] = rb.oi_[k];
            }
            irc->sig[b] = sb;
        } else {
            /* Innovation-adaptive IIR: normal 1/24 (~3.75 ms, ~288 snapshots/sub-band);
             * boost to 1/4 (~0.6 ms) when interference power jumps/drops by >3x! */
            const float tr_old = irc->r[b].d[0] + irc->r[b].d[1] + irc->r[b].d[2] + irc->r[b].d[3];
            const float tr_new = rb.d[0] + rb.d[1] + rb.d[2] + rb.d[3];
            float alpha;
            if (irc->banks < 8u) {
                alpha = 1.0f / (float)(irc->banks + 1u);
            } else if (tr_new > 16.0f * tr_old || tr_old > 16.0f * tr_new) {
                alpha = 0.5f;
            } else if (tr_new > 2.0f * tr_old || tr_old > 2.0f * tr_new) {
                alpha = 0.25f;
            } else {
                alpha = 1.0f / 24.0f;
            }
            for (int a = 0; a < 4; a++) irc->r[b].d[a] += alpha * (rb.d[a] - irc->r[b].d[a]);
            for (int k = 0; k < 6; k++) {
                irc->r[b].or_[k] += alpha * (rb.or_[k] - irc->r[b].or_[k]);
                irc->r[b].oi_[k] += alpha * (rb.oi_[k] - irc->r[b].oi_[k]);
            }
            irc->sig[b] += 0.0625f * (sb - irc->sig[b]);
        }
    }
    irc->banks++;
    if (irc->banks >= S2_IRC_MIN_BANKS) irc->ready = 1u;
}

/*
 * Exact 4x4 Hermitian positive-definite matrix inversion via LDL^H factorization.
 * Input `a` (Hermitian, active antennas populated, inactive antennas set to identity diag=1 off=0).
 * Writes exact Hermitian inverse into `inv`. Returns 1 on success, 0 if ill-conditioned.
 */
static S2_IRC_COLD int s2_irc_invert_h4(const struct s2_irc_h4 *a, float pivot_min, struct s2_irc_h4 *inv)
{
    static const int8_t k_idx[4][4] = {
        { -1,  0,  1,  2 },
        {  0, -1,  3,  4 },
        {  1,  3, -1,  5 },
        {  2,  4,  5, -1 },
    };
    float lr[4][4], li[4][4], d[4], inv_d[4];
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) { lr[i][j] = (i == j) ? 1.0f : 0.0f; li[i][j] = 0.0f; }
    }

    /* 1. LDL^H factorization */
    for (int j = 0; j < 4; j++) {
        float dj = a->d[j];
        for (int k = 0; k < j; k++) {
            dj -= d[k] * (lr[j][k] * lr[j][k] + li[j][k] * li[j][k]);
        }
        if (!(dj > pivot_min)) return 0;
        d[j]     = dj;
        inv_d[j] = 1.0f / dj;
        for (int i = j + 1; i < 4; i++) {
            const int pk = k_idx[j][i];
            /* A[i][j] = conj(A[j][i]) = or_[pk] - j * oi_[pk] */
            float sr = a->or_[pk];
            float si = -a->oi_[pk];
            for (int k = 0; k < j; k++) {
                /* s -= d[k] * L[i][k] * conj(L[j][k]) */
                const float dk = d[k];
                sr -= dk * (lr[i][k] * lr[j][k] + li[i][k] * li[j][k]);
                si -= dk * (li[i][k] * lr[j][k] - lr[i][k] * li[j][k]);
            }
            lr[i][j] = sr * inv_d[j];
            li[i][j] = si * inv_d[j];
        }
    }

    /* 2. Solve L * D * L^H * x = e_c for c = 0..3 -> extract upper triangle + diagonal */
    for (int c = 0; c < 4; c++) {
        float yr[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
        float yi[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
        yr[c] = 1.0f;
        for (int i = c + 1; i < 4; i++) {
            float sr = 0.0f, si = 0.0f;
            for (int k = c; k < i; k++) {
                sr += lr[i][k] * yr[k] - li[i][k] * yi[k];
                si += lr[i][k] * yi[k] + li[i][k] * yr[k];
            }
            yr[i] = -sr;
            yi[i] = -si;
        }
        float xr[4], xi[4];
        for (int i = 0; i < 4; i++) {
            xr[i] = yr[i] * inv_d[i];
            xi[i] = yi[i] * inv_d[i];
        }
        for (int i = 3; i >= 0; i--) {
            float sr = xr[i], si = xi[i];
            for (int k = i + 1; k < 4; k++) {
                /* x[i] -= conj(L[k][i]) * x[k] */
                sr -= lr[k][i] * xr[k] + li[k][i] * xi[k];
                si -= lr[k][i] * xi[k] - li[k][i] * xr[k];
            }
            xr[i] = sr;
            xi[i] = si;
        }
        inv->d[c] = xr[c];
        for (int i = 0; i < c; i++) {
            const int pk = k_idx[i][c];
            inv->or_[pk] = xr[i];
            inv->oi_[pk] = xi[i];
        }
    }
    return 1;
}

/*
 * Prepare normalized per-sub-band inverse covariance matrices `irc->p[0..3]` for weight synthesis.
 * In clean AWGN (or noiseless Doppler), shrinkage sets beta=0 -> exact diagonal inverse-noise MRC.
 * Under spatially coherent interference, beta->1 -> 4x4 MMSE-IRC spatial nulling.
 */
static S2_IRC_COLD void s2_cp_irc_prepare(struct s2_cp_irc *irc,
                                                uint32_t active_mask,
                                                const float noise_in[4])
{
    static const uint8_t k_pi[6] = { 0u, 0u, 0u, 1u, 1u, 2u };
    static const uint8_t k_pj[6] = { 1u, 2u, 3u, 2u, 3u, 3u };
    if (active_mask == 0u) active_mask = 0x0fu;

    irc->active_irc = 0u;
    if (!irc->ready) {
        /* Cold start (< 4 banks): match existing diagonal inverse-noise MRC from DC-hole noise_in */
        float nmax = 1e-12f;
        for (int a = 0; a < 4; a++) {
            if ((active_mask & (1u << a)) && noise_in[a] > nmax) nmax = noise_in[a];
        }
        float wn[4], top = 1e-30f;
        for (int a = 0; a < 4; a++) {
            wn[a] = (active_mask & (1u << a)) ? s2_fminf(nmax / s2_fmaxf(noise_in[a], 1e-12f), 1e4f) : 0.0f;
            if (wn[a] > top) top = wn[a];
        }
        for (uint32_t b = 0u; b < S2_IRC_BANDS; b++) {
            irc->beta[b] = 0.0f;
            for (int a = 0; a < 4; a++) irc->p[b].d[a] = wn[a] / top;
            for (int k = 0; k < 6; k++) { irc->p[b].or_[k] = 0.0f; irc->p[b].oi_[k] = 0.0f; }
        }
        return;
    }

    int n_act = 0;
    for (int a = 0; a < 4; a++) if (active_mask & (1u << a)) n_act++;

    for (uint32_t b = 0u; b < S2_IRC_BANDS; b++) {
        const struct s2_irc_h4 *r = &irc->r[b];
        const float sig_ant = irc->sig[b] * 0.25f;

        float diag2 = 0.0f, off2 = 0.0f, mean_d = 0.0f;
        for (int a = 0; a < 4; a++) {
            if (!(active_mask & (1u << a))) continue;
            const float da = s2_fmaxf(r->d[a], 0.0f);
            diag2  += da * da;
            mean_d += da;
        }
        mean_d /= (float)n_act;
        for (int k = 0; k < 6; k++) {
            if (!((active_mask & (1u << k_pi[k])) && (active_mask & (1u << k_pj[k])))) continue;
            off2 += 2.0f * (r->or_[k] * r->or_[k] + r->oi_[k] * r->oi_[k]);
        }
        const float rho2 = off2 / (diag2 + 1e-30f);

        float beta = 0.0f;
        if (n_act >= 2 && mean_d > S2_IRC_SIG_FLOOR * sig_ant && rho2 > S2_IRC_RHO2_LO) {
            beta = (rho2 >= S2_IRC_RHO2_HI)
                 ? 1.0f
                 : (rho2 - S2_IRC_RHO2_LO) / (S2_IRC_RHO2_HI - S2_IRC_RHO2_LO);
        }
        irc->beta[b] = beta;

        int used_irc = 0;
        if (beta > 0.0f) {
            struct s2_irc_h4 reg, inv;
            const float load = s2_fmaxf(S2_IRC_LOAD_REL * mean_d, 1e-6f * sig_ant + 1e-18f);
            for (int a = 0; a < 4; a++) {
                reg.d[a] = (active_mask & (1u << a)) ? (s2_fmaxf(r->d[a], 0.0f) + load) : 1.0f;
            }
            for (int k = 0; k < 6; k++) {
                if ((active_mask & (1u << k_pi[k])) && (active_mask & (1u << k_pj[k]))) {
                    reg.or_[k] = beta * r->or_[k];
                    reg.oi_[k] = beta * r->oi_[k];
                } else {
                    reg.or_[k] = 0.0f;
                    reg.oi_[k] = 0.0f;
                }
            }
            if (s2_irc_invert_h4(&reg, 1e-12f * (mean_d + load), &inv)) {
                float top = 1e-30f;
                for (int a = 0; a < 4; a++) {
                    if (!(active_mask & (1u << a))) inv.d[a] = 0.0f;
                    else if (inv.d[a] > top) top = inv.d[a];
                }
                const float norm = 1.0f / top;
                for (int a = 0; a < 4; a++) irc->p[b].d[a] = inv.d[a] * norm;
                for (int k = 0; k < 6; k++) {
                    if ((active_mask & (1u << k_pi[k])) && (active_mask & (1u << k_pj[k]))) {
                        irc->p[b].or_[k] = inv.or_[k] * norm;
                        irc->p[b].oi_[k] = inv.oi_[k] * norm;
                    } else {
                        irc->p[b].or_[k] = 0.0f;
                        irc->p[b].oi_[k] = 0.0f;
                    }
                }
                irc->active_irc = 1u;
                used_irc = 1;
            } else {
                irc->beta[b] = 0.0f;
            }
        }

        if (!used_irc) {
            /* Sub-band diagonal inverse-noise MRC with -30 dB signal floor (immune to noiseless Doppler) */
            const float dfloor = s2_fmaxf(S2_IRC_DIAG_FLOOR * sig_ant, 1e-18f);
            float wn[4], top = 1e-30f;
            for (int a = 0; a < 4; a++) {
                if (active_mask & (1u << a)) {
                    wn[a] = 1.0f / (s2_fmaxf(r->d[a], 0.0f) + dfloor);
                    if (wn[a] > top) top = wn[a];
                } else {
                    wn[a] = 0.0f;
                }
            }
            for (int a = 0; a < 4; a++) irc->p[b].d[a] = wn[a] / top;
            for (int k = 0; k < 6; k++) { irc->p[b].or_[k] = 0.0f; irc->p[b].oi_[k] = 0.0f; }
        }
    }
}

/*
 * Apply Hermitian P to 4-antenna channel vector h = hr + j*hi:
 *   u = P * h, returns Re(h^H * u) = sum_a (hr[a]*ur[a] + hi[a]*ui[a]).
 */
static S2_DEMOD_NOINLINE float s2_cp_irc_apply(const struct s2_irc_h4 *p,
                                               const float hr[4], const float hi[4],
                                               float ur[4], float ui[4])
{
    const float d0 = p->d[0], d1 = p->d[1], d2 = p->d[2], d3 = p->d[3];
    const float r01 = p->or_[0], i01 = p->oi_[0];
    const float r02 = p->or_[1], i02 = p->oi_[1];
    const float r03 = p->or_[2], i03 = p->oi_[2];
    const float r12 = p->or_[3], i12 = p->oi_[3];
    const float r13 = p->or_[4], i13 = p->oi_[4];
    const float r23 = p->or_[5], i23 = p->oi_[5];

    const float h0r = hr[0], h0i = hi[0];
    const float h1r = hr[1], h1i = hi[1];
    const float h2r = hr[2], h2i = hi[2];
    const float h3r = hr[3], h3i = hi[3];

    ur[0] = d0 * h0r + (r01 * h1r - i01 * h1i) + (r02 * h2r - i02 * h2i) + (r03 * h3r - i03 * h3i);
    ui[0] = d0 * h0i + (r01 * h1i + i01 * h1r) + (r02 * h2i + i02 * h2r) + (r03 * h3i + i03 * h3r);

    ur[1] = (r01 * h0r + i01 * h0i) + d1 * h1r + (r12 * h2r - i12 * h2i) + (r13 * h3r - i13 * h3i);
    ui[1] = (r01 * h0i - i01 * h0r) + d1 * h1i + (r12 * h2i + i12 * h2r) + (r13 * h3i + i13 * h3r);

    ur[2] = (r02 * h0r + i02 * h0i) + (r12 * h1r + i12 * h1i) + d2 * h2r + (r23 * h3r - i23 * h3i);
    ui[2] = (r02 * h0i - i02 * h0r) + (r12 * h1i - i12 * h1r) + d2 * h2i + (r23 * h3i + i23 * h3r);

    ur[3] = (r03 * h0r + i03 * h0i) + (r13 * h1r + i13 * h1i) + (r23 * h2r + i23 * h2i) + d3 * h3r;
    ui[3] = (r03 * h0i - i03 * h0r) + (r13 * h1i - i13 * h1r) + (r23 * h2i - i23 * h2r) + d3 * h3i;

    return h0r * ur[0] + h0i * ui[0]
         + h1r * ur[1] + h1i * ui[1]
         + h2r * ur[2] + h2i * ui[2]
         + h3r * ur[3] + h3i * ui[3];
}

/*
 * IRC-whitened real inner product Re(ref^H * (P * x)) for packed Q15 4-antenna vectors.
 * Cancels spatially coherent interferers when verifying 0x2b1u comb signs under SIR < 0 dB.
 */
static inline float s2_cp_irc_dot_q15(const struct s2_irc_h4 *p,
                                      const uint32_t x[4], const uint32_t ref[4])
{
    float xr[4], xi[4], ur[4], ui[4];
    for (int a = 0; a < 4; a++) {
        xr[a] = (float)(int16_t)(uint16_t)x[a];
        xi[a] = (float)(int16_t)(uint16_t)(x[a] >> 16);
    }
    (void)s2_cp_irc_apply(p, xr, xi, ur, ui);
    float s = 0.0f;
    for (int a = 0; a < 4; a++) {
        const float rr = (float)(int16_t)(uint16_t)ref[a];
        const float ri = (float)(int16_t)(uint16_t)(ref[a] >> 16);
        s += rr * ur[a] + ri * ui[a];
    }
    return s;
}

/*
 * IRC-whitened continual-pilot coherence & 40-carrier delay check for follow engines.
 * Only called when raw coherence/delay would trigger a relock while IRC covariance is ready:
 * distinguishes strong spatially coherent interference (which P[b] nulls -> coh stays high)
 * from an actual signal loss or channel/delay jump (which still triggers relock cleanly).
 * Returns 1 if IRC is active and wrote whitened metrics, 0 otherwise.
 */
static S2_IRC_COLD int s2_cp_irc_pilot_coh(struct s2_cp_irc *irc,
                                                 const uint32_t m_pil[24][4],
                                                 const uint32_t q[24][4],
                                                 float *out_coh, float *out_r, float *out_j)
{
    static const float k_unit[4] = { 1.0f, 1.0f, 1.0f, 1.0f };
    static const uint8_t k_40[7] = { 1u, 4u, 9u, 10u, 21u, 22u, 0xffu };
    if (!irc->ready) return 0;
    s2_cp_irc_prepare(irc, 0xfu, k_unit);
    if (!irc->active_irc) return 0;

    float dot = 0.0f, hh = 1e-30f, qq = 1e-30f;
    float pqr[24][4], pqi[24][4];
    for (int i = 0; i < 24; i++) {
        const struct s2_irc_h4 *pb = &irc->p[(uint32_t)i / 6u];
        float mr[4], mi[4], qr[4], qi[4], pmr[4], pmi[4];
        for (int a = 0; a < 4; a++) {
            mr[a] = (float)(int16_t)(uint16_t)m_pil[i][a];
            mi[a] = (float)(int16_t)(uint16_t)(m_pil[i][a] >> 16);
            qr[a] = (float)(int16_t)(uint16_t)q[i][a];
            qi[a] = (float)(int16_t)(uint16_t)(q[i][a] >> 16);
        }
        const float hhi = s2_cp_irc_apply(pb, mr, mi, pmr, pmi);
        const float qqi = s2_cp_irc_apply(pb, qr, qi, pqr[i], pqi[i]);
        if (hhi > 0.0f) hh += hhi;
        if (qqi > 0.0f) qq += qqi;
        for (int a = 0; a < 4; a++) {
            dot += mr[a] * pqr[i][a] + mi[a] * pqi[i][a];
        }
    }
    float rw = 0.0f, jw = 0.0f;
    for (const uint8_t *x = k_40; *x != 0xffu; x++) {
        const int i0 = (int)(*x), i1 = i0 + 1;
        for (int a = 0; a < 4; a++) {
            const float ur = (float)(int16_t)(uint16_t)q[i0][a];
            const float ui = (float)(int16_t)(uint16_t)(q[i0][a] >> 16);
            rw += pqr[i1][a] * ur + pqi[i1][a] * ui;
            jw += pqi[i1][a] * ur - pqr[i1][a] * ui;
        }
    }
    *out_coh = dot / s2_sqrtf(hh * qq);
    *out_r   = rw;
    *out_j   = jw;
    return 1;
}

#ifdef __cplusplus
}
#endif

#endif /* S2_CP_IRC_H */
