/* SPDX-License-Identifier: MIT */
/*
 * s2_ofdm_demod.h — Bare-metal Sparrow2 Phase C 2-Antenna MRC OpenOFDM OFDM Demodulator.
 *
 * Designed to execute cleanly on BOTH:
 *   - Sparrow2 AP Cortex-M7 @ 416 MHz (FPv5-SP hard-float, zero libm, -ffreestanding)
 *     paired with CEVA-XC DSP hardware 16-wide SIMD MRC (`OP_CMUL_CONJ` + `OP_VADD16`), AND
 *   - Host C/C++ (x86/ARM64) for bit-exact offline & silicon-loopback regression tests.
 *
 * Pipeline per OFDM symbol (1024-pt FFT outputs Y0 [ANT2], Y1 [ANT3] in Q15 int16):
 *   1. `s2_ofdm_demod_pre_mrc()`:
 *        - 24-bin continual-pilot phase & slope tracker -> (c, g, coherence, fine CFO/timing)
 *        - 11-bin DC-hole noise variance estimator per antenna -> MRC weights w0=1/N0, w1=1/N1
 *        - 28-bin scattered-pilot comb phase detector (0..3) + sliding window h2_sum[2][112]
 *   2. `s2_ofdm_demod_build_mrc_weights()` (runs once every 16 symbols = 0.62 ms):
 *        - Half-angle square-root unwrap + 8-tap comb interpolation for ANT2 & ANT3
 *        - Half-band 180-deg antenna sign alignment (`agree[0..1]`) via 24 continual pilots
 *        - Builds normalized Q15 complex weights W0[1024], W1[1024] (with BACK=8 slope absorbed)
 *          for CEVA-XC DSP: Z_MRC = conj(W0)*Y0/32768 + conj(W1)*Y1/32768 (`OP_CMUL_CONJ` + `OP_VADD16`)
 *   3. `s2_ofdm_demod_post_mrc_slice()`:
 *        - Fast Q15 integer recurrence derotation exp(-j*(c + g*k)) on combined Z_MRC
 *        - Half-band continual-pilot sign vote + RMS power normalization
 *        - Extracts 3 normalized datalink QPSK symbols (MSP OSD) + slices 889 active carriers
 *          into 448 B packed 4-bit 16-QAM nibbles -> 480-byte `struct s2_ofdm_sym_pkt` (12.27 MB/s).
 */
#ifndef S2_OFDM_DEMOD_H
#define S2_OFDM_DEMOD_H

#include <stdint.h>
#include "s2_usb_proto.h"

#if !defined(__arm__) || defined(__linux__)
#include <math.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define S2_DEMOD_N          1024
#define S2_DEMOD_BACK       8
#define S2_DEMOD_B0         69    /* K = -444 -> j = K + 513 = 69 */
#define S2_DEMOD_MID        513   /* K = 0    -> j = 513 */
#define S2_DEMOD_NB         889   /* K = -444..+444 inclusive */
#define S2_DEMOD_AVG        32    /* 32-symbol (8 full comb cycles = 1.25 ms) sliding window */
#define S2_DEMOD_GAIN_EVERY 128u  /* 5.00 ms MRC weight refresh (16 tiny ~20 us incremental steps!) */
#define S2_DEMOD_FAST_AVG   8u    /* tracking refresh: 8 symbols before refresh (each comb pilot twice) */

#ifndef S2_DEMOD_PILOT_RMS
#define S2_DEMOD_PILOT_RMS  0.78f /* rms of a data carrier over the amplitude of a continual pilot */
#endif

/* S2_AP_LEVEL (the N3's test image): each symbol packet's `reserved` carries one antenna's input level, in turn by sym_idx:
 * bit 31 set, bits 24-25 the antenna, bits 16-23 its gain in dB (signed), bits 0-15 its peak on the 16-bit scale,
 * bits 26-30 its signal-to-noise ratio in dB (s2_snr.h).
 * Without it the packets are unchanged. Not with S2_RXLOG, which uses the word itself. */
#ifdef S2_AP_LEVEL
#ifdef S2_RXLOG
#error "S2_AP_LEVEL and S2_RXLOG both use the symbol packet's reserved word"
#endif
static uint32_t g_s2_level_w[4];
#define S2_LEVEL_PUT(pkt) ((pkt)->reserved = g_s2_level_w[(pkt)->sym_idx & 3u])
#else
#define S2_LEVEL_PUT(pkt) ((void)0)
#endif

static inline uint32_t s2_demod_refresh_every(uint32_t track)
{
    const uint32_t lvl = track & S2_DEMOD_TRACK_REFRESH;
    return lvl ? (128u >> lvl) : S2_DEMOD_GAIN_EVERY;
}

#if defined(__GNUC__) || defined(__clang__)
#define S2_DEMOD_NOINLINE __attribute__((noinline, unused))
#else
#define S2_DEMOD_NOINLINE
#endif
#if defined(__clang__)
#define S2_DEMOD_SMALL     __attribute__((noinline, minsize, unused))
#define S2_DEMOD_NO_UNROLL _Pragma("clang loop unroll(disable)")
#else
#define S2_DEMOD_SMALL     S2_DEMOD_NOINLINE
#define S2_DEMOD_NO_UNROLL
#endif

/* OpenOFDM OFDM air-interface continual pilot carrier indices (-444..+444) and signs */
static const int16_t k_s2_ofdm_pilots[24] = {
    -444, -400, -360, -312, -280, -240, -224, -200, -168, -136, -96, -56,
      56,  104,  128,  160,  184,  216,  264,  280,  312,  364, 404, 444,
};
static const int8_t k_s2_ofdm_pilot_signs[24] = {
    1, -1, 1, 1, 1, -1, -1, -1, -1, -1, 1, 1,
    1, -1, -1, -1, -1, 1, -1, -1, 1, 1, 1, -1,
};
/* Precomputed exp(+j * wph * (k + 1)) for all 24 continual pilots (wph = -2*pi*8/1024) */
static const float k_s2_pil_w_cs[24] = {
    -0.97003125f, +0.74095113f, +0.33688985f, -0.90398929f, +0.42755509f, +0.67155895f,
    -0.04906767f, -0.94154407f, -0.33688985f, +0.94154407f, -0.04906767f, -0.90398929f,
    -0.94154407f, +0.42755509f, +0.99879546f, -0.04906767f, -0.94154407f, -0.33688985f,
    +0.90398929f, +0.33688985f, -0.94154407f, +0.59569930f, +0.51410274f, -0.98917651f,
};
static const float k_s2_pil_w_sn[24] = {
    +0.24298018f, +0.67155895f, -0.94154407f, +0.42755509f, +0.90398929f, -0.74095113f,
    -0.99879546f, -0.33688985f, +0.94154407f, +0.33688985f, -0.99879546f, +0.42755509f,
    -0.33688985f, +0.90398929f, -0.04906767f, -0.99879546f, -0.33688985f, +0.94154407f,
    -0.42755509f, -0.94154407f, -0.33688985f, +0.80320753f, -0.85772861f, -0.14673047f,
};

/* ---- Zero-libm single-precision FPU math primitives (Cortex-M7 FPv5-SP / host) ---- */

static inline float s2_fabsf(float x)
{
#if defined(__arm__) && defined(__VFP_FP__) && !defined(__SOFTFP__)
    float r;
    __asm__("vabs.f32 %0, %1" : "=t"(r) : "t"(x));
    return r;
#elif defined(__arm__) && !defined(__linux__)
    union { float f; uint32_t u; } v;
    v.f = x;
    v.u &= 0x7fffffffu;
    return v.f;
#else
    return (x < 0.0f) ? -x : x;
#endif
}

static inline float s2_fmaxf(float a, float b)
{
#if defined(__arm__) && defined(__VFP_FP__) && !defined(__SOFTFP__)
    float r;
    __asm__("vmaxnm.f32 %0, %1, %2" : "=t"(r) : "t"(a), "t"(b));
    return r;
#else
    return (a > b) ? a : b;
#endif
}

static inline float s2_fminf(float a, float b)
{
#if defined(__arm__) && defined(__VFP_FP__) && !defined(__SOFTFP__)
    float r;
    __asm__("vminnm.f32 %0, %1, %2" : "=t"(r) : "t"(a), "t"(b));
    return r;
#else
    return (a < b) ? a : b;
#endif
}

static inline float s2_u64_to_f32(uint64_t v)
{
    return (float)(uint32_t)(v >> 32) * 4294967296.0f + (float)(uint32_t)v;
}

static inline float s2_sqrtf(float x)
{
#if defined(__arm__) && defined(__VFP_FP__) && !defined(__SOFTFP__)
    float r;
    x = s2_fmaxf(x, 0.0f);
    __asm__("vsqrt.f32 %0, %1" : "=t"(r) : "t"(x));
    return r;
#elif defined(__arm__) && !defined(__linux__)
    float r;
    if (x <= 0.0f) return 0.0f;
    __asm__(".fpu fpv5-sp-d16\n  vmov s0, %1\n  vsqrt.f32 s0, s0\n  vmov %0, s0"
            : "=r"(r) : "r"(x) : "s0");
    return r;
#else
    if (x <= 0.0f) return 0.0f;
    return sqrtf(x);
#endif
}

static inline float s2_copysignf(float mag, float sgn)
{
    return (sgn < 0.0f) ? -mag : mag;
}

static inline float s2_wrapf(float a)
{
    const float inv_2pi = 0.15915494309189535f;
    const float two_pi  = 6.28318530717958648f;
    float q = a * inv_2pi;
#if defined(__arm__) && defined(__VFP_FP__) && !defined(__SOFTFP__)
    float qf;
    __asm__("vrintn.f32 %0, %1" : "=t"(qf) : "t"(q));
    return a - two_pi * qf;
#elif defined(__arm__) && !defined(__linux__)
    float qf;
    __asm__(".fpu fpv5-sp-d16\n  vmov s0, %1\n  vrintn.f32 s0, s0\n  vmov %0, s0"
            : "=r"(qf) : "r"(q) : "s0");
    return a - two_pi * qf;
#else
    int32_t qi = (int32_t)(q + ((q < 0.0f) ? -0.5f : 0.5f));
    return a - two_pi * (float)qi;
#endif
}

static inline float s2_atan2f(float y, float x)
{
    const float pi   = 3.14159265358979324f;
    const float pi_2 = 1.57079632679489662f;
    float ax = s2_fabsf(x), ay = s2_fabsf(y);
    float mx = s2_fmaxf(ax, ay);
    float mn = s2_fminf(ax, ay);
    float t  = mn / (mx + 1e-30f);
    float u  = t * t;
    /* 3-term minimax atan(t) on [0,1]: max error < 6e-4 rad, zero vmrs on abs/min/max! */
    float r  = t * (0.999403f + u * (-0.326696f + u * (0.161653f - u * 0.049308f)));
    if (ay > ax) r = pi_2 - r;
    if (x < 0.0f) r = pi - r;
    return s2_copysignf(r, y);
}

static inline void s2_sincosf(float a, float *sn, float *cs)
{
    a = s2_wrapf(a);
    float h = 0.5f * a;
    float u = h * h;
    float sh = h * (0.999999996f + u * (-0.16666658f + u * (0.00833305062f + u * (-0.000198090464f + u * 2.60516628e-06f))));
    float ch = 0.999999953f + u * (-0.499999051f + u * (0.0416635789f + u * (-0.00138536669f + u * 2.31531742e-05f)));
    *sn = 2.0f * sh * ch;
    *cs = 1.0f - 2.0f * sh * sh;
}

/* Fast 3-term minimax sincos for angles ALREADY wrapped to [-pi, +pi] (max err < 5e-6 rad!) */
static inline void s2_sincosf_wrapped(float a, float *sn, float *cs)
{
    float h = 0.5f * a;
    float u = h * h;
    float sh = h * (0.9999966f + u * (-0.1666482f + u * (0.00830629f - u * 0.00018363f)));
    float ch = 0.9999933f + u * (-0.4999124f + u * (0.0414877f - u * 0.0012712f));
    *sn = 2.0f * sh * ch;
    *cs = 1.0f - 2.0f * sh * sh;
}

/* Ultra-fast 2-term half-angle sincos for wrapped c0 wrap-center (refined by exact linear c1!) */
static inline void s2_sincosf_coarse(float a, float *sn, float *cs)
{
    float h = 0.5f * a;
    float u = h * h;
    float sh = h * (1.0f - 0.16666667f * u);
    float ch = 1.0f + u * (-0.5f + 0.04166667f * u);
    *sn = 2.0f * sh * ch;
    *cs = 1.0f - 2.0f * sh * sh;
}

static inline void s2_sincosf_fast(float a, float *sn, float *cs)
{
    s2_sincosf_wrapped(s2_wrapf(a), sn, cs);
}

static inline int16_t s2_clamp_i16(int32_t v)
{
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    int32_t r;
    __asm__("ssat %0, #16, %1" : "=r"(r) : "r"(v));
    return (int16_t)r;
#else
    if (v >  32767) return  32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
#endif
}

/* ---- Demodulator state (~29 KiB total — fits comfortably in AP DTCM BSS) ---- */

#define S2_DEMOD_MAX_ANTS   4
#define S2_DEMOD_MOVE_MAX   6.0f  /* Stage D0.4 verified gap guard: |delta| > 6.0 samps -> CP re-anchor */

struct s2_ofdm_demod {
    int32_t  ants;                      /* 1, 2, or 4 */
    int32_t  sh;                        /* integer FFT bin shift (typically -1) */
    int32_t  locked;
    int32_t  have_ref;
    uint32_t sym_in;
    uint32_t bad_streak;
    uint32_t weights_valid;
    uint32_t need_lock_flag;
    uint32_t clip_mask;                 /* 4-bit clipping-excluded antenna mask (from AP auto_fe) */
    uint32_t inv_pp_mask;               /* active_mask for which inv_pp[] is currently cached */
    uint32_t timing_jump_req;           /* 1 when |delta| > S2_DEMOD_MOVE_MAX -> AP triggers CP re-anchor */
    uint32_t fast_reseed_req;           /* 1 after brief-fade pref re-seed or AGC step -> immediate CP rebuild */
    uint32_t need_rec_build;            /* 1 after >=8 bad syms -> trigger rebuild on 2 consecutive good syms */
    uint32_t reseed_pending;            /* 1: explicit slope-preserving pref reseed (LNA switch / cold start) */
    uint32_t just_reseeded;             /* 1 on symbol right after reseed/promotion (soft gate + fast avg) */
    uint32_t cand_state;                /* shadow pref probe during locked fades: 0=idle, 1=capture, 2=verify */
    uint32_t known_mode;                /* 1 when CP confirmed 0x2b1u comb signs -> joint 24-pilot sign vote */

    /* Per-antenna continual pilot phase reference (24 bins) & DC-hole noise variance (up to 4 ants!) */
    float    pref_re[S2_DEMOD_MAX_ANTS][24];
    float    pref_im[S2_DEMOD_MAX_ANTS][24];
    float    cand_re[S2_DEMOD_MAX_ANTS][24]; /* shadow candidate pref (only promoted if verified on next sym) */
    float    cand_im[S2_DEMOD_MAX_ANTS][24];
    float    inv_pp[24];                /* cached 1 / (sum_a |pref[a]|^2 + 1e-30) */
    float    noise[S2_DEMOD_MAX_ANTS];

    /* Scattered-pilot phase voter & 16-symbol sliding window comb accumulator (112 bins) */
    float    ph_votes[4];
    uint8_t  win_ph[S2_DEMOD_AVG];
    float    sq_re[2][S2_DEMOD_AVG][28];
    float    sq_im[2][S2_DEMOD_AVG][28];
    float    h2_re[2][112];
    float    h2_im[2][112];
    uint16_t h2_cnt[112];

    /* Per-carrier channel equalizer arrays (recomputed incrementally across 8 banks) */
    float    amp[2][113];
    float    ur[2][112];
    float    ui[2][112];
    float    g_re[2][896];
    float    g_im[2][896];
    float    a2[2][896];

    /* Incremental 8-step MRC weight builder scratch (lives in 0-wait-state AP DTCM) */
    float    w_agree[2];
    float    w_wn[2];
    float    w_share0;                  /* ANT2 combining share at continual pilots */
    float    w_agree_coh;               /* half-band sign-vote agreement coherence [0..1] */
    float    w_dl[4];
    float    w_max_mag;
    float    w_sum_mag;
    uint32_t w_cnt_mag;
    float    w_g_cur;
    float    w_sc;
    float    w_sn, w_cs, w_dsn, w_dcs;
    float    c0r_buf[S2_DEMOD_NB];
    float    c0i_buf[S2_DEMOD_NB];
    float    c1r_buf[S2_DEMOD_NB];
    float    c1i_buf[S2_DEMOD_NB];

    /* Power normalization & timing/CFO loop telemetry */
    float    pow_avg;
    float    pil_q8_avg;                /* noise-unbiased coherent continual-pilot mean amplitude (Q8) */
    float    pil_rms_ratio;             /* self-calibrated data_rms / pil_mean ratio (init 0.76f) */
    uint32_t pil_step_n;                /* consecutive >3 dB pilot-level steps for instant snap */
    float    bpwr_ref;                  /* slow-smoothed raw band power reference (updated on full gather) */
    float    last_w_sc;
    float    last_w_ratio;
    float    g_baked;
    float    g_frame;                   /* S2_DEMOD_SLIP: slope offset from post-bake slips (rad/bin) */
    float    last_c;
    float    last_g;
    float    g_filt;                    /* smoothed timing slope (rad/bin) for low-SNR dg & good=0 hold */
    uint32_t g_filt_valid;
    uint32_t g_jump_cnt;                /* consecutive large |g_raw - g_filt| spikes (snap only on >=2) */
    float    cfo_hz;
    float    timing_err_samps;
    float    drift;
    float    sym_t_acc;
    float    evm_avg;

    /* Static lookup masks for active carriers j=0..888 (K = j - 444) */
    uint8_t  scale_mask[S2_DEMOD_NB];   /* |K|>=12, !pilot, K%8 != 4 (used for pow_avg) */
    uint8_t  data_mask[S2_DEMOD_NB];    /* |K|>=12, !pilot, K%8 != 4 (used for inner/EVM) */
    uint16_t pil_j[24];                 /* j = K + 444 in [0..888] */
    uint16_t comb_j[112];               /* j = 8*n for n=0..111 (K = -444 + 8*n) */

    /* Ported lukdmine tracking / slip / level / DC-hole controls */
    uint32_t track;                     /* S2_DEMOD_TRACK_* (s2_usb_proto.h) */
    uint32_t slip;                      /* S2_DEMOD_SLIP */
    uint32_t level, level_n;            /* S2_DEMOD_LEVEL + consecutive >3 dB step count */
    float    w_mean_last;               /* S2_DEMOD_LEVEL: previous weights' mean Q15 size */
    uint32_t lost_ref;                  /* pilot reference dropped (24 bad syms) since start/relock */
    float    sx_re[S2_DEMOD_AVG][28];   /* XSIGN: e0 * conj(e1) at stored comb pilots */
    float    sx_im[S2_DEMOD_AVG][28];
    float    x_re[112], x_im[112];      /* XSIGN: summed over refresh window */
    uint32_t dc_skip;                   /* S2_DEMOD_DC_HOLE */
    int32_t  dc_q8;                     /* receiver DC bin * 256 (from NCO) */
};

static inline int s2_demod_dc_near(const struct s2_ofdm_demod *d, int f)
{
    if (!d->dc_skip) return 0;
    int32_t dq = (int32_t)(((uint32_t)(f << 8) - (uint32_t)d->dc_q8) & 0x3ffffu);
    if (dq >= 0x20000) dq -= 0x40000;
    return dq > -384 && dq < 384;
}

static S2_DEMOD_SMALL void s2_demod_hole_noise_dc(const struct s2_ofdm_demod *d, const int16_t *y0,
                                                  const int16_t *y1, int two, int gathered,
                                                  float *pw0, float *pw1)
{
    const float kS = 1.0f / 32768.0f;
    float s0 = 0.0f, s1 = 0.0f;
    int nn = 0, i = 24;
    S2_DEMOD_NO_UNROLL
    for (int k = -8; k <= 3; k++) {
        if (k == 0) continue;
        const int f = (k + 1 + d->sh) & 1023, at = gathered ? i++ : f;
        if (s2_demod_dc_near(d, f)) continue;
        nn++;
        const float r0 = (float)y0[2 * at] * kS, i0 = (float)y0[2 * at + 1] * kS;
        s0 += r0 * r0 + i0 * i0;
        if (two) {
            const float r1 = (float)y1[2 * at] * kS, i1 = (float)y1[2 * at + 1] * kS;
            s1 += r1 * r1 + i1 * i1;
        }
    }
    const float sc = nn ? 11.0f / (float)nn : 0.0f;
    *pw0 = s0 * sc;
    *pw1 = s1 * sc;
}

static inline int s2_demod_fft_bin(int j_band, int sh)
{
    /* j_band in [0..888] -> K = j_band - 444 -> raw FFT bin = (K + 1 + sh) & 1023 */
    return ((j_band - 444) + 1 + sh) & 1023;
}

static inline void s2_ofdm_demod_init(struct s2_ofdm_demod *d, int ants)
{
    uint8_t *p = (uint8_t *)d;
    for (uint32_t i = 0u; i < sizeof(*d); i++) p[i] = 0u;

    d->ants          = (ants == 4) ? 4 : ((ants == 2) ? 2 : 1);
    d->sh            = -1;
    d->w_share0      = 1.0f / (float)d->ants;
    d->w_agree_coh   = 1.0f;
    d->pil_rms_ratio = 0.76f;
    for (int a = 0; a < S2_DEMOD_MAX_ANTS; a++) d->noise[a] = -1.0f;
    d->evm_avg       = -1.0f;

    for (int i = 0; i < 24; i++) {
        d->pil_j[i] = (uint16_t)(k_s2_ofdm_pilots[i] + 444);
    }
    for (int n = 0; n < 112; n++) {
        d->comb_j[n] = (uint16_t)(n * 8);
    }
    for (int j = 0; j < S2_DEMOD_NB; j++) {
        int k = j - 444;
        int is_pil = 0;
        for (int i = 0; i < 24; i++) {
            if (k_s2_ofdm_pilots[i] == k) { is_pil = 1; break; }
        }
        int is_comb = (((k % 8) + 8) % 8 == 4);
        int ak = (k < 0) ? -k : k;
        uint8_t sc = (ak >= 12 && !is_pil && !is_comb) ? 1u : 0u;
        d->scale_mask[j] = sc;
        d->data_mask[j]  = sc;
    }
}

/* Fast re-lock reset after a CP boundary jump / RF dropout (keeps carrier shift `sh` & layout masks) */
static inline void s2_ofdm_demod_relock(struct s2_ofdm_demod *d)
{
    d->have_ref       = 0;
    d->bad_streak     = 0u;
    d->lost_ref       = 0u;
    d->weights_valid  = 0u;
    d->need_lock_flag = 1u;
    d->sym_in         = 0u;
    d->pow_avg        = 0.0f;
    d->pil_q8_avg     = 0.0f;
    d->pil_step_n     = 0u;
    d->last_w_sc      = 0.0f;
    d->w_mean_last    = 0.0f;
    d->level_n        = 0u;
    d->g_frame        = 0.0f;
    d->last_g         = 0.0f;
    d->g_filt         = 0.0f;
    d->g_filt_valid   = 0u;
    d->g_jump_cnt     = 0u;
    d->sym_t_acc      = 0.0f;
    d->drift          = 0.0f;
    d->cfo_hz          = 0.0f;
    d->timing_jump_req = 0u;
    d->fast_reseed_req = 0u;
    d->need_rec_build  = 0u;
    d->reseed_pending  = 0u;
    d->just_reseeded   = 0u;
    d->cand_state      = 0u;
    d->known_mode      = 0u;
    for (int a = 0; a < S2_DEMOD_MAX_ANTS; a++) d->noise[a] = -1.0f;
    for (int o = 0; o < 4; o++) d->ph_votes[o] = 0.0f;
    for (int n = 0; n < 112; n++) {
        d->h2_re[0][n] = 0.0f; d->h2_im[0][n] = 0.0f;
        d->h2_re[1][n] = 0.0f; d->h2_im[1][n] = 0.0f;
        d->h2_cnt[n]   = 0u;
    }
}

/*
 * Coherently shift the demodulator's timing reference by `delta_samps` (+2 or -2) when
 * `rd_samp` is stepped toward the center of the 32-sample CP by `s2_auto_fe`:
 *   - Y_new[k] = Y_old[k] * exp(+j * omega * k),  omega = delta_samps * (2*pi / 1024).
 *   - Rotate continual pilot refs `pref` by exp(+j * omega * k_i) so `g` stays near 0.
 *   - Rotate scattered comb squares `sq` by exp(+j * 2*omega * k) so the 32-sym ring stays coherent.
 *   - Decrement `g_baked -= omega` so in-flight old MRC weights stay aligned via `dg = g - g_used`
 *     until the 21-step background weight rebuild finishes (~3.2 ms, zero EVM hit!).
 */
static S2_DEMOD_NOINLINE void s2_ofdm_demod_shift_ref(struct s2_ofdm_demod *d, int delta_samps)
{
    if (!d->have_ref || delta_samps == 0) return;
    d->cand_state = 0u;
    const float omega = (float)delta_samps * (6.283185307f / 1024.0f);
    const int   na    = d->ants;
    const int   two   = (na == 2);

    for (int i = 0; i < 24; i++) {
        float sn, cs;
        s2_sincosf_fast(omega * (float)k_s2_ofdm_pilots[i], &sn, &cs);
        for (int a = 0; a < na; a++) {
            float pr = d->pref_re[a][i], pi = d->pref_im[a][i];
            d->pref_re[a][i] = pr * cs - pi * sn;
            d->pref_im[a][i] = pr * sn + pi * cs;
        }
    }

    float c2[112], s2[112];
    float sn, cs, dsn, dcs;
    s2_sincosf_fast(2.0f * omega * (-444.0f), &sn, &cs);
    s2_sincosf_fast(2.0f * omega * 8.0f, &dsn, &dcs);
    for (int n = 0; n < 112; n++) {
        c2[n] = cs;
        s2[n] = sn;
        float ncs = cs * dcs - sn * dsn;
        sn = cs * dsn + sn * dcs;
        cs = ncs;
    }

    uint32_t n_slots = (d->sym_in < S2_DEMOD_AVG) ? d->sym_in : S2_DEMOD_AVG;
    for (uint32_t s = 0u; s < n_slots; s++) {
        int ph_s = (int)d->win_ph[s];
        for (int idx = 0; idx < 28; idx++) {
            int n = ph_s + (idx << 2);
            float cr = c2[n], ci = s2[n];
            float r0 = d->sq_re[0][s][idx], i0 = d->sq_im[0][s][idx];
            d->sq_re[0][s][idx] = r0 * cr - i0 * ci;
            d->sq_im[0][s][idx] = r0 * ci + i0 * cr;
            if (two) {
                float r1 = d->sq_re[1][s][idx], i1 = d->sq_im[1][s][idx];
                d->sq_re[1][s][idx] = r1 * cr - i1 * ci;
                d->sq_im[1][s][idx] = r1 * ci + i1 * cr;
            }
        }
    }
    d->g_baked -= omega;
}

#ifdef S2_AP_RELOCK
/* The shift from before a loss (s2_relock.h) + 100, 0: none. It stays unless another one is clearly better: a few symbols of a
 * weak signal say little */
static int g_s2_shift_hint;
#endif

/* Auto-detect integer FFT bin shift sh in [-6..+6] from occupied-vs-DC-hole spectrum (supports multi-pass accum) */
static inline int s2_ofdm_demod_detect_shift_ex(struct s2_ofdm_demod *d, const int16_t *fft_syms,
                                                uint32_t n_syms, int reset_pwr, int finalize)
{
    static float pwr[1024];
    if (reset_pwr) {
        for (int k = 0; k < 1024; k++) pwr[k] = 0.0f;
    }
    uint32_t np = (n_syms > 32u) ? 32u : n_syms;
    const float kS = 1.0f / 32768.0f;
    for (uint32_t s = 0u; s < np; s++) {
        const int16_t *p0 = fft_syms + s * 2048u;
        for (int k = 0; k < 1024; k++) {
            float re = (float)p0[2 * k] * kS;
            float im = (float)p0[2 * k + 1] * kS;
            pwr[k] += re * re + im * im;
        }
    }
    if (!finalize) return d->sh;
    int best_d = -1;
    float best_score = -1e30f;
#ifdef S2_AP_RELOCK
    float hint_score = 0.0f, hint_level = 0.0f;
#endif
    int skip_lo = 0, skip_n = 0;
    if (d->dc_skip) {
        const int c = (d->dc_q8 + 128) >> 8;
        for (int o = -2; o <= 2; o++) {
            if (!s2_demod_dc_near(d, (c + o) & 1023)) continue;
            if (!skip_n) skip_lo = (c + o) & 1023;
            skip_n++;
        }
    }
    for (int sh = -6; sh <= 6; sh++) {
        float occ = 0.0f, hole = 0.0f;
        int n_occ = 0, n_hole = 0;
        for (int k = -456; k <= 456; k++) {
            int f = (k + 1 + sh) & 1023;
            if ((unsigned)((f - skip_lo) & 1023) < (unsigned)skip_n) continue;
            if (k < -444 || k > 444) {
                hole += pwr[f]; n_hole++;
            } else if (k >= -8 && k <= 3) {
                if (k != 0) { hole += pwr[f]; n_hole++; }
            } else {
                occ += pwr[f]; n_occ++;
            }
        }
        float score = (occ / (float)n_occ) - (hole / (float)n_hole);
        if (score > best_score) {
            best_score = score;
            best_d     = sh;
        }
#ifdef S2_AP_RELOCK
        if (sh + 100 == g_s2_shift_hint) {
            hint_score = score;
            hint_level = occ / (float)n_occ;
        }
#endif
    }
#ifdef S2_AP_RELOCK
    if (g_s2_shift_hint && best_score - hint_score < 0.05f * hint_level) best_d = g_s2_shift_hint - 100;
#endif
    d->sh = best_d;
    d->locked = 1;
    d->need_lock_flag = 1u;
    return best_d;
}

static inline int s2_ofdm_demod_detect_shift(struct s2_ofdm_demod *d, const int16_t *fft_syms, uint32_t n_syms)
{
    return s2_ofdm_demod_detect_shift_ex(d, fft_syms, n_syms, 1, 1);
}

/* Step A of channel gain: half-angle roots on [n0..n1) + optional unwrap (~18 us per half!) */
static S2_DEMOD_NOINLINE void s2_ofdm_channel_gain_roots_range(const float *h2r, const float *h2i,
                                                              const uint16_t *cnt,
                                                              float *amp, float *ur, float *ui,
                                                              int n0, int n1, int do_unwrap)
{
    for (int n = n0; n < n1; n++) {
        float c_inv = (cnt[n] > 0u) ? (1.0f / (float)cnt[n]) : 0.0f;
        float hr = (cnt[n] > 0u) ? (h2r[n] * c_inv) : 1.0f;
        float hi = (cnt[n] > 0u) ? (h2i[n] * c_inv) : 0.0f;
        float m  = s2_sqrtf(hr * hr + hi * hi);
        float c  = (m > 1e-30f) ? (hr / m) : 1.0f;
        amp[n]   = s2_sqrtf(m);
        float p1 = 0.5f * (1.0f + c);
        float m1 = 0.5f * (1.0f - c);
        ur[n]    = s2_sqrtf(p1);
        ui[n]    = s2_copysignf(s2_sqrtf(m1), hi);
    }
    if (do_unwrap) {
        amp[112] = amp[111];
        float pr = ur[0], pi = ui[0], sgn = 1.0f;
        for (int n = 1; n < 112; n++) {
            float dot = ur[n] * pr + ui[n] * pi;
            pr = ur[n]; pi = ui[n];
            if (dot < 0.0f) sgn = -sgn;
            ur[n] *= sgn;
            ui[n] *= sgn;
        }
    }
}

/* S2_DEMOD_SLIP: comb places at K = -444, 364, 404, 444 carry continual pilots. They were taken to be of amp 1 and
 * scaled by 4/3; in real.bin they are as strong as the comb pilots (0.97 to 1.02 of them), so nothing is scaled. */
static inline void s2_ofdm_comb_cp_amp(const struct s2_ofdm_demod *d, float *amp, int n0, int n1)
{
    (void)n0;
    if (!d->slip) return;
    if (n1 == 112) amp[112] = amp[111];
}

/* Step B of channel gain: 8th-root comb interpolation on [n0..n1) (~22 us per half!) */
static S2_DEMOD_NOINLINE void s2_ofdm_channel_gain_interp_range(const float *amp, const float *ur, const float *ui,
                                                               float *g_re, float *g_im, float *a2,
                                                               int n0, int n1)
{
    for (int n = n0; n < n1; n++) {
        float sr = (n < 111) ? (ur[n + 1] * ur[n] + ui[n + 1] * ui[n]) : 1.0f;
        float si = (n < 111) ? (ui[n + 1] * ur[n] - ur[n + 1] * ui[n]) : 0.0f;
        for (int k = 0; k < 3; k++) {
            float p1 = 0.5f * (1.0f + sr);
            float m1 = 0.5f * (1.0f - sr);
            sr = s2_sqrtf(p1);
            si = s2_copysignf(s2_sqrtf(m1), si);
        }
        float inv0 = 1.0f / (amp[n] + 1e-30f);
        float inv1 = 1.0f / (amp[n + 1] + 1e-30f);
        float dinv = (inv1 - inv0) * 0.125f;
        float da   = (amp[n + 1] - amp[n]) * 0.125f;
        float s1r = sr, s1i = -si;
        float qr  = ur[n], qi = -ui[n];
        float inv_cur = inv0;
        float a_cur   = amp[n];
        for (int i = 0; i < 8; i++) {
            int idx = 8 * n + i;
            g_re[idx] = qr * inv_cur;
            g_im[idx] = qi * inv_cur;
            if (a2) a2[idx] = a_cur * a_cur;
            float nr = qr * s1r - qi * s1i;
            qi = qr * s1i + qi * s1r;
            qr = nr;
            inv_cur += dinv;
            a_cur   += da;
        }
    }
}

/* Compute interpolated channel gain g = exp(-j*phi)/amp and |H|^2 for one antenna */
static inline void s2_ofdm_channel_gain_ant(const float *h2r, const float *h2i, const uint16_t *cnt,
                                           float *amp, float *ur, float *ui,
                                           float *g_re, float *g_im, float *a2)
{
    s2_ofdm_channel_gain_roots_range(h2r, h2i, cnt, amp, ur, ui, 0, 112, 1);
    s2_ofdm_channel_gain_interp_range(amp, ur, ui, g_re, g_im, a2, 0, 112);
}

/*
 * Step 1 (per symbol, BEFORE CEVA-XC MRC): reads ONLY 24 continual pilots + 11 DC hole bins +
 * 28 scattered comb pilots per antenna from raw FFT outputs `y0` (ANT2) and `y1` (ANT3).
 */
static S2_DEMOD_NOINLINE void s2_ofdm_demod_pre_mrc(struct s2_ofdm_demod *d,
                                                   const int16_t *y0, const int16_t *y1,
                                                   float *out_c, float *out_g, int *out_good,
                                                   uint8_t *out_ph, float *out_bpwr,
                                                   int *out_need_w_upd, int *out_slip,
                                                   uint32_t *out_sym_idx)
{
    const float kS  = 1.0f / 32768.0f;
    const float wph = -0.04908738521234052f; /* 2*pi*(-8)/1024 */
    const int   sh  = d->sh;
    const int   two = (d->ants == 2 && y1 != 0);
    int slip_req = 0;

    /* 1. Continual-pilot phase & slope regression across 24 pilots */
    float mg[24], phi[24];
    if (!d->have_ref) {
        for (int i = 0; i < 24; i++) {
            int k = k_s2_ofdm_pilots[i];
            int f = (k + 1 + sh) & 1023;
            float sn, cs;
            s2_sincosf(wph * (float)(k + 1), &sn, &cs);
            float r0 = (float)y0[2 * f] * kS, i0 = (float)y0[2 * f + 1] * kS;
            d->pref_re[0][i] = r0 * cs - i0 * sn;
            d->pref_im[0][i] = r0 * sn + i0 * cs;
            if (two) {
                float r1 = (float)y1[2 * f] * kS, i1 = (float)y1[2 * f + 1] * kS;
                d->pref_re[1][i] = r1 * cs - i1 * sn;
                d->pref_im[1][i] = r1 * sn + i1 * cs;
            }
        }
        d->have_ref = 1;
    }

    for (int i = 0; i < 24; i++) {
        int k = k_s2_ofdm_pilots[i];
        int f = (k + 1 + sh) & 1023;
        float r0 = (float)y0[2 * f] * kS, i0 = (float)y0[2 * f + 1] * kS;
        float pr = d->pref_re[0][i], pi = d->pref_im[0][i];
        float zr = r0 * pr + i0 * pi;
        float zi = i0 * pr - r0 * pi;
        float pp = pr * pr + pi * pi;
        if (two) {
            float r1 = (float)y1[2 * f] * kS, i1 = (float)y1[2 * f + 1] * kS;
            float qr = d->pref_re[1][i], qi = d->pref_im[1][i];
            zr += r1 * qr + i1 * qi;
            zi += i1 * qr - r1 * qi;
            pp += qr * qr + qi * qi;
        }
        mg[i]  = s2_sqrtf(zr * zr + zi * zi) / (pp + 1e-30f);
        phi[i] = s2_atan2f(zi, zr) + wph * (float)(k + 1);
    }

    float num = 0.0f;
    for (int i = 0; i < 23; i++) num += s2_wrapf(phi[i + 1] - phi[i]);
    float g0 = num * (1.0f / 888.0f); /* PILOTS[23] - PILOTS[0] = 444 - (-444) = 888 */

    float sre = 0.0f, sim = 0.0f, mag = 0.0f;
    for (int i = 0; i < 24; i++) {
        float sn, cs;
        phi[i] = s2_wrapf(phi[i] - g0 * (float)k_s2_ofdm_pilots[i]);
        s2_sincosf(phi[i], &sn, &cs);
        sre += mg[i] * cs;
        sim += mg[i] * sn;
        mag += mg[i];
    }
    float c0  = s2_atan2f(sim, sre);
    float coh = s2_sqrtf(sre * sre + sim * sim) / (mag + 1e-30f);

    float sk = 0.0f, sa = 0.0f, skk = 0.0f, ska = 0.0f;
    for (int i = 0; i < 24; i++) {
        float kf = (float)k_s2_ofdm_pilots[i];
        float an = s2_wrapf(phi[i] - c0);
        sk  += kf;
        sa  += an;
        skk += kf * kf;
        ska += kf * an;
    }
    float g1 = (24.0f * ska - sk * sa) / (24.0f * skk - sk * sk + 1e-30f);
    float c1 = (sa - g1 * sk) * (1.0f / 24.0f);
    float c  = c0 + c1;
    float g  = g0 + g1;
    int good = (coh >= 0.5f) ? 1 : 0;

    uint32_t prev_bad = d->bad_streak;
    int was_good = (prev_bad == 0u) ? 1 : 0;
    d->bad_streak = good ? 0u : (prev_bad + 1u);
    /* Re-seed pref in-place after brief 0.31 ms null (8 bad syms, without dropping frame!);
     * require 2 consecutive good symbols after a fade to trigger recovery CP rebuild (immune to
     * single-symbol noise false positives!), and only flag lost_ref after 3.75 ms (96 bad syms). */
    if (good && was_good && d->need_rec_build) {
        d->need_rec_build = 0u;
        if (d->weights_valid) d->fast_reseed_req = 1u;
    } else if (d->bad_streak == 4u && d->weights_valid) {
        d->need_rec_build = 1u;
    } else if (d->bad_streak == 8u) {
        d->have_ref = 0;
        if (d->weights_valid) d->fast_reseed_req = 1u;
    } else if (d->bad_streak > 8u && ((d->bad_streak & 31u) == 8u)) {
        d->have_ref = 0;
    }
    if (d->bad_streak == 96u) { d->lost_ref = 1u; }
    if (good) {
        float delta = g * (1024.0f / 6.283185307f);
        d->timing_err_samps = delta;
        /* Hysteresis even-slip (+-2 sample) timing tracker:
         * Inside the 32-sample CP, |dt| <= 1.45 samples has zero ISI (slope removed by MRC W0/W1).
         * Only slip -2 when smoothed dt >= +1.45 (-> -0.55) or +2 when <= -1.45 (-> +0.55) with
         * 32-symbol cooldown -> ZERO +-2 ping-pong and ZERO g_jumped CPU spikes! */
        if (d->sym_in == 0u || !was_good) {
            d->sym_t_acc = delta;
        } else {
            d->sym_t_acc += (delta - d->sym_t_acc) * 0.0625f;
        }
        if (d->drift > 0.0f) {
            d->drift -= 1.0f;
        } else if (was_good && d->sym_t_acc >= 1.35f) {
            slip_req      = -2;
            d->sym_t_acc -= 2.0f;
            d->drift      = 64.0f;
        } else if (was_good && d->sym_t_acc <= -1.35f) {
            slip_req      = +2;
            d->sym_t_acc += 2.0f;
            d->drift      = 64.0f;
        }
        if (d->sym_in > 0u && was_good) {
            float nom_step = 6.283185307f * (float)(1 + sh) * (1056.0f / 1024.0f);
            float dc = s2_wrapf(c - d->last_c - nom_step);
            float inst_cfo = dc * (27000000.0f / (6.283185307f * 1056.0f));
            d->cfo_hz += 0.02f * (inst_cfo - d->cfo_hz);
        }
        d->last_c = c;
    }

    /* Update 24 continual pilot references every 4 symbols (alpha=1/16 == 64-sym EMA, 4x fewer trig calls!) */
    if (good && ((d->sym_in & 7u) == 0u || d->sym_in < 16u)) {
        float alpha = (d->sym_in < 16u) ? (1.0f / 64.0f) : (1.0f / 8.0f);
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
        for (int i = 0; i < 24; i++) {
            int k = k_s2_ofdm_pilots[i];
            int f = (k + 1 + sh) & 1023;
            float sn, cs;
            s2_sincosf(wph * (float)(k + 1) - c - g * (float)k, &sn, &cs);
            float r0 = (float)y0[2 * f] * kS, i0 = (float)y0[2 * f + 1] * kS;
            float e0r = r0 * cs - i0 * sn, e0i = r0 * sn + i0 * cs;
            d->pref_re[0][i] += (e0r - d->pref_re[0][i]) * alpha;
            d->pref_im[0][i] += (e0i - d->pref_im[0][i]) * alpha;
            if (two) {
                float r1 = (float)y1[2 * f] * kS, i1 = (float)y1[2 * f + 1] * kS;
                float e1r = r1 * cs - i1 * sn, e1i = r1 * sn + i1 * cs;
                d->pref_re[1][i] += (e1r - d->pref_re[1][i]) * alpha;
                d->pref_im[1][i] += (e1i - d->pref_im[1][i]) * alpha;
            }
        }
    }

    /* 2. DC-hole noise variance estimator (11 empty carriers: -8..-1, +1..+3) */
    {
        float pw0 = 0.0f, pw1 = 0.0f;
        if (d->dc_skip) {
            s2_demod_hole_noise_dc(d, y0, y1, two, 0, &pw0, &pw1);
        } else {
            for (int k = -8; k <= 3; k++) {
                if (k == 0) continue;
                int f = (k + 1 + sh) & 1023;
                float r0 = (float)y0[2 * f] * kS, i0 = (float)y0[2 * f + 1] * kS;
                pw0 += r0 * r0 + i0 * i0;
                if (two) {
                    float r1 = (float)y1[2 * f] * kS, i1 = (float)y1[2 * f + 1] * kS;
                    pw1 += r1 * r1 + i1 * i1;
                }
            }
        }
        pw0 *= (1.0f / 11.0f);
        d->noise[0] = (d->noise[0] < 0.0f) ? pw0 : (d->noise[0] + (pw0 - d->noise[0]) * (1.0f / 64.0f));
        if (two) {
            pw1 *= (1.0f / 11.0f);
            d->noise[1] = (d->noise[1] < 0.0f) ? pw1 : (d->noise[1] + (pw1 - d->noise[1]) * (1.0f / 64.0f));
        }
    }

    /* 3. Scattered-pilot comb phase detector (0..3) + raw band power estimate
     * (ask every sym for first 32 syms, then once every 32 syms using fast O(28) sum instead of O(28^2) rank!) */
    int ask = (d->sym_in < 32u || (d->sym_in & 31u) == 0u);
    float bpwr_est = 0.0f;
    if (ask) {
        /* Exclude m == 13 (contains empty DC-hole bin n=55, K=-4) and any comb group hitting receiver DC
         * across all 4 phases equally so residual DC spurs never bias the 4-symbol comb phase vote. */
        uint32_t vote_mask = 0x0fffffffu & ~(1u << 13);
        uint32_t vote_cnt  = 27u;
        if (d->dc_skip) {
            for (int m = 0; m < 28; m++) {
                if (!(vote_mask & (1u << (uint32_t)m))) continue;
                for (int b = 0; b < 4; b++) {
                    int k = -444 + (b + 4 * m) * 8;
                    int f = (k + 1 + sh) & 1023;
                    if (s2_demod_dc_near(d, f)) {
                        vote_mask &= ~(1u << (uint32_t)m);
                        vote_cnt--;
                        break;
                    }
                }
            }
        }
        int meas = 0;
        float best_sum = -1.0f;
        for (int b = 0; b < 4; b++) {
            float bsum = 0.0f;
            for (int m = 0; m < 28; m++) {
                if (!(vote_mask & (1u << (uint32_t)m))) continue;
                int k = -444 + (b + 4 * m) * 8;
                int f = (k + 1 + sh) & 1023;
                float r0 = (float)y0[2 * f] * kS, i0 = (float)y0[2 * f + 1] * kS;
                float e  = r0 * r0 + i0 * i0;
                if (two) {
                    float r1 = (float)y1[2 * f] * kS, i1 = (float)y1[2 * f + 1] * kS;
                    e += r1 * r1 + i1 * i1;
                }
                bsum     += e;
                bpwr_est += e;
            }
            if (bsum > best_sum) { best_sum = bsum; meas = b; }
        }
        bpwr_est *= (vote_cnt > 0u) ? (889.0f / (float)(4u * vote_cnt)) : (889.0f / 112.0f);
        if (good) {
            int off = (int)(((uint32_t)meas + d->sym_in) & 3u);
            const float decay = (d->sym_in >= 64u) ? 0.90f : 0.75f;
            for (int o = 0; o < 4; o++) {
                d->ph_votes[o] = d->ph_votes[o] * decay + ((o == off) ? 1.0f : 0.0f);
            }
        }
    } else {
        /* Fast 28-bin comb power estimate when not voting */
        for (int m = 0; m < 28; m++) {
            int k = -444 + (4 * m) * 8;
            int f = (k + 1 + sh) & 1023;
            float r0 = (float)y0[2 * f] * kS, i0 = (float)y0[2 * f + 1] * kS;
            bpwr_est += r0 * r0 + i0 * i0;
            if (two) {
                float r1 = (float)y1[2 * f] * kS, i1 = (float)y1[2 * f + 1] * kS;
                bpwr_est += r1 * r1 + i1 * i1;
            }
        }
        bpwr_est *= (889.0f / 28.0f);
    }

    int best_off = 0;
    for (int o = 1; o < 4; o++) {
        if (d->ph_votes[o] > d->ph_votes[best_off]) best_off = o;
    }
    uint8_t ph = (uint8_t)(((best_off - (int)(d->sym_in & 3u)) + 4) & 3);

    /* 4. Store active 28 scattered comb bins into 32-symbol ring buffer using fast FMA phasor recurrence
     * (2 trig calls total instead of 28 per symbol: step = 32 * (wph - g)!) */
    uint32_t slot = d->sym_in & (S2_DEMOD_AVG - 1u);
    d->win_ph[slot] = ph;

    int k0 = -444 + (int)ph * 8;
    float sn, cs, dsn, dcs;
    s2_sincosf(wph * (float)(k0 + 1) - c - g * (float)k0, &sn, &cs);
    s2_sincosf(32.0f * (wph - g), &dsn, &dcs);
    for (int n = (int)ph, idx = 0; n < 112; n += 4, idx++) {
        int k = -444 + n * 8;
        int f = (k + 1 + sh) & 1023;

        float r0 = (float)y0[2 * f] * kS, i0 = (float)y0[2 * f + 1] * kS;
        float e0r = r0 * cs - i0 * sn, e0i = r0 * sn + i0 * cs;
        d->sq_re[0][slot][idx] = e0r * e0r - e0i * e0i;
        d->sq_im[0][slot][idx] = 2.0f * e0r * e0i;

        if (two) {
            float r1 = (float)y1[2 * f] * kS, i1 = (float)y1[2 * f + 1] * kS;
            float e1r = r1 * cs - i1 * sn, e1i = r1 * sn + i1 * cs;
            d->sq_re[1][slot][idx] = e1r * e1r - e1i * e1i;
            d->sq_im[1][slot][idx] = 2.0f * e1r * e1i;
        }
        float ncs = cs * dcs - sn * dsn;
        sn = cs * dsn + sn * dcs;
        cs = ncs;
    }

    int g_moved  = (s2_fabsf(g - d->g_baked) > 0.0010f) ? 1 : 0; /* > 0.04 samples -> rebake slope into W0/W1 */
    int need_upd = (!d->weights_valid) || (d->sym_in < 8u) || ((d->sym_in & (S2_DEMOD_GAIN_EVERY - 1u)) == 0u) || g_moved;
    uint32_t cur_idx = d->sym_in;
    d->sym_in = cur_idx + 1u;

    *out_c          = c;
    *out_g          = g;
    *out_good       = good;
    *out_ph         = ph;
    *out_bpwr       = bpwr_est;
    *out_need_w_upd = need_upd;
    if (out_slip)    *out_slip    = slip_req;
    if (out_sym_idx) *out_sym_idx = cur_idx;
}

/* Zero all 1024 bins of W0/W1 once at startup/relock so step 7 never re-zeros guard bins */
static inline void s2_ofdm_demod_zero_weights(const struct s2_ofdm_demod *d,
                                             int16_t *w0_q15, int16_t *w1_q15)
{
    const int two = (d->ants == 2 && w1_q15 != 0);
    uint32_t *p0 = (uint32_t *)w0_q15;
    uint32_t *p1 = (uint32_t *)w1_q15;
    for (int f = 0; f < 1024; f++) {
        p0[f] = 0u;
        if (two) p1[f] = 0u;
    }
}

/*
 * Incremental 21-step MRC equalizer weight builder (steps 0..20, <= 22 us each!).
 * Runs 1 step per 4-symbol bank completely hidden behind the 118.7 us DSP bank — ZERO spike!
 * On a timing slip (`g_jumped`), only steps 13..20 need to run (~150 us total)!
 */
static S2_DEMOD_NOINLINE void s2_ofdm_demod_build_mrc_step(struct s2_ofdm_demod *d,
                                                          int step, float g_cur,
                                                          int16_t *w0_q15, int16_t *w1_q15)
{
    const float wph = -0.04908738521234052f;
    const int   sh  = d->sh;
    const int   two = (d->ants == 2 && w1_q15 != 0);
    /* XSIGN: compute both inputs' roots first (steps 3, 4), then interpolate (5..8 input 0, 9..12 input 1) */
    const int   xs  = two && (d->track & S2_DEMOD_TRACK_XSIGN) != 0u;
    if (xs && step >= 3 && step <= 8) step = (step <= 4) ? step + 4 : step - 2;

    if (step == 0) {
        /* Step 0: Cleanly re-sum h2_re/im and h2_cnt from the 32-symbol ring */
        for (int n = 0; n < 112; n++) {
            d->h2_re[0][n] = 0.0f; d->h2_im[0][n] = 0.0f;
            if (two) { d->h2_re[1][n] = 0.0f; d->h2_im[1][n] = 0.0f; }
            if (xs)  { d->x_re[n] = 0.0f; d->x_im[n] = 0.0f; }
            d->h2_cnt[n] = 0u;
        }
        uint32_t n_slots = (d->sym_in < S2_DEMOD_AVG) ? d->sym_in : S2_DEMOD_AVG;
        uint32_t s0 = 0u;
        if ((d->track & S2_DEMOD_TRACK_REFRESH) && d->sym_in >= S2_DEMOD_AVG) {
            n_slots = S2_DEMOD_FAST_AVG;
            s0 = (d->sym_in & ~(s2_demod_refresh_every(d->track) - 1u)) - S2_DEMOD_FAST_AVG;
        }
        for (uint32_t i = 0u; i < n_slots; i++) {
            const uint32_t s = (s0 + i) & (S2_DEMOD_AVG - 1u);
            int ph_s = (int)d->win_ph[s];
            for (int n = ph_s; n < 112; n += 4) {
                int idx = n >> 2;
                d->h2_re[0][n] += d->sq_re[0][s][idx];
                d->h2_im[0][n] += d->sq_im[0][s][idx];
                if (two) {
                    d->h2_re[1][n] += d->sq_re[1][s][idx];
                    d->h2_im[1][n] += d->sq_im[1][s][idx];
                }
                if (xs) {
                    d->x_re[n] += d->sx_re[s][idx];
                    d->x_im[n] += d->sx_im[s][idx];
                }
                d->h2_cnt[n]++;
            }
        }
    } else if (step == 1) {
        s2_ofdm_channel_gain_roots_range(d->h2_re[0], d->h2_im[0], d->h2_cnt,
                                        d->amp[0], d->ur[0], d->ui[0], 0, 56, 0);
        s2_ofdm_comb_cp_amp(d, d->amp[0], 0, 56);
    } else if (step == 2) {
        s2_ofdm_channel_gain_roots_range(d->h2_re[0], d->h2_im[0], d->h2_cnt,
                                        d->amp[0], d->ur[0], d->ui[0], 56, 112, !xs);
        s2_ofdm_comb_cp_amp(d, d->amp[0], 56, 112);
    } else if (step >= 3 && step <= 6) {
        int q = step - 3;
        s2_ofdm_channel_gain_interp_range(d->amp[0], d->ur[0], d->ui[0],
                                         d->g_re[0], d->g_im[0], d->a2[0], q * 28, (q + 1) * 28);
    } else if (step == 7) {
        if (two) {
            s2_ofdm_channel_gain_roots_range(d->h2_re[1], d->h2_im[1], d->h2_cnt,
                                            d->amp[1], d->ur[1], d->ui[1], 0, 56, 0);
            s2_ofdm_comb_cp_amp(d, d->amp[1], 0, 56);
        }
    } else if (step == 8) {
        if (two) {
            s2_ofdm_channel_gain_roots_range(d->h2_re[1], d->h2_im[1], d->h2_cnt,
                                            d->amp[1], d->ur[1], d->ui[1], 56, 112, !xs);
            s2_ofdm_comb_cp_amp(d, d->amp[1], 56, 112);
        }
        if (xs) {
            /* Align ANT3 per comb pilot via root0 * conj(root1) vs e0 * conj(e1), then joint sign chain */
            float sgn = 1.0f, p0r = 0.0f, p0i = 0.0f, p1r = 0.0f, p1i = 0.0f, pa0 = 0.0f, pa1 = 0.0f;
            for (int n = 0; n < 112; n++) {
                float u1r = d->ur[1][n], u1i = d->ui[1][n];
                const float pr = d->ur[0][n] * u1r + d->ui[0][n] * u1i;
                const float pi = d->ui[0][n] * u1r - d->ur[0][n] * u1i;
                if (pr * d->x_re[n] + pi * d->x_im[n] < 0.0f) { u1r = -u1r; u1i = -u1i; }
                const float u0r = d->ur[0][n], u0i = d->ui[0][n];
                const float a0 = d->amp[0][n] * d->amp[0][n], a1 = d->amp[1][n] * d->amp[1][n];
                if (n > 0 && a0 * pa0 * (u0r * p0r + u0i * p0i) + a1 * pa1 * (u1r * p1r + u1i * p1i) < 0.0f) {
                    sgn = -sgn;
                }
                p0r = u0r; p0i = u0i; p1r = u1r; p1i = u1i; pa0 = a0; pa1 = a1;
                d->ur[0][n] = u0r * sgn; d->ui[0][n] = u0i * sgn;
                d->ur[1][n] = u1r * sgn; d->ui[1][n] = u1i * sgn;
            }
            d->amp[0][112] = d->amp[0][111];
            d->amp[1][112] = d->amp[1][111];
        }
    } else if (step >= 9 && step <= 12) {
        int q = step - 9;
        if (two) {
            s2_ofdm_channel_gain_interp_range(d->amp[1], d->ur[1], d->ui[1],
                                             d->g_re[1], d->g_im[1], d->a2[1], q * 28, (q + 1) * 28);
        }
        if (step == 12) {
            /* Resolve 180-deg half-band sign agreement + noise weights + datalink comb equalizer */
            float agree0 = 1.0f, agree1 = 1.0f;
            float w0_n = 1.0f, w1_n = 0.0f;
            if (two) {
                float n0 = s2_fmaxf(d->noise[0], 1e-12f);
                float n1 = s2_fmaxf(d->noise[1], 1e-12f);
                float nmax = s2_fmaxf(n0, n1);
                w0_n = s2_fminf(nmax / n0, 1e4f);
                w1_n = s2_fminf(nmax / n1, 1e4f);

                float s0 = 0.0f, s1 = 0.0f, coh = 1.0f;
                for (int half = 0; half < 2; half++) {
                    float dot = 0.0f, mag = 0.0f;
                    for (int i = half * 12; i < half * 12 + 12; i++) {
                        int j = (int)d->pil_j[i];
                        float z0r = d->pref_re[0][i] * d->g_re[0][j] - d->pref_im[0][i] * d->g_im[0][j];
                        float z0i = d->pref_re[0][i] * d->g_im[0][j] + d->pref_im[0][i] * d->g_re[0][j];
                        float z1r = d->pref_re[1][i] * d->g_re[1][j] - d->pref_im[1][i] * d->g_im[1][j];
                        float z1i = d->pref_re[1][i] * d->g_im[1][j] + d->pref_im[1][i] * d->g_re[1][j];
                        float qv  = d->a2[0][j] * w0_n * d->a2[1][j] * w1_n;
                        const float v = (z0r * z1r + z0i * z1i) * qv;
                        dot += v;
                        mag += s2_fabsf(v);
                        s0  += d->a2[0][j];
                        s1  += d->a2[1][j];
                    }
                    if (half == 0) agree0 = (dot < 0.0f && !xs) ? -1.0f : 1.0f;
                    else           agree1 = (dot < 0.0f && !xs) ? -1.0f : 1.0f;
                    coh = s2_fminf(coh, s2_fabsf(dot) / (mag + 1e-30f));
                }
                d->w_agree_coh = coh;
                s0 *= w0_n;
                s1 *= w1_n;
                d->w_share0 = s0 / (s0 + s1 + 1e-30f);
            } else {
                d->w_share0 = 1.0f;
            }
            d->w_agree[0] = agree0;
            d->w_agree[1] = agree1;
            d->w_wn[0]    = w0_n;
            d->w_wn[1]    = w1_n;

            const int dl_n = 54; /* (-12 + 444) / 8 */
            if (!two) {
                float inv = 1.0f / (d->amp[0][dl_n] + 1e-30f);
                d->w_dl[0] =  d->ur[0][dl_n] * inv;
                d->w_dl[1] = -d->ui[0][dl_n] * inv;
                d->w_dl[2] = 0.0f;
                d->w_dl[3] = 0.0f;
            } else {
                float k0 = d->amp[0][dl_n] * d->amp[0][dl_n] * w0_n;
                float k1 = d->amp[1][dl_n] * d->amp[1][dl_n] * w1_n;
                float inv = 1.0f / (k0 + k1 + 1e-30f);
                float s0 = (k0 * inv) / (d->amp[0][dl_n] + 1e-30f);
                float s1 = (k1 * inv * agree0) / (d->amp[1][dl_n] + 1e-30f);
                d->w_dl[0] =  d->ur[0][dl_n] * s0; d->w_dl[1] = -d->ui[0][dl_n] * s0;
                d->w_dl[2] =  d->ur[1][dl_n] * s1; d->w_dl[3] = -d->ui[1][dl_n] * s1;
            }
        }
    } else if (step >= 13 && step <= 16) {
        /* Steps 13..16: 4 quarters of 889 active carriers (~222 bins each, ~18 us!) */
        static const int k_q_bounds[5] = { 0, 222, 444, 666, S2_DEMOD_NB };
        int q = step - 13;
        int j_start = k_q_bounds[q];
        int j_end   = k_q_bounds[q + 1];
        float sn, cs, dsn, dcs;
        float max_mag, sum_mag;
        uint32_t cnt_mag;
        if (q == 0) {
            d->w_g_cur = g_cur;
            s2_sincosf(wph * (-443.0f) - g_cur * (-444.0f), &sn, &cs);
            s2_sincosf(wph - g_cur, &dsn, &dcs);
            d->w_dsn = dsn;
            d->w_dcs = dcs;
            max_mag = 1e-30f;
            sum_mag = 0.0f;
            cnt_mag = 0u;
        } else {
            sn      = d->w_sn;
            cs      = d->w_cs;
            dsn     = d->w_dsn;
            dcs     = d->w_dcs;
            max_mag = d->w_max_mag;
            sum_mag = d->w_sum_mag;
            cnt_mag = d->w_cnt_mag;
        }
        const float w0_n = d->w_wn[0], w1_n = d->w_wn[1];
        const float agr  = d->w_agree[(q < 2) ? 0 : 1];
        const float dl0r = d->w_dl[0], dl0i = d->w_dl[1], dl1r = d->w_dl[2], dl1i = d->w_dl[3];

        for (int j = j_start; j < j_end; j++) {
            int k = j - 444;
            float r0, i0, r1 = 0.0f, i1 = 0.0f;
            if (k >= -11 && k <= -9) {
                r0 = dl0r; i0 = dl0i;
                r1 = dl1r; i1 = dl1i;
            } else if (!two) {
                r0 = d->g_re[0][j]; i0 = d->g_im[0][j];
            } else {
                float q0 = d->a2[0][j] * w0_n;
                float q1 = d->a2[1][j] * w1_n;
                float inv = 1.0f / (q0 + q1 + 1e-30f);
                float f0 = q0 * inv;
                float f1 = q1 * inv * agr;
                r0 = d->g_re[0][j] * f0; i0 = d->g_im[0][j] * f0;
                r1 = d->g_re[1][j] * f1; i1 = d->g_im[1][j] * f1;
            }
            float c0r = r0 * cs - i0 * sn;
            float c0i = r0 * sn + i0 * cs;
            d->c0r_buf[j] = c0r;
            d->c0i_buf[j] = c0i;
            float c1r = 0.0f, c1i = 0.0f;
            if (two) {
                c1r = r1 * cs - i1 * sn;
                c1i = r1 * sn + i1 * cs;
                d->c1r_buf[j] = c1r;
                d->c1i_buf[j] = c1i;
            }
            float ncs = cs * dcs - sn * dsn;
            sn = cs * dsn + sn * dcs;
            cs = ncs;
            if (!(k >= -8 && k <= 3)) {
                float a0r = s2_fabsf(c0r), a0i = s2_fabsf(c0i);
                max_mag = s2_fmaxf(max_mag, s2_fmaxf(a0r, a0i));
                float m0 = a0r + a0i;
                if (two) {
                    float a1r = s2_fabsf(c1r), a1i = s2_fabsf(c1i);
                    max_mag = s2_fmaxf(max_mag, s2_fmaxf(a1r, a1i));
                    m0 = s2_fmaxf(m0, a1r + a1i);
                }
                sum_mag += m0;
                cnt_mag++;
            }
        }
        d->w_sn      = sn;
        d->w_cs      = cs;
        d->w_max_mag = max_mag;
        d->w_sum_mag = sum_mag;
        d->w_cnt_mag = cnt_mag;
    } else if (step >= 17 && step <= 20) {
        /* Steps 17..20: Quantize Q15 conjugated weights in 4 quarters (~222 bins, ~20 us each!) */
        static const int k_q_bounds[5] = { 0, 222, 444, 666, S2_DEMOD_NB };
        int q = step - 17;
        float sc;
        if (q == 0) {
            float max_mag  = d->w_max_mag;
            float mean_mag = (d->w_cnt_mag > 0u) ? (d->w_sum_mag / (float)d->w_cnt_mag) : max_mag;
            float ref_mag  = s2_fminf(max_mag, 3.0f * mean_mag);
            if (ref_mag < 1e-30f) ref_mag = 1.0f;
            sc = 28672.0f / ref_mag;
            d->w_sc = sc;
        } else {
            sc = d->w_sc;
        }
        int j_start = k_q_bounds[q];
        int j_end   = k_q_bounds[q + 1];
        uint32_t *p0 = (uint32_t *)w0_q15;
        uint32_t *p1 = (uint32_t *)w1_q15;
        for (int j = j_start; j < j_end; j++) {
            int f = s2_demod_fft_bin(j, sh);
            float k0 = sc;
            if (d->slip) {
                const float m2 = (d->c0r_buf[j] * d->c0r_buf[j] + d->c0i_buf[j] * d->c0i_buf[j]) * sc * sc;
                if (m2 > 32000.0f * 32000.0f) k0 = sc * 32000.0f / s2_sqrtf(m2);
            }
            uint32_t q0r = (uint16_t)s2_clamp_i16((int32_t)(d->c0r_buf[j] * k0));
            uint32_t q0i = (uint16_t)s2_clamp_i16((int32_t)(-d->c0i_buf[j] * k0));
            p0[f] = q0r | (q0i << 16);
            if (two) {
                float k1 = sc;
                if (d->slip) {
                    const float m2 = (d->c1r_buf[j] * d->c1r_buf[j] + d->c1i_buf[j] * d->c1i_buf[j]) * sc * sc;
                    if (m2 > 32000.0f * 32000.0f) k1 = sc * 32000.0f / s2_sqrtf(m2);
                }
                uint32_t q1r = (uint16_t)s2_clamp_i16((int32_t)(d->c1r_buf[j] * k1));
                uint32_t q1i = (uint16_t)s2_clamp_i16((int32_t)(-d->c1i_buf[j] * k1));
                p1[f] = q1r | (q1i << 16);
            }
        }
        if (step == 20) {
            d->last_w_ratio = (d->last_w_sc > 0.0f) ? (sc / d->last_w_sc) : 1.0f;
            d->last_w_sc = sc;
            d->g_baked   = d->w_g_cur;
            d->weights_valid = 1u;
        }
    }
}

/*
 * Monolithic wrapper (used on cold-start bootstrap & host offline unit tests):
 * runs all 21 steps of `s2_ofdm_demod_build_mrc_step` back-to-back.
 */
static inline void s2_ofdm_demod_build_mrc_weights(struct s2_ofdm_demod *d,
                                                  float g_cur,
                                                  int16_t *w0_q15, int16_t *w1_q15)
{
    if (!d->weights_valid) {
        s2_ofdm_demod_zero_weights(d, w0_q15, w1_q15);
    }
    for (int st = 0; st < 21; st++) {
        s2_ofdm_demod_build_mrc_step(d, st, g_cur, w0_q15, w1_q15);
    }
    if (d->last_w_ratio > 0.0f && d->last_w_ratio != 1.0f) {
        if (d->pow_avg > 1.0f) d->pow_avg *= d->last_w_ratio * d->last_w_ratio;
        if (d->pil_q8_avg > 1.0f) d->pil_q8_avg *= d->last_w_ratio;
        d->last_w_ratio = 1.0f;
    }
}

/*
 * Ultra-tight zero-spill Cortex-M7 DSP-SIMD inner kernel: slices `n_pairs * 2` contiguous carriers
 * from circular `z32[1024]` using ONE constant Q14 complex scalar (cr, ci) and integer threshold `thr`.
 * Uses Cortex-M7 1-cycle `smuad` (packed 16x16 + 16x16 complex multiply) + branchless sign-bit
 * extraction (`(thr6 - ar) >> 31`) -> ~14 insns/carrier, ZERO stack spills, ~15 us/symbol!
 */
static inline int32_t s2_smuad(uint32_t a, uint32_t b)
{
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    int32_t r;
    __asm__("smuad %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    return r;
#else
    int32_t a0 = (int16_t)(a & 0xffffu), a1 = (int16_t)(a >> 16);
    int32_t b0 = (int16_t)(b & 0xffffu), b1 = (int16_t)(b >> 16);
    return a0 * b0 + a1 * b1;
#endif
}

static inline int32_t s2_smusd(uint32_t a, uint32_t b)
{
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    int32_t r;
    __asm__("smusd %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    return r;
#else
    return (int32_t)((uint32_t)((int32_t)(int16_t)(a & 0xffffu) * (int16_t)(b & 0xffffu)) -
                     (uint32_t)((int32_t)(int16_t)(a >> 16) * (int16_t)(b >> 16)));
#endif
}

static inline int32_t s2_smuadx(uint32_t a, uint32_t b)
{
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    int32_t r;
    __asm__("smuadx %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    return r;
#else
    return (int32_t)((uint32_t)((int32_t)(int16_t)(a & 0xffffu) * (int16_t)(b >> 16)) +
                     (uint32_t)((int32_t)(int16_t)(a >> 16) * (int16_t)(b & 0xffffu)));
#endif
}

static S2_DEMOD_NOINLINE void s2_ofdm_slice_run(const uint32_t *z32, uint32_t f_start,
                                               int32_t cr, int32_t ci, int32_t thr,
                                               uint8_t *nib_out, uint32_t n_pairs)
{
    /* Pack Q14 rotation constants for 1-cycle Cortex-M7 SMUAD:
     *   c_re = { -ci (hi16), cr (lo16) } -> smuad(w, c_re) = z_r*cr - z_i*ci
     *   c_im = { +cr (hi16), ci (lo16) } -> smuad(w, c_im) = z_r*ci + z_i*cr */
    uint32_t c_re = ((uint32_t)(uint16_t)(int16_t)(-ci) << 16) | (uint16_t)(int16_t)cr;
    uint32_t c_im = ((uint32_t)(uint16_t)(int16_t)( cr) << 16) | (uint16_t)(int16_t)ci;
    int32_t  thr6 = thr << 6;

    uint32_t f = f_start;
    for (uint32_t p = 0u; p < n_pairs; p++) {
        uint32_t w0  = z32[f];
        f = (f + 1u) & 1023u;
        int32_t  re0 = s2_smuad(w0, c_re);
        int32_t  im0 = s2_smuad(w0, c_im);
        int32_t  sr0 = re0 >> 31;
        int32_t  si0 = im0 >> 31;
        int32_t  ar0 = (re0 ^ sr0) - sr0;
        int32_t  ai0 = (im0 ^ si0) - si0;
        uint32_t n0  = (((uint32_t)(~re0)) >> 31) |
                       ((((uint32_t)(~im0)) >> 31) << 1) |
                       ((((uint32_t)(thr6 - ar0)) >> 31) << 2) |
                       ((((uint32_t)(thr6 - ai0)) >> 31) << 3);

        uint32_t w1  = z32[f];
        f = (f + 1u) & 1023u;
        int32_t  re1 = s2_smuad(w1, c_re);
        int32_t  im1 = s2_smuad(w1, c_im);
        int32_t  sr1 = re1 >> 31;
        int32_t  si1 = im1 >> 31;
        int32_t  ar1 = (re1 ^ sr1) - sr1;
        int32_t  ai1 = (im1 ^ si1) - si1;
        uint32_t n1  = (((uint32_t)(~re1)) >> 31) |
                       ((((uint32_t)(~im1)) >> 31) << 1) |
                       ((((uint32_t)(thr6 - ar1)) >> 31) << 2) |
                       ((((uint32_t)(thr6 - ai1)) >> 31) << 3);

        nib_out[p] = (uint8_t)(n0 | (n1 << 4));
    }
}

/*
 * Step 3 (per symbol, AFTER CEVA-XC MRC `Z_MRC = conj(W0)*Y0 + conj(W1)*Y1`):
 * Pure-integer SINGLE-PASS scalar derotation exp(-j*c) + zero-spill 16-QAM slicer + 64-carrier
 * power/inner/EVM estimator!
 */
static S2_DEMOD_NOINLINE void s2_ofdm_demod_post_mrc_slice(struct s2_ofdm_demod *d,
                                                          const int16_t *z_mrc,
                                                          float c, float g, int good,
                                                          uint8_t ph, float bpwr,
                                                          uint32_t sym_idx,
                                                          struct s2_ofdm_sym_pkt *pkt)
{
    (void)g;
    const int sh = d->sh;
    const uint32_t *z32 = (const uint32_t *)z_mrc;

    float sn_c, cs_c;
    s2_sincosf(-c, &sn_c, &cs_c);
    int32_t cs_q0 = (int32_t)(cs_c * 16384.0f);
    int32_t sn_q0 = (int32_t)(sn_c * 16384.0f);

    /* 1. Vote half-band 180-deg sign directly on the 24 continual pilots FIRST (pure integer!) */
    int32_t sgn_h[2] = { 1, 1 };
    for (int half = 0; half < 2; half++) {
        int vote = 0;
        for (int i = half * 12; i < half * 12 + 12; i++) {
            int f = (k_s2_ofdm_pilots[i] + 1 + sh) & 1023;
            uint32_t w = z32[f];
            int32_t zr = (int16_t)(w & 0xffffu);
            int32_t zi = (int16_t)(w >> 16);
            int32_t re = zr * cs_q0 - zi * sn_q0;
            vote += (int)k_s2_ofdm_pilot_signs[i] * ((re > 0) ? 1 : -1);
        }
        sgn_h[half] = (vote < 0) ? -1 : 1;
    }

    /* Bootstrap smoothed RMS on sym 0..1 from 16 sampled bins (in Q8 units) */
    if (d->pow_avg <= 1.0f || sym_idx <= 1u) {
        float p0 = 0.0f;
        for (int k = -400; k <= 400; k += 50) {
            if (k == 0) continue;
            int f = (k + 1 + sh) & 1023;
            uint32_t w = z32[f];
            float zr = (float)(int16_t)(w & 0xffffu) * 256.0f;
            float zi = (float)(int16_t)(w >> 16)     * 256.0f;
            p0 += zr * zr + zi * zi;
        }
        p0 *= (1.0f / 16.0f);
        d->pow_avg = (p0 > 1.0f) ? p0 : 1.0f;
    }

    float   rms   = s2_sqrtf(d->pow_avg);
    if (rms < 1.0f) rms = 1.0f;
    int32_t thr   = (int32_t)(0.67f * rms);
    int32_t p_in  = (int32_t)(0.4472136f * rms);
    int32_t p_out = (int32_t)(0.8944272f * rms);

    int32_t cs_lo = cs_q0 * sgn_h[0], sn_lo = sn_q0 * sgn_h[0];
    int32_t cs_hi = cs_q0 * sgn_h[1], sn_hi = sn_q0 * sgn_h[1];

    /* 2. Extract 3 normalized datalink QPSK symbols (K = -9, -10, -11) in Q12 */
    float dl_sc = 4096.0f / rms;
    for (int i = 0; i < 3; i++) {
        int f = ((-9 - i) + 1 + sh) & 1023;
        uint32_t w = z32[f];
        int32_t zr = (int16_t)(w & 0xffffu);
        int32_t zi = (int16_t)(w >> 16);
        int32_t re = (zr * cs_lo - zi * sn_lo) >> 6;
        int32_t im = (zr * sn_lo + zi * cs_lo) >> 6;
        pkt->dl_iq[2 * i]     = s2_clamp_i16((int32_t)((float)re * dl_sc));
        pkt->dl_iq[2 * i + 1] = s2_clamp_i16((int32_t)((float)im * dl_sc));
    }

    /* 3. Zero-spill 16-QAM hard slicer on lower half (222 pairs) + upper half (222 pairs) */
    uint32_t f_lo = (uint32_t)((1 + sh - 444) & 1023);
    uint32_t f_hi = (uint32_t)((1 + sh) & 1023);
    s2_ofdm_slice_run(z32, f_lo, cs_lo, sn_lo, thr, pkt->nib,       222u);
    s2_ofdm_slice_run(z32, f_hi, cs_hi, sn_hi, thr, pkt->nib + 222, 222u);

    /* Final carrier j = 888 (K = +444) */
    {
        uint32_t w0 = z32[(f_hi + 444u) & 1023u];
        int32_t z0r = (int16_t)(w0 & 0xffffu);
        int32_t z0i = (int16_t)(w0 >> 16);
        int32_t re0 = (z0r * cs_hi - z0i * sn_hi) >> 6;
        int32_t im0 = (z0r * sn_hi + z0i * cs_hi) >> 6;
        int32_t ar0 = (re0 < 0) ? -re0 : re0;
        int32_t ai0 = (im0 < 0) ? -im0 : im0;
        pkt->nib[444] = (uint8_t)(((re0 > 0) ? 1u : 0u) | ((im0 > 0) ? 2u : 0u) |
                                  ((ar0 > thr) ? 4u : 0u) | ((ai0 > thr) ? 8u : 0u));
        pkt->nib[445] = 0u;
        pkt->nib[446] = 0u;
        pkt->nib[447] = 0u;
    }

    /* 4. Fast 110-carrier strided power / inner-ring / EVM telemetry (step=8, skips comb & DC hole!) */
    uint64_t pw_u64  = 0ull;
    uint64_t err_u64 = 0ull;
    uint32_t inner_cnt = 0u, data_cnt = 0u;
    const uint8_t *d_mask = d->data_mask;
    for (int j = 2; j < S2_DEMOD_NB; j += 8) {
        if (!d_mask[j]) continue;
        int32_t cr = (j < 444) ? cs_lo : cs_hi;
        int32_t ci = (j < 444) ? sn_lo : sn_hi;
        uint32_t w = z32[(f_lo + (uint32_t)j) & 1023u];
        int32_t zr = (int16_t)(w & 0xffffu);
        int32_t zi = (int16_t)(w >> 16);
        int32_t re = (zr * cr - zi * ci) >> 6;
        int32_t im = (zr * ci + zi * cr) >> 6;
        int32_t ar = (re < 0) ? -re : re;
        int32_t ai = (im < 0) ? -im : im;
        uint8_t or0 = (ar > thr) ? 1u : 0u;
        uint8_t oi0 = (ai > thr) ? 1u : 0u;
        int32_t rs = re >> 4, is = im >> 4;
        pw_u64 += (uint64_t)(uint32_t)(rs * rs + is * is);
        data_cnt++;
        if (!(or0 | oi0)) inner_cnt++;
        int32_t dr = (ar - (or0 ? p_out : p_in)) >> 4;
        int32_t di = (ai - (oi0 ? p_out : p_in)) >> 4;
        err_u64 += (uint64_t)(uint32_t)(dr * dr + di * di);
    }

    float pw = (data_cnt > 0u) ? ((s2_u64_to_f32(pw_u64) * 256.0f) / (float)data_cnt) : d->pow_avg;
    d->pow_avg += (pw - d->pow_avg) * (1.0f / 64.0f);

    float mean_err = (data_cnt > 0u) ? ((s2_u64_to_f32(err_u64) * 256.0f) / ((float)data_cnt * d->pow_avg)) : 1.0f;
    if (d->evm_avg < 0.0f) d->evm_avg = mean_err;
    else d->evm_avg += (mean_err - d->evm_avg) * (1.0f / 256.0f);

    uint32_t in_q15 = (data_cnt > 0u) ? ((inner_cnt * 32768u) / data_cnt) : 0u;
    uint32_t ev_q15 = (mean_err > 1.99f) ? 65535u : (uint32_t)(mean_err * 32768.0f);

    pkt->magic     = S2_OFDM_SYM_PKT_MAGIC;
    pkt->ph        = ph;
    pkt->flags     = (uint8_t)((good ? S2_OFDM_SYM_FLAG_GOOD : 0u) |
                               ((d->ants >= 2) ? S2_OFDM_SYM_FLAG_2ANT_MRC : 0u) |
                               ((d->ants == 4) ? S2_OFDM_SYM_FLAG_4ANT_MRC : 0u) |
                               (d->need_lock_flag ? S2_OFDM_SYM_FLAG_LOCK_RESET : 0u));
    d->need_lock_flag = 0u;
    pkt->sym_idx   = sym_idx;
    pkt->inner_q15 = (uint16_t)((in_q15 > 65535u) ? 65535u : in_q15);
    pkt->evm_q15   = (uint16_t)((ev_q15 > 65535u) ? 65535u : ev_q15);
    pkt->band_pwr  = bpwr;
    pkt->reserved  = 0u;
    S2_LEVEL_PUT(pkt);
}

/* Host/offline helper: bit-exact Q15 CEVA-XC OP_CMUL_CONJ + OP_VADD16 MRC emulation for unit tests */
static inline void s2_ofdm_mrc_q15_emu(const int16_t *w0, const int16_t *y0,
                                      const int16_t *w1, const int16_t *y1,
                                      int16_t *z_out, int two_ant)
{
    for (int f = 0; f < 1024; f++) {
        int32_t ar = w0[2 * f], ai = w0[2 * f + 1];
        int32_t br = y0[2 * f], bi = y0[2 * f + 1];
        /* conj(W0) * Y0 / 32768 */
        int32_t rr = (ar * br + ai * bi + 16384) >> 15;
        int32_t ri = (ar * bi - ai * br + 16384) >> 15;
        if (two_ant && w1 && y1) {
            int32_t cr = w1[2 * f], ci = w1[2 * f + 1];
            int32_t dr = y1[2 * f], di = y1[2 * f + 1];
            rr += (cr * dr + ci * di + 16384) >> 15;
            ri += (cr * di - ci * dr + 16384) >> 15;
        }
        z_out[2 * f]     = s2_clamp_i16(rr);
        z_out[2 * f + 1] = s2_clamp_i16(ri);
    }
}

/* ============================================================================
 * Phase C-Fast: Compact CEVA-XC Gathered-Pilot + DSP-Sliced Pipeline APIs
 *
 * Cuts AP SHARERAM reads from ~240 cold L1 cache lines/sym down to ~23 lines/sym
 * and offloads 889-carrier 16-QAM derotation/slicing/nibble-packing to CEVA-XC
 * `sub_ofdm_rot_slice` (~8.4 us/sym vs ~191 us/sym on AP!).
 * ============================================================================ */

#define S2_OFDM_GATHER_PRE_FULL_N 148u /* 24 pilots + 11 DC + 112 comb + 1 pad = 592 B */
#define S2_OFDM_GATHER_PRE_FAST_N  64u /* 24 pilots + 11 DC +  28 comb + 1 pad = 256 B */
#define S2_OFDM_POST_DATA_N        40u /* 40 evenly-spaced valid data bins (20 lo + 20 hi) */
#define S2_OFDM_GATHER_POST_N      68u /* 24 pilots +  3 DL +  40 data + 1 pad = 272 B */

/* Matches the exact 32-byte DMEM control block read by CEVA-XC `sub_ofdm_rot_slice` */
struct s2_ofdm_rot_slice_params {
    uint32_t z_mrc_dmem;
    uint32_t nib_out_dmem;
    uint32_t scratch_dmem;
    uint32_t rot_hi_u32;
    uint32_t rot_lo_u32;
    int32_t  thr_i32;
    uint32_t base_f;
    uint32_t drot_32_u32; /* packed Q15 {lo=cos(32*dg), hi=-sin(32*dg)} per 32-bin pair (0 => unity) */
};

/* Precompute DMEM byte-offset gather tables (`f * 4`) for `sh = d->sh` */
static inline void s2_ofdm_demod_build_gather_tables(const struct s2_ofdm_demod *d,
                                                    uint32_t tbl_full[S2_OFDM_GATHER_PRE_FULL_N],
                                                    uint32_t tbl_fast[4][S2_OFDM_GATHER_PRE_FAST_N],
                                                    uint32_t tbl_post[S2_OFDM_GATHER_POST_N],
                                                    uint8_t  post_half[S2_OFDM_POST_DATA_N])
{
    const int sh = d->sh;

    /* Shared prefix [0..23] = 24 continual pilots, [24..34] = 11 DC-hole bins */
    for (int i = 0; i < 24; i++) {
        uint32_t off = (uint32_t)((k_s2_ofdm_pilots[i] + 1 + sh) & 1023) * 4u;
        tbl_full[i] = off;
        tbl_post[i] = off;
        for (int p = 0; p < 4; p++) tbl_fast[p][i] = off;
    }
    {
        int idx = 24;
        for (int k = -8; k <= 3; k++) {
            if (k == 0) continue;
            uint32_t off = (uint32_t)((k + 1 + sh) & 1023) * 4u;
            tbl_full[idx] = off;
            for (int p = 0; p < 4; p++) tbl_fast[p][idx] = off;
            idx++;
        }
    }

    /* Full table [35..146] = all 112 scattered comb bins, [147] = pad */
    for (int n = 0; n < 112; n++) {
        int k = -444 + n * 8;
        tbl_full[35 + n] = (uint32_t)((k + 1 + sh) & 1023) * 4u;
    }
    tbl_full[147] = 0u;

    /* Fast tables [35..62] = 28 active comb bins for phase p (0..3), [63] = pad */
    for (int p = 0; p < 4; p++) {
        for (int m = 0; m < 28; m++) {
            int k = -444 + (p + 4 * m) * 8;
            tbl_fast[p][35 + m] = (uint32_t)((k + 1 + sh) & 1023) * 4u;
        }
        tbl_fast[p][63] = 0u;
    }

    /* Post-MRC table [24..26] = 3 datalink QPSK bins (K = -9, -10, -11) */
    for (int i = 0; i < 3; i++) {
        tbl_post[24 + i] = (uint32_t)(((-9 - i) + 1 + sh) & 1023) * 4u;
    }

    /* Post-MRC table [27..66] = 40 evenly-spaced valid data bins (20 lower half, 20 upper half).
     * Store `(half << 7) | pair_idx` in `post_half[cnt]` so `prep_slice_dg` matches CEVA-XC
     * `sub_ofdm_rot_slice`'s 15-pair piecewise linear-slope rotation table bit-for-bit! */
    int cnt = 0;
    const int half_n = (int)(S2_OFDM_POST_DATA_N / 2u);
    for (int j = 2; j < 444 && cnt < half_n; j += 20) {
        int jj = j;
        while (jj < 444 && !d->data_mask[jj]) jj++;
        if (jj < 444) {
            uint32_t f = (uint32_t)s2_demod_fft_bin(jj, sh);
            uint32_t p = (f >= 544u) ? ((f - 544u) >> 5) : 0u;
            if (p > 14u) p = 14u;
            tbl_post[27 + cnt] = f * 4u;
            post_half[cnt]     = (uint8_t)p; /* bit7=0 (lower half), bits[3:0]=pair 0..14 */
            cnt++;
        }
    }
    for (int j = 458; j < S2_DEMOD_NB && cnt < (int)S2_OFDM_POST_DATA_N; j += 20) {
        int jj = j;
        while (jj < S2_DEMOD_NB && !d->data_mask[jj]) jj++;
        if (jj < S2_DEMOD_NB) {
            uint32_t f = (uint32_t)s2_demod_fft_bin(jj, sh);
            uint32_t p = (f < 512u) ? (f >> 5) : 14u;
            if (p > 14u) p = 14u;
            tbl_post[27 + cnt] = f * 4u;
            post_half[cnt]     = (uint8_t)(0x80u | p); /* bit7=1 (upper half), bits[3:0]=pair 0..14 */
            cnt++;
        }
    }
    while (cnt < (int)S2_OFDM_POST_DATA_N) {
        tbl_post[27 + cnt] = tbl_post[27];
        post_half[cnt]     = post_half[0];
        cnt++;
    }
    tbl_post[27 + S2_OFDM_POST_DATA_N] = 0u;
}

/* Predict next symbol's active comb phase `ph` (0..3) and whether full 148-bin gather is needed */
static inline void s2_ofdm_demod_predict_gather(const struct s2_ofdm_demod *d, uint32_t sym_offset,
                                               int *out_use_full, uint8_t *out_ph)
{
    uint32_t s = d->sym_in + sym_offset;
    int best_off = 0;
    for (int o = 1; o < 4; o++) {
        if (d->ph_votes[o] > d->ph_votes[best_off]) best_off = o;
    }
    *out_use_full = (s < 8u || (s & 31u) == 0u || (d->bad_streak >= 4u && (s & 15u) == 0u)) ? 1 : 0;
    *out_ph       = (uint8_t)(((best_off - (int)(s & 3u)) + 4) & 3);
}

/* S2_DEMOD_SLIP: exact pilot derotation recurrence (eliminates coarse-sine 8% slope bias & window creep,
 * and uses only 2 sincos calls instead of 24!). */
static S2_DEMOD_NOINLINE void s2_ofdm_pil_derot_exact(const float *ur, const float *ui, float g0_s,
                                                      float *vr, float *vi,
                                                      float *sre, float *sim, float *sum_p2)
{
    static const uint8_t k_step[23] = { 3, 2, 4, 1, 2, 0, 6, 1, 1, 2, 2, 7, 4, 6, 1, 6, 1, 4, 0, 1, 5, 2, 2 };
    float u4c, u4s, rc[8], rs[8];
    s2_sincosf_fast(4.0f * g0_s, &u4s, &u4c);
    const float u8c = u4c * u4c - u4s * u4s, u8s = 2.0f * u4c * u4s;
    rc[0] = u8c * u8c - u8s * u8s;  rs[0] = 2.0f * u8c * u8s;                            /* 16 */
    rc[1] = rc[0] * rc[0] - rs[0] * rs[0];  rs[1] = 2.0f * rc[0] * rs[0];                /* 32 */
    rc[2] = rc[1] * u8c - rs[1] * u8s;  rs[2] = rc[1] * u8s + rs[1] * u8c;              /* 40 */
    rc[3] = rc[2] * u4c - rs[2] * u4s;  rs[3] = rc[2] * u4s + rs[2] * u4c;              /* 44 */
    rc[4] = rc[1] * rc[0] - rs[1] * rs[0];  rs[4] = rc[1] * rs[0] + rs[1] * rc[0];      /* 48 */
    rc[5] = rc[4] * u4c - rs[4] * u4s;  rs[5] = rc[4] * u4s + rs[4] * u4c;              /* 52 */
    rc[6] = rc[0] * u8c - rs[0] * u8s;  rs[6] = rc[0] * u8s + rs[0] * u8c;              /* 24 */
    const float c64 = rc[1] * rc[1] - rs[1] * rs[1], s64 = 2.0f * rc[1] * rs[1];
    rc[7] = c64 * rc[4] - s64 * rs[4];  rs[7] = c64 * rs[4] + s64 * rc[4];              /* 112 */
    float cs, sn, a = 0.0f, b = 0.0f, p = 0.0f;
    s2_sincosf_fast(g0_s * (float)k_s2_ofdm_pilots[0], &sn, &cs);
    for (int i = 0; i < 24; i++) {
        const float r = ur[i] * cs + ui[i] * sn, im = ui[i] * cs - ur[i] * sn;
        vr[i] = r;
        vi[i] = im;
        a += r;
        b += im;
        p += r * r + im * im;
        if (i < 23) {
            const int t = k_step[i];
            const float nc = cs * rc[t] - sn * rs[t];
            sn = cs * rs[t] + sn * rc[t];
            cs = nc;
        }
    }
    *sre = a;
    *sim = b;
    *sum_p2 = p;
}

/* Tikhonov-regularized continual-pilot weights: equalizes normal ripple without blowing up noise in deep notches */
static inline void s2_ofdm_recompute_inv_pp(struct s2_ofdm_demod *d, uint32_t act_mask)
{
    const int na = d->ants;
    float pp[24];
    float sum_pp = 0.0f;
    for (int i = 0; i < 24; i++) {
        float p = 0.0f;
        for (int a = 0; a < na; a++) {
            if (!(act_mask & (1u << (uint32_t)a))) continue;
            float pr = d->pref_re[a][i], pi = d->pref_im[a][i];
            p += pr * pr + pi * pi;
        }
        pp[i] = p;
        sum_pp += p;
    }
    const float floor_pp = (sum_pp * (0.25f / 24.0f)) + 1e-30f;
    for (int i = 0; i < 24; i++) {
        d->inv_pp[i] = 1.0f / (pp[i] + floor_pp);
    }
    d->inv_pp_mask = act_mask;
}

/* Helper: slope-preserving capture of 24 continual pilots into dst_re/im[0..na-1][24] at slope g_keep. */
static S2_DEMOD_SMALL void s2_ofdm_capture_pref_slope(const int16_t *const g_ptrs[S2_DEMOD_MAX_ANTS],
                                                      int na, float g_keep, float c_off,
                                                      float dst_re[S2_DEMOD_MAX_ANTS][24],
                                                      float dst_im[S2_DEMOD_MAX_ANTS][24],
                                                      int blend_half)
{
    static const uint8_t k_rstep[23] = { 3, 2, 4, 1, 2, 0, 6, 1, 1, 2, 2, 7, 4, 6, 1, 6, 1, 4, 0, 1, 5, 2, 2 };
    const float kS   = 1.0f / 32768.0f;
    const float wph  = -0.04908738521234052f;
    const float dg_r = wph - g_keep;
    float u4c, u4s, rc[8], rs[8];
    s2_sincosf_fast(4.0f * dg_r, &u4s, &u4c);
    const float u8c = u4c * u4c - u4s * u4s, u8s = 2.0f * u4c * u4s;
    rc[0] = u8c * u8c - u8s * u8s;  rs[0] = 2.0f * u8c * u8s;
    rc[1] = rc[0] * rc[0] - rs[0] * rs[0];  rs[1] = 2.0f * rc[0] * rs[0];
    rc[2] = rc[1] * u8c - rs[1] * u8s;  rs[2] = rc[1] * u8s + rs[1] * u8c;
    rc[3] = rc[2] * u4c - rs[2] * u4s;  rs[3] = rc[2] * u4s + rs[2] * u4c;
    rc[4] = rc[1] * rc[0] - rs[1] * rs[0];  rs[4] = rc[1] * rs[0] + rs[1] * rc[0];
    rc[5] = rc[4] * u4c - rs[4] * u4s;  rs[5] = rc[4] * u4s + rs[4] * u4c;
    rc[6] = rc[0] * u8c - rs[0] * u8s;  rs[6] = rc[0] * u8s + rs[0] * u8c;
    const float c64 = rc[1] * rc[1] - rs[1] * rs[1], s64 = 2.0f * rc[1] * rs[1];
    rc[7] = c64 * rc[4] - s64 * rs[4];  rs[7] = c64 * rs[4] + s64 * rc[4];
    float cs, sn;
    s2_sincosf_fast(wph * (-443.0f) - c_off - g_keep * (-444.0f), &sn, &cs);
    S2_DEMOD_NO_UNROLL
    for (int i = 0; i < 24; i++) {
        for (int a = 0; a < na; a++) {
            const int16_t *ga = g_ptrs[a];
            float r = (float)ga[2 * i] * kS, im = (float)ga[2 * i + 1] * kS;
            float er = r * cs - im * sn, ei = r * sn + im * cs;
            if (blend_half) {
                dst_re[a][i] = 0.5f * (dst_re[a][i] + er);
                dst_im[a][i] = 0.5f * (dst_im[a][i] + ei);
            } else {
                dst_re[a][i] = er;
                dst_im[a][i] = ei;
            }
        }
        if (i < 23) {
            const int t = k_rstep[i];
            const float nc = cs * rc[t] - sn * rs[t];
            sn = cs * rs[t] + sn * rc[t];
            cs = nc;
        }
    }
}

/* Verify a shadow candidate pref captured on the previous symbol: only promote into d->pref_re/im
 * (as a coherent 2-symbol average!) if the candidate correlates strongly (coh >= 0.59, <0.02% FAR)
 * AND beats the existing pref by >2x in coherence^2. Protects clean pref from noisy overwrites! */
static S2_DEMOD_SMALL void s2_ofdm_verify_cand_pref(struct s2_ofdm_demod *d,
                                                    const int16_t *const g_ptrs[S2_DEMOD_MAX_ANTS],
                                                    uint32_t act_mask, float g_hold,
                                                    float orig_s2, float orig_sum_p2)
{
    const float kS = 1.0f / 32768.0f;
    const int   na = d->ants;
    float pp[24], sum_pp = 0.0f;
    float zr[24], zi[24];
    for (int i = 0; i < 24; i++) { pp[i] = 0.0f; zr[i] = 0.0f; zi[i] = 0.0f; }
    for (int a = 0; a < na; a++) {
        if (!(act_mask & (1u << (uint32_t)a))) continue;
        const int16_t *ga = g_ptrs[a];
        const float *cr = d->cand_re[a], *ci = d->cand_im[a];
        S2_DEMOD_NO_UNROLL
        for (int i = 0; i < 24; i++) {
            float r = (float)ga[2 * i], im = (float)ga[2 * i + 1];
            float pr = cr[i], pi = ci[i];
            pp[i] += pr * pr + pi * pi;
            zr[i] += r * pr + im * pi;
            zi[i] += im * pr - r * pi;
        }
    }
    for (int i = 0; i < 24; i++) sum_pp += pp[i];
    const float floor_pp = (sum_pp * (0.25f / 24.0f)) + 1e-30f;
    float ur[24], ui[24];
    S2_DEMOD_NO_UNROLL
    for (int i = 0; i < 24; i++) {
        float invp = (1.0f / (pp[i] + floor_pp)) * kS;
        float wc = k_s2_pil_w_cs[i] * invp;
        float ws = k_s2_pil_w_sn[i] * invp;
        ur[i] = zr[i] * wc - zi[i] * ws;
        ui[i] = zr[i] * ws + zi[i] * wc;
    }
    float vr[24], vi[24];
    float sre = 0.0f, sim = 0.0f, sum_p2 = 0.0f;
    if (s2_fabsf(g_hold) >= 0.0005f) {
        s2_ofdm_pil_derot_exact(ur, ui, g_hold, vr, vi, &sre, &sim, &sum_p2);
    } else {
        for (int i = 0; i < 24; i++) {
            sre    += ur[i];
            sim    += ui[i];
            sum_p2 += ur[i] * ur[i] + ui[i] * ui[i];
        }
    }
    const float s2 = sre * sre + sim * sim;
    if (sum_p2 > 1e-24f && s2 >= 8.4f * sum_p2 &&
        (orig_sum_p2 <= 1e-24f || s2 * orig_sum_p2 > 2.0f * orig_s2 * sum_p2)) {
        const float c_c = s2_atan2f(sim, sre);
        for (int a = 0; a < na; a++) {
            for (int i = 0; i < 24; i++) {
                d->pref_re[a][i] = d->cand_re[a][i];
                d->pref_im[a][i] = d->cand_im[a][i];
            }
        }
        s2_ofdm_capture_pref_slope(g_ptrs, na, g_hold, c_c, d->pref_re, d->pref_im, 1);
        s2_ofdm_recompute_inv_pp(d, act_mask);
        d->just_reseeded  = 1u;
        d->need_rec_build = 2u;
    }
}

/*
 * Generalized 1/2/4-antenna Step 1 (per symbol, BEFORE CEVA-XC MRC):
 *   - Reads contiguous CEVA-XC gathered buffers `g_ptrs[0..ants-1]` (64 or 148 bins each)
 *   - Clipping-aware continual-pilot phase & slope regression (ignores clipped chains if others active)
 *   - Stage D0.4 MOVE_MAX = 6.0 timing-jump guard -> sets `d->timing_jump_req = 1` for CP re-anchor
 *   - When `skip_comb_ring != 0` (CP async MRC offload active), skips local `sq_re/im` ring writes!
 */
static S2_DEMOD_NOINLINE void s2_ofdm_demod_pre_mrc_gathered_n(struct s2_ofdm_demod *d,
                                                               const int16_t *const g_ptrs[S2_DEMOD_MAX_ANTS],
                                                               int gathered_full, uint8_t gathered_ph,
                                                               int skip_comb_ring,
                                                               float *out_c, float *out_g, int *out_good,
                                                               uint8_t *out_ph, float *out_bpwr,
                                                               int *out_need_w_upd, int *out_slip,
                                                               uint32_t *out_sym_idx)
{
    const float kS  = 1.0f / 32768.0f;
    const float kS2 = kS * kS;
    const float wph = -0.04908738521234052f;
    const int   sh  = d->sh;
    const int   na  = d->ants;
    const uint32_t all_mask = (1u << (uint32_t)na) - 1u;
    uint32_t act_mask = all_mask & ~d->clip_mask;
    if (act_mask == 0u) act_mask = all_mask;
    int slip_req = 0;

    int reseeded_now = 0;
    if (!d->have_ref) {
        for (int i = 0; i < 24; i++) {
            float cs = k_s2_pil_w_cs[i], sn = k_s2_pil_w_sn[i];
            for (int a = 0; a < na; a++) {
                const int16_t *ga = g_ptrs[a];
                float r = (float)ga[2 * i] * kS, im = (float)ga[2 * i + 1] * kS;
                d->pref_re[a][i] = r * cs - im * sn;
                d->pref_im[a][i] = r * sn + im * cs;
            }
        }
        s2_ofdm_recompute_inv_pp(d, act_mask);
        d->have_ref       = 1;
        d->last_g         = 0.0f;
        d->g_filt         = 0.0f;
        d->g_filt_valid   = 0u;
        d->g_jump_cnt     = 0u;
        d->reseed_pending = 0u;
        d->just_reseeded  = 0u;
        d->cand_state     = 0u;
    } else if (d->reseed_pending) {
        /* Explicit mid-stream slope-preserving reseed (LNA switch or cold startup):
         * derotates by existing smoothed slope so g_out never teleports relative to W/CP ring,
         * and keeps good=0 on this symbol so noise never self-correlates to fake good=1! */
        const float g_keep = d->g_filt_valid ? d->g_filt : d->last_g;
        s2_ofdm_capture_pref_slope(g_ptrs, na, g_keep, 0.0f, d->pref_re, d->pref_im, 0);
        s2_ofdm_recompute_inv_pp(d, act_mask);
        d->reseed_pending = 0u;
        d->just_reseeded  = 1u;
        d->cand_state     = 0u;
        reseeded_now      = 1;
    } else if (d->inv_pp_mask != act_mask) {
        s2_ofdm_recompute_inv_pp(d, act_mask);
    }

    /* 1. Continual-pilot correlation: antenna-outer linear reads (3 cache lines/ant, 0 vdiv!) */
    const float g_hold = d->g_filt_valid ? d->g_filt : d->last_g;
    float c = d->last_c, g = g_hold, g_raw = g_hold;
    float orig_s2 = 0.0f, orig_sum_p2 = 0.0f;
    int   good = 0;
    const int was_reseeded = (!reseeded_now && d->just_reseeded != 0u) ? 1 : 0;
    if (!reseeded_now) {
        d->just_reseeded = 0u;
        float zr[24], zi[24];
        for (int i = 0; i < 24; i++) { zr[i] = 0.0f; zi[i] = 0.0f; }
        for (int a = 0; a < na; a++) {
            if (!(act_mask & (1u << (uint32_t)a))) continue;
            const int16_t *ga = g_ptrs[a];
            const float *pre_r = d->pref_re[a];
            const float *pre_i = d->pref_im[a];
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
            for (int i = 0; i < 24; i++) {
                float r  = (float)ga[2 * i], im = (float)ga[2 * i + 1];
                float pr = pre_r[i],         pi = pre_i[i];
                zr[i] += r * pr + im * pi;
                zi[i] += im * pr - r * pi;
            }
        }
        float ur[24], ui[24];
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
        for (int i = 0; i < 24; i++) {
            float invp = d->inv_pp[i] * kS;
            float wc = k_s2_pil_w_cs[i] * invp;
            float ws = k_s2_pil_w_sn[i] * invp;
            ur[i] = zr[i] * wc - zi[i] * ws;
            ui[i] = zr[i] * ws + zi[i] * wc;
        }

        /* Try predicted slope g_hold first (zero trig when |g_hold| < 0.0005, and immune to pilot phase
         * wrap when timing sits near +-1 sample inside the PI deadband!). Only fall back to noisy
         * pairwise adjacent-pilot atan2 if predicted-slope coherence is poor (< 0.50). */
        float vr[24], vi[24];
        float sre = 0.0f, sim = 0.0f, sum_p2 = 0.0f;
        float g0_s = 0.0f;
        if (s2_fabsf(g_hold) >= 0.0005f) {
            g0_s = g_hold;
            s2_ofdm_pil_derot_exact(ur, ui, g0_s, vr, vi, &sre, &sim, &sum_p2);
        } else {
            for (int i = 0; i < 24; i++) {
                vr[i]   = ur[i];
                vi[i]   = ui[i];
                sre    += ur[i];
                sim    += ui[i];
                sum_p2 += ur[i] * ur[i] + ui[i] * ui[i];
            }
        }
        float s2 = sre * sre + sim * sim;
        if (s2 < 6.0f * sum_p2 && sum_p2 > 1e-24f) {
            float dr = 0.0f, di = 0.0f;
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
            for (int i = 0; i < 23; i++) {
                if (i == 11) continue;
                dr += ur[i + 1] * ur[i] + ui[i + 1] * ui[i];
                di += ui[i + 1] * ur[i] - ur[i + 1] * ui[i];
            }
            float g_try = s2_atan2f(di, dr) * (22.0f / 776.0f);
            float vr_t[24], vi_t[24];
            float sre_t = 0.0f, sim_t = 0.0f, sum_p2_t = 0.0f;
            s2_ofdm_pil_derot_exact(ur, ui, g_try, vr_t, vi_t, &sre_t, &sim_t, &sum_p2_t);
            float s2_t = sre_t * sre_t + sim_t * sim_t;
            if (s2_t > 2.25f * s2 && s2_t >= 7.2f * sum_p2_t) {
                g0_s   = g_try;
                sre    = sre_t;
                sim    = sim_t;
                s2     = s2_t;
                sum_p2 = sum_p2_t;
                for (int i = 0; i < 24; i++) { vr[i] = vr_t[i]; vi[i] = vi_t[i]; }
            }
        }
        float c0 = s2_atan2f(sim, sre);
        /* 6.0 * sum_p2 ~= coh >= 0.50 while tracking or right after 1-sym reseed;
         * 7.2 * sum_p2 (~0.55) to break out of a fade (cuts pure-noise false-good spikes 3.3x). */
        const float coh_gate = (d->bad_streak >= 2u && !was_reseeded) ? 7.2f : 6.0f;
        good = (s2 >= coh_gate * sum_p2 && sum_p2 > 1e-24f) ? 1 : 0;
        orig_s2     = s2;
        orig_sum_p2 = sum_p2;

        c     = c0;
        g_raw = g0_s;
        if (good) {
            float inv_s = 1.0f / (s2_sqrtf(s2) + 1e-30f);
            float cs0   = sre * inv_s;
            float sn0   = sim * inv_s;
            /* In-phase amplitude-weighted 2x2 linear regression: suppresses notched & outlier pilots */
            float s0 = 0.0f, sk = 0.0f, sk2 = 0.0f, sa = 0.0f, ska = 0.0f;
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
            for (int i = 0; i < 24; i++) {
                float wr  = vr[i] * cs0 + vi[i] * sn0;
                if (wr <= 0.0f) continue;
                float wi  = vi[i] * cs0 - vr[i] * sn0;
                float den = wr * wr + 0.28f * wi * wi + 1e-30f;
                float an  = (wi * wr) / den;
                float kf  = (float)k_s2_ofdm_pilots[i];
                float w   = wr;
                s0  += w;
                sk  += w * kf;
                sk2 += w * kf * kf;
                sa  += w * an;
                ska += w * kf * an;
            }
            float det = s0 * sk2 - sk * sk;
            if (det > 1e-12f) {
                float inv_det = 1.0f / det;
                c     = c0   + (sk2 * sa - sk * ska) * inv_det;
                g_raw = g0_s + (s0 * ska - sk * sa)  * inv_det;
            }
        }
    }

    /* Shadow-candidate pref verification/capture during locked fades:
     * Never overwrite a clean pref with a single noisy symbol! Only promote a candidate after
     * confirming strong coherence across 2 consecutive symbols (and >2x stronger than existing pref). */
    if (!reseeded_now) {
        if (good) {
            d->cand_state = 0u;
        } else if (d->cand_state == 2u) {
            d->cand_state = 0u;
            s2_ofdm_verify_cand_pref(d, g_ptrs, act_mask, g_hold, orig_s2, orig_sum_p2);
        } else if (d->cand_state == 1u) {
            s2_ofdm_capture_pref_slope(g_ptrs, na, g_hold, 0.0f, d->cand_re, d->cand_im, 0);
            d->cand_state = 2u;
        }
    }

    uint32_t prev_bad = d->bad_streak;
    int was_good = (prev_bad == 0u) ? 1 : 0;
    d->bad_streak = good ? 0u : (prev_bad + 1u);
    /* Hold intact pref across edge-of-range fades!
     * During cold startup (!weights_valid), direct reseed every 16 bad syms; once locked, probe a
     * verified 2-symbol shadow candidate every 128 bad syms instead of blindly overwriting pref. */
    if (good && d->need_rec_build) {
        d->need_rec_build--;
        if (d->need_rec_build == 0u && d->weights_valid) d->fast_reseed_req = 1u;
    } else if (d->bad_streak == 8u && d->weights_valid) {
        d->need_rec_build = 4u;
    } else if (!d->weights_valid && d->bad_streak >= 16u && (d->bad_streak & 15u) == 0u) {
        d->reseed_pending = 1u;
    } else if (d->weights_valid && d->bad_streak >= 128u && (d->bad_streak & 127u) == 0u) {
        d->cand_state = 1u;
    }
    const uint32_t lost_thr = (d->weights_valid && d->sym_in >= 2048u) ? 12800u : 384u;
    if (d->bad_streak == lost_thr) { d->lost_ref = 1u; }
    if (good) {
        d->last_g = g_raw;
        if (!d->g_filt_valid || !was_good) {
            d->g_filt       = g_raw;
            d->g_filt_valid = 1u;
            d->g_jump_cnt   = 0u;
        } else {
            float dg_raw = g_raw - d->g_filt;
            if (s2_fabsf(dg_raw) > 0.0025f) {
                /* Guard against single-symbol multipath/noise slope spikes (>0.41 samp = >64 deg at band edge):
                 * only snap g_filt if confirmed on 2 consecutive symbols; clamp single outliers gently! */
                d->g_jump_cnt++;
                if (d->g_jump_cnt >= 2u) {
                    d->g_filt     = g_raw;
                    d->g_jump_cnt = 0u;
                } else {
                    d->g_filt += (dg_raw > 0.0f) ? 0.0005f : -0.0005f;
                }
            } else {
                d->g_jump_cnt = 0u;
                d->g_filt += dg_raw * (1.0f / 8.0f);
            }
        }
        g = d->g_filt;
        float delta_raw = g_raw * (1024.0f / 6.283185307f);
        float delta     = g * (1024.0f / 6.283185307f);
        d->timing_err_samps = delta;
        /* Stage D0.4 MOVE_MAX = 6.0 gap guard: require 2 consecutive good symbols (was_good) so a
         * single isolated noise false-good (which snaps g_filt=g_raw above) cannot force a CP restart! */
        if (was_good && s2_fabsf(delta_raw) > S2_DEMOD_MOVE_MAX && s2_fabsf(delta) > S2_DEMOD_MOVE_MAX * 0.5f) {
            d->timing_jump_req = 1u;
        } else {
            /* Hysteretic +-2 sample tracker: slip at +-1.35 (-> -+0.65, 0.70-sample hysteresis),
             * 16-sym EMA + 64-sym (2.5 ms) cooldown eliminates outdoor multipath +-2 ping-pong! */
            if (d->sym_in == 0u || !was_good) {
                d->sym_t_acc = delta;
            } else {
                d->sym_t_acc += (delta - d->sym_t_acc) * 0.0625f;
            }
            if (d->drift > 0.0f) {
                d->drift -= 1.0f;
            } else if (was_good && d->sym_t_acc >= 1.35f) {
                slip_req      = -2;
                d->sym_t_acc -= 2.0f;
                d->drift      = 64.0f;
            } else if (was_good && d->sym_t_acc <= -1.35f) {
                slip_req      = +2;
                d->sym_t_acc += 2.0f;
                d->drift      = 64.0f;
            }
        }
        if (d->sym_in > 0u && was_good) {
            float nom_step = 6.283185307f * (float)(1 + sh) * (1056.0f / 1024.0f);
            float dc = s2_wrapf(c - d->last_c - nom_step);
            float inst_cfo = dc * (27000000.0f / (6.283185307f * 1056.0f));
            d->cfo_hz += 0.02f * (inst_cfo - d->cfo_hz);
        }
        d->last_c = c;
    }

    if (good && (was_reseeded || (d->sym_in & 3u) == 0u || d->sym_in < 8u)) {
        static const uint8_t k_pstep[23] = { 3, 2, 4, 1, 2, 0, 6, 1, 1, 2, 2, 7, 4, 6, 1, 6, 1, 4, 0, 1, 5, 2, 2 };
        const float alpha = was_reseeded ? 0.5f : ((d->sym_in < 16u) ? (1.0f / 4.0f) : (1.0f / 8.0f));
        const float dg = wph - g;
        float u4c, u4s, rc[8], rs[8];
        s2_sincosf_fast(4.0f * dg, &u4s, &u4c);
        const float u8c = u4c * u4c - u4s * u4s, u8s = 2.0f * u4c * u4s;
        rc[0] = u8c * u8c - u8s * u8s;  rs[0] = 2.0f * u8c * u8s;
        rc[1] = rc[0] * rc[0] - rs[0] * rs[0];  rs[1] = 2.0f * rc[0] * rs[0];
        rc[2] = rc[1] * u8c - rs[1] * u8s;  rs[2] = rc[1] * u8s + rs[1] * u8c;
        rc[3] = rc[2] * u4c - rs[2] * u4s;  rs[3] = rc[2] * u4s + rs[2] * u4c;
        rc[4] = rc[1] * rc[0] - rs[1] * rs[0];  rs[4] = rc[1] * rs[0] + rs[1] * rc[0];
        rc[5] = rc[4] * u4c - rs[4] * u4s;  rs[5] = rc[4] * u4s + rs[4] * u4c;
        rc[6] = rc[0] * u8c - rs[0] * u8s;  rs[6] = rc[0] * u8s + rs[0] * u8c;
        const float c64 = rc[1] * rc[1] - rs[1] * rs[1], s64 = 2.0f * rc[1] * rs[1];
        rc[7] = c64 * rc[4] - s64 * rs[4];  rs[7] = c64 * rs[4] + s64 * rc[4];
        float cs, sn;
        s2_sincosf_fast(wph * (-443.0f) - c - g * (-444.0f), &sn, &cs);
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
        for (int i = 0; i < 24; i++) {
            for (int a = 0; a < na; a++) {
                const int16_t *ga = g_ptrs[a];
                float r = (float)ga[2 * i] * kS, im = (float)ga[2 * i + 1] * kS;
                float er = r * cs - im * sn, ei = r * sn + im * cs;
                d->pref_re[a][i] += (er - d->pref_re[a][i]) * alpha;
                d->pref_im[a][i] += (ei - d->pref_im[a][i]) * alpha;
            }
            if (i < 23) {
                const int t = k_pstep[i];
                const float nc = cs * rc[t] - sn * rs[t];
                sn = cs * rs[t] + sn * rc[t];
                cs = nc;
            }
        }
        s2_ofdm_recompute_inv_pp(d, act_mask);
    }

    /* 2. DC-hole noise variance across contiguous g[24..34] using 1-cycle SMUAD */
    if ((d->sym_in & 3u) == 0u || d->noise[0] < 0.0f) {
        uint32_t dc_mask = 0x7ffu;
        int nn = 11;
        if (d->dc_skip) {
            dc_mask = 0u;
            nn = 0;
            int idx = 0;
            for (int k = -8; k <= 3; k++) {
                if (k == 0) continue;
                int f = (k + 1 + sh) & 1023;
                if (!s2_demod_dc_near(d, f)) {
                    dc_mask |= (1u << (uint32_t)idx);
                    nn++;
                }
                idx++;
            }
        }
        float inv_n = (nn > 0) ? (kS2 / (float)nn) : 0.0f;
        for (int a = 0; a < na; a++) {
            const uint32_t *gw = (const uint32_t *)(const void *)g_ptrs[a];
            uint32_t acc_lo = 0u, acc_hi = 0u;
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
            for (int i = 0; i < 11; i++) {
                if (!(dc_mask & (1u << (uint32_t)i))) continue;
                uint32_t w = gw[24 + i];
                uint32_t p = (uint32_t)s2_smuad(w, w);
                uint32_t nlo = acc_lo + p;
                if (nlo < acc_lo) acc_hi++;
                acc_lo = nlo;
            }
            float pa = ((float)acc_hi * 4294967296.0f + (float)acc_lo) * inv_n;
            d->noise[a] = (d->noise[a] < 0.0f) ? pa : (d->noise[a] + (pa - d->noise[a]) * (1.0f / 16.0f));
        }
    }

    /* 3. Scattered-pilot comb phase detector (when gathered_full) + band power via 1-cycle SMUAD */
    float bpwr_est = 0.0f;
    if (gathered_full) {
        /* Exclude m == 13 (contains empty DC-hole bin n=55, K=-4, phase 3) and any comb group hitting
         * receiver DC across all 4 phases equally so residual DC spurs never flip comb phase ("confetti")! */
        uint32_t vote_mask = 0x0fffffffu & ~(1u << 13);
        uint32_t vote_cnt  = 27u;
        if (d->dc_skip) {
            for (int m = 0; m < 28; m++) {
                if (!(vote_mask & (1u << (uint32_t)m))) continue;
                for (int b = 0; b < 4; b++) {
                    int k = -444 + (b + 4 * m) * 8;
                    int f = (k + 1 + sh) & 1023;
                    if (s2_demod_dc_near(d, f)) {
                        vote_mask &= ~(1u << (uint32_t)m);
                        vote_cnt--;
                        break;
                    }
                }
            }
        }
        float bsum[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
        for (int a = 0; a < na; a++) {
            if (!(act_mask & (1u << (uint32_t)a))) continue;
            const uint32_t *gw = (const uint32_t *)(const void *)g_ptrs[a];
            uint32_t lo0 = 0u, hi0 = 0u, lo1 = 0u, hi1 = 0u, lo2 = 0u, hi2 = 0u, lo3 = 0u, hi3 = 0u;
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
            for (int m = 0; m < 28; m++) {
                if (!(vote_mask & (1u << (uint32_t)m))) continue;
                int gi = 35 + (m << 2);
                uint32_t w0 = gw[gi + 0], w1 = gw[gi + 1], w2 = gw[gi + 2], w3 = gw[gi + 3];
                uint32_t p0 = (uint32_t)s2_smuad(w0, w0);
                uint32_t p1 = (uint32_t)s2_smuad(w1, w1);
                uint32_t p2 = (uint32_t)s2_smuad(w2, w2);
                uint32_t p3 = (uint32_t)s2_smuad(w3, w3);
                uint32_t n0 = lo0 + p0; if (n0 < lo0) hi0++; lo0 = n0;
                uint32_t n1 = lo1 + p1; if (n1 < lo1) hi1++; lo1 = n1;
                uint32_t n2 = lo2 + p2; if (n2 < lo2) hi2++; lo2 = n2;
                uint32_t n3 = lo3 + p3; if (n3 < lo3) hi3++; lo3 = n3;
            }
            bsum[0] += ((float)hi0 * 4294967296.0f + (float)lo0) * kS2;
            bsum[1] += ((float)hi1 * 4294967296.0f + (float)lo1) * kS2;
            bsum[2] += ((float)hi2 * 4294967296.0f + (float)lo2) * kS2;
            bsum[3] += ((float)hi3 * 4294967296.0f + (float)lo3) * kS2;
        }
        int meas = 0;
        for (int b = 1; b < 4; b++) {
            if (bsum[b] > bsum[meas]) meas = b;
        }
        /* Update slow raw band-power scale reference (used by prep_slice_dg with full-band z_post) */
        const float bpwr_sc = (vote_cnt > 0u) ? (889.0f / (float)(4u * vote_cnt)) : (889.0f / 112.0f);
        bpwr_est = (bsum[0] + bsum[1] + bsum[2] + bsum[3]) * bpwr_sc;
        d->bpwr_ref = (d->bpwr_ref > 0.0f) ? (d->bpwr_ref + 0.125f * (bpwr_est - d->bpwr_ref)) : bpwr_est;
        if (good) {
            int off = (int)(((uint32_t)meas + d->sym_in) & 3u);
            const float decay = (d->sym_in >= 64u) ? 0.90f : 0.75f;
            for (int o = 0; o < 4; o++) {
                d->ph_votes[o] = d->ph_votes[o] * decay + ((o == off) ? 1.0f : 0.0f);
            }
        }
    }

    int best_off = 0;
    for (int o = 1; o < 4; o++) {
        if (d->ph_votes[o] > d->ph_votes[best_off]) best_off = o;
    }
    uint8_t ph = (uint8_t)(((best_off - (int)(d->sym_in & 3u)) + 4) & 3);

    const uint32_t every = s2_demod_refresh_every(d->track);
    const uint32_t win   = (d->track & S2_DEMOD_TRACK_REFRESH) ? S2_DEMOD_FAST_AVG : S2_DEMOD_AVG;
    const int      two   = (na == 2 && g_ptrs[1] != 0);
    const int      xs    = two && (d->track & S2_DEMOD_TRACK_XSIGN) != 0u;
    int need_comb_ring = (!skip_comb_ring && na <= 2 &&
                          (d->sym_in < S2_DEMOD_AVG ||
                           (d->sym_in & (every - 1u)) >= (every - win))) ? 1 : 0;
    if (need_comb_ring && (gathered_full || ph == gathered_ph)) {
        const int16_t *g0 = g_ptrs[0];
        const int16_t *g1 = g_ptrs[1];
        uint32_t slot = d->sym_in & (S2_DEMOD_AVG - 1u);
        d->win_ph[slot] = ph;
        int k0 = -444 + (int)ph * 8;
        float sn, cs, dsn, dcs;
        s2_sincosf_fast(wph * (float)(k0 + 1) - c - g * (float)k0, &sn, &cs);
        s2_sincosf_fast(32.0f * (wph - g), &dsn, &dcs);
        float bp_acc = 0.0f;
        for (int idx = 0; idx < 28; idx++) {
            int gi = gathered_full ? (35 + (int)ph + 4 * idx) : (35 + idx);
            float r0 = (float)g0[2 * gi] * kS, i0 = (float)g0[2 * gi + 1] * kS;
            float e0r = r0 * cs - i0 * sn, e0i = r0 * sn + i0 * cs;
            d->sq_re[0][slot][idx] = e0r * e0r - e0i * e0i;
            d->sq_im[0][slot][idx] = 2.0f * e0r * e0i;
            if (!gathered_full) bp_acc += r0 * r0 + i0 * i0;
            if (two) {
                float r1 = (float)g1[2 * gi] * kS, i1 = (float)g1[2 * gi + 1] * kS;
                float e1r = r1 * cs - i1 * sn, e1i = r1 * sn + i1 * cs;
                d->sq_re[1][slot][idx] = e1r * e1r - e1i * e1i;
                d->sq_im[1][slot][idx] = 2.0f * e1r * e1i;
                if (xs) {
                    d->sx_re[slot][idx] = e0r * e1r + e0i * e1i;
                    d->sx_im[slot][idx] = e0i * e1r - e0r * e1i;
                }
                if (!gathered_full) bp_acc += r1 * r1 + i1 * i1;
            }
            float ncs = cs * dcs - sn * dsn;
            sn = cs * dsn + sn * dcs;
            cs = ncs;
        }
        if (!gathered_full) bpwr_est = bp_acc * (889.0f / 28.0f);
    } else if (!gathered_full) {
        /* When post-MRC is active, prep_slice_dg computes exact 40-bin full-band data loudness
         * (pw_q8 / pow_avg * bpwr_ref) with zero extra cache lines; fallback to bpwr_ref before lock. */
        bpwr_est = d->bpwr_ref;
    }

    int g_moved  = (good && was_good && s2_fabsf(g - (d->g_baked + d->g_frame)) > 0.0040f) ? 1 : 0;
    const uint32_t sched_every = (d->bad_streak >= 16u && every < 128u) ? 128u : every;
    int need_upd = (!d->weights_valid) || (d->sym_in == 4u) || ((d->sym_in & (sched_every - 1u)) == 0u) ||
                   g_moved || (d->fast_reseed_req != 0u);
    d->fast_reseed_req = 0u;
    uint32_t cur_idx = d->sym_in;
    d->sym_in = cur_idx + 1u;

    *out_c          = c;
    *out_g          = g;
    *out_good       = good;
    *out_ph         = ph;
    *out_bpwr       = bpwr_est;
    *out_need_w_upd = need_upd;
    if (out_slip)    *out_slip    = slip_req;
    if (out_sym_idx) *out_sym_idx = cur_idx;
}

/*
 * Backwards-compatible 1/2-antenna Step 1 wrapper (preserves existing host & inline callers).
 */
static inline void s2_ofdm_demod_pre_mrc_gathered(struct s2_ofdm_demod *d,
                                                  const int16_t *g0, const int16_t *g1,
                                                  int gathered_full, uint8_t gathered_ph,
                                                  float *out_c, float *out_g, int *out_good,
                                                  uint8_t *out_ph, float *out_bpwr,
                                                  int *out_need_w_upd, int *out_slip,
                                                  uint32_t *out_sym_idx)
{
    const int16_t *ptrs[S2_DEMOD_MAX_ANTS] = { g0, g1, (const int16_t *)0, (const int16_t *)0 };
    s2_ofdm_demod_pre_mrc_gathered_n(d, ptrs, gathered_full, gathered_ph, 0,
                                     out_c, out_g, out_good, out_ph, out_bpwr,
                                     out_need_w_upd, out_slip, out_sym_idx);
}

/*
 * Fast Step 3A (per symbol, AFTER CEVA-XC `sub_ofdm_mrc_combine` + 60-bin post-MRC gather):
 * Reads ONLY 60 contiguous gathered Z_MRC bins (`240 B = 7.5 cache lines`!):
 *   - Votes half-band sign `sgn_h[0..1]` on [0..23]
 *   - Packs `pkt->dl_iq[6]` from [24..26]
 *   - Updates smoothed RMS power, `inner_q15`, `evm_q15`, and 32-byte header from [27..58]
 *   - Fills `dsp_p` (`rot_hi_u32`, `rot_lo_u32`, `thr_i32`, `base_f`) for CEVA-XC `sub_ofdm_rot_slice`!
 */
static S2_DEMOD_NOINLINE void s2_ofdm_demod_prep_slice_dg(struct s2_ofdm_demod *d,
                                                         const int16_t *z_post,
                                                         const uint8_t  post_half[S2_OFDM_POST_DATA_N],
                                                         float c, float dg, int good,
                                                         uint8_t ph, float bpwr,
                                                         uint32_t sym_idx,
                                                         struct s2_ofdm_sym_pkt *pkt,
                                                         struct s2_ofdm_rot_slice_params *dsp_p)
{
    const int sh = d->sh;

    /* Build exact 15-pair Q15 piecewise linear-slope rotation tables matching CEVA-XC `sub_ofdm_rot_slice`:
     *   Pass 1A (upper half, f=0..479):   k_hi0 = 15.5 - (1 + sh), stepping +32 bins/pair
     *   Pass 1B (lower half, f=544..1023): k_lo0 = 559.5 - 1024 - (1 + sh), stepping +32 bins/pair
     * Only 3 trig calls total! Removes ALL residual timing slope dg = g - g_used at 0 extra DSP cycles! */
    float k_hi0 = 15.5f - (float)(1 + sh);
    float k_lo0 = -464.5f - (float)(1 + sh);
    float sn_hi0, cs_hi0, sn_lo0, cs_lo0, sn_d, cs_d;
    s2_sincosf_fast(-(c + dg * k_hi0), &sn_hi0, &cs_hi0);
    s2_sincosf_fast(-(c + dg * k_lo0), &sn_lo0, &cs_lo0);
    s2_sincosf_fast(-32.0f * dg, &sn_d, &cs_d);

    int32_t cs_hi_q = (int32_t)(cs_hi0 * 32767.0f), sn_hi_q = (int32_t)(sn_hi0 * 32767.0f);
    int32_t cs_lo_q = (int32_t)(cs_lo0 * 32767.0f), sn_lo_q = (int32_t)(sn_lo0 * 32767.0f);
    int32_t dcs_q   = (int32_t)(cs_d   * 32767.0f), dsn_q   = (int32_t)(sn_d   * 32767.0f);

    /* Recurrence: rot_next = rot * exp(-j*32*dg) = (cr*dcs - ci*dsn) + j*(ci*dcs + cr*dsn) */
    int32_t rh_r[15], rh_i[15], rl_r[15], rl_i[15];
    {
        int32_t hr = cs_hi_q, hi = sn_hi_q, lr = cs_lo_q, li = sn_lo_q;
        for (int p = 0; p < 15; p++) {
            rh_r[p] = hr; rh_i[p] = hi;
            rl_r[p] = lr; rl_i[p] = li;
            int32_t nhr = (hr * dcs_q - hi * dsn_q) >> 15;
            int32_t nhi = (hi * dcs_q + hr * dsn_q) >> 15;
            int32_t nlr = (lr * dcs_q - li * dsn_q) >> 15;
            int32_t nli = (li * dcs_q + lr * dsn_q) >> 15;
            hr = nhr; hi = nhi; lr = nlr; li = nli;
        }
    }

    /* 1. Soft amplitude-weighted 180-deg sign vote + coherent pilot amplitude on z_post[0..23].
     * When CP confirmed 0x2b1u known comb signs (`d->known_mode == 1`), there is NO half-band
     * 180-deg ambiguity across the DC hole -> vote all 24 pilots jointly (+3 dB sign-flip SNR
     * and eliminates lower/upper half cancellation in host SEQ_SYNC/SEQ_FILL correlation!). */
    int64_t vote_h[2] = { 0LL, 0LL };
    for (int half = 0; half < 2; half++) {
        int64_t vote = 0LL;
        for (int i = half * 12; i < half * 12 + 12; i++) {
            uint32_t f = (uint32_t)((k_s2_ofdm_pilots[i] + 1 + sh) & 1023);
            int32_t cr, ci;
            if (half == 0) {
                uint32_t p = (f >= 544u) ? ((f - 544u) >> 5) : 0u;
                if (p > 14u) p = 14u;
                cr = rl_r[p]; ci = rl_i[p];
            } else {
                uint32_t p = (f < 512u) ? (f >> 5) : 14u;
                if (p > 14u) p = 14u;
                cr = rh_r[p]; ci = rh_i[p];
            }
            int32_t zr = z_post[2 * i];
            int32_t zi = z_post[2 * i + 1];
            int32_t re = zr * cr - zi * ci;
            vote += (int64_t)k_s2_ofdm_pilot_signs[i] * (int64_t)re;
        }
        vote_h[half] = vote;
    }
    int32_t sgn_h[2] = { 1, 1 };
    int32_t pil_sum  = 0;                        /* pilots as sent, summed: the level of this very symbol */
    if (d->known_mode) {
        int64_t v_all = vote_h[0] + vote_h[1];
        int32_t s_all = (v_all < 0LL) ? -1 : 1;
        sgn_h[0] = s_all;
        sgn_h[1] = s_all;
        pil_sum  = s_all * (int32_t)(v_all >> 15);
    } else {
        sgn_h[0] = (vote_h[0] < 0LL) ? -1 : 1;
        sgn_h[1] = (vote_h[1] < 0LL) ? -1 : 1;
        pil_sum  = sgn_h[0] * (int32_t)(vote_h[0] >> 15) + sgn_h[1] * (int32_t)(vote_h[1] >> 15);
    }

    /* Bootstrap smoothed RMS on sym 0..1 from the sampled data bins (Q8 units, matches pow_avg) */
    if (d->pow_avg <= 1.0f || sym_idx <= 1u) {
        float p0 = 0.0f;
        for (int i = 0; i < (int)S2_OFDM_POST_DATA_N; i++) {
            float zr = (float)z_post[2 * (27 + i)]     * 256.0f;
            float zi = (float)z_post[2 * (27 + i) + 1] * 256.0f;
            p0 += zr * zr + zi * zi;
        }
        p0 *= (1.0f / (float)S2_OFDM_POST_DATA_N);
        d->pow_avg = (p0 > 1.0f) ? p0 : 1.0f;
    }

    /* Following: the weights change all the time, so the level comes from this symbol's pilots, not from an average */
    const int by_pilots = (d->ants == 4 && (d->track & S2_DEMOD_TRACK_FOLLOW) && good &&
                           pil_sum > 24 * 64 && S2_DEMOD_PILOT_RMS > 0.0f);
    if (by_pilots) {
        const float a = (float)pil_sum * (256.0f * S2_DEMOD_PILOT_RMS / 24.0f);
        d->pow_avg = a * a;
    }
    /* Noise-unbiased slicing scale from coherent post-MRC continual pilot amplitude (zero +|N|^2 bias!).
     * Zero-mean noise averages out across 24 pilots x 16 symbols, preventing outer 16-QAM points from
     * being pulled inside thr_q0 at low SNR; self-calibrated against data RMS when signal is clean. */
    const float pil_q8 = (float)pil_sum * (256.0f / 24.0f);
    if (good && pil_q8 > 256.0f * 8.0f) {
        if (d->pil_q8_avg <= 1.0f || sym_idx <= 1u) {
            d->pil_q8_avg = pil_q8;
            d->pil_step_n = 0u;
        } else {
            const int pstep = d->level && (pil_q8 > 1.414f * d->pil_q8_avg || 1.414f * pil_q8 < d->pil_q8_avg);
            d->pil_step_n = pstep ? (d->pil_step_n + 1u) : 0u;
            if (d->pil_step_n >= 2u) {
                d->pil_q8_avg = pil_q8;
                d->pil_step_n = 0u;
            } else {
                d->pil_q8_avg += (pil_q8 - d->pil_q8_avg) * (1.0f / 16.0f);
            }
        }
    } else if (!good && d->bad_streak >= 4u && d->pil_q8_avg > 256.0f * 8.0f &&
               pil_q8 > 256.0f * 8.0f && pil_q8 < 0.70f * d->pil_q8_avg) {
        /* Gentle relaxation during deep sustained fades so thr_q0 doesn't freeze above the constellation */
        d->pil_q8_avg += (pil_q8 - d->pil_q8_avg) * (1.0f / 32.0f);
    }

    float rms_q8 = by_pilots ? s2_sqrtf(d->pow_avg)
                 : (d->pil_q8_avg > 256.0f * 8.0f && d->pil_rms_ratio >= 0.65f && d->pil_rms_ratio <= 1.15f)
                 ? (d->pil_q8_avg * d->pil_rms_ratio)
                 : s2_sqrtf(d->pow_avg);
    if (rms_q8 < 256.0f) rms_q8 = 256.0f;
    float rms_q0  = rms_q8 * (1.0f / 256.0f);
    int32_t thr_q0 = (int32_t)(0.67f * rms_q0 + 0.5f);
    int32_t p_in   = (int32_t)(0.4472136f * rms_q0 + 0.5f);
    int32_t p_out  = (int32_t)(0.8944272f * rms_q0 + 0.5f);

    int32_t cs_lo = cs_lo_q * sgn_h[0], sn_lo = sn_lo_q * sgn_h[0];
    int32_t cs_hi = cs_hi_q * sgn_h[1], sn_hi = sn_hi_q * sgn_h[1];

    /* Populate CEVA-XC `sub_ofdm_rot_slice` control parameters!
     * Remember `vmpyxp_conj(z, rot)` computes `z * conj(rot) >> 15`:
     *   rot_hi/lo = {lo=+cs, hi=-sn}, and drot_32 = {lo=+cos(32*dg), hi=-sin(32*dg)} = {dcs_q, dsn_q}! */
    dsp_p->rot_hi_u32  = ((uint32_t)(uint16_t)s2_clamp_i16(-sn_hi) << 16) |
                         (uint32_t)(uint16_t)s2_clamp_i16(cs_hi);
    dsp_p->rot_lo_u32  = ((uint32_t)(uint16_t)s2_clamp_i16(-sn_lo) << 16) |
                         (uint32_t)(uint16_t)s2_clamp_i16(cs_lo);
    dsp_p->thr_i32     = thr_q0;
    dsp_p->base_f      = (uint32_t)((1 + sh - 444) & 1023);
    dsp_p->drot_32_u32 = ((uint32_t)(uint16_t)s2_clamp_i16(dsn_q) << 16) |
                         (uint32_t)(uint16_t)s2_clamp_i16(dcs_q);

    /* 2. Extract 3 normalized datalink QPSK symbols from z_post[24..26] (K=-9,-10,-11, lower half pair 14) */
    float sn_dl, cs_dl;
    s2_sincosf_fast(-(c - 10.0f * dg), &sn_dl, &cs_dl);
    int32_t dl_cr = (int32_t)(cs_dl * 32767.0f) * sgn_h[0];
    int32_t dl_ci = (int32_t)(sn_dl * 32767.0f) * sgn_h[0];
    float dl_sc = 4096.0f / rms_q0;
    for (int i = 0; i < 3; i++) {
        int32_t zr = z_post[2 * (24 + i)];
        int32_t zi = z_post[2 * (24 + i) + 1];
        int32_t re = (zr * dl_cr - zi * dl_ci) >> 15;
        int32_t im = (zr * dl_ci + zi * dl_cr) >> 15;
        pkt->dl_iq[2 * i]     = s2_clamp_i16((int32_t)((float)re * dl_sc));
        pkt->dl_iq[2 * i + 1] = s2_clamp_i16((int32_t)((float)im * dl_sc));
    }

    /* 3. Compute power / inner-ring / EVM telemetry on the sampled data bins z_post[27..66].
     * Pack signed rotations as int16 pairs for Cortex-M7 dual multiplies (SMUSD, SMUADX): ~50 us/chunk saved! */
    uint32_t rot_pk[32];
    for (int p = 0; p < 15; p++) {
        rot_pk[p]      = (uint32_t)(uint16_t)(rl_r[p] * sgn_h[0]) | ((uint32_t)(uint16_t)(rl_i[p] * sgn_h[0]) << 16);
        rot_pk[16 + p] = (uint32_t)(uint16_t)(rh_r[p] * sgn_h[1]) | ((uint32_t)(uint16_t)(rh_i[p] * sgn_h[1]) << 16);
    }
    const uint32_t *z_pk = (const uint32_t *)(const void *)(z_post + 2 * 27);
    uint64_t pw_u64    = 0ULL;
    uint64_t err_u64   = 0ULL;
    uint32_t axes_cnt  = 0u;
    for (int i = 0; i < (int)S2_OFDM_POST_DATA_N; i++) {
        const uint32_t tag = post_half[i];
        const uint32_t c   = rot_pk[(tag & 0x0fu) | ((tag >> 3) & 0x10u)];
        int32_t re = s2_smusd(z_pk[i], c) >> 15;
        int32_t im = s2_smuadx(z_pk[i], c) >> 15;
        int32_t ar = (re < 0) ? -re : re;
        int32_t ai = (im < 0) ? -im : im;
        uint8_t or0 = (ar > thr_q0) ? 1u : 0u;
        uint8_t oi0 = (ai > thr_q0) ? 1u : 0u;
        pw_u64 += (uint64_t)(int64_t)re * (uint64_t)(int64_t)re +
                  (uint64_t)(int64_t)im * (uint64_t)(int64_t)im;
        /* Axes test: min(|re|,|im|) < tan(22.5 deg) * max(|re|,|im|) (~100/241 = 0.4149) */
        int32_t hi_v = (ar > ai) ? ar : ai;
        int32_t lo_v = (ar < ai) ? ar : ai;
        if (lo_v * 241 < hi_v * 100) axes_cnt++;
        int32_t dr = ar - (or0 ? p_out : p_in);
        int32_t di = ai - (oi0 ? p_out : p_in);
        err_u64 += (uint64_t)(int64_t)dr * (uint64_t)(int64_t)dr +
                   (uint64_t)(int64_t)di * (uint64_t)(int64_t)di;
    }

    /* Convert Q0 power to Q8^2 units (x 65536) without libgcc __aeabi_ul2f (bare-metal CM7). */
    const float pw_f  = (float)(uint32_t)(pw_u64 >> 32) * 4294967296.0f + (float)(uint32_t)pw_u64;
    const float err_f = (float)(uint32_t)(err_u64 >> 32) * 4294967296.0f + (float)(uint32_t)err_u64;
    float pw_q8  = (pw_f * 65536.0f) * (1.0f / (float)S2_OFDM_POST_DATA_N);
    float bp_out = (d->pow_avg > 1.0f && d->bpwr_ref > 0.0f)
                 ? ((pw_q8 / d->pow_avg) * d->bpwr_ref) : bpwr;
    /* Update data pow_avg ONLY on good symbols so fades/noise never pull level off target
     * (S2_DEMOD_LEVEL: two consecutive good symbols > 3 dB off pow_avg snap immediately) */
    if (good) {
        const int step = d->level && d->pow_avg > 1.0f &&
                         (pw_q8 > 2.0f * d->pow_avg || 2.0f * pw_q8 < d->pow_avg);
        d->level_n = step ? (d->level_n + 1u) : 0u;
        if (by_pilots) {
            d->level_n = 0u;
        } else if (d->level_n >= 2u) {
            d->pow_avg = pw_q8;
            d->level_n = 0u;
        } else {
            d->pow_avg += (pw_q8 - d->pow_avg) * (1.0f / 64.0f);
        }
    } else {
        d->level_n = 0u;
    }

    const float sig_pw_q8 = rms_q8 * rms_q8;
    float mean_err = (err_f * 65536.0f) / ((float)S2_OFDM_POST_DATA_N * sig_pw_q8);
    if (good && mean_err < 0.015f && pil_q8 > 256.0f * 16.0f) {
        /* Self-calibrate pilot-to-data amplitude ratio in clean signal (noise < 1.5% of power) */
        float inst_r = s2_sqrtf(pw_q8) / pil_q8;
        if (inst_r >= 0.65f && inst_r <= 1.15f) {
            d->pil_rms_ratio += (inst_r - d->pil_rms_ratio) * (1.0f / 128.0f);
        }
    }
    if (d->evm_avg < 0.0f) d->evm_avg = mean_err;
    else d->evm_avg += (mean_err - d->evm_avg) * (1.0f / 256.0f);

    int32_t  ax_q15 = (((int32_t)(2u * axes_cnt) - (int32_t)S2_OFDM_POST_DATA_N) * 32767) / (int32_t)S2_OFDM_POST_DATA_N;
    uint32_t ev_q15 = (mean_err > 1.99f) ? 65535u : (uint32_t)(mean_err * 32768.0f);

    pkt->magic     = S2_OFDM_SYM_PKT_MAGIC;
    pkt->ph        = ph;
    pkt->flags     = (uint8_t)((good ? S2_OFDM_SYM_FLAG_GOOD : 0u) |
                               ((d->ants >= 2) ? S2_OFDM_SYM_FLAG_2ANT_MRC : 0u) |
                               ((d->ants == 4) ? S2_OFDM_SYM_FLAG_4ANT_MRC : 0u) |
                               S2_OFDM_SYM_FLAG_AXES |
                               (d->need_lock_flag ? S2_OFDM_SYM_FLAG_LOCK_RESET : 0u));
    d->need_lock_flag = 0u;
    pkt->sym_idx   = sym_idx;
    pkt->inner_q15 = (uint16_t)s2_clamp_i16(ax_q15);
    pkt->evm_q15   = (uint16_t)((ev_q15 > 65535u) ? 65535u : ev_q15);
    pkt->band_pwr  = bp_out;
#ifndef S2_RXLOG         /* s2_rxlog.h writes it instead */
    pkt->reserved  = 0u;
    S2_LEVEL_PUT(pkt);
#endif
}

static inline void s2_ofdm_demod_prep_slice(struct s2_ofdm_demod *d,
                                           const int16_t *z_post,
                                           const uint8_t  post_half[S2_OFDM_POST_DATA_N],
                                           float c, int good,
                                           uint8_t ph, float bpwr,
                                           uint32_t sym_idx,
                                           struct s2_ofdm_sym_pkt *pkt,
                                           struct s2_ofdm_rot_slice_params *dsp_p)
{
    s2_ofdm_demod_prep_slice_dg(d, z_post, post_half, c, 0.0f, good, ph, bpwr, sym_idx, pkt, dsp_p);
}

/* Host/offline bit-exact emulators matching CEVA-XC `sub_ofdm_gather` + `sub_ofdm_rot_slice` */
static inline void s2_ofdm_gather_emu(const int16_t *src_fft, int16_t *dst,
                                     const uint32_t *idx_bytes, uint32_t count)
{
    const uint32_t *s32 = (const uint32_t *)src_fft;
    uint32_t       *d32 = (uint32_t *)dst;
    for (uint32_t i = 0u; i < count; i++) {
        d32[i] = s32[idx_bytes[i] >> 2];
    }
}

static inline void s2_ofdm_rot_slice_emu(const int16_t *z_mrc,
                                        const struct s2_ofdm_rot_slice_params *p,
                                        uint8_t nib_out[448])
{
    int32_t r_hi_r = (int16_t)(p->rot_hi_u32 & 0xffffu);
    int32_t r_hi_i = (int16_t)(p->rot_hi_u32 >> 16);
    int32_t r_lo_r = (int16_t)(p->rot_lo_u32 & 0xffffu);
    int32_t r_lo_i = (int16_t)(p->rot_lo_u32 >> 16);
    int32_t thr    = p->thr_i32;

    for (int i = 0; i < 448; i++) nib_out[i] = 0u;
    for (int j = 0; j < S2_DEMOD_NB; j++) {
        int f = ((int)p->base_f + j) & 1023;
        int32_t zr = z_mrc[2 * f];
        int32_t zi = z_mrc[2 * f + 1];
        int32_t wr = (f < 512) ? r_hi_r : r_lo_r;
        int32_t wi = (f < 512) ? r_hi_i : r_lo_i;
        /* Exact CEVA-XC vmpyxp_conj(z, rot): z * conj(rot) >> 15 */
        int32_t re = (int16_t)((zr * wr + zi * wi) >> 15);
        int32_t im = (int16_t)((zi * wr - zr * wi) >> 15);
        int32_t ar = (re < 0) ? -re : re;
        int32_t ai = (im < 0) ? -im : im;
        uint8_t b  = (uint8_t)(((re >= 0) ? 1u : 0u) |
                               ((im >= 0) ? 2u : 0u) |
                               ((ar > thr) ? 4u : 0u) |
                               ((ai > thr) ? 8u : 0u));
        if ((j & 1) == 0) nib_out[j >> 1]  = b;
        else              nib_out[j >> 1] |= (uint8_t)(b << 4);
    }
}

#ifdef __cplusplus
}
#endif

#endif /* S2_OFDM_DEMOD_H */
