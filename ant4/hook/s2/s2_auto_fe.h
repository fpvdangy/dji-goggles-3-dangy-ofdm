/* SPDX-License-Identifier: MIT */
/*
 * s2_auto_fe.h — Autonomous bare-metal Sparrow2 AP RF/PHY Front-End Controller (Phase B).
 *
 * Runs directly on Sparrow2 AP (Cortex-M7 @ 416 MHz) with zero host (E3T) control loop
 * and zero libm / floating-point dependencies:
 *   1. Independent per-antenna (ANT0..ANT3) two-regime hysteresis AGC targeting
 *      the measured 280 LSB linear RFIC P1dB sweet spot (panic_peak = 1350, external
 *      FEM LNA bypass <=-1 dB / ON >=+9 dB hysteresis, 30 ms LNA cooldown).
 *   2. Local SHARERAM Gram-Schmidt per-antenna IQMC calibration -> 0x731948f0.
 *   3. Fast (<0.4 ms) 8-symbol sliding-window CP-boundary acquire -> even-aligned rd_samp
 *      (128-bit DDMA_IN safe) + initial live RXDFE NCO frequency snap.
 *   4. Per-chunk (1.25 ms / 32-symbol) early/on-time/late (-4/0/+4) CP timing tracker
 *      with 2-tick persistence and even +-2 sample slips + damped quantized live RXDFE
 *      NCO CFO tracking (patches L1C ITCM 0x71016862..0x71016869 with zero re-tune).
 *   5. Publishes 80-byte struct s2_ofdm_telem at S2_OFDM_TELEM_ADDR (0x733f0100).
 *
 * Strictly receive-only (never touches TXDFE 0x52080000..0x5209ffff) and strictly volatile.
 */
#ifndef S2_AUTO_FE_H
#define S2_AUTO_FE_H

#include <stdint.h>
#include "s2_hw.h"
#include "s2_cm7.h"
#include "s2_rxdfe.h"
#include "s2_l1c_amt.h"
#include "s2_usb_proto.h"

/* OpenOFDM OFDM constants at 27.000 MSPS */
#define S2_OFDM_NFFT         1024u
#define S2_OFDM_CP           32u
#define S2_OFDM_TSYM         1056u

/* Tuned AGC constants matching s2_loop_sim.py (wide 9 dB deadband prevents +-2 dB step ping-pong!) */
#define S2_AGC_TARGET_RMS   280u
#define S2_AGC_DEAD_LO      160u  /* -4.9 dB below 280 */
#define S2_AGC_DEAD_HI      450u  /* +4.1 dB above 280 */
#define S2_AGC_PANIC_PEAK   1450u
#define S2_AGC_MIN_DB       (-33) /* External FEM bypass (+18 dB RFIC comp) extends monotonic gain to -33 dB */
#define S2_AGC_MAX_DB       45
/* The AGC's top, S2_AGC_MAX_DB unless DEMOD_STREAM asks for less (a3 bits 24..31 without S2_DEMOD_GAIN_HOLD, view's
 * agc_max): at +45 dB the carriers around the DC hole come wrong in every symbol (the stripes of 2026-12-22) */
static int32_t g_s2_agc_cut_db;                 /* how far below S2_AGC_MAX_DB the top is (zero: no .data in the image) */
#define g_s2_agc_top_db (S2_AGC_MAX_DB - g_s2_agc_cut_db)
#define S2_AGC_LNA_LOW_MAX  8     /* External FEM LNA bypassed regime: -33..+8 dB (matches rfic.c) */
#define S2_AGC_LNA_HI_MIN   0     /* External FEM LNA high-gain regime: 0..+45 dB (matches rfic.c) */
#define S2_AGC_LNA_UP_THR   9     /* Bypass -> FEM ON threshold (+9 dB, 10 dB hysteresis) */
#define S2_AGC_LNA_DN_THR   (-1)  /* FEM ON -> Bypass threshold (-1 dB, 10 dB hysteresis) */
#define S2_AGC_LNA_CD_TICKS    48u /* 48 * 1.25 ms = 60 ms LNA cooldown */
#define S2_AGC_SETTLE_TICKS    32u /* 32 * 1.25 ms = 40 ms SPI settle hold on gain-up (zero ping-pong!) */
#define S2_AGC_SETTLE_DN_TICKS 16u /* 16 * 1.25 ms = 20 ms faster step-down on fade re-entry */

/* 4x8-bit RXDFE AGC scaling: with RXDFE d[34][19:16]=2 (+12 dB saturating left-shift before
 * the 0x30 >>6 packer -> net x_14>>4), S2_AGC_8B_RMS_MUL=16 aligns int8 [10..28] LSB (target
 * ~17.5, panic >= 90, hard >= 108, rail +-127) 1:1 onto 2-ant's 280 / 1450 RFIC operating point. */
#define S2_AGC_8B_RMS_MUL   16u
#define S2_AGC_8B_PK_MUL    16u
#define S2_AGC_8B_OVER_LO   90u
#define S2_AGC_8B_OVER_HI   108u

/* Minimum active RMS gate for CP acquire/track (8-bit +45 dB room noise floor is ~7-10 LSB with d[34] sh=2) */
#define S2_FE_MIN_RMS_8B    2u
#define S2_FE_MIN_RMS_16B   15u

/* CP coherence thresholds in Q10 (multi-antenna coherent CP sum scales noise std by 1/sqrt(n_ants)):
 * 350 Q10 on 4-ant 16-sym tone-cancelled acquire gives >10 sigma rejection of pure room noise
 * (0 false locks in 20+ s no-signal soak) while still locking cleanly below -1 dB/ant! */
#define S2_CP_COH_LOCK_Q10  240u
#define S2_CP_COH_ACQ_Q10   350u

static inline uint32_t s2_cp_coh_lock_thr(uint32_t n_ants)
{
    if (n_ants >= 3u) return S2_CP_COH_LOCK_Q10;
    return (n_ants == 2u) ? 280u : 340u;
}

static inline uint32_t s2_cp_coh_acq_thr(uint32_t n_ants)
{
    if (n_ants >= 3u) return S2_CP_COH_ACQ_Q10;
    return (n_ants == 2u) ? 420u : 480u;
}

struct s2_agc_ch {
    int32_t  gain_db;
    uint32_t lna_high;
    uint32_t lna_cd;
    uint32_t settle_hold;
    uint32_t lna_switches;
    uint32_t panic_streak;
};

struct s2_auto_fe {
    uint32_t ant_mask;       /* 0x04=ANT2, 0x08=ANT3, 0x0c=2-ant, 0x0f=4-ant (Door 2 4x16p or DUMP_DMA 4x8b) */
    uint32_t fmt_4x8b;       /* 1 when ant_mask == 0x0f in 4x8-bit packed DUMP_DMA mode */
    uint32_t fmt_4x16p;      /* 1 when ant_mask == 0x0f in Door 2 planar 16-bit DMA mode */
    uint32_t lane_stride;    /* Door 2 byte stride between planar antenna rings (0x40000 = 256 KiB) */
    uint32_t f_adc_hz;       /* 221000000 (AFE 0x21) or 247000000 (AFE 0x25) */
    uint32_t use_dsp_nco;    /* 1: keep HW RXDFE NCO frozen; CEVA-XC DSP NCO tracks CFO phase-continuously */
    uint32_t allow_acq;      /* 1: allow s2_auto_cp_acquire inside tick (0 while demod locked to avoid 180 us spike) */
    uint32_t tick_stride;    /* chunks per s2_auto_fe_tick call (1 = 1.25ms, 4 = 5ms -> saves ~120 us/chunk!) */
    uint32_t state;          /* 0=IDLE, 1=ACQ, 2=TRACK */
    uint32_t seq;
    uint32_t lock_ticks;
    uint32_t loss_ticks;
    uint32_t acq_cd;
    struct s2_agc_ch agc_a0;
    struct s2_agc_ch agc_a1;
    struct s2_agc_ch agc_a2;
    struct s2_agc_ch agc_a3;
    uint32_t agc_updates;
    uint32_t fs_hz;          /* ring sample rate: 27,000,000 (wide) or 17,000,000 (narrow) */
    int32_t  hw_nco_hz;      /* hardware RXDFE d[29] NCO offset (Hz; 0 when DSP NCO handles LO offset) */
    int32_t  dsp_nco_base_hz;/* expected baseband signal center in SHARERAM before DSP NCO (-lo_off + hw_nco) */
    int32_t  nco_init_hz;    /* net DC offset (hw_nco_hz - dsp_nco_base_hz = lo_off_hz) */
    int32_t  nco_hz;         /* net DC offset including tracked CFO (hw_nco_hz - dsp_nco_hz) */
    int32_t  cfo_resid_hz;
    int32_t  cfo_accum;      /* damped integral accumulator (units: Hz * 20) */
    int32_t  slip_total;
    uint32_t slip_count;
    uint32_t slip_rev;
    int32_t  last_slip_dir;  /* -1, 0, +1 */
    int32_t  slip_vote_dir;  /* -1, 0, +1 */
    uint32_t slip_vote_cnt;
    uint32_t slip_cd;
    uint32_t cp_coh_q10;
    uint32_t rms_a0;
    uint32_t rms_a1;
    uint32_t rms_a2;
    uint32_t rms_a3;
    uint32_t peak_a0;
    uint32_t peak_a1;
    uint32_t peak_a2;
    uint32_t peak_a3;
    uint32_t over_a0;
    uint32_t over_a1;
    uint32_t over_a2;        /* low16: count >= 1450, high16: count >= 1750 */
    uint32_t over_a3;
    uint32_t clip_pct[4];    /* per-antenna clipping percentage [0..100] */
    uint32_t clip_mask;      /* 4-bit clipping-excluded antenna mask with hysteresis (50%/25%) */
    int32_t  dc_i[4];        /* per-antenna mean I (in s2_ring_read_iq units) for DC-free CP corr */
    int32_t  dc_q[4];        /* per-antenna mean Q (in s2_ring_read_iq units) for DC-free CP corr */
    int16_t  dc_q4[4][2];    /* smoothed per-antenna mean IQ in int8<<4 (0.0625 LSB) for DSP UNPACK_4ANT */
    uint32_t dc_q4_valid;    /* 1 once dc_q4 IIR has been seeded */
    uint32_t cp_build_us;    /* mirrored from CP MRC ctrl for telemetry */
    uint32_t cp_builds;
    uint32_t share_q8;       /* packed 4 x uint8 combining share */
    uint32_t agc_peaks;      /* S2_DEMOD_AGC_PEAKS: panic needs >=3 samples & >=2 ticks post-change */
    uint32_t gain_hold;      /* S2_DEMOD_GAIN_HOLD: lock gain at gain_hold_db */
    int32_t  gain_hold_db;
    int32_t  good_db;        /* last gain that carried a clean signal (tune gain at first), see s2_agc_back */
    int32_t  good_last;
    uint32_t good_run;
    uint32_t agc_backs;
    uint32_t good_age;       /* AGC ticks since good_db was last confirmed */
    uint32_t over_n, over_bad; /* s2_agc_over_note: ticks of the window that runs, bad ones of them */
    uint32_t over_chain;     /* ticks left in which a further step may follow the last one */
    uint32_t over_lock;      /* ticks the rule waits after steps that did not help */
    uint32_t over_steps;
    int64_t  bg_re;          /* smoothed mid-symbol (delta=+512) lag-1024 CW correlation (8-sym scale) */
    int64_t  bg_im;
    uint32_t bg_valid;
    uint32_t bg_cp_mask;
};

/* Static BSS fold buffers for 4x-faster O(N/2) even-offset CP acquisition (6.3 KiB in AP DTCM) */
#define S2_OFDM_HALF_TSYM    (S2_OFDM_TSYM / 2u) /* 528 even offsets */
#define S2_OFDM_HALF_CP      (S2_OFDM_CP / 2u)   /* 16 even CP taps */
static int32_t g_s2_fe_fold_re[S2_OFDM_HALF_TSYM];
static int32_t g_s2_fe_fold_im[S2_OFDM_HALF_TSYM];
static int32_t g_s2_fe_fold_en[S2_OFDM_HALF_TSYM];

/* Freestanding 64-bit unsigned/signed division (zero libgcc/__aeabi_* runtime deps).
 * Kept out-of-line so 20+ non-hot call sites in AP don't duplicate the 64-step loop. */
#if defined(__GNUC__) || defined(__clang__)
static __attribute__((noinline, unused)) uint64_t s2_udiv64(uint64_t n, uint64_t d)
#else
static inline uint64_t s2_udiv64(uint64_t n, uint64_t d)
#endif
{
    if (d == 0ULL) return 0ULL;
    if (n <= 0xffffffffULL && d <= 0xffffffffULL) {
        return (uint64_t)((uint32_t)n / (uint32_t)d); /* Cortex-M7 hardware UDIV */
    }
    uint64_t q = 0ULL, r = 0ULL;
    for (int i = 63; i >= 0; i--) {
        r = (r << 1) | ((n >> i) & 1ULL);
        if (r >= d) {
            r -= d;
            q |= (1ULL << i);
        }
    }
    return q;
}

static inline int64_t s2_sdiv64(int64_t n, int64_t d)
{
    if (d == 0LL) return 0LL;
    int neg = ((n < 0LL) ^ (d < 0LL));
    uint64_t un = (n < 0LL) ? (uint64_t)(-n) : (uint64_t)n;
    uint64_t ud = (d < 0LL) ? (uint64_t)(-d) : (uint64_t)d;
    uint64_t q  = s2_udiv64(un, ud);
    return neg ? -(int64_t)q : (int64_t)q;
}

/* Exact 64-bit integer square root (pure integer, zero libm) */
static inline uint32_t s2_isqrt64(uint64_t x)
{
    uint64_t op  = x;
    uint64_t res = 0ULL;
    uint64_t one = 1ULL << 62;
    while (one > op) one >>= 2;
    while (one != 0ULL) {
        if (op >= res + one) {
            op  -= res + one;
            res += one << 1;
        }
        res >>= 1;
        one >>= 2;
    }
    return (uint32_t)res;
}

static inline uint32_t s2_abs32(int32_t v)
{
    return (v < 0) ? (uint32_t)(-v) : (uint32_t)v;
}

/*
 * Fast pure-integer atan2(im, re) -> OpenOFDM CP CFO in Q4 Hz (1/16 Hz units) for sample rate `fs_hz`.
 * Subcarrier spacing in Q4 Hz is exact for both 27 MS/s (421,875) and 17 MS/s (265,625) = fs_hz >> 6.
 */
static inline int32_t s2_atan2_cfo_q4_fs(int64_t re, int64_t im, uint32_t fs_hz)
{
    if (re == 0LL && im == 0LL) return 0;
    uint64_t ax = (re < 0LL) ? (uint64_t)(-re) : (uint64_t)re;
    uint64_t ay = (im < 0LL) ? (uint64_t)(-im) : (uint64_t)im;
    while (ax > 0x0000ffffULL || ay > 0x0000ffffULL) {
        ax >>= 1;
        ay >>= 1;
    }
    if (ax == 0ULL && ay == 0ULL) return 0;

    uint32_t mn = (uint32_t)((ax < ay) ? ax : ay);
    uint32_t mx = (uint32_t)((ax < ay) ? ay : ax);
    uint32_t q  = (mn << 15) / mx; /* 0..32768 */
    uint32_t oct = (uint32_t)(((uint64_t)q * (41720ULL - (((uint64_t)8952ULL * q) >> 15))) >> 15);
    if (oct > 32768u) oct = 32768u;

    int32_t ang;
    if (ax >= ay) {
        ang = (re >= 0LL) ? (int32_t)oct : (131072 - (int32_t)oct);
    } else {
        ang = (re >= 0LL) ? (65536 - (int32_t)oct) : (65536 + (int32_t)oct);
    }
    if (im < 0LL) ang = -ang;

    int32_t half_q4 = (int32_t)((fs_hz ? fs_hz : 27000000u) >> 7); /* (fs/1024 * 16) / 2 */
    return (int32_t)(((int64_t)ang * (int64_t)half_q4) >> 17);
}

static inline int32_t s2_atan2_cfo_hz(int64_t re, int64_t im)
{
    return s2_atan2_cfo_q4_fs(re, im, 27000000u) >> 4;
}

/* Unwrap modulo-subcarrier CP CFO estimate relative to known SHARERAM baseband offset `base_hz`
 * (e.g. +92,000 Hz wide or +58,000 Hz narrow when RFIC LO is offset and RXDFE d[29]=0). */
static inline int32_t s2_unwrap_cp_cfo_hz(int32_t raw_q4, int32_t base_hz, uint32_t fs_hz)
{
    int32_t sc_q4   = (int32_t)((fs_hz ? fs_hz : 27000000u) >> 6);
    int32_t half_q4 = sc_q4 >> 1;
    int32_t diff_q4 = raw_q4 - (base_hz << 4);
    int32_t k = (diff_q4 >= 0) ? ((diff_q4 + half_q4) / sc_q4) : ((diff_q4 - half_q4) / sc_q4);
    diff_q4 -= k * sc_q4;
    return diff_q4 >> 4;
}

/* Verify LK-installed lock-free atomic NCO hook @ 0x7101685c..0x7101686b, or standalone AMT Lite:
 *   movw r0, #0x89bc (0x10bcf648); movt r0, #0x7306 (0x3006f2c7); ldr r0,[r0] + nop (0xbf006800)
 * Never patches live executing L1C ITCM instructions -> zero torn-instruction asserts! */
static inline int s2_auto_nco_sig_ok(void)
{
    if (s2_amt_lite_active()) return 1;
    return (S2_REG32(0x7101685cu) == 0x10bcf648u &&
            S2_REG32(0x71016860u) == 0x3006f2c7u &&
            S2_REG32(0x71016864u) == 0xbf006800u);
}

/* Read current atomic 32-bit hardware RXDFE NCO frequency (Hz) from SHARERAM or AMT Lite mailbox */
static inline int32_t s2_auto_nco_read_hz(uint32_t f_adc_hz)
{
    if (s2_amt_lite_active()) {
        const volatile struct s2_amt_lite_mailbox *mb =
            (const volatile struct s2_amt_lite_mailbox *)(uintptr_t)S2_AMT_LITE_MAILBOX_GLOBAL;
        int32_t step = (int32_t)mb->tune.nco_step;
        return (int32_t)(((int64_t)step * (int64_t)f_adc_hz) >> 32);
    }
    if (!s2_auto_nco_sig_ok()) return 0;
    int32_t step = (int32_t)S2_REG32(S2_L1C_NCO_STEP_ADDR);
    return (int32_t)(((int64_t)step * (int64_t)f_adc_hz) >> 32);
}

/* Live-update hardware RXDFE NCO frequency (Hz) via atomic SHARERAM store or AMT Lite mailbox */
static inline int s2_auto_nco_write_hz(int32_t nco_hz, uint32_t f_adc_hz)
{
    if (!s2_auto_nco_sig_ok() || f_adc_hz == 0u) return -1;
    if (nco_hz >  2000000) nco_hz =  2000000;
    if (nco_hz < -2000000) nco_hz = -2000000;
    int64_t num = ((int64_t)nco_hz) << 32;
    int64_t half = (int64_t)(f_adc_hz >> 1);
    int64_t step64 = (num >= 0LL) ? s2_sdiv64(num + half, (int64_t)f_adc_hz)
                                  : s2_sdiv64(num - half, (int64_t)f_adc_hz);
    if (s2_amt_lite_active()) {
        return s2_amt_lite_rpc_fast(S2_AMT_LITE_SET_NCO, (uint32_t)step64, 0u, 0u);
    }
    S2_REG32(S2_L1C_NCO_STEP_ADDR) = (uint32_t)step64;
    cm7_dsb();
    return 0;
}

/* Program hardware RXDFE IQMC table @ 0x731948f0 for a single antenna mask (0x04=ANT2, 0x08=ANT3) */
static inline void s2_auto_write_iqmc_ant(uint32_t ant_mask, uint32_t enable, int16_t w5, uint16_t w6)
{
    if (s2_amt_lite_active()) return;
    for (uint32_t band = 0u; band < 3u; band++) {
        for (uint32_t ant = 0u; ant < 4u; ant++) {
            if (!(ant_mask & (1u << ant))) continue;
            uint32_t e = 0x731948f0u + band * 0x120u + ant * 0x24u;
            S2_REG32(e + 0x90u) = 4u;
            S2_REG32(e + 0x94u) = 0u;
            S2_REG32(e + 0x98u) = 0u;
            S2_REG32(e + 0x9cu) = 0u;
            S2_REG32(e + 0xa0u) = 0x01ffu;
            S2_REG32(e + 0xa4u) = (uint32_t)(uint16_t)w5;
            S2_REG32(e + 0xa8u) = (uint32_t)w6;
            S2_REG32(e + 0xacu) = 0u;
            S2_REG16(e + 0xb0u) = (uint16_t)(enable ? 1u : 0u);
        }
    }
    cm7_dsb();
}

/*
 * Local SHARERAM Gram-Schmidt per-antenna IQMC calibration (ANT2 = W0, ANT3 = W1).
 * Inspects `nsamps` 8-byte samples starting at `ring_base` (strided by 2 -> ~150 us for 16384),
 * computes exact (w5, w6) in pure 64-bit integer math, programs 0x731948f0 per antenna,
 * and returns packed `(w6 << 16) | (uint16_t)w5` in `*out_a2` / `*out_a3`.
 */
static inline void s2_auto_iqmc_cal_shareram(uint32_t ring_base, uint32_t nsamps,
                                             uint32_t *out_a2, uint32_t *out_a3)
{
    const volatile uint32_t *ring = (const volatile uint32_t *)(uintptr_t)ring_base;
    uint32_t packed[2] = { 0x08000000u, 0x08000000u };
    uint32_t step = (nsamps >= 8192u) ? 2u : 1u;
    uint32_t cnt  = nsamps / step;
    if (cnt < 256u) {
        if (out_a2) *out_a2 = packed[0];
        if (out_a3) *out_a3 = packed[1];
        return;
    }

    for (uint32_t a = 0u; a < 2u; a++) {
        int64_t sum_i = 0LL, sum_q = 0LL;
        for (uint32_t n = 0u; n < nsamps; n += step) {
            uint32_t w = ring[(n << 1) + a];
            sum_i += (int16_t)(w & 0xffffu);
            sum_q += (int16_t)(w >> 16);
        }
        int32_t mi = (int32_t)s2_sdiv64(sum_i, (int64_t)cnt);
        int32_t mq = (int32_t)s2_sdiv64(sum_q, (int64_t)cnt);

        int64_t vi = 0LL, vq = 0LL, cov = 0LL;
        for (uint32_t n = 0u; n < nsamps; n += step) {
            uint32_t w = ring[(n << 1) + a];
            int32_t di = (int32_t)(int16_t)(w & 0xffffu) - mi;
            int32_t dq = (int32_t)(int16_t)(w >> 16) - mq;
            vi  += (int64_t)di * di;
            vq  += (int64_t)dq * dq;
            cov += (int64_t)di * dq;
        }
        /* Require mean RMS >= 40 LSB before calibrating so pure thermal noise stays in unity bypass */
        uint64_t min_var = (uint64_t)cnt * 800ULL;
        uint32_t mask = (a == 0u) ? 0x04u : 0x08u;
        if ((uint64_t)vi < min_var || (uint64_t)vq < min_var) {
            s2_auto_write_iqmc_ant(mask, 0u, 0, 0x0800u);
            packed[a] = 0x08000000u;
            continue;
        }

        /* c_iq in Q15 = (cov << 15) / vi, clamped to +-0.35 (+-11469) */
        int64_t c_q15 = s2_sdiv64(cov << 15, vi);
        if (c_q15 >  11469LL) c_q15 =  11469LL;
        if (c_q15 < -11469LL) c_q15 = -11469LL;

        /* rho^2 in Q15 = (cov * c_q15) / vq, clamped to 0.1225 (4014) */
        int64_t rho2_q15 = s2_sdiv64(cov * c_q15, vq);
        if (rho2_q15 < 0LL) rho2_q15 = 0LL;
        if (rho2_q15 > 4014LL) rho2_q15 = 4014LL;

        /* g_q in Q11 (0x0800 = 1.0) = sqrt( (vi * 32768 * 2^22) / (vq * (32768 - rho2_q15)) ) */
        int64_t denom = (vq * (32768LL - rho2_q15)) >> 15;
        if (denom < 1LL) denom = 1LL;
        /* Shift vi/denom safely so (vi_s << 22) never overflows uint64_t */
        uint64_t num64 = (uint64_t)vi;
        uint64_t den64 = (uint64_t)denom;
        while (num64 > 0x000003ffffffffffULL) { num64 >>= 1; den64 >>= 1; }
        if (den64 == 0ULL) den64 = 1ULL;
        uint32_t g_q11 = s2_isqrt64(s2_udiv64(num64 << 22, den64));
        if (g_q11 < 1331u) g_q11 = 1331u; /* 0.65 * 2048 */
        if (g_q11 > 3072u) g_q11 = 3072u; /* 1.50 * 2048 */

        int64_t w5_64 = -(((int64_t)g_q11 * c_q15) >> 15);
        if (w5_64 >  1024LL) w5_64 =  1024LL;
        if (w5_64 < -1024LL) w5_64 = -1024LL;
        int16_t  w5 = (int16_t)w5_64;
        uint16_t w6 = (uint16_t)g_q11;

        s2_auto_write_iqmc_ant(mask, 1u, w5, w6);
        packed[a] = ((uint32_t)w6 << 16) | (uint16_t)w5;
    }

    if (out_a2) *out_a2 = packed[0];
    if (out_a3) *out_a3 = packed[1];
}

/* Compute damped AGC step (dB) around target = 280 LSB (wide 9 dB deadband [160..450]) */
static inline int32_t s2_agc_step_db(uint32_t rms, uint32_t peak)
{
    if (peak >= 1750u) return -12;
    if (peak >= S2_AGC_PANIC_PEAK) return -8;
    if (rms >= S2_AGC_DEAD_LO && rms <= S2_AGC_DEAD_HI) return 0;

    if (rms > S2_AGC_DEAD_HI) {
        if (rms > 1579u) return -12;
        if (rms > 1117u) return -9;
        if (rms >  790u) return -6;
        if (rms >  580u) return -4;
        return -2;
    } else {
        if (rms <  50u) return 10;
        if (rms <  85u) return 6;
        if (rms < 120u) return 4;
        return 2;
    }
}

#define S2_AGC_PANIC_HARD   1750u
#define S2_AGC_PEAK_MIN     3u
#define S2_AGC_PANIC_AFTER  2u

static inline int32_t s2_agc_step_db_peaks(uint32_t rms, uint32_t over)
{
    if ((over >> 16) >= S2_AGC_PEAK_MIN) return -12;
    if ((over & 0xffffu) >= S2_AGC_PEAK_MIN) return -8;
    return s2_agc_step_db(rms, 0u);
}

static inline int s2_agc_ch_apply(struct s2_agc_ch *ch, int32_t step)
{
    if (step == 0) return 0;

    int32_t desired = ch->gain_db + step;
    if (desired < S2_AGC_MIN_DB) desired = S2_AGC_MIN_DB;
    if (desired > g_s2_agc_top_db) desired = g_s2_agc_top_db;

    int32_t next_g = desired;
    if (!ch->lna_high) {
        /* Currently in external FEM bypassed regime [-33..+8 dB] */
        if (desired >= S2_AGC_LNA_UP_THR && ch->lna_cd == 0u) {
            ch->lna_high = 1u;
            ch->lna_cd   = S2_AGC_LNA_CD_TICKS;
            ch->lna_switches++;
            next_g = (desired > S2_AGC_LNA_UP_THR) ? desired : S2_AGC_LNA_UP_THR;
        } else if (next_g > S2_AGC_LNA_LOW_MAX) {
            next_g = S2_AGC_LNA_LOW_MAX;
        }
    } else {
        /* Currently in external FEM LNA ON regime [0..+45 dB] */
        if (desired <= S2_AGC_LNA_DN_THR && ch->lna_cd == 0u) {
            ch->lna_high = 0u;
            ch->lna_cd   = S2_AGC_LNA_CD_TICKS;
            ch->lna_switches++;
            next_g = (desired < S2_AGC_LNA_DN_THR) ? desired : S2_AGC_LNA_DN_THR;
        } else if (next_g < S2_AGC_LNA_HI_MIN) {
            next_g = S2_AGC_LNA_HI_MIN;
        }
    }

    if (next_g == ch->gain_db) return 0;
    const int stepping_down = (next_g < ch->gain_db);
    ch->gain_db     = next_g;
    ch->settle_hold = stepping_down ? S2_AGC_SETTLE_DN_TICKS : S2_AGC_SETTLE_TICKS;
    return 1;
}

/* One tick (1.25 ms * dt) of independent per-antenna two-regime hysteresis AGC */
static inline int s2_agc_ch_tick_dt(struct s2_agc_ch *ch, uint32_t rms, uint32_t peak, uint32_t dt)
{
    if (dt == 0u) dt = 1u;
    if (ch->lna_cd > 0u) ch->lna_cd = (ch->lna_cd > dt) ? (ch->lna_cd - dt) : 0u;
    if (ch->settle_hold > 0u) {
        ch->settle_hold = (ch->settle_hold > dt) ? (ch->settle_hold - dt) : 0u;
        /* Allow immediate panic drop even during settle_hold if severely clipping */
        if (peak < 1750u) return 0;
    }
    return s2_agc_ch_apply(ch, s2_agc_step_db(rms, peak));
}

/* Impulse-debounced AGC tick (S2_DEMOD_AGC_PEAKS): rejects single-tick interference bursts by
 * requiring 3 consecutive ticks (15 ms) of soft panic or 2 consecutive ticks (10 ms) of hard clip! */
static inline int s2_agc_ch_tick_peaks_dt(struct s2_agc_ch *ch, uint32_t rms, uint32_t over, uint32_t dt)
{
    if (dt == 0u) dt = 1u;
    if (ch->lna_cd > 0u) ch->lna_cd = (ch->lna_cd > dt) ? (ch->lna_cd - dt) : 0u;
    const uint32_t ov_lo = over & 0xffffu;
    const uint32_t ov_hi = over >> 16;
    if (ov_hi >= S2_AGC_PEAK_MIN || ov_lo >= S2_AGC_PEAK_MIN) {
        if (ch->panic_streak < 16u) ch->panic_streak++;
    } else {
        ch->panic_streak = 0u;
    }
    uint32_t eff_over = 0u;
    if (ov_hi >= 16u) {
        /* Severe sustained rail saturation (>=12.5% of samples at rail, e.g. close VTX power-on
         * after max-gain no-signal soak): step down immediately without impulse-debounce delay! */
        eff_over = over;
    } else if (ov_hi >= S2_AGC_PEAK_MIN && ch->panic_streak >= 2u) {
        eff_over = over;
    } else if (ov_lo >= S2_AGC_PEAK_MIN && ch->panic_streak >= 3u) {
        eff_over = ov_lo;
    }
    if (ch->settle_hold > 0u) {
        ch->settle_hold = (ch->settle_hold > dt) ? (ch->settle_hold - dt) : 0u;
        if (ov_hi < 16u &&
            ((eff_over >> 16) < S2_AGC_PEAK_MIN ||
             ch->settle_hold + S2_AGC_PANIC_AFTER > S2_AGC_SETTLE_TICKS)) {
            return 0;
        }
    }
    int changed = s2_agc_ch_apply(ch, s2_agc_step_db_peaks(rms, eff_over));
    if (changed) ch->panic_streak = 0u;
    return changed;
}

static inline int s2_agc_ch_tick(struct s2_agc_ch *ch, uint32_t rms, uint32_t peak)
{
    return s2_agc_ch_tick_dt(ch, rms, peak, 1u);
}

/* Gain memory against a stuck AGC. Without signal the AGC climbs to +45 dB on the noise. When a near transmitter comes
 * back, the analog stages before the sampler saturate: the samples stay small (rms 5..12 int8 at +45 dB, no clipping),
 * so the rms AGC sees nothing too loud and keeps the gain while the symbols carry nothing. So the gain is remembered
 * whenever the demodulator's error stays clean for S2_AGC_GOOD_CHUNKS ticks without a gain change, and every demod
 * restart (which happens when the signal returns) goes back to that gain if the AGC stands more than S2_AGC_BACK_DB
 * above it. A weak signal that really needs more gain is reached again within a few AGC steps. */
#define S2_AGC_GOOD_EVM     0.0631f /* -12 dB */
#define S2_AGC_GOOD_CHUNKS  32u     /* AGC ticks: 160 ms at a tick every 4th chunk */
#define S2_AGC_BACK_DB      6

static inline void s2_agc_good_note(struct s2_auto_fe *fe, float evm_avg)
{
    if (fe->agc_a2.gain_db != fe->good_last) {
        fe->good_last = fe->agc_a2.gain_db;
        fe->good_run  = 0u;
        return;
    }
    if (evm_avg < 0.0f || evm_avg >= S2_AGC_GOOD_EVM) { fe->good_run = 0u; return; }
    if (fe->good_run < S2_AGC_GOOD_CHUNKS) fe->good_run++;
    if (fe->good_run >= S2_AGC_GOOD_CHUNKS) { fe->good_db = fe->good_last; fe->good_age = 0u; }
}

static inline void s2_auto_apply_gain(uint32_t ant_mask, int32_t gain_db);

/* The overload these guard against has a signal far above the noise: at +45 dB the noise alone is int8 rms 1..2, a signal
 * that carries nothing at rms 8 or more is ~15 dB above it. A weak signal at the edge of range stays below. */
#define S2_AGC_STRONG_RMS   8u
#define S2_AGC_BACK_MAX_DB  12      /* at most so far down with one restart */
#define S2_AGC_GOOD_TICKS   2000u   /* 10 s: a good_db not confirmed for so long is forgotten */

static inline uint32_t s2_agc_max_rms(const struct s2_auto_fe *fe)
{
    uint32_t m = fe->rms_a2 > fe->rms_a3 ? fe->rms_a2 : fe->rms_a3;
    if (fe->fmt_4x8b || fe->fmt_4x16p) {
        if (fe->rms_a0 > m) m = fe->rms_a0;
        if (fe->rms_a1 > m) m = fe->rms_a1;
    }
    if (!fe->fmt_4x8b) {
        m /= 20u;   /* 16-bit (2-ant or Door 2 4-ant): the 280 target stands for int8 14 */
    }
    return m;
}

static inline void s2_agc_set_all(struct s2_auto_fe *fe, int32_t g)
{
    if (g > g_s2_agc_top_db) g = g_s2_agc_top_db;
    const uint32_t hi = (g >= S2_AGC_LNA_HI_MIN) ? 1u : 0u;
    struct s2_agc_ch *ch[4] = { &fe->agc_a0, &fe->agc_a1, &fe->agc_a2, &fe->agc_a3 };
    for (uint32_t a = 0u; a < 4u; a++) {
        if (ch[a]->lna_high != hi) ch[a]->lna_switches++;
        ch[a]->gain_db     = g;
        ch[a]->lna_high    = hi;
        ch[a]->settle_hold = S2_AGC_SETTLE_TICKS;
        ch[a]->lna_cd      = S2_AGC_LNA_CD_TICKS;
    }
    fe->good_last = g;
    fe->good_run  = 0u;
    s2_auto_apply_gain(fe->ant_mask, g);
    fe->agc_updates++;
}

/* 1: the gain went back towards good_db. Called before the demodulator starts anew, so the new gain is in its first
 * symbols. Only for a signal that is strong (a restart at the edge of range must not throw the gain back to what it was
 * near by), by at most 12 dB, and only with a good_db that is recent. */
static inline int s2_agc_back(struct s2_auto_fe *fe)
{
    if (fe->gain_hold || fe->good_age >= S2_AGC_GOOD_TICKS || fe->agc_a2.gain_db <= fe->good_db + S2_AGC_BACK_DB ||
        s2_agc_max_rms(fe) < S2_AGC_STRONG_RMS) return 0;
    int32_t g = fe->good_db;
    if (g < fe->agc_a2.gain_db - S2_AGC_BACK_MAX_DB) g = fe->agc_a2.gain_db - S2_AGC_BACK_MAX_DB;
    s2_agc_set_all(fe, g);
    fe->agc_backs++;
    return 1;
}

/* Overload without a restart. The analog stages saturate before the sampler: the samples stay at rms 8..22, inside the
 * dead band, so the rms AGC holds the gain while the symbols carry nothing, and the demodulator need not start anew.
 * One AGC tick each: a tick counts when the gain is high, the signal strong and the error bad (or there is none). After
 * a window of 32 ticks (160 ms) with three quarters of them so, the gain goes 12 dB down; within 64 ticks after such a
 * step another may follow down to the low LNA range. Steps that end without a clean window lock the rule for 2 s, the
 * normal AGC brings the gain back up meanwhile; so a signal that is bad for another reason costs one try every 2 s. */
#define S2_AGC_OVER_DB      40
#define S2_AGC_OVER_WIN     32u
#define S2_AGC_OVER_STEP    12
#define S2_AGC_OVER_CHAIN   64u
#define S2_AGC_OVER_LOCK    400u
#define S2_AGC_OVER_EVM     0.1f    /* -10 dB */

/* 1: the gain was stepped down */
static inline int s2_agc_over_note(struct s2_auto_fe *fe, float evm_avg, int lost)
{
    if (fe->good_age < S2_AGC_GOOD_TICKS) fe->good_age++;               /* ages also while the signal is lost */
    if (fe->over_lock) { fe->over_lock--; return 0; }
    if (fe->over_chain && !--fe->over_chain) fe->over_lock = S2_AGC_OVER_LOCK;  /* the last step did not help */
    const int32_t g   = fe->agc_a2.gain_db;
    const int32_t min = fe->over_chain ? S2_AGC_LNA_HI_MIN : S2_AGC_OVER_DB;
    const int bad     = lost || evm_avg < 0.0f || evm_avg >= S2_AGC_OVER_EVM;
    if (fe->gain_hold || g < min || s2_agc_max_rms(fe) < S2_AGC_STRONG_RMS) {
        fe->over_n = fe->over_bad = 0u;
        return 0;
    }
    fe->over_n++;
    fe->over_bad += bad ? 1u : 0u;
    if (fe->over_n < S2_AGC_OVER_WIN) return 0;
    const int over = 4u * fe->over_bad >= 3u * fe->over_n;
    fe->over_n = fe->over_bad = 0u;
    if (!over) { fe->over_chain = 0u; return 0; }                     /* clean again: done */
    int32_t to = g - S2_AGC_OVER_STEP;
    if (to < S2_AGC_LNA_HI_MIN) to = S2_AGC_LNA_HI_MIN;
    if (to >= g) return 0;
    s2_agc_set_all(fe, to);
    fe->over_steps++;
    fe->over_chain = S2_AGC_OVER_CHAIN;
    return 1;
}

#ifdef S2_AP_RELOCK
static uint32_t g_s2_relock_counts;     /* s2_relock_counts() */
#endif

static inline void s2_auto_fe_publish_telem(const struct s2_auto_fe *fe,
                                            uint32_t overruns, uint32_t dsp_us, uint32_t chunks_sent)
{
    volatile struct s2_ofdm_telem *tm = (volatile struct s2_ofdm_telem *)(uintptr_t)S2_OFDM_TELEM_ADDR;
    tm->magic        = S2_OFDM_TELEM_MAGIC;
    tm->seq          = fe->seq;
    tm->state        = fe->state;
    tm->gain_a2      = fe->agc_a2.gain_db;
    tm->gain_a3      = fe->agc_a3.gain_db;
    tm->rms_a2       = fe->rms_a2;
    tm->rms_a3       = fe->rms_a3;
    tm->peak_a2      = fe->peak_a2;
    tm->peak_a3      = fe->peak_a3;
    tm->nco_hz       = fe->nco_hz;
    tm->cfo_resid_hz = fe->cfo_resid_hz;
    tm->slip_total   = fe->slip_total;
    tm->slip_count   = fe->slip_count;
    tm->slip_rev     = fe->slip_rev;
    tm->cp_coh_q10   = fe->cp_coh_q10;
    tm->overruns     = overruns;
    tm->dsp_us       = dsp_us;
    tm->agc_updates  = fe->agc_updates;
    tm->lna_switches = fe->agc_a0.lna_switches + fe->agc_a1.lna_switches +
                       fe->agc_a2.lna_switches + fe->agc_a3.lna_switches;
    tm->chunks_sent  = chunks_sent;
    tm->gain_a0      = fe->agc_a0.gain_db;
    tm->gain_a1      = fe->agc_a1.gain_db;
    tm->rms_a0       = fe->rms_a0;
    tm->rms_a1       = fe->rms_a1;
    tm->peak_a0      = fe->peak_a0;
    tm->peak_a1      = fe->peak_a1;
    tm->ant_mask     = fe->ant_mask;
    tm->clip_mask    = fe->clip_mask;
    tm->cp_build_us  = fe->cp_build_us;
    tm->cp_builds    = fe->cp_builds;
    tm->share_q8     = fe->share_q8;
#ifdef S2_AP_RELOCK
    tm->reserved_d1  = g_s2_relock_counts;
#else
    tm->reserved_d1  = 0u;
#endif
    cm7_dsb();
}

static inline void s2_auto_apply_gain(uint32_t ant_mask, int32_t gain_db)
{
    if (s2_amt_lite_active()) {
        (void)s2_amt_lite_rpc_fast(S2_AMT_LITE_SET_GAIN, ant_mask,
                                   (uint32_t)gain_db, (uint32_t)gain_db);
        return;
    }
    s2_l1c_set_ant_gain_db(ant_mask, (int16_t)gain_db);
    if (S2_REG32(S2_L1C_AMT_SCHED_HOOK) == S2_L1C_AMT_SCHED_BR &&
        S2_REG32(S2_L1C_AMT_TRAMP_CTL) == 0xadu) {
        s2_l1c_tramp_set_ctl(S2_L1C_AMT_CTL_ONESHOT_AC);
    }
}

/* Independent per-pair RFIC gain update on standalone L1C (port0=0x03: A0/A1, port1=0x0c: A2/A3). */
static inline void s2_auto_apply_gain_pair(uint32_t pair_mask, int32_t gain_even_db, int32_t gain_odd_db)
{
    if (s2_amt_lite_active()) {
        (void)s2_amt_lite_rpc_fast(S2_AMT_LITE_SET_GAIN, pair_mask,
                                   (uint32_t)gain_even_db, (uint32_t)gain_odd_db);
    }
}

static inline void s2_auto_fe_init(struct s2_auto_fe *fe, uint32_t ant_mask)
{
    uint8_t *p = (uint8_t *)fe;
    for (uint32_t i = 0u; i < sizeof(*fe); i++) p[i] = 0u;

    fe->ant_mask    = ant_mask ? ant_mask : 0x0cu;
    fe->fmt_4x16p   = ((fe->ant_mask & 0x0fu) == 0x0fu && s2_door2_active()) ? 1u : 0u;
    fe->fmt_4x8b    = ((fe->ant_mask & 0x0fu) == 0x0fu && !fe->fmt_4x16p) ? 1u : 0u;
    fe->lane_stride = fe->fmt_4x16p ? S2_DOOR2_LANE_STRIDE : 0u;
    fe->f_adc_hz    = ((S2_REG32(S2_AFE_BASE + 0x120u) & 0xffu) == 0x21u) ? 221000000u : 247000000u;
    fe->use_dsp_nco = s2_amt_lite_active() ? 1u : 0u;
    fe->allow_acq   = 1u;
    fe->tick_stride = 1u;
    fe->state       = 1u; /* ACQ */

    int32_t g2 = 10, g3 = 10;
    if (s2_amt_lite_active()) {
        const volatile struct s2_amt_lite_mailbox *mb =
            (const volatile struct s2_amt_lite_mailbox *)(uintptr_t)S2_AMT_LITE_MAILBOX_GLOBAL;
        g2 = mb->tune.gain_db;
        g3 = mb->tune.gain_db;
    } else {
        g2 = (int32_t)s2_l1c_read_ant_gain_db(2u);
        g3 = (int32_t)s2_l1c_read_ant_gain_db(3u);
    }
    if (g2 < S2_AGC_MIN_DB || g2 > S2_AGC_MAX_DB) g2 = 10;
    if (g3 < S2_AGC_MIN_DB || g3 > S2_AGC_MAX_DB) g3 = 10;
    fe->agc_a0.gain_db  = g2;
    fe->agc_a0.lna_high = (g2 >= S2_AGC_LNA_HI_MIN) ? 1u : 0u;
    fe->agc_a1.gain_db  = g2;
    fe->agc_a1.lna_high = (g2 >= S2_AGC_LNA_HI_MIN) ? 1u : 0u;
    fe->agc_a2.gain_db  = g2;
    fe->agc_a2.lna_high = (g2 >= S2_AGC_LNA_HI_MIN) ? 1u : 0u;
    fe->agc_a3.gain_db  = g3;
    fe->agc_a3.lna_high = (g3 >= S2_AGC_LNA_HI_MIN) ? 1u : 0u;

    fe->good_db     = g2;
    fe->good_last   = g2;

    fe->hw_nco_hz       = s2_auto_nco_read_hz(fe->f_adc_hz);
    fe->fs_hz           = 27000000u;
    fe->dsp_nco_base_hz = 0;
    if (s2_amt_lite_active()) {
        const volatile struct s2_amt_lite_mailbox *mb =
            (const volatile struct s2_amt_lite_mailbox *)(uintptr_t)S2_AMT_LITE_MAILBOX_GLOBAL;
        if (mb->tune.resampler_step > 0x30000000u) fe->fs_hz = 17000000u;
        int32_t lo_off_hz = ((int32_t)mb->tune.lo_khz - (int32_t)mb->tune.center_khz) * 1000;
        if (lo_off_hz >= -500000 && lo_off_hz <= 500000) {
            fe->dsp_nco_base_hz = fe->hw_nco_hz - lo_off_hz;
        }
    }
    fe->nco_init_hz = fe->hw_nco_hz - fe->dsp_nco_base_hz;
    fe->nco_hz      = fe->nco_init_hz;
    s2_auto_fe_publish_telem(fe, 0u, 0u, 0u);
}

static inline void s2_auto_nco_limits(const struct s2_auto_fe *fe, int32_t *lo_out, int32_t *hi_out)
{
    int32_t lo = fe->nco_init_hz - 100000;
    int32_t hi = fe->nco_init_hz + 100000;
    if (lo < -1500000) lo = -1500000;
    if (hi >  1500000) hi =  1500000;
    *lo_out = lo;
    *hi_out = hi;
}

/* Clamp fe->nco_hz within +-100 kHz of initial tuned frequency (and +-1.5 MHz abs).
 * On stock L1C: writes lock-free atomic desc[29] SHARERAM hook.
 * On standalone AMT Lite: updates fe->nco_hz in RAM ONLY — hardware RXDFE NCO stays frozen
 * (zero phase/inter-antenna jump!), and CEVA-XC OP_OFDM_NCO_MIX_2ANT tracks smoothly to < 1 Hz! */
static inline void s2_auto_nco_apply_delta(struct s2_auto_fe *fe, int32_t delta_hz)
{
    int32_t next = fe->nco_hz + delta_hz;
    int32_t lo, hi;
    s2_auto_nco_limits(fe, &lo, &hi);
    if (next < lo) next = lo;
    if (next > hi) next = hi;
    fe->nco_hz = next;
    if (!fe->use_dsp_nco) {
        (void)s2_auto_nco_write_hz(fe->nco_hz, fe->f_adc_hz);
    }
}

static inline void s2_ring_read_iq(const volatile uint32_t *ring, uint32_t idx,
                                   uint32_t fmt_4x8b, uint32_t ant,
                                   int32_t *out_i, int32_t *out_q)
{
    if (fmt_4x8b) {
        uint32_t w  = ring[(idx << 1) + (ant >> 1)];
        uint32_t sh = (ant & 1u) << 4;
        /* RXDFE 8-bit packed mode truncates toward -inf (-0.5 LSB DC bias); 2*x+1 cancels it exactly */
        *out_i = ((int32_t)(int8_t)((w >> sh) & 0xffu) << 1) + 1;
        *out_q = ((int32_t)(int8_t)((w >> (sh + 8u)) & 0xffu) << 1) + 1;
    } else {
        uint32_t w = ring[(idx << 1) + (ant & 1u)];
        *out_i = (int32_t)(int16_t)(w & 0xffffu);
        *out_q = (int32_t)(int16_t)(w >> 16);
    }
}

/* Pick strongest non-clipped active antenna index (0..3 in 4x8b mode, 0..1 in 2x16b mode) */
static inline uint32_t s2_auto_fe_best_ant(const struct s2_auto_fe *fe, uint32_t *out_rms)
{
    if (fe->fmt_4x8b) {
        const uint32_t rms[4] = { fe->rms_a0, fe->rms_a1, fe->rms_a2, fe->rms_a3 };
        uint32_t best = 0u, best_r = 0u;
        int found_unclipped = 0;
        for (uint32_t a = 0u; a < 4u; a++) {
            if (fe->clip_mask & (1u << a)) continue;
            if (!found_unclipped || rms[a] > best_r) {
                best = a; best_r = rms[a]; found_unclipped = 1;
            }
        }
        if (!found_unclipped) {
            for (uint32_t a = 0u; a < 4u; a++) {
                if (rms[a] > best_r) { best = a; best_r = rms[a]; }
            }
        }
        if (out_rms) *out_rms = best_r;
        return best;
    }
    uint32_t aw = 0u;
    if ((fe->ant_mask & 0x0cu) == 0x08u) {
        aw = 1u;
    } else if ((fe->ant_mask & 0x0cu) == 0x0cu && fe->rms_a3 > fe->rms_a2) {
        aw = 1u;
    }
    if (out_rms) *out_rms = (aw == 0u) ? fe->rms_a2 : fe->rms_a3;
    return aw;
}

/* Return bitmask of active non-clipped antennas for multi-antenna CP correlation (bits 0..3 in 4-ant, 0..1 in 2x16b) */
static inline uint32_t s2_auto_fe_cp_ant_mask(const struct s2_auto_fe *fe, uint32_t *out_n_ants,
                                              uint32_t *out_max_rms)
{
    uint32_t mask = 0u, n = 0u, max_r = 0u;
    if (fe->fmt_4x8b || fe->fmt_4x16p) {
        const uint32_t rms[4] = { fe->rms_a0, fe->rms_a1, fe->rms_a2, fe->rms_a3 };
        mask = 0x0fu & ~fe->clip_mask;
        if (mask == 0u) mask = 0x0fu;
        for (uint32_t a = 0u; a < 4u; a++) {
            if (!(mask & (1u << a))) continue;
            n++;
            if (rms[a] > max_r) max_r = rms[a];
        }
    } else {
        uint32_t all = 0u;
        if (fe->ant_mask & 0x04u) all |= 1u;
        if (fe->ant_mask & 0x08u) all |= 2u;
        if (all == 0u) all = 1u;
        mask = all & ~fe->clip_mask;
        if (mask == 0u) mask = all;
        if (mask & 1u) { n++; if (fe->rms_a2 > max_r) max_r = fe->rms_a2; }
        if (mask & 2u) { n++; if (fe->rms_a3 > max_r) max_r = fe->rms_a3; }
    }
    if (out_n_ants)  *out_n_ants  = n;
    if (out_max_rms) *out_max_rms = max_r;
    return mask;
}

/* Per-antenna clipping exclusion with hysteresis:
 * exclude when clip_pct >= 50% AND another active chain has >= 1/64 power (rms*8 >= max_rms);
 * re-admit once clip_pct < 25%. Never excludes all active chains. */
static inline void s2_auto_fe_update_clip_mask(struct s2_auto_fe *fe)
{
    const uint32_t is_4ant = (fe->fmt_4x8b || fe->fmt_4x16p) ? 1u : 0u;
    const uint32_t na = is_4ant ? 4u : (((fe->ant_mask & 0x0cu) == 0x0cu) ? 2u : 1u);
    if (na < 2u) { fe->clip_mask = 0u; return; }
    uint32_t rms[4];
    if (is_4ant) {
        rms[0] = fe->rms_a0; rms[1] = fe->rms_a1; rms[2] = fe->rms_a2; rms[3] = fe->rms_a3;
    } else {
        rms[0] = fe->rms_a2; rms[1] = fe->rms_a3; rms[2] = 0u; rms[3] = 0u;
    }
    uint32_t max_rms = 0u;
    for (uint32_t a = 0u; a < na; a++) {
        if (rms[a] > max_rms) max_rms = rms[a];
    }
    uint32_t min_other = (max_rms + 7u) >> 3; /* sqrt(1/64) = 1/8 of max RMS */
    uint32_t min_floor = fe->fmt_4x8b ? 4u : 32u;
    if (min_other < min_floor) min_other = min_floor;

    uint32_t mask = fe->clip_mask & ((1u << na) - 1u);
    for (uint32_t a = 0u; a < na; a++) {
        if (mask & (1u << a)) {
            if (fe->clip_pct[a] < 25u) mask &= ~(1u << a);
        } else if (fe->clip_pct[a] >= 50u) {
            int have_other = 0;
            for (uint32_t b = 0u; b < na; b++) {
                if (b == a) continue;
                if (fe->clip_pct[b] < 50u && rms[b] >= min_other) { have_other = 1; break; }
            }
            if (have_other) mask |= (1u << a);
        }
    }
    if (mask == ((1u << na) - 1u)) mask = 0u;
    fe->clip_mask = mask;
}

#ifdef S2_AP_LEVEL
/* for the HUD's level word: each antenna's average power without its DC, as an RMS in int8 steps x16 (4x8b only) */
static uint32_t g_s2_level_rms16[4];
#endif

/* Measure 2-ant (2x16b) or 4-ant (4x8b) RMS, Peak, over-threshold counts, and clipping % over 128 samples */
static inline void s2_auto_fe_measure_rms(struct s2_auto_fe *fe, uint32_t ring_base,
                                          uint32_t ring_mask, uint32_t start_samp, uint32_t n_samps)
{
    const volatile uint32_t *ring = (const volatile uint32_t *)(uintptr_t)ring_base;
    uint32_t step = (n_samps >= 128u) ? (n_samps >> 7) : 1u;
    if (step == 33u) step = 31u; /* avoid exact divisor of T_SYM=1056 (32*33) */
    uint32_t cnt = 0u;

    if (fe->fmt_4x16p) {
        /* Door 2 4-antenna planar 16-bit IQ (exact 12-bit [-2048..+2047] scale, matching 2-ant 16-bit!) */
        uint32_t pk[4] = { 0u, 0u, 0u, 0u };
        uint32_t ov[4] = { 0u, 0u, 0u, 0u };
        uint32_t rms_out[4] = { 0u, 0u, 0u, 0u };
        const uint32_t lstr = fe->lane_stride ? fe->lane_stride : S2_DOOR2_LANE_STRIDE;
        for (uint32_t a = 0u; a < 4u; a++) {
            const volatile uint32_t *lring = (const volatile uint32_t *)(uintptr_t)(ring_base + a * lstr);
            uint64_t s2 = 0ULL;
            int32_t  si = 0, sq = 0;
            uint32_t cl = 0u;
            cnt = 0u;
            for (uint32_t k = 0u; k < n_samps && cnt < 256u; k += step, cnt++) {
                uint32_t idx = (start_samp + k) & ring_mask;
                uint32_t w   = lring[idx];
                int32_t  iv  = (int16_t)(w & 0xffffu);
                int32_t  qv  = (int16_t)(w >> 16);
                uint32_t ai  = s2_abs32(iv), aq = s2_abs32(qv);
                uint32_t m   = (ai > aq) ? ai : aq;
                if (m > pk[a]) pk[a] = m;
                if (m >= S2_AGC_PANIC_PEAK) ov[a] += 1u + ((m >= S2_AGC_PANIC_HARD) ? 0x10000u : 0u);
                if (m >= 1800u) cl++;
                si += iv;
                sq += qv;
                s2 += (uint64_t)(int64_t)(iv * iv + qv * qv);
            }
            if (cnt > 0u) {
                int32_t icnt = (int32_t)cnt;
                int32_t mi = si / icnt;
                int32_t mq = sq / icnt;
                fe->dc_i[a] = mi;
                fe->dc_q[a] = mq;
                int32_t mi_q4 = (si * 16) / icnt;
                int32_t mq_q4 = (sq * 16) / icnt;
                if (mi_q4 >  32767) mi_q4 =  32767; else if (mi_q4 < -32767) mi_q4 = -32767;
                if (mq_q4 >  32767) mq_q4 =  32767; else if (mq_q4 < -32767) mq_q4 = -32767;
                if (!fe->dc_q4_valid) {
                    fe->dc_q4[a][0] = (int16_t)mi_q4;
                    fe->dc_q4[a][1] = (int16_t)mq_q4;
                } else {
                    fe->dc_q4[a][0] = (int16_t)(fe->dc_q4[a][0] + ((mi_q4 - (int32_t)fe->dc_q4[a][0]) >> 2));
                    fe->dc_q4[a][1] = (int16_t)(fe->dc_q4[a][1] + ((mq_q4 - (int32_t)fe->dc_q4[a][1]) >> 2));
                }
                fe->clip_pct[a] = (cl * 100u) / cnt;
                int64_t mean_p = (int64_t)s2_udiv64(s2, (uint64_t)cnt) -
                                 ((int64_t)mi * mi + (int64_t)mq * mq);
                rms_out[a] = (mean_p > 0LL) ? s2_isqrt64((uint64_t)mean_p) : 0u;
            }
        }
        fe->dc_q4_valid = 1u;
        fe->rms_a0  = rms_out[0]; fe->rms_a1  = rms_out[1]; fe->rms_a2  = rms_out[2]; fe->rms_a3  = rms_out[3];
        fe->peak_a0 = pk[0];      fe->peak_a1 = pk[1];      fe->peak_a2 = pk[2];      fe->peak_a3 = pk[3];
        fe->over_a0 = ov[0];      fe->over_a1 = ov[1];      fe->over_a2 = ov[2];      fe->over_a3 = ov[3];
        s2_auto_fe_update_clip_mask(fe);
        return;
    }

    if (fe->fmt_4x8b) {
        uint64_t s2[4] = { 0ULL, 0ULL, 0ULL, 0ULL };
        int32_t  si[4] = { 0, 0, 0, 0 };
        int32_t  sq[4] = { 0, 0, 0, 0 };
        uint32_t pk[4] = { 0u, 0u, 0u, 0u };
        uint32_t ov[4] = { 0u, 0u, 0u, 0u };
        uint32_t cl[4] = { 0u, 0u, 0u, 0u };
        for (uint32_t k = 0u; k < n_samps && cnt < 256u; k += step, cnt++) {
            uint32_t idx = (start_samp + k) & ring_mask;
            uint32_t w0  = ring[(idx << 1) + 0u];
            uint32_t w1  = ring[(idx << 1) + 1u];
            int32_t iv[4] = {
                (int8_t)(w0 & 0xffu), (int8_t)((w0 >> 16) & 0xffu),
                (int8_t)(w1 & 0xffu), (int8_t)((w1 >> 16) & 0xffu)
            };
            int32_t qv[4] = {
                (int8_t)((w0 >> 8) & 0xffu), (int8_t)((w0 >> 24) & 0xffu),
                (int8_t)((w1 >> 8) & 0xffu), (int8_t)((w1 >> 24) & 0xffu)
            };
            for (uint32_t a = 0u; a < 4u; a++) {
                uint32_t ai = s2_abs32(iv[a]), aq = s2_abs32(qv[a]);
                uint32_t m  = (ai > aq) ? ai : aq;
                if (m > pk[a]) pk[a] = m;
                if (m >= S2_AGC_8B_OVER_LO) ov[a] += 1u + ((m >= S2_AGC_8B_OVER_HI) ? 0x10000u : 0u);
                if (m >= 120u) cl[a]++;
                si[a] += (iv[a] << 1) + 1;
                sq[a] += (qv[a] << 1) + 1;
                s2[a] += (uint64_t)(int64_t)(iv[a] * iv[a] + qv[a] * qv[a]);
            }
        }
        if (cnt > 0u) {
            int32_t icnt = (int32_t)cnt;
            for (uint32_t a = 0u; a < 4u; a++) {
                fe->dc_i[a] = si[a] / icnt;
                fe->dc_q[a] = sq[a] / icnt;
                /* Exact mean(int8) * 16 for CEVA-XC UNPACK_4ANT pre-NCO DC subtraction:
                 * si[a] = sum(2*x + 1), so sum(x) = (si[a] - icnt) / 2 -> mean(x)*16 = (si[a] - icnt)*8 / icnt */
                int32_t mi_q4 = ((si[a] - icnt) * 8) / icnt;
                int32_t mq_q4 = ((sq[a] - icnt) * 8) / icnt;
                if (!fe->dc_q4_valid) {
                    fe->dc_q4[a][0] = (int16_t)mi_q4;
                    fe->dc_q4[a][1] = (int16_t)mq_q4;
                } else {
                    fe->dc_q4[a][0] = (int16_t)(fe->dc_q4[a][0] + ((mi_q4 - (int32_t)fe->dc_q4[a][0]) >> 2));
                    fe->dc_q4[a][1] = (int16_t)(fe->dc_q4[a][1] + ((mq_q4 - (int32_t)fe->dc_q4[a][1]) >> 2));
                }
                fe->clip_pct[a] = (cl[a] * 100u) / cnt;
#ifdef S2_AP_LEVEL
                {   /* finer than rms_a* below: one whole int8 step is up to 6 dB on a weak signal */
                    int64_t mi = (int64_t)si[a] - icnt, mq = (int64_t)sq[a] - icnt;    /* 2 * sum(x) */
                    int64_t pw = (int64_t)s2_udiv64(s2[a] * 256ULL, (uint64_t)cnt) -
                                 (int64_t)s2_udiv64((uint64_t)(mi * mi + mq * mq) * 64ULL, (uint64_t)cnt * cnt);
                    g_s2_level_rms16[a] = (pw > 0LL) ? s2_isqrt64((uint64_t)pw) : 0u;
                }
#endif
                /* Remove exact 0-Hz DC power (mean(x)^2, using mi_q4/mq_q4 rather than 2*x+1 dc_i/dc_q
                 * which biased DC^2 by +0.5 LSB per axis!) so LO leakage never skews AGC or min_rms. */
                int64_t dc2 = ((int64_t)mi_q4 * mi_q4 + (int64_t)mq_q4 * mq_q4) >> 8;
                int64_t mean_p = (int64_t)s2_udiv64(s2[a], (uint64_t)cnt) - dc2;
                uint32_t r = (mean_p > 0LL) ? s2_isqrt64((uint64_t)mean_p) : 0u;
                if (a == 0u) fe->rms_a0 = r;
                else if (a == 1u) fe->rms_a1 = r;
                else if (a == 2u) fe->rms_a2 = r;
                else fe->rms_a3 = r;
            }
            fe->dc_q4_valid = 1u;
        }
        fe->peak_a0 = pk[0]; fe->peak_a1 = pk[1]; fe->peak_a2 = pk[2]; fe->peak_a3 = pk[3];
        fe->over_a0 = ov[0]; fe->over_a1 = ov[1]; fe->over_a2 = ov[2]; fe->over_a3 = ov[3];
        s2_auto_fe_update_clip_mask(fe);
        return;
    }

    uint64_t s2_a2 = 0ULL, s2_a3 = 0ULL;
    int32_t  si_a2 = 0, sq_a2 = 0, si_a3 = 0, sq_a3 = 0;
    uint32_t pk_a2 = 0u, pk_a3 = 0u;
    uint32_t ov_a2 = 0u, ov_a3 = 0u;
    uint32_t cl_a2 = 0u, cl_a3 = 0u;

    for (uint32_t k = 0u; k < n_samps && cnt < 256u; k += step, cnt++) {
        uint32_t idx = (start_samp + k) & ring_mask;
        uint32_t w0  = ring[(idx << 1) + 0u];
        uint32_t w1  = ring[(idx << 1) + 1u];

        int32_t i2 = (int16_t)(w0 & 0xffffu);
        int32_t q2 = (int16_t)(w0 >> 16);
        uint32_t a2 = s2_abs32(i2);
        uint32_t b2 = s2_abs32(q2);
        uint32_t m2 = (a2 > b2) ? a2 : b2;
        if (m2 > pk_a2) pk_a2 = m2;
        if (m2 >= S2_AGC_PANIC_PEAK) ov_a2 += 1u + ((m2 >= S2_AGC_PANIC_HARD) ? 0x10000u : 0u);
        if (m2 >= 1800u) cl_a2++;
        si_a2 += i2; sq_a2 += q2;
        s2_a2 += (uint64_t)(int64_t)(i2 * i2 + q2 * q2);

        int32_t i3 = (int16_t)(w1 & 0xffffu);
        int32_t q3 = (int16_t)(w1 >> 16);
        uint32_t a3 = s2_abs32(i3);
        uint32_t b3 = s2_abs32(q3);
        uint32_t m3 = (a3 > b3) ? a3 : b3;
        if (m3 > pk_a3) pk_a3 = m3;
        if (m3 >= S2_AGC_PANIC_PEAK) ov_a3 += 1u + ((m3 >= S2_AGC_PANIC_HARD) ? 0x10000u : 0u);
        if (m3 >= 1800u) cl_a3++;
        si_a3 += i3; sq_a3 += q3;
        s2_a3 += (uint64_t)(int64_t)(i3 * i3 + q3 * q3);
    }

    if (cnt > 0u) {
        int32_t icnt = (int32_t)cnt;
        fe->dc_i[0] = si_a2 / icnt; fe->dc_q[0] = sq_a2 / icnt;
        fe->dc_i[1] = si_a3 / icnt; fe->dc_q[1] = sq_a3 / icnt;
        fe->dc_i[2] = 0; fe->dc_q[2] = 0; fe->dc_i[3] = 0; fe->dc_q[3] = 0;
        int64_t p2 = (int64_t)s2_udiv64(s2_a2, (uint64_t)cnt) -
                     ((int64_t)fe->dc_i[0] * fe->dc_i[0] + (int64_t)fe->dc_q[0] * fe->dc_q[0]);
        int64_t p3 = (int64_t)s2_udiv64(s2_a3, (uint64_t)cnt) -
                     ((int64_t)fe->dc_i[1] * fe->dc_i[1] + (int64_t)fe->dc_q[1] * fe->dc_q[1]);
        fe->rms_a2  = (p2 > 0LL) ? s2_isqrt64((uint64_t)p2) : 0u;
        fe->rms_a3  = (p3 > 0LL) ? s2_isqrt64((uint64_t)p3) : 0u;
        fe->clip_pct[0] = (cl_a2 * 100u) / cnt;
        fe->clip_pct[1] = (cl_a3 * 100u) / cnt;
        fe->clip_pct[2] = 0u;
        fe->clip_pct[3] = 0u;
    }
    fe->rms_a0  = 0u; fe->rms_a1  = 0u;
    fe->peak_a0 = 0u; fe->peak_a1 = 0u;
    fe->peak_a2 = pk_a2;
    fe->peak_a3 = pk_a3;
    fe->over_a2 = ov_a2;
    fe->over_a3 = ov_a3;
    s2_auto_fe_update_clip_mask(fe);
}

/*
 * Multi-antenna 2-stage coarse-to-fine CP-boundary acquisition (up to 16 symbols = +6 dB over
 * 4-sym acquire, <0.5 ms on CM7 -> never approaches the 2.43 ms RXDFE ring depth!):
 *   - Stage 1 (coarse): stride 8 samples (132 offsets x up to 16 syms) + circular mean subtraction
 *     (cancels LO leakage / CW tones at ANY NCO offset!) + 4-tap boxcar (32-sample CP).
 *   - Stage 2 (fine): stride 2 samples over +-10 samples around coarse peak (26 taps -> 11 even
 *     offsets, 16-tap exact CP boxcar) for exact 128-bit DDMA-aligned boundary & CFO snap.
 */
static inline void s2_auto_cp_sample_pair(uint32_t ring_base, uint32_t ring_mask,
                                          const struct s2_auto_fe *fe, uint32_t cp_mask,
                                          uint32_t idx0, uint32_t idx1,
                                          int32_t *out_re, int32_t *out_im, int32_t *out_en)
{
    int32_t re = 0, im = 0, en = 0;
    const int32_t *dc_i = fe->dc_i;
    const int32_t *dc_q = fe->dc_q;
    if (fe->fmt_4x16p) {
        const uint32_t lstr = fe->lane_stride ? fe->lane_stride : S2_DOOR2_LANE_STRIDE;
        for (uint32_t a = 0u; a < 4u; a++) {
            if (!(cp_mask & (1u << a))) continue;
            const volatile uint32_t *lring = (const volatile uint32_t *)(uintptr_t)(ring_base + a * lstr);
            uint32_t w0 = lring[idx0];
            uint32_t w1 = lring[idx1];
            int32_t a0 = (int32_t)(int16_t)(w0 & 0xffffu) - dc_i[a];
            int32_t b0 = (int32_t)(int16_t)(w0 >> 16) - dc_q[a];
            int32_t a1 = (int32_t)(int16_t)(w1 & 0xffffu) - dc_i[a];
            int32_t b1 = (int32_t)(int16_t)(w1 >> 16) - dc_q[a];
            re += a0 * a1 + b0 * b1;
            im += a0 * b1 - b0 * a1;
            en += (a0 * a0 + b0 * b0 + a1 * a1 + b1 * b1) >> 1;
        }
        (void)ring_mask;
        *out_re = re;
        *out_im = im;
        *out_en = en;
        return;
    }
    /* Single 64-bit LDRD AXI load per sample (2x fewer uncached SHARERAM transactions vs 2x LDR) */
    const volatile uint64_t *ring64 = (const volatile uint64_t *)(uintptr_t)ring_base;
    const uint64_t q0 = ring64[idx0];
    const uint64_t q1 = ring64[idx1];
    if (fe->fmt_4x8b) {
        if (cp_mask & 0x03u) {
            uint32_t w0 = (uint32_t)q0;
            uint32_t w1 = (uint32_t)q1;
            if (cp_mask & 0x01u) {
                int32_t a0 = ((int32_t)(int8_t)(w0 & 0xffu) << 1) + 1 - dc_i[0];
                int32_t b0 = ((int32_t)(int8_t)((w0 >> 8) & 0xffu) << 1) + 1 - dc_q[0];
                int32_t a1 = ((int32_t)(int8_t)(w1 & 0xffu) << 1) + 1 - dc_i[0];
                int32_t b1 = ((int32_t)(int8_t)((w1 >> 8) & 0xffu) << 1) + 1 - dc_q[0];
                re += a0 * a1 + b0 * b1;
                im += a0 * b1 - b0 * a1;
                en += (a0 * a0 + b0 * b0 + a1 * a1 + b1 * b1) >> 1;
            }
            if (cp_mask & 0x02u) {
                int32_t a0 = ((int32_t)(int8_t)((w0 >> 16) & 0xffu) << 1) + 1 - dc_i[1];
                int32_t b0 = ((int32_t)(int8_t)((w0 >> 24) & 0xffu) << 1) + 1 - dc_q[1];
                int32_t a1 = ((int32_t)(int8_t)((w1 >> 16) & 0xffu) << 1) + 1 - dc_i[1];
                int32_t b1 = ((int32_t)(int8_t)((w1 >> 24) & 0xffu) << 1) + 1 - dc_q[1];
                re += a0 * a1 + b0 * b1;
                im += a0 * b1 - b0 * a1;
                en += (a0 * a0 + b0 * b0 + a1 * a1 + b1 * b1) >> 1;
            }
        }
        if (cp_mask & 0x0cu) {
            uint32_t w0 = (uint32_t)(q0 >> 32);
            uint32_t w1 = (uint32_t)(q1 >> 32);
            if (cp_mask & 0x04u) {
                int32_t a0 = ((int32_t)(int8_t)(w0 & 0xffu) << 1) + 1 - dc_i[2];
                int32_t b0 = ((int32_t)(int8_t)((w0 >> 8) & 0xffu) << 1) + 1 - dc_q[2];
                int32_t a1 = ((int32_t)(int8_t)(w1 & 0xffu) << 1) + 1 - dc_i[2];
                int32_t b1 = ((int32_t)(int8_t)((w1 >> 8) & 0xffu) << 1) + 1 - dc_q[2];
                re += a0 * a1 + b0 * b1;
                im += a0 * b1 - b0 * a1;
                en += (a0 * a0 + b0 * b0 + a1 * a1 + b1 * b1) >> 1;
            }
            if (cp_mask & 0x08u) {
                int32_t a0 = ((int32_t)(int8_t)((w0 >> 16) & 0xffu) << 1) + 1 - dc_i[3];
                int32_t b0 = ((int32_t)(int8_t)((w0 >> 24) & 0xffu) << 1) + 1 - dc_q[3];
                int32_t a1 = ((int32_t)(int8_t)((w1 >> 16) & 0xffu) << 1) + 1 - dc_i[3];
                int32_t b1 = ((int32_t)(int8_t)((w1 >> 24) & 0xffu) << 1) + 1 - dc_q[3];
                re += a0 * a1 + b0 * b1;
                im += a0 * b1 - b0 * a1;
                en += (a0 * a0 + b0 * b0 + a1 * a1 + b1 * b1) >> 1;
            }
        }
    } else {
        if (cp_mask & 0x01u) {
            uint32_t w0 = (uint32_t)q0;
            uint32_t w1 = (uint32_t)q1;
            int32_t a0 = (int32_t)(int16_t)(w0 & 0xffffu) - dc_i[0];
            int32_t b0 = (int32_t)(int16_t)(w0 >> 16) - dc_q[0];
            int32_t a1 = (int32_t)(int16_t)(w1 & 0xffffu) - dc_i[0];
            int32_t b1 = (int32_t)(int16_t)(w1 >> 16) - dc_q[0];
            re += a0 * a1 + b0 * b1;
            im += a0 * b1 - b0 * a1;
            en += (a0 * a0 + b0 * b0 + a1 * a1 + b1 * b1) >> 1;
        }
        if (cp_mask & 0x02u) {
            uint32_t w0 = (uint32_t)(q0 >> 32);
            uint32_t w1 = (uint32_t)(q1 >> 32);
            int32_t a0 = (int32_t)(int16_t)(w0 & 0xffffu) - dc_i[1];
            int32_t b0 = (int32_t)(int16_t)(w0 >> 16) - dc_q[1];
            int32_t a1 = (int32_t)(int16_t)(w1 & 0xffffu) - dc_i[1];
            int32_t b1 = (int32_t)(int16_t)(w1 >> 16) - dc_q[1];
            re += a0 * a1 + b0 * b1;
            im += a0 * b1 - b0 * a1;
            en += (a0 * a0 + b0 * b0 + a1 * a1 + b1 * b1) >> 1;
        }
    }
    (void)ring_mask;
    *out_re = re;
    *out_im = im;
    *out_en = en;
}

/* Exact variance-preserving CP coherence denominator under a CW tone: sqrt(E_tot^2 - P_tone^2).
 * Cancelling CW correlation leaves cross-terms (2 * P_tone * P_noise + P_noise^2 = E_tot^2 - P_tone^2),
 * so normalizing by sqrt(E_tot^2 - P_tone^2) keeps the exact zero-tone false-alarm distribution! */
static inline uint64_t s2_cp_eff_en(uint64_t tot_en, uint64_t tone_en)
{
    if (tot_en == 0ULL) return 1ULL;
    uint64_t floor_en = (tot_en >> 2) + 1ULL;
    if (tone_en >= tot_en) return floor_en;
    uint64_t eff = (uint64_t)s2_isqrt64(tot_en * tot_en - tone_en * tone_en);
    return (eff > floor_en) ? eff : floor_en;
}

__attribute__((noinline))
static int s2_auto_cp_acquire(struct s2_auto_fe *fe, uint32_t ring_base,
                              uint32_t ring_mask, uint32_t base_samp,
                              uint32_t *rd_samp, uint32_t wr_samp)
{
    enum { COARSE_N = 132u, COARSE_CP = 4u, FINE_OFFS = 9u, FINE_TAPS = 24u };
    uint32_t avail_samps = (wr_samp - base_samp) & ring_mask;
    uint32_t n_acq_syms  = 4u;
    if (avail_samps < (ring_mask >> 1)) {
        if (avail_samps >= 17u * S2_OFDM_TSYM)      n_acq_syms = 16u;
        else if (avail_samps >= 9u * S2_OFDM_TSYM)  n_acq_syms = 8u;
    }

    s2_auto_fe_measure_rms(fe, ring_base, ring_mask, base_samp, n_acq_syms * S2_OFDM_TSYM);

    uint32_t n_cp_ants = 1u, active_rms = 0u;
    const uint32_t cp_mask = s2_auto_fe_cp_ant_mask(fe, &n_cp_ants, &active_rms);
    uint32_t min_rms = fe->fmt_4x8b ? S2_FE_MIN_RMS_8B : S2_FE_MIN_RMS_16B;
    if (active_rms < min_rms) {
        fe->cp_coh_q10   = 0u;
        fe->cfo_resid_hz = 0;
        fe->state        = 1u;
        return 0;
    }

    /* Stage 1 (coarse): stride 8 samples x up to 8 syms (1,056 LDRD pairs -> ~0.5 ms total!) */
    const uint32_t n_coarse_syms = (n_acq_syms >= 8u) ? 8u : n_acq_syms;
    for (uint32_t c = 0u; c < COARSE_N; c++) {
        g_s2_fe_fold_re[c] = 0;
        g_s2_fe_fold_im[c] = 0;
        g_s2_fe_fold_en[c] = 0;
    }

    for (uint32_t sym = 0u; sym < n_coarse_syms; sym++) {
        uint32_t sbase = base_samp + sym * S2_OFDM_TSYM;
        for (uint32_t c = 0u; c < COARSE_N; c++) {
            uint32_t m    = c << 3;
            uint32_t idx0 = (sbase + m) & ring_mask;
            uint32_t idx1 = (sbase + m + S2_OFDM_NFFT) & ring_mask;
            int32_t re, im, en;
            s2_auto_cp_sample_pair(ring_base, ring_mask, fe, cp_mask, idx0, idx1, &re, &im, &en);
            g_s2_fe_fold_re[c] += re;
            g_s2_fe_fold_im[c] += im;
            g_s2_fe_fold_en[c] += en;
        }
    }

    /* Subtract circular mean lag-1024 correlation (cancels NCO-shifted LO leakage / CW tones!) */
    int32_t avg_re, avg_im, tone_en;
    {
        int64_t m_re = 0LL, m_im = 0LL;
        for (uint32_t c = 0u; c < COARSE_N; c++) {
            m_re += (int64_t)g_s2_fe_fold_re[c];
            m_im += (int64_t)g_s2_fe_fold_im[c];
        }
        avg_re  = (int32_t)s2_sdiv64(m_re, (int64_t)COARSE_N);
        avg_im  = (int32_t)s2_sdiv64(m_im, (int64_t)COARSE_N);
        tone_en = (int32_t)s2_isqrt64((uint64_t)((int64_t)avg_re * avg_re + (int64_t)avg_im * avg_im));
        for (uint32_t c = 0u; c < COARSE_N; c++) {
            g_s2_fe_fold_re[c] -= avg_re;
            g_s2_fe_fold_im[c] -= avg_im;
            int32_t ej = g_s2_fe_fold_en[c] - tone_en;
            g_s2_fe_fold_en[c] = (ej > 1) ? ej : 1;
        }
    }

    /* Running 4-tap circular boxcar over 132 coarse offsets (= 32-sample CP) */
    int64_t csr = 0LL, csi = 0LL;
    for (uint32_t k = 0u; k < COARSE_CP; k++) {
        csr += g_s2_fe_fold_re[k];
        csi += g_s2_fe_fold_im[k];
    }
    uint64_t coarse_best_m2 = 0ULL;
    uint32_t coarse_best_c  = 0u;
    for (uint32_t c = 0u; c < COARSE_N; c++) {
        int64_t sr_s = csr >> 5, si_s = csi >> 5;
        uint64_t m2 = (uint64_t)(sr_s * sr_s + si_s * si_s);
        if (m2 > coarse_best_m2) {
            coarse_best_m2 = m2;
            coarse_best_c  = c;
        }
        uint32_t add_c = c + COARSE_CP;
        if (add_c >= COARSE_N) add_c -= COARSE_N;
        csr += (int64_t)g_s2_fe_fold_re[add_c] - (int64_t)g_s2_fe_fold_re[c];
        csi += (int64_t)g_s2_fe_fold_im[add_c] - (int64_t)g_s2_fe_fold_im[c];
    }

    /* Stage 2 (fine): exact stride-2 16-tap CP scan across +-8 samples around coarse_best_c << 3,
     * split into two equal symbol halves (h0, h1) so brief Wi-Fi / burst interferers are rejected! */
    int32_t fine_re0[FINE_TAPS], fine_im0[FINE_TAPS], fine_en0[FINE_TAPS];
    int32_t fine_re1[FINE_TAPS], fine_im1[FINE_TAPS], fine_en1[FINE_TAPS];
    for (uint32_t i = 0u; i < FINE_TAPS; i++) {
        fine_re0[i] = 0; fine_im0[i] = 0; fine_en0[i] = 0;
        fine_re1[i] = 0; fine_im1[i] = 0; fine_en1[i] = 0;
    }
    const uint32_t half_syms = n_acq_syms >> 1;
    const int32_t coarse_off = (int32_t)(coarse_best_c << 3);
    for (uint32_t sym = 0u; sym < n_acq_syms; sym++) {
        uint32_t sbase = base_samp + sym * S2_OFDM_TSYM;
        int32_t *fre = (sym < half_syms) ? fine_re0 : fine_re1;
        int32_t *fim = (sym < half_syms) ? fine_im0 : fine_im1;
        int32_t *fen = (sym < half_syms) ? fine_en0 : fine_en1;
        for (uint32_t i = 0u; i < FINE_TAPS; i++) {
            int32_t m = coarse_off - 8 + (int32_t)(i << 1);
            if (m < 0) m += (int32_t)S2_OFDM_TSYM;
            else if (m >= (int32_t)S2_OFDM_TSYM) m -= (int32_t)S2_OFDM_TSYM;
            uint32_t idx0 = (sbase + (uint32_t)m) & ring_mask;
            uint32_t idx1 = (sbase + (uint32_t)m + S2_OFDM_NFFT) & ring_mask;
            int32_t re, im, en;
            s2_auto_cp_sample_pair(ring_base, ring_mask, fe, cp_mask, idx0, idx1, &re, &im, &en);
            fre[i] += re;
            fim[i] += im;
            fen[i] += en;
        }
    }
    const int32_t avg_re_h  = (half_syms == n_coarse_syms) ? avg_re
                            : (int32_t)s2_sdiv64((int64_t)avg_re * (int64_t)half_syms, (int64_t)n_coarse_syms);
    const int32_t avg_im_h  = (half_syms == n_coarse_syms) ? avg_im
                            : (int32_t)s2_sdiv64((int64_t)avg_im * (int64_t)half_syms, (int64_t)n_coarse_syms);
    const int32_t tone_en_h = (half_syms == n_coarse_syms) ? tone_en
                            : (int32_t)s2_sdiv64((int64_t)tone_en * (int64_t)half_syms, (int64_t)n_coarse_syms);
    for (uint32_t i = 0u; i < FINE_TAPS; i++) {
        fine_re0[i] -= avg_re_h;
        fine_im0[i] -= avg_im_h;
        if (fine_en0[i] < 1) fine_en0[i] = 1;
        fine_re1[i] -= avg_re_h;
        fine_im1[i] -= avg_im_h;
        if (fine_en1[i] < 1) fine_en1[i] = 1;
    }

    int64_t sr0 = 0LL, si0 = 0LL, se0 = 0LL;
    int64_t sr1 = 0LL, si1 = 0LL, se1 = 0LL;
    for (uint32_t k = 0u; k < S2_OFDM_HALF_CP; k++) {
        sr0 += fine_re0[k]; si0 += fine_im0[k]; se0 += fine_en0[k];
        sr1 += fine_re1[k]; si1 += fine_im1[k]; se1 += fine_en1[k];
    }

    uint64_t best_m2  = 0ULL;
    int64_t  best_re  = 0LL, best_im = 0LL, best_en = 1LL;
    int64_t  b_re0 = 0LL, b_im0 = 0LL, b_en0 = 1LL;
    int64_t  b_re1 = 0LL, b_im1 = 0LL, b_en1 = 1LL;
    uint32_t best_off = (uint32_t)coarse_off;
    for (uint32_t i = 0u; i < FINE_OFFS; i++) {
        int64_t sr = sr0 + sr1, si = si0 + si1, se = se0 + se1;
        int64_t sr_s = sr >> 7, si_s = si >> 7;
        uint64_t m2 = (uint64_t)(sr_s * sr_s + si_s * si_s);
        if (m2 > best_m2) {
            best_m2  = m2;
            best_re  = sr;
            best_im  = si;
            best_en  = (se > 128LL) ? (se >> 7) : 1LL;
            b_re0 = sr0; b_im0 = si0; b_en0 = se0;
            b_re1 = sr1; b_im1 = si1; b_en1 = se1;
            int32_t bo = coarse_off - 8 + (int32_t)(i << 1);
            if (bo < 0) bo += (int32_t)S2_OFDM_TSYM;
            else if (bo >= (int32_t)S2_OFDM_TSYM) bo -= (int32_t)S2_OFDM_TSYM;
            best_off = (uint32_t)bo;
        }
        if (i + 1u < FINE_OFFS) {
            sr0 += (int64_t)fine_re0[i + S2_OFDM_HALF_CP] - (int64_t)fine_re0[i];
            si0 += (int64_t)fine_im0[i + S2_OFDM_HALF_CP] - (int64_t)fine_im0[i];
            se0 += (int64_t)fine_en0[i + S2_OFDM_HALF_CP] - (int64_t)fine_en0[i];
            sr1 += (int64_t)fine_re1[i + S2_OFDM_HALF_CP] - (int64_t)fine_re1[i];
            si1 += (int64_t)fine_im1[i + S2_OFDM_HALF_CP] - (int64_t)fine_im1[i];
            se1 += (int64_t)fine_en1[i + S2_OFDM_HALF_CP] - (int64_t)fine_en1[i];
        }
    }

    uint32_t mag = s2_isqrt64(best_m2);
    uint64_t te_all = (uint64_t)(((int64_t)tone_en_h * (int64_t)(2u * S2_OFDM_HALF_CP)) >> 7);
    uint64_t eff_all = s2_cp_eff_en((uint64_t)best_en, te_all);
    uint32_t coh_q10 = (uint32_t)s2_udiv64((uint64_t)mag << 10, eff_all);
    if (coh_q10 > 1024u) coh_q10 = 1024u;

    uint32_t acq_thr = s2_cp_coh_acq_thr(n_cp_ants) + ((n_acq_syms < 16u) ? 80u : 0u);
    int continuous_ok = 1;
    if (coh_q10 >= acq_thr && n_acq_syms >= 8u) {
        /* Reject short Wi-Fi / switching bursts that only hit one half of the 16-symbol window:
         * a continuous OFDM signal has stationary energy (<=4x ratio), positive half-to-half phase
         * correlation, and >= 0.5*acq_thr coherence in BOTH halves! */
        int64_t r0 = b_re0 >> 6, i0 = b_im0 >> 6, e0 = (b_en0 > 64LL) ? (b_en0 >> 6) : 1LL;
        int64_t r1 = b_re1 >> 6, i1 = b_im1 >> 6, e1 = (b_en1 > 64LL) ? (b_en1 >> 6) : 1LL;
        uint64_t te_h = (uint64_t)(((int64_t)tone_en_h * (int64_t)S2_OFDM_HALF_CP) >> 6);
        uint64_t ee0 = s2_cp_eff_en((uint64_t)e0, te_h);
        uint64_t ee1 = s2_cp_eff_en((uint64_t)e1, te_h);
        uint32_t c0 = (uint32_t)s2_udiv64((uint64_t)s2_isqrt64((uint64_t)(r0 * r0 + i0 * i0)) << 10, ee0);
        uint32_t c1 = (uint32_t)s2_udiv64((uint64_t)s2_isqrt64((uint64_t)(r1 * r1 + i1 * i1)) << 10, ee1);
        int64_t dot = r0 * r1 + i0 * i1;
        uint32_t half_thr = acq_thr >> 1;
        if (b_en0 * 4LL < b_en1 || b_en1 * 4LL < b_en0 || dot <= 0LL || c0 < half_thr || c1 < half_thr) {
            continuous_ok = 0;
            coh_q10 = (c0 < c1) ? c0 : c1;
        }
    }
    fe->cp_coh_q10 = coh_q10;

    if (continuous_ok && coh_q10 >= acq_thr && coh_q10 <= 1022u && active_rms >= min_rms) {
        uint32_t locked = (base_samp + best_off) & ring_mask;
        /* Sample fresh live RXDFE write pointer right AFTER acquire loop and advance `locked`
         * by exact multiples of T_SYM=1056 so lag stays cleanly <= 4 * T_SYM (zero overrun!). */
        (void)s2_rxdfe_read_wr_samp(ring_base, (ring_mask + 1u) << 3, ring_mask,
                                    (int)fe->fmt_4x16p, &wr_samp);
        uint32_t lag = (wr_samp - locked) & ring_mask;
        if (lag > 4u * S2_OFDM_TSYM && lag < (ring_mask + 1u) - 2048u) {
            uint32_t skip_syms = (lag - 2u * S2_OFDM_TSYM) / S2_OFDM_TSYM;
            locked = (locked + skip_syms * S2_OFDM_TSYM) & ring_mask;
        }
        *rd_samp = locked;
        int32_t raw_q4  = s2_atan2_cfo_q4_fs(best_re, best_im, fe->fs_hz);
        int32_t cfo_est = s2_unwrap_cp_cfo_hz(raw_q4, fe->dsp_nco_base_hz, fe->fs_hz);
        fe->cfo_resid_hz = cfo_est;
        if (fe->use_dsp_nco) {
            /* Raw SHARERAM IQ is pre-DSP-NCO -> keep HW RXDFE NCO frozen and record offset for DSP NCO */
            fe->nco_hz = fe->nco_init_hz - cfo_est;
        } else {
            s2_auto_nco_apply_delta(fe, -cfo_est);
        }
        fe->state      = 2u; /* TRACK */
        fe->loss_ticks = 0u;
        fe->lock_ticks = 2u;
        return 1;
    }
    fe->cfo_resid_hz = 0;
    fe->state        = 1u; /* ACQ */
    return 0;
}

/* Evaluate one multi-antenna CP correlation tap at `delta` (-6, 0, +6) across 32/sym_step symbols
 * (sym_step=4 -> 8 syms for +3 dB cleaner on-time lock metric; sym_step=8 -> 4 syms for early/late)
 * using 64-bit LDRD AXI loads (2x fewer uncached SHARERAM transactions!). */
static __attribute__((noinline)) void s2_cp_tap_corr(const volatile uint32_t *ring, uint32_t ring_mask,
                                  uint32_t chunk_start, const struct s2_auto_fe *fe,
                                  uint32_t cp_mask, int32_t delta, uint32_t sym_step,
                                  int64_t *out_re, int64_t *out_im, uint64_t *out_en)
{
    const volatile uint64_t *ring64 = (const volatile uint64_t *)(const volatile void *)ring;
    int64_t sr = 0LL, si = 0LL;
    uint64_t se = 0ULL;
    if (sym_step == 0u) sym_step = 8u;
    if (fe->fmt_4x16p) {
        const uint32_t rbase = (uint32_t)(uintptr_t)ring;
        const uint32_t lstr  = fe->lane_stride ? fe->lane_stride : S2_DOOR2_LANE_STRIDE;
        for (uint32_t a = 0u; a < 4u; a++) {
            if (!(cp_mask & (1u << a))) continue;
            const volatile uint32_t *lring = (const volatile uint32_t *)(uintptr_t)(rbase + a * lstr);
            const int32_t mia = fe->dc_i[a], mqa = fe->dc_q[a];
            for (uint32_t s = 0u; s < 32u; s += sym_step) {
                uint32_t sbase = (uint32_t)((int32_t)(chunk_start + s * S2_OFDM_TSYM) + delta);
                for (uint32_t k = 0u; k < S2_OFDM_CP; k += 2u) {
                    uint32_t idx0 = (sbase + k) & ring_mask;
                    uint32_t idx1 = (sbase + k + S2_OFDM_NFFT) & ring_mask;
                    uint32_t w0 = lring[idx0];
                    uint32_t w1 = lring[idx1];
                    int32_t a0 = (int32_t)(int16_t)(w0 & 0xffffu) - mia;
                    int32_t b0 = (int32_t)(int16_t)(w0 >> 16) - mqa;
                    int32_t a1 = (int32_t)(int16_t)(w1 & 0xffffu) - mia;
                    int32_t b1 = (int32_t)(int16_t)(w1 >> 16) - mqa;
                    sr += (int64_t)(a0 * a1 + b0 * b1);
                    si += (int64_t)(a0 * b1 - b0 * a1);
                    se += (uint64_t)(int64_t)(a0 * a0 + b0 * b0 + a1 * a1 + b1 * b1) >> 1;
                }
            }
        }
    } else if (fe->fmt_4x8b) {
        const int32_t mi0 = fe->dc_i[0], mq0 = fe->dc_q[0];
        const int32_t mi1 = fe->dc_i[1], mq1 = fe->dc_q[1];
        const int32_t mi2 = fe->dc_i[2], mq2 = fe->dc_q[2];
        const int32_t mi3 = fe->dc_i[3], mq3 = fe->dc_q[3];
        for (uint32_t s = 0u; s < 32u; s += sym_step) {
            uint32_t sbase = (uint32_t)((int32_t)(chunk_start + s * S2_OFDM_TSYM) + delta);
            for (uint32_t k = 0u; k < S2_OFDM_CP; k += 2u) {
                uint32_t idx0 = (sbase + k) & ring_mask;
                uint32_t idx1 = (sbase + k + S2_OFDM_NFFT) & ring_mask;
                const uint64_t q0 = ring64[idx0];
                const uint64_t q1 = ring64[idx1];
                if (cp_mask & 0x03u) {
                    uint32_t w0 = (uint32_t)q0;
                    uint32_t w1 = (uint32_t)q1;
                    if (cp_mask & 0x01u) {
                        int32_t a0 = ((int32_t)(int8_t)(w0 & 0xffu) << 1) + 1 - mi0;
                        int32_t b0 = ((int32_t)(int8_t)((w0 >> 8) & 0xffu) << 1) + 1 - mq0;
                        int32_t a1 = ((int32_t)(int8_t)(w1 & 0xffu) << 1) + 1 - mi0;
                        int32_t b1 = ((int32_t)(int8_t)((w1 >> 8) & 0xffu) << 1) + 1 - mq0;
                        sr += (int64_t)(a0 * a1 + b0 * b1);
                        si += (int64_t)(a0 * b1 - b0 * a1);
                        se += (uint64_t)(int64_t)(a0 * a0 + b0 * b0 + a1 * a1 + b1 * b1) >> 1;
                    }
                    if (cp_mask & 0x02u) {
                        int32_t a0 = ((int32_t)(int8_t)((w0 >> 16) & 0xffu) << 1) + 1 - mi1;
                        int32_t b0 = ((int32_t)(int8_t)((w0 >> 24) & 0xffu) << 1) + 1 - mq1;
                        int32_t a1 = ((int32_t)(int8_t)((w1 >> 16) & 0xffu) << 1) + 1 - mi1;
                        int32_t b1 = ((int32_t)(int8_t)((w1 >> 24) & 0xffu) << 1) + 1 - mq1;
                        sr += (int64_t)(a0 * a1 + b0 * b1);
                        si += (int64_t)(a0 * b1 - b0 * a1);
                        se += (uint64_t)(int64_t)(a0 * a0 + b0 * b0 + a1 * a1 + b1 * b1) >> 1;
                    }
                }
                if (cp_mask & 0x0cu) {
                    uint32_t w0 = (uint32_t)(q0 >> 32);
                    uint32_t w1 = (uint32_t)(q1 >> 32);
                    if (cp_mask & 0x04u) {
                        int32_t a0 = ((int32_t)(int8_t)(w0 & 0xffu) << 1) + 1 - mi2;
                        int32_t b0 = ((int32_t)(int8_t)((w0 >> 8) & 0xffu) << 1) + 1 - mq2;
                        int32_t a1 = ((int32_t)(int8_t)(w1 & 0xffu) << 1) + 1 - mi2;
                        int32_t b1 = ((int32_t)(int8_t)((w1 >> 8) & 0xffu) << 1) + 1 - mq2;
                        sr += (int64_t)(a0 * a1 + b0 * b1);
                        si += (int64_t)(a0 * b1 - b0 * a1);
                        se += (uint64_t)(int64_t)(a0 * a0 + b0 * b0 + a1 * a1 + b1 * b1) >> 1;
                    }
                    if (cp_mask & 0x08u) {
                        int32_t a0 = ((int32_t)(int8_t)((w0 >> 16) & 0xffu) << 1) + 1 - mi3;
                        int32_t b0 = ((int32_t)(int8_t)((w0 >> 24) & 0xffu) << 1) + 1 - mq3;
                        int32_t a1 = ((int32_t)(int8_t)((w1 >> 16) & 0xffu) << 1) + 1 - mi3;
                        int32_t b1 = ((int32_t)(int8_t)((w1 >> 24) & 0xffu) << 1) + 1 - mq3;
                        sr += (int64_t)(a0 * a1 + b0 * b1);
                        si += (int64_t)(a0 * b1 - b0 * a1);
                        se += (uint64_t)(int64_t)(a0 * a0 + b0 * b0 + a1 * a1 + b1 * b1) >> 1;
                    }
                }
            }
        }
    } else {
        const int32_t mi0 = fe->dc_i[0], mq0 = fe->dc_q[0];
        const int32_t mi1 = fe->dc_i[1], mq1 = fe->dc_q[1];
        for (uint32_t s = 0u; s < 32u; s += sym_step) {
            uint32_t sbase = (uint32_t)((int32_t)(chunk_start + s * S2_OFDM_TSYM) + delta);
            for (uint32_t k = 0u; k < S2_OFDM_CP; k += 2u) {
                uint32_t idx0 = (sbase + k) & ring_mask;
                uint32_t idx1 = (sbase + k + S2_OFDM_NFFT) & ring_mask;
                const uint64_t q0 = ring64[idx0];
                const uint64_t q1 = ring64[idx1];
                if (cp_mask & 0x01u) {
                    uint32_t w0 = (uint32_t)q0;
                    uint32_t w1 = (uint32_t)q1;
                    int32_t a0 = (int32_t)(int16_t)(w0 & 0xffffu) - mi0;
                    int32_t b0 = (int32_t)(int16_t)(w0 >> 16) - mq0;
                    int32_t a1 = (int32_t)(int16_t)(w1 & 0xffffu) - mi0;
                    int32_t b1 = (int32_t)(int16_t)(w1 >> 16) - mq0;
                    sr += (int64_t)(a0 * a1 + b0 * b1);
                    si += (int64_t)(a0 * b1 - b0 * a1);
                    se += (uint64_t)(int64_t)(a0 * a0 + b0 * b0 + a1 * a1 + b1 * b1) >> 1;
                }
                if (cp_mask & 0x02u) {
                    uint32_t w0 = (uint32_t)(q0 >> 32);
                    uint32_t w1 = (uint32_t)(q1 >> 32);
                    int32_t a0 = (int32_t)(int16_t)(w0 & 0xffffu) - mi1;
                    int32_t b0 = (int32_t)(int16_t)(w0 >> 16) - mq1;
                    int32_t a1 = (int32_t)(int16_t)(w1 & 0xffffu) - mi1;
                    int32_t b1 = (int32_t)(int16_t)(w1 >> 16) - mq1;
                    sr += (int64_t)(a0 * a1 + b0 * b1);
                    si += (int64_t)(a0 * b1 - b0 * a1);
                    se += (uint64_t)(int64_t)(a0 * a0 + b0 * b0 + a1 * a1 + b1 * b1) >> 1;
                }
            }
        }
    }
    *out_re = sr;
    *out_im = si;
    *out_en = (se > 1ULL) ? se : 1ULL;
}

/*
 * Per-chunk (1.25 ms / 32-symbol) autonomous Sparrow2 front-end control tick (~25 us total):
 *   1. Independent per-antenna hysteresis AGC (ANT2 + ANT3, target 280 LSB, one-shot 0x000100ac).
 *   2. Early/On-Time/Late (-4/0/+4) CP timing tracker -> even +-2 sample slips directly on `*rd_samp`.
 *   3. Damped quantized live RXDFE NCO CFO tracking (zero re-tune).
 *   4. Publishes 80-byte live telemetry struct at S2_OFDM_TELEM_ADDR (0x733f0100).
 */
static inline void s2_auto_fe_tick(struct s2_auto_fe *fe, uint32_t ring_base, uint32_t ring_mask,
                                   uint32_t chunk_start_samp, uint32_t *rd_samp, uint32_t wr_samp,
                                   uint32_t overruns, uint32_t dsp_us, uint32_t chunks_sent)
{
    uint32_t dt = fe->tick_stride ? fe->tick_stride : 1u;
    fe->seq += dt;
    if (fe->acq_cd > 0u) fe->acq_cd = (fe->acq_cd > dt) ? (fe->acq_cd - dt) : 0u;

    /* 1. Measure ANT2 & ANT3 RMS/peak and run joint stronger-antenna hysteresis AGC.
     * Note: stock L1C AMT RX gain path (0x7100e7d8..e0 + 0x71203600) applies one scalar gain
     * to both RFIC channels, so controlling from max(ANT2, ANT3) keeps the hotter antenna at
     * the 280 LSB linear P1dB sweet spot and eliminates dual-loop tug-of-war! */
    s2_auto_fe_measure_rms(fe, ring_base, ring_mask, chunk_start_samp, 32u * S2_OFDM_TSYM);

    uint32_t rms_ctl = 0u, pk_ctl = 0u;
    uint32_t ov_lo = 0u, ov_hi = 0u;
    if (fe->fmt_4x8b || fe->fmt_4x16p) {
        const uint32_t rm[4] = { fe->rms_a0, fe->rms_a1, fe->rms_a2, fe->rms_a3 };
        const uint32_t pk[4] = { fe->peak_a0, fe->peak_a1, fe->peak_a2, fe->peak_a3 };
        const uint32_t ov[4] = { fe->over_a0, fe->over_a1, fe->over_a2, fe->over_a3 };
        for (uint32_t a = 0u; a < 4u; a++) {
            if (rm[a] > rms_ctl) rms_ctl = rm[a];
            if (pk[a] > pk_ctl)  pk_ctl  = pk[a];
            if ((ov[a] & 0xffffu) > ov_lo) ov_lo = ov[a] & 0xffffu;
            if ((ov[a] >> 16) > ov_hi)     ov_hi = ov[a] >> 16;
        }
        if (fe->fmt_4x8b) {
            /* Map int8 [13..37] LSB linear RFIC sweet spot onto 280 / 1450 AGC curve */
            rms_ctl *= S2_AGC_8B_RMS_MUL;
            pk_ctl  *= S2_AGC_8B_PK_MUL;
        }
    } else {
        if (fe->ant_mask & 0x04u) {
            if (fe->rms_a2 > rms_ctl) rms_ctl = fe->rms_a2;
            if (fe->peak_a2 > pk_ctl) pk_ctl  = fe->peak_a2;
            if ((fe->over_a2 & 0xffffu) > ov_lo) ov_lo = fe->over_a2 & 0xffffu;
            if ((fe->over_a2 >> 16) > ov_hi)     ov_hi = fe->over_a2 >> 16;
        }
        if (fe->ant_mask & 0x08u) {
            if (fe->rms_a3 > rms_ctl) rms_ctl = fe->rms_a3;
            if (fe->peak_a3 > pk_ctl) pk_ctl  = fe->peak_a3;
            if ((fe->over_a3 & 0xffffu) > ov_lo) ov_lo = fe->over_a3 & 0xffffu;
            if ((fe->over_a3 >> 16) > ov_hi)     ov_hi = fe->over_a3 >> 16;
        }
    }
    uint32_t prev_agc_updates = fe->agc_updates;
    if (!fe->gain_hold) {
        if ((fe->fmt_4x8b || fe->fmt_4x16p) && s2_amt_lite_active()) {
            /* Independent per-antenna RFIC gain control on standalone L1C (Door 2 4x16p or 4x8b):
             * keeps all 4 chains at optimal 280 LSB linear sweet spot even with 12+ dB patch/omni mismatch! */
            struct s2_agc_ch *chs[4] = { &fe->agc_a0, &fe->agc_a1, &fe->agc_a2, &fe->agc_a3 };
            const uint32_t rm[4] = { fe->rms_a0, fe->rms_a1, fe->rms_a2, fe->rms_a3 };
            const uint32_t pk[4] = { fe->peak_a0, fe->peak_a1, fe->peak_a2, fe->peak_a3 };
            const uint32_t ov[4] = { fe->over_a0, fe->over_a1, fe->over_a2, fe->over_a3 };
            const uint32_t rm_mul = fe->fmt_4x8b ? S2_AGC_8B_RMS_MUL : 1u;
            const uint32_t pk_mul = fe->fmt_4x8b ? S2_AGC_8B_PK_MUL  : 1u;
            int chg[4] = { 0, 0, 0, 0 };
            for (uint32_t a = 0u; a < 4u; a++) {
                uint32_t ra = rm[a] * rm_mul;
                uint32_t pa = pk[a] * pk_mul;
                chg[a] = fe->agc_peaks
                       ? s2_agc_ch_tick_peaks_dt(chs[a], ra, ov[a], dt)
                       : s2_agc_ch_tick_dt(chs[a], ra, pa, dt);
            }
            if (chg[0] || chg[1]) {
                s2_auto_apply_gain_pair(0x03u, fe->agc_a0.gain_db, fe->agc_a1.gain_db);
                fe->agc_updates++;
            }
            if (chg[2] || chg[3]) {
                s2_auto_apply_gain_pair(0x0cu, fe->agc_a2.gain_db, fe->agc_a3.gain_db);
                fe->agc_updates++;
            }
        } else {
            int changed = fe->agc_peaks
                        ? s2_agc_ch_tick_peaks_dt(&fe->agc_a2, rms_ctl, ov_lo | (ov_hi << 16), dt)
                        : s2_agc_ch_tick_dt(&fe->agc_a2, rms_ctl, pk_ctl, dt);
            if (changed) {
                fe->agc_a0.gain_db  = fe->agc_a2.gain_db;
                fe->agc_a0.lna_high = fe->agc_a2.lna_high;
                fe->agc_a1.gain_db  = fe->agc_a2.gain_db;
                fe->agc_a1.lna_high = fe->agc_a2.lna_high;
                fe->agc_a3.gain_db  = fe->agc_a2.gain_db;
                fe->agc_a3.lna_high = fe->agc_a2.lna_high;
                s2_auto_apply_gain(fe->ant_mask, fe->agc_a2.gain_db);
                fe->agc_updates++;
            }
        }
    }

    /* 2. Early (-6) / On-Time (0) / Late (+6) multi-antenna CP timing & fine-CFO tracker */
    uint32_t n_cp_ants = 1u, active_rms = 0u;
    const uint32_t cp_mask = s2_auto_fe_cp_ant_mask(fe, &n_cp_ants, &active_rms);

    const volatile uint32_t *ring = (const volatile uint32_t *)(uintptr_t)ring_base;
    int64_t  on_re = 0LL, on_im = 0LL;
    uint64_t on_en = 1ULL;
    s2_cp_tap_corr(ring, ring_mask, chunk_start_samp, fe, cp_mask, 0, 4u, &on_re, &on_im, &on_en);

    /* Measure mid-symbol body (delta=+512, 4 syms) lag-1024 correlation to cancel stationary CW tones
     * (e.g. NCO-shifted RFIC LO leakage at -92 kHz / -58 kHz / +500 kHz) without attenuating real CP! */
    int64_t  bg_re = 0LL, bg_im = 0LL;
    uint64_t bg_en = 1ULL;
    s2_cp_tap_corr(ring, ring_mask, chunk_start_samp, fe, cp_mask, 512, 8u, &bg_re, &bg_im, &bg_en);
    bg_re <<= 1; /* match 8-symbol on_re/on_im scale */
    bg_im <<= 1;
    if (!fe->bg_valid || fe->agc_updates != prev_agc_updates || fe->bg_cp_mask != cp_mask) {
        fe->bg_re      = bg_re;
        fe->bg_im      = bg_im;
        fe->bg_valid   = 1u;
        fe->bg_cp_mask = cp_mask;
    } else {
        fe->bg_re += (bg_re - fe->bg_re) >> 3;
        fe->bg_im += (bg_im - fe->bg_im) >> 3;
    }
    on_re -= fe->bg_re;
    on_im -= fe->bg_im;

    /* Scale down before squaring so on_re^2 + on_im^2 never overflows uint64_t */
    int64_t  sr = on_re >> 6, si = on_im >> 6;
    uint64_t mag2_on = (uint64_t)(sr * sr + si * si);
    uint32_t mag_on  = s2_isqrt64(mag2_on);
    uint64_t en_s    = (on_en >> 6);
    if (en_s == 0ULL) en_s = 1ULL;
    int64_t  br_s = fe->bg_re >> 6, bi_s = fe->bg_im >> 6;
    uint64_t bg_tone_s = (uint64_t)s2_isqrt64((uint64_t)(br_s * br_s + bi_s * bi_s));
    uint64_t eff_en_s  = s2_cp_eff_en(en_s, bg_tone_s);
    uint32_t coh_q10 = (uint32_t)s2_udiv64((uint64_t)mag_on << 10, eff_en_s);
    if (coh_q10 > 1024u) coh_q10 = 1024u;
    fe->cp_coh_q10 = coh_q10;

    if (fe->slip_cd > 0u) fe->slip_cd = (fe->slip_cd > dt) ? (fe->slip_cd - dt) : 0u;

    uint32_t min_rms  = fe->fmt_4x8b ? S2_FE_MIN_RMS_8B : S2_FE_MIN_RMS_16B;
    uint32_t lock_thr = s2_cp_coh_lock_thr(n_cp_ants);
    if (coh_q10 >= lock_thr && coh_q10 <= 1022u && active_rms >= min_rms) {
        fe->loss_ticks = 0u;
        if (fe->state != 2u) {
            fe->lock_ticks++;
            if (fe->lock_ticks < 2u) {
                /* Require 2 consecutive ticks >= lock_thr before entering TRACK (zero false noise lock) */
                fe->cfo_resid_hz = 0;
                s2_auto_fe_publish_telem(fe, overruns, dsp_us, chunks_sent);
                return;
            }
            fe->state = 2u; /* TRACK */
        }

        /* Early/Late timing discriminator (+-6 sample gate, 1.35x deadband, 6-tick persistence,
         * 20 ms cooldown) — rejects indoor multipath CP asymmetry -> smooth unidirectional crystal tracking! */
        int64_t  er = 0LL, ei = 0LL, lr = 0LL, li = 0LL;
        uint64_t ee = 1ULL, le = 1ULL;
        s2_cp_tap_corr(ring, ring_mask, chunk_start_samp, fe, cp_mask, -6, 8u, &er, &ei, &ee);
        s2_cp_tap_corr(ring, ring_mask, chunk_start_samp, fe, cp_mask, +6, 8u, &lr, &li, &le);

        er -= fe->bg_re >> 1; ei -= fe->bg_im >> 1;
        lr -= fe->bg_re >> 1; li -= fe->bg_im >> 1;
        er >>= 5; ei >>= 5; lr >>= 5; li >>= 5;
        uint64_t m2_e = (uint64_t)(er * er + ei * ei);
        uint64_t m2_l = (uint64_t)(lr * lr + li * li);

        int32_t vote = 0;
        if (m2_e * 20ULL > m2_l * 27ULL) {
            vote = -1; /* symbol boundary drifted earlier -> step rd_samp by -2 */
        } else if (m2_l * 20ULL > m2_e * 27ULL) {
            vote = +1; /* symbol boundary drifted later -> step rd_samp by +2 */
        }

        if (vote != 0 && vote == fe->slip_vote_dir) {
            fe->slip_vote_cnt++;
        } else {
            fe->slip_vote_dir = vote;
            fe->slip_vote_cnt = (vote != 0) ? 1u : 0u;
        }

        if (fe->slip_vote_cnt >= 6u && fe->slip_cd == 0u) {
            int32_t delta = (fe->slip_vote_dir > 0) ? 2 : -2;
            *rd_samp = (uint32_t)((int32_t)(*rd_samp) + delta) & ring_mask;
            fe->slip_total += delta;
            fe->slip_count++;
            if (fe->last_slip_dir != 0 && fe->last_slip_dir != fe->slip_vote_dir) {
                fe->slip_rev++;
            }
            fe->last_slip_dir = fe->slip_vote_dir;
            fe->slip_vote_cnt = 0u;
            fe->slip_cd       = 16u; /* 20 ms minimum spacing between slips */
        }

        /* Damped quantized live RXDFE NCO CFO tracker (40 Hz quantum, 0.05 damping) for Phase B FFT stream.
         * In Phase C demod-stream (use_dsp_nco == 1), closed-loop CFO tracking runs inside ap_ofdm via CEVA-XC
         * OP_OFDM_NCO_MIX_2ANT (phase-continuous, zero inter-antenna skew, zero HW NCO resets!). */
        if (!fe->use_dsp_nco) {
            int32_t cfo_hz = s2_atan2_cfo_hz(on_re, on_im);
            fe->cfo_resid_hz = cfo_hz;
            fe->cfo_accum   += cfo_hz;
            if (fe->cfo_accum >= 800 || fe->cfo_accum <= -800) {
                int32_t step_hz = fe->cfo_accum / 20; /* 0.05 damping */
                fe->cfo_accum  -= step_hz * 20;
                s2_auto_nco_apply_delta(fe, -step_hz);
            }
        }
    } else {
        fe->cfo_resid_hz  = 0;
        fe->lock_ticks    = 0u;
        fe->slip_vote_dir = 0;
        fe->slip_vote_cnt = 0u;
        if (fe->state == 2u) {
            fe->loss_ticks += dt;
            if (fe->loss_ticks >= 24u) {
                fe->state = 1u; /* fall back to ACQ after 30 ms of no CP coherence */
            }
        }
        /* Automatic re-acquire while in ACQ if RF energy is present (only when caller allows
         * rd_samp snap, avoiding 180 us spikes while demod is locked!) */
        if (fe->allow_acq && fe->state == 1u && active_rms >= min_rms && fe->acq_cd == 0u) {
            (void)s2_auto_cp_acquire(fe, ring_base, ring_mask, chunk_start_samp, rd_samp, wr_samp);
            fe->acq_cd = 64u; /* at most once every 80 ms while searching (0 overruns!) */
        }
    }

    s2_auto_fe_publish_telem(fe, overruns, dsp_us, chunks_sent);
}

#endif /* S2_AUTO_FE_H */
