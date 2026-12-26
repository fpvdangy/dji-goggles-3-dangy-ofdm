/* SPDX-License-Identifier: MIT */
/*
 * s2_cp_mrc.h — Shared 4-Antenna 2-State Viterbi + MRC Weight Synthesis Engine & AP<->CP Protocol.
 *
 * Runs asynchronously on Sparrow2 CP (416 MHz Cortex-M7, FPv5-SP, WB-WA L1 D-Cache on 0x73310000)
 * in parallel with AP + CEVA-XC DSP, and also compiles identically on host C/C++ (and as an
 * inline AP fallback if CP is unavailable).
 *
 * Stage D0.3/D0.4 locked memory & math contracts:
 *   - Uncached AP<->CP control block in CP DTCM: local 0x20000100 / global 0x70200100 (4 KiB)
 *   - Cacheable WB-WA SHARERAM (0x73310000..0x7331EFFF, 60 KiB <= 64 KiB, strict single-writer):
 *       GPRE[0..1] @ 0x73310000 / 0x73312800 (10 KiB each; DSP writes, AP & CP read-only)
 *       GPST[0..1] @ 0x73315000 / 0x73315800 ( 2 KiB each; DSP writes, AP reads)
 *       NIB [0..1] @ 0x73316000 / 0x73316800 ( 2 KiB each; DSP writes, AP reads)
 *       W_BUF[0..1]@ 0x73317000 / 0x7331B000 (16 KiB each; CP writes + cleans, DSP DDMA_IN reads)
 *   - Per-antenna 2-state Viterbi unwrap_pilots + mean_turn anchored to pref[a] * OFDM_PILOT_SIGNS
 *     with clipping-aware inverse-noise MRC weighting and half-band sign safety check.
 */
#ifndef S2_CP_MRC_H
#define S2_CP_MRC_H

#include <stdint.h>
#include "s2_ofdm_demod.h"
#include "s2_cp_irc.h"

#ifdef __cplusplus
extern "C" {
#endif

#define S2_CP_MRC_MAX_ANTS      4u
#define S2_CP_MRC_CTRL_LOCAL    0x20000100u
#define S2_CP_MRC_CTRL_GLOBAL   0x70200100u
#define S2_CP_MRC_MAGIC         0x53324d34u /* "S2M4" */

/* Generation-stamped live 4-ant comb-pilot CSI snapshot in uncached CP DTCM (readable via MEM_READ) */
#define S2_CSI_SNAP_LOCAL       0x20001000u
#define S2_CSI_SNAP_GLOBAL      0x70201000u
#define S2_CSI_SNAP_MAGIC       0x53324353u /* "S2CS" */
#define S2_CSI_SNAP_VERSION     1u

/* Unified Stage D0.3/D3 64 KiB WB-WA SHARERAM map (0x73310000..0x7331FFFF, all 32B aligned):
 *   GPRE[0..2] @ 0x73310000 / 0x73312600 / 0x73314C00 (3 x 9,728 B = 29,184 B -> 0 us wait_gpre!)
 *   GPST[0..1] @ 0x73317200 / 0x73317700              (2 x 1,280 B =  2,560 B)
 *   WBUF[0..1] @ 0x73318000 / 0x7331C000              (2 x 16 KiB  = 32,768 B) */
#define S2_DEM_GPRE_SLOTS       3u
#define S2_DEM_SRAM_GPRE(b)     (0x73310000u + ((b) * 0x00002600u)) /* 9,728 B/slot (4x4x608 B) */
#ifdef S2_AP_REFINE
#define S2_DEM_SRAM_GPST(b)     (0x73317200u + ((b) * 0x00000600u)) /* 1,536 B/bank (4x384 B) */
#else
#define S2_DEM_SRAM_GPST(b)     (0x73317200u + ((b) * 0x00000500u)) /* 1,280 B/bank (4x320 B) */
#endif
#define S2_DEM_SRAM_WBUF(slot)  (0x73318000u + ((slot) * 0x00004000u)) /* 16 KiB/slot */
#define S2_DEM_GPRE_ANT_OFF     0x00000260u /* 608 B per antenna (152 bins >= 148, 32B aligned) */

static inline uint32_t s2_dem_gpre_sym_stride(uint32_t ants)
{
    return (ants == 4u) ? 0x00000980u : 0x000004c0u;
}

/* Request bitmask written by AP into s2_cp_mrc_ctrl.req_flags before bumping req_seq */
#define S2_CP_MRC_REQ_RESET      (1u << 0) /* reset ring/accumulators for new stream/relock */
#define S2_CP_MRC_REQ_SHIFT_REF  (1u << 1) /* rotate sq ring by req_shift_samps (+-2) */
#define S2_CP_MRC_REQ_INGEST     (1u << 2) /* read DEM_SRAM_GPRE(req_bank) into sq ring */
#define S2_CP_MRC_REQ_BUILD      (1u << 3) /* full 4-ant Viterbi + interp + W_BUF[next_slot] */
#define S2_CP_MRC_REQ_REBAKE     (1u << 4) /* slope-only rebake (reuse g_re/im, a2) */
#define S2_CP_MRC_REQ_FLUSH_RING (1u << 5) /* invalidate pre-LNA-switch ring slots before ingest */

/*
 * Lock-free uncached AP<->CP control block in CP DTCM (0x20000100 local / 0x70200100 global).
 * Fits comfortably inside the 4 KiB reserved .mrc_ctrl window (~1,088 B).
 */
struct s2_cp_mrc_ctrl {
    /* Status & sequence counters (strictly single-writer per field!) */
    volatile uint32_t magic;            /* CP writes S2_CP_MRC_MAGIC at boot */
    volatile uint32_t ready;            /* CP writes 1 when ready for AP jobs */
    volatile uint32_t active;           /* AP writes 1 while DEMOD_STREAM/BATCH is active */
    volatile uint32_t req_seq;          /* AP increments after filling req_* fields */
    volatile uint32_t gpre_done_seq;    /* CP sets = req_seq immediately after reading GPRE(b) */
    volatile uint32_t ack_seq;          /* CP sets = req_seq after completing all req_flags */
    volatile uint32_t w_gen;            /* CP increments after cleaning W_BUF[w_slot] to SHARERAM */
    volatile uint32_t w_slot;           /* 0 or 1: latest valid W_BUF slot */

    /* CP performance & health telemetry */
    volatile uint32_t ingest_cnt;
    volatile uint32_t build_cnt;
    volatile uint32_t last_ingest_cyc;
    volatile uint32_t last_build_cyc;
    volatile uint32_t max_build_cyc;
    volatile uint32_t active_build;     /* 1 while CP is inside build_weights */

    /* AP -> CP request payload (written ONLY by AP while req_seq == gpre_done_seq) */
    uint32_t req_flags;
    uint32_t req_bank;                  /* GPRE slot 0..2 */
    uint32_t req_n_syms;                /* 1..4 */
    uint32_t req_ants;                  /* 1, 2, or 4 */
    int32_t  req_sh;                    /* carrier bin shift (-6..+6) */
    uint32_t req_track;                 /* S2_DEMOD_TRACK_* */
    uint32_t req_slip_mode;             /* S2_DEMOD_SLIP enabled */
    uint32_t req_level_mode;            /* S2_DEMOD_LEVEL enabled */
    int32_t  req_shift_samps;           /* +-2 when S2_CP_MRC_REQ_SHIFT_REF */
    uint32_t req_clip_mask;             /* bit a = 1 => antenna a excluded due to clipping */
    uint32_t req_freq_khz;              /* tuned RF center frequency (kHz) for CSI snapshot */
    int32_t  req_nco_hz;                /* live NCO offset (Hz) for CSI snapshot */
    int32_t  req_gain_db[4];            /* per-antenna RF gain (dB) for CSI snapshot */
    uint32_t req_rms[4];                /* per-antenna time-domain RMS LSB for CSI snapshot */
    float    req_avg_g;                 /* target slope to bake into W0..W3 */
    int32_t  req_bake_acc;              /* AP g_dem_acc snapshot at build request */
    uint32_t req_sym_in_end;            /* d->sym_in AFTER this bank's pre_mrc_gathered */

    uint32_t req_sym_idx[4];
    uint8_t  req_use_full[4];
    uint8_t  req_pred_ph[4];
    uint8_t  req_ph[4];
    uint8_t  req_good[4];
    float    req_c[4];
    float    req_g[4];
    float    req_noise[4];

    /* Continual pilot references copied by AP on BUILD (4 x 24 x 8 B = 768 B) */
    float    req_pref_re[4][24];
    float    req_pref_im[4][24];

    /* CP -> AP published weight metadata (written by CP BEFORE bumping w_gen) */
    float    w_g_baked;
    int32_t  w_bake_acc;
    float    w_sc_ratio;
    float    w_mean_last;
    float    w_agree_coh;
    float    w_share[4];
    uint32_t w_used_mask;
    uint32_t w_known_mode;              /* 1 when 0x2b1u known comb signs active (joint 24-pilot sign vote) */
};

static inline volatile struct s2_cp_mrc_ctrl *s2_cp_mrc_ctrl_ap(void)
{
    return (volatile struct s2_cp_mrc_ctrl *)(uintptr_t)S2_CP_MRC_CTRL_GLOBAL;
}

/*
 * Lock-free seqlock-stamped 4-antenna unweighted comb-pilot CSI snapshot (~1.85 KiB) in
 * uncached CP DTCM (`0x20001000` local / `0x70201000` global).
 * Updated by CP on every full weight rebuild with zero AP or DSP overhead.
 * Host tools read via `S2_USB_OP_MEM_READ(0x70201000, sizeof(struct s2_csi_snap))` and
 * verify `magic == S2_CSI_SNAP_MAGIC && gen_start == gen_end && gen_start != 0`.
 */
struct s2_csi_snap {
    volatile uint32_t magic;              /* +0x000: "S2CS" */
    volatile uint32_t version;            /* +0x004: 1 */
    volatile uint32_t gen_start;          /* +0x008: seqlock start (= w_gen before write) */
    volatile uint32_t w_gen;              /* +0x00c: weight generation counter */
    uint32_t          sym_idx;            /* +0x010: OFDM symbol index at rebuild */
    uint32_t          freq_khz;           /* +0x014: tuned RF frequency (kHz) */
    int32_t           nco_hz;             /* +0x018: live NCO offset (Hz) */
    int32_t           sh;                 /* +0x01c: carrier bin shift (-6..+6) */
    uint32_t          ants;               /* +0x020: active antenna count (1, 2, or 4) */
    uint32_t          clip_mask;          /* +0x024: 4-bit clipping-excluded antenna mask */
    int32_t           gain_db[4];         /* +0x028: per-antenna RF gain (dB) */
    float             noise[4];           /* +0x038: per-antenna DC-hole noise variance */
    uint32_t          rms[4];             /* +0x048: per-antenna time-domain RMS LSB */
    float             h_scale;            /* +0x058: Q15 scale: H_comb[a][n] = int16 / h_scale */
    float             g_baked;            /* +0x05c: baked timing slope (rad/bin) */
    uint32_t          h_comb_q15[4][112]; /* +0x060: 1792 B: unweighted comb CSI {int16 re, int16 im} */
    volatile uint32_t gen_end;            /* +0x760: seqlock end (= w_gen after write) */
};

static inline volatile struct s2_csi_snap *s2_csi_snap_ap(void)
{
    return (volatile struct s2_csi_snap *)(uintptr_t)S2_CSI_SNAP_GLOBAL;
}

/*
 * Private CP DTCM (or host / AP-fallback) working state for 4-antenna Viterbi + MRC engine.
 * Size: ~58 KiB (CP has 440 KiB DTCM!).
 */
struct s2_cp_mrc_engine {
    uint32_t ants;
    int32_t  sh;
    uint32_t track;
    uint32_t slip_mode;
    uint32_t level_mode;
    uint32_t sym_in;
    uint32_t min_sym;
    uint32_t weights_valid;
    uint32_t cur_slot;

    uint8_t  win_ph[S2_DEMOD_AVG];
    uint8_t  win_good[S2_DEMOD_AVG];
    uint8_t  known_mode;
    uint8_t  known_strange;
    uint8_t  known_locked;
    uint8_t  pad_k;
    float    dc_bin;
    float    lin_re[S2_CP_MRC_MAX_ANTS][S2_DEMOD_AVG][28]; /* derotated linear comb pilots */
    float    lin_im[S2_CP_MRC_MAX_ANTS][S2_DEMOD_AVG][28];
    float    pil_re[S2_CP_MRC_MAX_ANTS][S2_DEMOD_AVG][24]; /* time-aligned continual pilots (signs removed) */
    float    pil_im[S2_CP_MRC_MAX_ANTS][S2_DEMOD_AVG][24];
    float    h2_re[S2_CP_MRC_MAX_ANTS][112];
    float    h2_im[S2_CP_MRC_MAX_ANTS][112];
    uint16_t h2_cnt[112];

    float    turn_sure[S2_CP_MRC_MAX_ANTS];

    float    amp[S2_CP_MRC_MAX_ANTS][113];
    float    ur[S2_CP_MRC_MAX_ANTS][112];
    float    ui[S2_CP_MRC_MAX_ANTS][112];
    float    g_re[S2_CP_MRC_MAX_ANTS][896];
    float    g_im[S2_CP_MRC_MAX_ANTS][896];
    float    a2[S2_CP_MRC_MAX_ANTS][896];

    float    c_re[S2_CP_MRC_MAX_ANTS][S2_DEMOD_NB];
    float    c_im[S2_CP_MRC_MAX_ANTS][S2_DEMOD_NB];

    float    agree[S2_CP_MRC_MAX_ANTS][2];
    float    wn[S2_CP_MRC_MAX_ANTS];
    float    dl_re[S2_CP_MRC_MAX_ANTS];
    float    dl_im[S2_CP_MRC_MAX_ANTS];
    float    share[S2_CP_MRC_MAX_ANTS];
    float    agree_coh;
    float    last_w_sc;
    float    w_mean_last;
    float    last_w_ratio;
    float    g_baked;
    uint32_t used_mask;
    struct s2_cp_irc irc;
};

/* Precomputed 8-tap Wiener comb interpolation table (FIT_DELAY=0.85 rad/comb, FIT_NOISE=0.02):
 * denoises comb pilots across frequency (+4.3 dB pilot SNR) while preserving echoes up to +-17 samps.
 * Stored as const .rodata (2 KiB) so cold-start reset pays 0 us (no runtime Gauss-Jordan/sincosf). */
static const float k_s2_cp_fit[8][8][8] = {
    {
        { +0.82229590f, +0.29047236f, -0.03376799f, -0.11012167f, -0.03160285f, +0.05590427f, +0.05161240f, -0.04479240f },
        { +0.74043030f, +0.32083613f, +0.02052916f, -0.08787347f, -0.04642820f, +0.03328161f, +0.04894958f, -0.02972511f },
        { +0.66256320f, +0.34654287f, +0.07158449f, -0.06411637f, -0.05771729f, +0.01200064f, +0.04454433f, -0.01540191f },
        { +0.58859098f, +0.36778280f, +0.11939067f, -0.03904231f, -0.06557956f, -0.00780992f, +0.03860116f, -0.00193380f },
        { +0.51843554f, +0.38473055f, +0.16392475f, -0.01284601f, -0.07012039f, -0.02601895f, +0.03132412f, +0.01057037f },
        { +0.45204175f, +0.39754945f, +0.20515066f, +0.01427310f, -0.07144433f, -0.04249386f, +0.02291867f, +0.02200457f },
        { +0.38937366f, +0.40639576f, +0.24302174f, +0.04210931f, -0.06965835f, -0.05710180f, +0.01359320f, +0.03226649f },
        { +0.33041203f, +0.41142237f, +0.27748343f, +0.07044937f, -0.06487493f, -0.06971116f, +0.00356019f, +0.04125869f },
    },
    {
        { +0.27515116f, +0.41278264f, +0.30847597f, +0.09907158f, -0.05721501f, -0.08019337f, -0.00696305f, +0.04889007f },
        { +0.22359586f, +0.41063362f, +0.33593756f, +0.12774540f, -0.04681083f, -0.08842520f, -0.01775400f, +0.05507757f },
        { +0.17575833f, +0.40513945f, +0.35980755f, +0.15623139f, -0.03380863f, -0.09429120f, -0.02858507f, +0.05974818f },
        { +0.13165501f, +0.39647412f, +0.38002986f, +0.18428174f, -0.01837108f, -0.09768654f, -0.03922416f, +0.06284107f },
        { +0.09130305f, +0.38482442f, +0.39655676f, +0.21164128f, -0.00067951f, -0.09852026f, -0.04943576f, +0.06431002f },
        { +0.05471684f, +0.37039199f, +0.40935272f, +0.23804919f, +0.01906439f, -0.09671856f, -0.05898258f, +0.06412598f },
        { +0.02190434f, +0.35339543f, +0.41839850f, +0.26324126f, +0.04063716f, -0.09222849f, -0.06762779f, +0.06227960f },
        { -0.00713669f, +0.33407152f, +0.42369503f, +0.28695264f, +0.06379283f, -0.08502149f, -0.07513773f, +0.05878387f },
    },
    {
        { -0.03242239f, +0.31267601f, +0.42526758f, +0.30892169f, +0.08826289f, -0.07509711f, -0.08128524f, +0.05367656f },
        { -0.05398643f, +0.28948367f, +0.42316943f, +0.32889375f, +0.11375690f, -0.06248636f, -0.08585344f, +0.04702248f },
        { -0.07188343f, +0.26478755f, +0.41748524f, +0.34662604f, +0.13996416f, -0.04725488f, -0.08863992f, +0.03891525f },
        { -0.08619206f, +0.23889731f, +0.40833396f, +0.36189255f, +0.16655608f, -0.02950538f, -0.08946121f, +0.02947876f },
        { -0.09701755f, +0.21213679f, +0.39587095f, +0.37448943f, +0.19318961f, -0.00937959f, -0.08815747f, +0.01886780f },
        { -0.10449367f, +0.18484060f, +0.38028932f, +0.38424030f, +0.21951163f, +0.01294082f, -0.08459705f, +0.00726806f },
        { -0.10878386f, +0.15734987f, +0.36181980f, +0.39100149f, +0.24516405f, +0.03723429f, -0.07868090f, -0.00510477f },
        { -0.11008145f, +0.13000728f, +0.34073028f, +0.39466682f, +0.26978979f, +0.06324060f, -0.07034650f, -0.01800681f },
    },
    {
        { -0.10860899f, +0.10315150f, +0.31732306f, +0.39517194f, +0.29303914f, +0.09066327f, -0.05957121f, -0.03116874f },
        { -0.10461640f, +0.07711118f, +0.29193190f, +0.39249751f, +0.31457669f, +0.11917320f, -0.04637465f, -0.04429939f },
        { -0.09837825f, +0.05219878f, +0.26491696f, +0.38667148f, +0.33408794f, +0.14841352f, -0.03082018f, -0.05709025f },
        { -0.09018994f, +0.02870441f, +0.23665944f, +0.37777027f, +0.35128614f, +0.17800540f, -0.01301511f, -0.06922061f },
        { -0.08036316f, +0.00689018f, +0.20755474f, +0.36591825f, +0.36591825f, +0.20755474f, +0.00689018f, -0.08036316f },
        { -0.06922061f, -0.01301511f, +0.17800540f, +0.35128614f, +0.37777027f, +0.23665944f, +0.02870441f, -0.09018994f },
        { -0.05709025f, -0.03082018f, +0.14841352f, +0.33408794f, +0.38667148f, +0.26491696f, +0.05219878f, -0.09837825f },
        { -0.04429939f, -0.04637465f, +0.11917320f, +0.31457669f, +0.39249751f, +0.29193190f, +0.07711118f, -0.10461640f },
    },
    {
        { -0.03116874f, -0.05957121f, +0.09066327f, +0.29303914f, +0.39517194f, +0.31732306f, +0.10315150f, -0.10860899f },
        { -0.01800681f, -0.07034650f, +0.06324060f, +0.26978979f, +0.39466682f, +0.34073028f, +0.13000728f, -0.11008145f },
        { -0.00510477f, -0.07868090f, +0.03723429f, +0.24516405f, +0.39100149f, +0.36181980f, +0.15734987f, -0.10878386f },
        { +0.00726806f, -0.08459705f, +0.01294082f, +0.21951163f, +0.38424030f, +0.38028932f, +0.18484060f, -0.10449367f },
        { +0.01886780f, -0.08815747f, -0.00937959f, +0.19318961f, +0.37448943f, +0.39587095f, +0.21213679f, -0.09701755f },
        { +0.02947876f, -0.08946121f, -0.02950538f, +0.16655608f, +0.36189255f, +0.40833396f, +0.23889731f, -0.08619206f },
        { +0.03891525f, -0.08863992f, -0.04725488f, +0.13996416f, +0.34662604f, +0.41748524f, +0.26478755f, -0.07188343f },
        { +0.04702248f, -0.08585344f, -0.06248636f, +0.11375690f, +0.32889375f, +0.42316943f, +0.28948367f, -0.05398643f },
    },
    {
        { +0.05367656f, -0.08128524f, -0.07509711f, +0.08826289f, +0.30892169f, +0.42526758f, +0.31267601f, -0.03242239f },
        { +0.05878387f, -0.07513773f, -0.08502149f, +0.06379283f, +0.28695264f, +0.42369503f, +0.33407152f, -0.00713669f },
        { +0.06227960f, -0.06762779f, -0.09222849f, +0.04063716f, +0.26324126f, +0.41839850f, +0.35339543f, +0.02190434f },
        { +0.06412598f, -0.05898258f, -0.09671856f, +0.01906439f, +0.23804919f, +0.40935272f, +0.37039199f, +0.05471684f },
        { +0.06431002f, -0.04943576f, -0.09852026f, -0.00067951f, +0.21164128f, +0.39655676f, +0.38482442f, +0.09130305f },
        { +0.06284107f, -0.03922416f, -0.09768654f, -0.01837108f, +0.18428174f, +0.38002986f, +0.39647412f, +0.13165501f },
        { +0.05974818f, -0.02858507f, -0.09429120f, -0.03380863f, +0.15623139f, +0.35980755f, +0.40513945f, +0.17575833f },
        { +0.05507757f, -0.01775400f, -0.08842520f, -0.04681083f, +0.12774540f, +0.33593756f, +0.41063362f, +0.22359586f },
    },
    {
        { +0.04889007f, -0.00696305f, -0.08019337f, -0.05721501f, +0.09907158f, +0.30847597f, +0.41278264f, +0.27515116f },
        { +0.04125869f, +0.00356019f, -0.06971116f, -0.06487493f, +0.07044937f, +0.27748343f, +0.41142237f, +0.33041203f },
        { +0.03226649f, +0.01359320f, -0.05710180f, -0.06965835f, +0.04210931f, +0.24302174f, +0.40639576f, +0.38937366f },
        { +0.02200457f, +0.02291867f, -0.04249386f, -0.07144433f, +0.01427310f, +0.20515066f, +0.39754945f, +0.45204175f },
        { +0.01057037f, +0.03132412f, -0.02601895f, -0.07012039f, -0.01284601f, +0.16392475f, +0.38473055f, +0.51843554f },
        { -0.00193380f, +0.03860116f, -0.00780992f, -0.06557956f, -0.03904231f, +0.11939067f, +0.36778280f, +0.58859098f },
        { -0.01540191f, +0.04454433f, +0.01200064f, -0.05771729f, -0.06411637f, +0.07158449f, +0.34654287f, +0.66256320f },
        { -0.02972511f, +0.04894958f, +0.03328161f, -0.04642820f, -0.08787347f, +0.02052916f, +0.32083613f, +0.74043030f },
    },
    {
        { -0.04479240f, +0.05161240f, +0.05590427f, -0.03160285f, -0.11012167f, -0.03376799f, +0.29047236f, +0.82229590f },
        { -0.06049098f, +0.05232555f, +0.07974289f, -0.01312418f, -0.13066952f, -0.09131772f, +0.25524083f, +0.90829313f },
        { -0.07670637f, +0.05087644f, +0.10467513f, +0.00913618f, -0.14932354f, -0.15215151f, +0.21490507f, +0.99858862f },
        { -0.09332223f, +0.04704398f, +0.13058223f, +0.03532191f, -0.16588508f, -0.21632440f, +0.16919687f, +1.09338677f },
        { -0.11021998f, +0.04059507f, +0.15734887f, +0.06559649f, -0.18014707f, -0.28391811f, +0.11780947f, +1.19293523f },
        { -0.12727807f, +0.03128029f, +0.18486297f, +0.10014814f, -0.19188991f, -0.35504469f, +0.06038968f, +1.29753160f },
        { -0.14437100f, +0.01882900f, +0.21301514f, +0.13919558f, -0.20087701f, -0.42985082f, -0.00347149f, +1.40753067f },
        { -0.16136788f, +0.00294343f, +0.24169806f, +0.18299469f, -0.20684920f, -0.50852293f, -0.07424992f, +1.52335370f },
    },
};

static inline void s2_cp_mrc_engine_reset(struct s2_cp_mrc_engine *e,
                                          uint32_t ants, int32_t sh,
                                          uint32_t track, uint32_t slip_mode, uint32_t level_mode)
{
    e->ants          = (ants == 4u) ? 4u : ((ants == 2u) ? 2u : 1u);
    e->sh            = sh;
    e->track         = track;
    e->slip_mode     = slip_mode;
    e->level_mode    = level_mode;
    e->sym_in        = 0u;
    e->min_sym       = 0u;
    e->weights_valid = 0u;
    e->known_mode    = 0u;
    e->known_strange = 0u;
    e->known_locked  = 0u;
    e->dc_bin        = 999.0f;
    e->last_w_sc     = 0.0f;
    e->w_mean_last   = 0.0f;
    e->last_w_ratio  = 1.0f;
    e->g_baked       = 0.0f;
    e->agree_coh     = 1.0f;
    e->used_mask     = (1u << e->ants) - 1u;
    for (uint32_t a = 0u; a < S2_CP_MRC_MAX_ANTS; a++) {
        e->share[a]     = (a < e->ants) ? (1.0f / (float)e->ants) : 0.0f;
        e->agree[a][0]  = 1.0f;
        e->agree[a][1]  = 1.0f;
        e->wn[a]        = (a < e->ants) ? 1.0f : 0.0f;
        e->turn_sure[a] = 0.0f;
        for (int n = 0; n < 112; n++) {
            e->h2_re[a][n] = 0.0f;
            e->h2_im[a][n] = 0.0f;
        }
    }
    for (int n = 0; n < 112; n++) e->h2_cnt[n] = 0u;
    for (uint32_t s = 0u; s < S2_DEMOD_AVG; s++) {
        e->win_ph[s]   = 0u;
        e->win_good[s] = 0u;
    }
    s2_cp_irc_reset(&e->irc);
}

static inline void s2_cp_mrc_engine_flush_ring(struct s2_cp_mrc_engine *e)
{
    e->min_sym = e->sym_in;
    for (uint32_t s = 0u; s < S2_DEMOD_AVG; s++) e->win_good[s] = 0u;
    s2_cp_irc_reset(&e->irc);
}

/* Rotate stored linear comb pilots by exp(+j * omega * k) on +-2 sample CP-centering slip */
static S2_DEMOD_NOINLINE void s2_cp_mrc_engine_shift_ref(struct s2_cp_mrc_engine *e, int32_t delta_samps)
{
    if (delta_samps == 0 || e->sym_in == 0u) return;
    const float omega = (float)delta_samps * (6.283185307f / 1024.0f);
    float c1[112], s1[112];
    float sn, cs, dsn, dcs;
    s2_sincosf_fast(omega * (-444.0f), &sn, &cs);
    s2_sincosf_fast(omega * 8.0f, &dsn, &dcs);
    for (int n = 0; n < 112; n++) {
        c1[n] = cs;
        s1[n] = sn;
        float ncs = cs * dcs - sn * dsn;
        sn = cs * dsn + sn * dcs;
        cs = ncs;
    }
    uint32_t n_slots = (e->sym_in < S2_DEMOD_AVG) ? e->sym_in : S2_DEMOD_AVG;
    for (uint32_t s = 0u; s < n_slots; s++) {
        int ph_s = (int)e->win_ph[s];
        for (int idx = 0; idx < 28; idx++) {
            int n = ph_s + (idx << 2);
            float cr = c1[n], ci = s1[n];
            for (uint32_t a = 0u; a < e->ants; a++) {
                float r = e->lin_re[a][s][idx], im = e->lin_im[a][s][idx];
                e->lin_re[a][s][idx] = r * cr - im * ci;
                e->lin_im[a][s][idx] = r * ci + im * cr;
            }
        }
    }
    /* Also rotate stored continual pilots (even slots) by exp(+j * omega * k) so pil_sum stays aligned */
    for (int i = 0; i < 24; i++) {
        float psn, pcs;
        s2_sincosf_fast(omega * (float)k_s2_ofdm_pilots[i], &psn, &pcs);
        for (uint32_t s = 0u; s < n_slots; s += 2u) {
            for (uint32_t a = 0u; a < e->ants; a++) {
                float r = e->pil_re[a][s][i], im = e->pil_im[a][s][i];
                e->pil_re[a][s][i] = r * pcs - im * psn;
                e->pil_im[a][s][i] = r * psn + im * pcs;
            }
        }
    }
    e->g_baked -= omega;
}

/*
 * Ingest 1..4 symbols of gathered pre-MRC comb + continual pilot bins from `gpre_base` into CP ring.
 * Uses antenna-outer linear cache-line loops (~22 us/bank on 4-ant, ~11 us on 2-ant at 416 MHz CP).
 * Tracks per-slot `win_good[]` so faded/noisy symbols never corrupt the 32-symbol channel average.
 */
static S2_DEMOD_NOINLINE void s2_cp_mrc_engine_ingest_bank_g(struct s2_cp_mrc_engine *e,
                                                             const uint8_t *gpre_base,
                                                             uint32_t n_syms,
                                                             const uint32_t sym_idx[4],
                                                             const uint8_t  use_full[4],
                                                             const uint8_t  pred_ph[4],
                                                             const uint8_t  ph[4],
                                                             const uint8_t  good_in[4],
                                                             const float    c_in[4],
                                                             const float    g_in[4])
{
    static const uint8_t k_pstep[23] = { 3, 2, 4, 1, 2, 0, 6, 1, 1, 2, 2, 7, 4, 6, 1, 6, 1, 4, 0, 1, 5, 2, 2 };
    const float kS  = 1.0f / 32768.0f;
    const float wph = -0.04908738521234052f;
    const uint32_t ants = e->ants;
    const uint32_t sym_stride = s2_dem_gpre_sym_stride(ants);
    float cs_t[28], sn_t[28];
    float pcr_t[24], pci_t[24];
    float irc_zr[4][24][4], irc_zi[4][24][4];
    uint8_t irc_good[4] = { 0u, 0u, 0u, 0u };

    for (uint32_t f = 0u; f < n_syms; f++) {
        uint32_t si = sym_idx[f];
        uint32_t slot = si & (S2_DEMOD_AVG - 1u);
        const uint8_t *sym_ptr = gpre_base + f * sym_stride;
        const float dg = wph - g_in[f];
        const int is_good = (good_in == (const uint8_t *)0 || good_in[f] != 0u) ? 1 : 0;

        const int skip_ring = (!is_good && e->weights_valid) ? 1 : 0;
        if (skip_ring) {
            e->win_good[slot] = 0u;
        } else if (use_full[f] || ph[f] == pred_ph[f]) {
            e->win_ph[slot]   = ph[f];
            e->win_good[slot] = (uint8_t)is_good;
            int k0 = -444 + (int)ph[f] * 8;
            float sn, cs, dsn, dcs;
            s2_sincosf_fast(wph * (float)(k0 + 1) - c_in[f] - g_in[f] * (float)k0, &sn, &cs);
            s2_sincosf_fast(32.0f * dg, &dsn, &dcs);
            for (int idx = 0; idx < 28; idx++) {
                cs_t[idx] = cs * kS;
                sn_t[idx] = sn * kS;
                float ncs = cs * dcs - sn * dsn;
                sn = cs * dsn + sn * dcs;
                cs = ncs;
            }
            if (use_full[f]) {
                const int gi0 = 35 + (int)ph[f];
                for (uint32_t a = 0u; a < ants; a++) {
                    const int16_t *ga = (const int16_t *)(const void *)(sym_ptr + a * S2_DEM_GPRE_ANT_OFF);
                    float *lr = e->lin_re[a][slot];
                    float *li = e->lin_im[a][slot];
                    for (int idx = 0; idx < 28; idx++) {
                        int gi = gi0 + (idx << 2);
                        float r = (float)ga[2 * gi], im = (float)ga[2 * gi + 1];
                        lr[idx] = r * cs_t[idx] - im * sn_t[idx];
                        li[idx] = r * sn_t[idx] + im * cs_t[idx];
                    }
                }
            } else {
                for (uint32_t a = 0u; a < ants; a++) {
                    const int16_t *ga = (const int16_t *)(const void *)(sym_ptr + a * S2_DEM_GPRE_ANT_OFF) + 70;
                    float *lr = e->lin_re[a][slot];
                    float *li = e->lin_im[a][slot];
                    for (int idx = 0; idx < 28; idx++) {
                        float r = (float)ga[2 * idx], im = (float)ga[2 * idx + 1];
                        lr[idx] = r * cs_t[idx] - im * sn_t[idx];
                        li[idx] = r * sn_t[idx] + im * cs_t[idx];
                    }
                }
            }
        }

        /* Ingest time-aligned continual pilots on even symbols (and all symbols on 4-ant for IRC,
         * even when post-MRC good==0 so heavy jamming never starves the spatial covariance estimator). */
        const int store_pil = (!skip_ring && ((slot & 1u) == 0u)) ? 1 : 0;
        const int store_irc = (ants == 4u && f < 4u) ? 1 : 0;
        if (store_pil || store_irc) {
            float u4c, u4s, rc[8], rs[8];
            s2_sincosf_fast(4.0f * dg, &u4s, &u4c);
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
            float pcs, psn;
            s2_sincosf_fast(wph * (-443.0f) - c_in[f] - g_in[f] * (-444.0f), &psn, &pcs);
            for (int i = 0; i < 24; i++) {
                float sc = kS * (float)k_s2_ofdm_pilot_signs[i];
                pcr_t[i] = pcs * sc;
                pci_t[i] = psn * sc;
                if (i < 23) {
                    const int t = k_pstep[i];
                    const float nc = pcs * rc[t] - psn * rs[t];
                    psn = pcs * rs[t] + psn * rc[t];
                    pcs = nc;
                }
            }
            for (uint32_t a = 0u; a < ants; a++) {
                const int16_t *ga = (const int16_t *)(const void *)(sym_ptr + a * S2_DEM_GPRE_ANT_OFF);
                float *pr = e->pil_re[a][slot];
                float *pi = e->pil_im[a][slot];
                for (int i = 0; i < 24; i++) {
                    float r = (float)ga[2 * i], im = (float)ga[2 * i + 1];
                    float zr = r * pcr_t[i] - im * pci_t[i];
                    float zi = r * pci_t[i] + im * pcr_t[i];
                    if (store_pil) {
                        pr[i] = zr;
                        pi[i] = zi;
                    }
                    if (store_irc) {
                        irc_zr[f][i][a] = zr;
                        irc_zi[f][i][a] = zi;
                    }
                }
            }
            if (store_irc) irc_good[f] = 1u;
        }

        e->sym_in = si + 1u;
    }
    if (ants == 4u) {
        s2_cp_irc_ingest_pilots(&e->irc, n_syms, irc_good, irc_zr, irc_zi);
    }
}

static inline void s2_cp_mrc_engine_ingest_bank(struct s2_cp_mrc_engine *e,
                                                const uint8_t *gpre_base,
                                                uint32_t n_syms,
                                                const uint32_t sym_idx[4],
                                                const uint8_t  use_full[4],
                                                const uint8_t  pred_ph[4],
                                                const uint8_t  ph[4],
                                                const float    c_in[4],
                                                const float    g_in[4])
{
    s2_cp_mrc_engine_ingest_bank_g(e, gpre_base, n_syms, sym_idx, use_full, pred_ph, ph,
                                   (const uint8_t *)0, c_in, g_in);
}

/* Deterministic OpenOFDM scattered comb pilot signs: every 8th bit of LFSR s[n]=s[n-2]^s[n-11]
 * seeded with 0x2b1u (matches all 24 continual pilots 24/24; bit n set => -1.0f, clear => +1.0f). */
static inline float s2_cp_comb_sign(int n)
{
    static const uint32_t k_comb_neg[4] = { 0x8f7655e0u, 0x7217494du, 0xbdc95d85u, 0x0000cb9cu };
    return ((k_comb_neg[n >> 5] >> (n & 31)) & 1u) ? -1.0f : 1.0f;
}

static inline int s2_cp_dc_comb(float dc_bin)
{
    if (dc_bin < -444.0f || dc_bin > 444.0f) return -1;
    float nf = (dc_bin + 444.0f) * 0.125f;
    int n = (int)(nf + 0.5f);
    if (n < 2 || n >= 110 || n == 55) return -1;
    float k_n = (float)(-444 + 8 * n);
    return (s2_fabsf(k_n - dc_bin) <= 1.5f) ? n : -1;
}

/* Optional cooperative callback so CP can ingest a new GPRE bank with <25 us latency;
 * returns non-zero if a RESET/SHIFT_REF/FLUSH_RING aborted the in-progress weight build. */
typedef int (*s2_cp_mrc_poll_fn)(void *ctx);

/*
 * 8-tap Wiener comb-to-carrier channel interpolator (FIT_DELAY=0.85 rad/comb, FIT_NOISE=0.02):
 *   - Removes mean delay turn^n before interpolating so large CP offsets never distort the filter
 *   - Cubic-interpolates empty DC-hole comb bin n=55 (k=-4) and any receiver DC-hit comb bin
 *   - Outputs conjugated H_conj = (hr_out, hi_out) and |H|^2 = a2_out across all 896 bins
 *   - Hoists the 8 comb taps into FP registers outside p=0..7 and polls poll_cb every 16 comb bins
 *   - Returns 1 immediately if poll_cb signals abort, else 0.
 */
static S2_DEMOD_NOINLINE int s2_cp_mrc_fit_carriers(const float *hcr, const float *hci,
                                                    float turn_r, float turn_i, int dc_fill,
                                                    float *hr_out, float *hi_out, float *a2_out,
                                                    s2_cp_mrc_poll_fn poll_cb, void *poll_ctx)
{
    float tr[112], ti[112];
    tr[0] = 1.0f;
    ti[0] = 0.0f;
    for (int n = 0; n < 111; n++) {
        tr[n + 1] = tr[n] * turn_r - ti[n] * turn_i;
        ti[n + 1] = tr[n] * turn_i + ti[n] * turn_r;
    }

    /* Exact 8th-root of (turn_r, turn_i) via 3 half-angle steps (zero atan2/trig!) */
    float sr = turn_r, si = turn_i;
    for (int k = 0; k < 3; k++) {
        float p1 = 0.5f * (1.0f + sr);
        float m1 = 0.5f * (1.0f - sr);
        sr = s2_sqrtf(s2_fmaxf(0.0f, p1));
        si = s2_copysignf(s2_sqrtf(s2_fmaxf(0.0f, m1)), si);
    }

    /* Remove mean delay turn^n from comb channel */
    float hr[112], hi[112];
    for (int n = 0; n < 112; n++) {
        hr[n] = hcr[n] * tr[n] + hci[n] * ti[n];
        hi[n] = hci[n] * tr[n] - hcr[n] * ti[n];
    }

    /* Fill empty DC-hole comb bin n=55 (k=-4) & optional receiver DC-hit comb bin via 4-pt cubic */
    hr[55] = ((hr[54] + hr[56]) * 4.0f - hr[53] - hr[57]) * (1.0f / 6.0f);
    hi[55] = ((hi[54] + hi[56]) * 4.0f - hi[53] - hi[57]) * (1.0f / 6.0f);
    if (dc_fill >= 2 && dc_fill < 110 && dc_fill != 55) {
        hr[dc_fill] = ((hr[dc_fill - 1] + hr[dc_fill + 1]) * 4.0f - hr[dc_fill - 2] - hr[dc_fill + 2]) * (1.0f / 6.0f);
        hi[dc_fill] = ((hi[dc_fill - 1] + hi[dc_fill + 1]) * 4.0f - hi[dc_fill - 2] - hi[dc_fill + 2]) * (1.0f / 6.0f);
    }

    for (int n = 0; n < 112; n++) {
        if (((n & 15) == 0) && n > 0 && poll_cb && poll_cb(poll_ctx)) return 1;
        const int at = (n < 3) ? 0 : ((n > 107) ? 104 : (n - 3));
        const int o  = n - at;
        const float h0r = hr[at + 0], h1r = hr[at + 1], h2r = hr[at + 2], h3r = hr[at + 3];
        const float h4r = hr[at + 4], h5r = hr[at + 5], h6r = hr[at + 6], h7r = hr[at + 7];
        const float h0i = hi[at + 0], h1i = hi[at + 1], h2i = hi[at + 2], h3i = hi[at + 3];
        const float h4i = hi[at + 4], h5i = hi[at + 5], h6i = hi[at + 6], h7i = hi[at + 7];
        float wr = tr[n], wi = ti[n];
        const float *fw = k_s2_cp_fit[o][0];
        float *or_p = hr_out + (n << 3);
        float *oi_p = hi_out + (n << 3);
        float *oa_p = a2_out + (n << 3);
        for (int p = 0; p < 8; p++, fw += 8) {
            float f0 = fw[0], f1 = fw[1], f2 = fw[2], f3 = fw[3];
            float f4 = fw[4], f5 = fw[5], f6 = fw[6], f7 = fw[7];
            float r = f0 * h0r + f1 * h1r + f2 * h2r + f3 * h3r
                    + f4 * h4r + f5 * h5r + f6 * h6r + f7 * h7r;
            float q = f0 * h0i + f1 * h1i + f2 * h2i + f3 * h3i
                    + f4 * h4i + f5 * h5i + f6 * h6i + f7 * h7i;
            /* Store conj(H) = (r*wr - q*wi, -(r*wi + q*wr)) and |H|^2 = r^2 + q^2 */
            or_p[p] =  (r * wr - q * wi);
            oi_p[p] = -(r * wi + q * wr);
            oa_p[p] =  r * r + q * q;
            float nwr = wr * sr - wi * si;
            wi = wr * si + wi * sr;
            wr = nwr;
        }
    }
    return 0;
}

/*
 * Fallback per-antenna 2-state Viterbi unwrap_pilots + mean_turn + DC-hole fill (for non-0x2b1u TX).
 * Anchored directly to time-aligned continual pilots pil_r/i so every antenna's 112 comb roots
 * resolve to the true +H[a] polarity across notches and the DC hole.
 */
static S2_DEMOD_NOINLINE void s2_cp_mrc_unwrap_viterbi_ant(float *amp, float *ur, float *ui,
                                                           const float *pref_r, const float *pref_i,
                                                           float *turn_sure,
                                                           float *out_tr, float *out_ti)
{
    /* 1. Power-agnostic squared-step mean turn across interior comb pilots [16..94] (skip hole n=54,55) */
    float sr = 0.0f, si = 0.0f;
    for (int n = 16; n < 95; n++) {
        if (n == 54 || n == 55) continue;
        float ar = ur[n + 1] * ur[n] + ui[n + 1] * ui[n];
        float ai = ui[n + 1] * ur[n] - ur[n + 1] * ui[n];
        sr += ar * ar - ai * ai;
        si += 2.0f * ar * ai;
    }
    float m  = s2_sqrtf(sr * sr + si * si);
    float c  = (m > 0.0f) ? (sr / m) : 1.0f;
    float tr = s2_sqrtf(s2_fmaxf(0.0f, 0.5f * (1.0f + c)));
    float ti = s2_copysignf(s2_sqrtf(s2_fmaxf(0.0f, 0.5f * (1.0f - c))), si);

    /* Disambiguate 180-deg half-turn (64-sample delay) using continual pilots spaced an odd number of comb bins apart */
    {
        float s = 0.0f, pw = 1e-30f;
        for (int i = 0; i < 24; i++) pw += pref_r[i] * pref_r[i] + pref_i[i] * pref_i[i];
        for (int i = 0; i < 23; i++) {
            int gap = (int)k_s2_ofdm_pilots[i + 1] - (int)k_s2_ofdm_pilots[i];
            if ((gap & 15) != 8 || gap > 40) continue;
            float r = tr, q = ti;
            for (int g = 8; g < gap; g += 8) {
                float x = r * tr - q * ti;
                q = r * ti + q * tr;
                r = x;
            }
            s += (pref_r[i + 1] * pref_r[i] + pref_i[i + 1] * pref_i[i]) * r +
                 (pref_i[i + 1] * pref_r[i] - pref_r[i + 1] * pref_i[i]) * q;
        }
        *turn_sure += (s / pw - *turn_sure) * 0.1f;
        if (*turn_sure < 0.0f) { tr = -tr; ti = -ti; }
    }
    *out_tr = tr;
    *out_ti = ti;

    /* Fill empty DC-hole comb bin n=55 from neighbors n=54 and n=56 before Viterbi unwrap */
    {
        const int a = 54, b = 56;
        float t2r = tr * tr - ti * ti, t2i = 2.0f * tr * ti;
        float dot = ur[b] * (ur[a] * t2r - ui[a] * t2i) + ui[b] * (ur[a] * t2i + ui[a] * t2r);
        float sg  = (dot < 0.0f) ? -1.0f : 1.0f;
        float rr  = ur[a] * tr - ui[a] * ti + sg * (ur[b] * tr + ui[b] * ti);
        float ri  = ur[a] * ti + ui[a] * tr + sg * (ui[b] * tr - ur[b] * ti);
        float mm  = s2_sqrtf(rr * rr + ri * ri);
        if (mm > 0.0f) { ur[55] = rr / mm; ui[55] = ri / mm; }
        amp[55] = 0.5f * (amp[a] + amp[b]);
    }

    /* 2. Soft sign evidence from all 24 continual pilots (already sign-removed in pil_r/pil_i) */
    float ev[112];
    float mean = 0.0f;
    for (int n = 0; n < 112; n++) {
        ev[n] = 0.0f;
        mean += amp[n];
    }
    mean = mean * (1.0f / 112.0f) + 1e-30f;
    const float inv = 1.0f / mean, inv2 = inv * inv;
    for (int i = 0; i < 24; i++) {
        const float pr  = pref_r[i];
        const float pi  = pref_i[i];
        const int   at  = (int)k_s2_ofdm_pilots[i] + 444;
        const int   n   = at >> 3;
        ev[n] += (ur[n] * pr + ui[n] * pi) * amp[n] * inv2;
        if (at & 7) {
            ev[n + 1] += (ur[n + 1] * pr + ui[n + 1] * pi) * amp[n + 1] * inv2;
        }
    }

    /* 3. Forward 2-state Viterbi DP (states: 0 = keep +, 1 = flip -) */
    const float k_neighbour = 2.0f;
    uint8_t from[112];
    from[0] = 0u;
    float p = ev[0], mn = -ev[0];
    for (int n = 1; n < 112; n++) {
        const float w = s2_fminf(amp[n], amp[n - 1]);
        const float d = k_neighbour * w * inv *
            ((ur[n] * ur[n - 1] + ui[n] * ui[n - 1]) * tr +
             (ui[n] * ur[n - 1] - ur[n] * ui[n - 1]) * ti);
        const float pp = p + d, pm = mn - d;
        const float mp = p - d, mm = mn + d;
        from[n] = (uint8_t)(((pm > pp) ? 1u : 0u) | (((mm > mp) ? 1u : 0u) << 1));
        p  = ((pm > pp) ? pm : pp) + ev[n];
        mn = ((mm > mp) ? mm : mp) - ev[n];
    }

    /* 4. Backtrack optimal sign sequence */
    int neg = (mn > p) ? 1 : 0;
    for (int n = 111; n >= 0; n--) {
        if (neg) {
            ur[n] = -ur[n];
            ui[n] = -ui[n];
        }
        if (n > 0) neg = (from[n] >> neg) & 1;
    }
}

/*
 * Full (or slope-only rebake) 1/2/4-antenna MRC weight builder -> contiguous Q15 `W0..W(ants-1)`
 * at `w_out_base` (`ants * 4096 B`, 64B aligned, stride `0x1000` per antenna for `OP_OFDM_MRC4_COMBINE`!).
 *
 * Clipping-aware: any antenna with bit `a` set in `clip_mask` receives weight `0` (unless ALL
 * antennas are flagged, in which case all are retained so demod never goes completely blind).
 */
static S2_DEMOD_NOINLINE void s2_cp_mrc_engine_build_weights(struct s2_cp_mrc_engine *e,
                                                             int rebake_only,
                                                             float g_cur,
                                                             uint32_t clip_mask,
                                                             const float noise_in[4],
                                                             const float pref_re[4][24],
                                                             const float pref_im[4][24],
                                                             int16_t *w_out_base,
                                                             s2_cp_mrc_poll_fn poll_cb,
                                                             void *poll_ctx)
{
    const float wph = -0.04908738521234052f;
    const uint32_t ants = e->ants;
    const int sh = e->sh;
    const uint32_t all_mask = (1u << ants) - 1u;
    uint32_t active_mask = all_mask & ~clip_mask;
    if (active_mask == 0u) active_mask = all_mask; /* safety: never zero all chains */
    e->used_mask = active_mask;

    if (!e->weights_valid) {
        uint32_t *wp = (uint32_t *)(void *)w_out_base;
        for (uint32_t i = 0u; i < ants * 1024u; i++) wp[i] = 0u;
    }

    /* Precompute clipping-aware inverse-noise weights wn[a] (needed for both channel est & MMSE reg) */
    float nmax = 1e-12f;
    for (uint32_t a = 0u; a < ants; a++) {
        if (!(active_mask & (1u << a))) continue;
        float na = s2_fmaxf(noise_in[a], 1e-12f);
        if (na > nmax) nmax = na;
    }
    for (uint32_t a = 0u; a < ants; a++) {
        if (!(active_mask & (1u << a))) {
            e->wn[a] = 0.0f;
        } else {
            float na = s2_fmaxf(noise_in[a], 1e-12f);
            e->wn[a] = s2_fminf(nmax / na, 1e4f);
        }
    }

    int do_ch_est = (!rebake_only || !e->weights_valid) ? 1 : 0;
    uint32_t n_slots = 0u, s0 = 0u, good_ph_mask = 0u;
    if (do_ch_est) {
        /* Always average full 32-symbol (1.25 ms) sliding window = 8 comb hits/pilot + 16 continual
         * pilots (+6 dB channel-est & anchor SNR vs 8-sym window!), while keeping fast refresh
         * cadence (every 16 or 32 syms). Exclude faded/bad slots; if any comb phase has 0 good
         * symbols while weights are already valid, hold existing channel estimate instead of
         * mixing stale un-ingested ring slots from 32+ symbols ago (or pre-LNA-switch)! */
        n_slots = (e->sym_in < S2_DEMOD_AVG) ? e->sym_in : S2_DEMOD_AVG;
        if (e->sym_in > e->min_sym) {
            uint32_t post_flush = e->sym_in - e->min_sym;
            if (post_flush >= 4u && post_flush < n_slots) n_slots = post_flush;
        }
        s0 = (e->sym_in >= n_slots) ? (e->sym_in - n_slots) : 0u;
        for (uint32_t i = 0u; i < n_slots; i++) {
            const uint32_t s = (s0 + i) & (S2_DEMOD_AVG - 1u);
            if (e->win_good[s]) good_ph_mask |= (1u << (e->win_ph[s] & 3u));
        }
        if (e->weights_valid && good_ph_mask != 0x0fu) {
            do_ch_est = 0;
        }
    }
    if (do_ch_est) {
        /* 1. Re-sum comb window (linear coherent; apply known 0x2b1u LFSR signs once at normalization) */
        for (uint32_t a = 0u; a < ants; a++) {
            float *hr_a = e->h2_re[a], *hi_a = e->h2_im[a];
            for (int n = 0; n < 112; n++) { hr_a[n] = 0.0f; hi_a[n] = 0.0f; }
        }
        for (int n = 0; n < 112; n++) e->h2_cnt[n] = 0u;
        const int use_good_only = (good_ph_mask == 0x0fu) ? 1 : 0;
        float pil_r[S2_CP_MRC_MAX_ANTS][24], pil_i[S2_CP_MRC_MAX_ANTS][24];
        for (uint32_t a = 0u; a < ants; a++) {
            for (int i = 0; i < 24; i++) { pil_r[a][i] = 0.0f; pil_i[a][i] = 0.0f; }
        }
        uint32_t pil_cnt = 0u;
        for (uint32_t i = 0u; i < n_slots; i++) {
            if (((i & 7u) == 0u) && i > 0u && poll_cb && poll_cb(poll_ctx)) return;
            const uint32_t s = (s0 + i) & (S2_DEMOD_AVG - 1u);
            if (use_good_only && !e->win_good[s]) continue;
            int ph_s = (int)e->win_ph[s];
            for (int n = ph_s; n < 112; n += 4) e->h2_cnt[n]++;
            for (uint32_t a = 0u; a < ants; a++) {
                const float *lr = e->lin_re[a][s], *li = e->lin_im[a][s];
                float *hr_a = e->h2_re[a], *hi_a = e->h2_im[a];
                for (int idx = 0, n = ph_s; idx < 28; idx++, n += 4) {
                    hr_a[n] += lr[idx];
                    hi_a[n] += li[idx];
                }
            }
            if ((s & 1u) == 0u) {
                for (uint32_t a = 0u; a < ants; a++) {
                    const float *pr = e->pil_re[a][s], *pi_s = e->pil_im[a][s];
                    for (int pi = 0; pi < 24; pi++) {
                        pil_r[a][pi] += pr[pi];
                        pil_i[a][pi] += pi_s[pi];
                    }
                }
                pil_cnt++;
            }
        }
        if (pil_cnt > 0u) {
            const float inv_ns = 1.0f / (float)pil_cnt;
            for (uint32_t a = 0u; a < ants; a++) {
                for (int pi = 0; pi < 24; pi++) {
                    pil_r[a][pi] *= inv_ns;
                    pil_i[a][pi] *= inv_ns;
                }
            }
        } else {
            for (uint32_t a = 0u; a < ants; a++) {
                for (int pi = 0; pi < 24; pi++) {
                    float sgn = (float)k_s2_ofdm_pilot_signs[pi];
                    pil_r[a][pi] = pref_re[a][pi] * sgn;
                    pil_i[a][pi] = pref_im[a][pi] * sgn;
                }
            }
        }
        if (poll_cb && poll_cb(poll_ctx)) return;

        /* Normalize linear comb averages and apply 0x2b1u LFSR signs once per comb bin.
         * Real HDZero VTXs match 112/112 signs (agree_lin ~0.70..0.99 even at 0 dB/ant), giving zero
         * squaring SNR loss (+3..5 dB!) and zero 180-deg root flips; non-matching TXs fall back cleanly. */
        float inv_sgn[112];
        for (int n = 0; n < 112; n++) {
            float inv_c = (e->h2_cnt[n] > 0u) ? (1.0f / (float)e->h2_cnt[n]) : 0.0f;
            inv_sgn[n] = inv_c * s2_cp_comb_sign(n);
        }
        for (uint32_t a = 0u; a < ants; a++) {
            float *hr_a = e->h2_re[a], *hi_a = e->h2_im[a];
            for (int n = 0; n < 112; n++) {
                hr_a[n] *= inv_sgn[n];
                hi_a[n] *= inv_sgn[n];
            }
        }
        float lin_sr = 0.0f, lin_si = 0.0f, lin_pw = 1e-30f;
        for (uint32_t a = 0u; a < ants; a++) {
            if (!(active_mask & (1u << a))) continue;
            float wa = e->wn[a];
            for (int n = 0; n < 111; n++) {
                if (n == 54 || n == 55) continue;
                float r0 = e->h2_re[a][n],     i0 = e->h2_im[a][n];
                float r1 = e->h2_re[a][n + 1], i1 = e->h2_im[a][n + 1];
                lin_sr += (r1 * r0 + i1 * i0) * wa;
                lin_si += (i1 * r0 - r1 * i0) * wa;
                lin_pw += (r0 * r0 + i0 * i0) * wa;
            }
        }
        float lin_m     = s2_sqrtf(lin_sr * lin_sr + lin_si * lin_si);
        float agree_lin = lin_m / lin_pw;
        if (agree_lin >= 0.42f) {
            e->known_locked  = 1u;
            e->known_strange = 0u;
        }
        /* Once 0x2b1u signs are confirmed on a real HDZero VTX, stay in coherent linear mode across
         * deep edge-of-range multipath dips (never drop into -4 dB squaring+Viterbi on noisy fades!). */
        int use_known = (agree_lin >= 0.25f || (e->known_locked && e->known_strange < 8u)) ? 1 : 0;
        if (agree_lin >= 0.25f) {
            e->known_mode    = 1u;
            e->known_strange = 0u;
        } else if (use_known) {
            if (e->known_strange < 255u) e->known_strange++;
            e->known_mode = 1u;
        } else {
            if (e->known_strange < 255u) e->known_strange++;
            e->known_mode = 0u;
        }

        static const uint8_t k_cp_n[4] = { 0u, 101u, 106u, 111u };
        const int dc_fill = s2_cp_dc_comb(e->dc_bin);

        if (use_known) {
            /* Global polarity check against continual pilots (normally +1.0f; guards global sign flip) */
            float gdot = 0.0f;
            for (uint32_t a = 0u; a < ants; a++) {
                if (!(active_mask & (1u << a))) continue;
                float wa = e->wn[a];
                for (int ci = 0; ci < 4; ci++) {
                    static const uint8_t k_cp_pi[4] = { 0u, 21u, 22u, 23u };
                    int cn = k_cp_n[ci];
                    int pi = k_cp_pi[ci];
                    gdot += (e->h2_re[a][cn] * pil_r[a][pi] + e->h2_im[a][cn] * pil_i[a][pi]) * wa;
                }
            }
            float gsgn = (gdot < 0.0f) ? -1.0f : 1.0f;

            for (uint32_t a = 0u; a < ants; a++) {
                if (poll_cb && poll_cb(poll_ctx)) return;
                float hcr[112], hci[112];
                for (int n = 0; n < 112; n++) {
                    hcr[n] = e->h2_re[a][n] * gsgn;
                    hci[n] = e->h2_im[a][n] * gsgn;
                }
                /* (the continual pilots on comb places are as strong as the comb pilots, so nothing is scaled there) */
                /* Per-antenna mean delay turn directly from linear H (zero squaring, zero 64-samp ambiguity!) */
                float asr = 0.0f, asi = 0.0f;
                for (int n = 0; n < 111; n++) {
                    if (n == 54 || n == 55) continue;
                    asr += hcr[n + 1] * hcr[n] + hci[n + 1] * hci[n];
                    asi += hci[n + 1] * hcr[n] - hcr[n + 1] * hci[n];
                }
                float am = s2_sqrtf(asr * asr + asi * asi);
                float tr = (am > 0.0f) ? (asr / am) : 1.0f;
                float ti = (am > 0.0f) ? (asi / am) : 0.0f;

                /* 8-tap Wiener comb interpolation (fills n=55 DC hole + receiver DC comb bin) */
                if (s2_cp_mrc_fit_carriers(hcr, hci, tr, ti, dc_fill, e->g_re[a], e->g_im[a], e->a2[a],
                                           poll_cb, poll_ctx)) return;
                e->agree[a][0] = 1.0f;
                e->agree[a][1] = 1.0f;
            }
            e->agree_coh = agree_lin;
            if (poll_cb && poll_cb(poll_ctx)) return;

            float share_num[S2_CP_MRC_MAX_ANTS] = { 0.0f, 0.0f, 0.0f, 0.0f };
            float share_den = 1e-30f;
            for (uint32_t a = 0u; a < ants; a++) {
                if (!(active_mask & (1u << a))) continue;
                for (int i = 0; i < 24; i++) {
                    int j = (int)k_s2_ofdm_pilots[i] + 444;
                    share_num[a] += e->a2[a][j] * e->wn[a];
                }
                share_den += share_num[a];
            }
            for (uint32_t a = 0u; a < S2_CP_MRC_MAX_ANTS; a++) {
                e->share[a] = (a < ants && (active_mask & (1u << a))) ? (share_num[a] / share_den) : 0.0f;
            }
        } else {
            /* Fallback path (non-0x2b1u TX): square linear comb samples -> half-angle roots ->
             * DC-hole fill + 2-state Viterbi + 8-tap Wiener interpolation + half-band agree check. */
            for (int n = 0; n < 112; n++) {
                for (uint32_t a = 0u; a < ants; a++) {
                    e->h2_re[a][n] = 0.0f;
                    e->h2_im[a][n] = 0.0f;
                }
            }
            for (uint32_t i = 0u; i < n_slots; i++) {
                if (((i & 7u) == 0u) && i > 0u && poll_cb && poll_cb(poll_ctx)) return;
                const uint32_t s = (s0 + i) & (S2_DEMOD_AVG - 1u);
                if (use_good_only && !e->win_good[s]) continue;
                int ph_s = (int)e->win_ph[s];
                for (int n = ph_s; n < 112; n += 4) {
                    int idx = n >> 2;
                    for (uint32_t a = 0u; a < ants; a++) {
                        float er = e->lin_re[a][s][idx];
                        float ei = e->lin_im[a][s][idx];
                        e->h2_re[a][n] += er * er - ei * ei;
                        e->h2_im[a][n] += 2.0f * er * ei;
                    }
                }
            }
            for (uint32_t a = 0u; a < ants; a++) {
                if (poll_cb && poll_cb(poll_ctx)) return;
                s2_ofdm_channel_gain_roots_range(e->h2_re[a], e->h2_im[a], e->h2_cnt,
                                                 e->amp[a], e->ur[a], e->ui[a], 0, 112, 0);
                e->amp[a][112] = e->amp[a][111];
                if (poll_cb && poll_cb(poll_ctx)) return;
                float tr = 1.0f, ti = 0.0f;
                s2_cp_mrc_unwrap_viterbi_ant(e->amp[a], e->ur[a], e->ui[a], pil_r[a], pil_i[a],
                                             &e->turn_sure[a], &tr, &ti);
                if (poll_cb && poll_cb(poll_ctx)) return;
                float hcr[112], hci[112];
                for (int n = 0; n < 112; n++) {
                    hcr[n] = e->amp[a][n] * e->ur[a][n];
                    hci[n] = e->amp[a][n] * e->ui[a][n];
                }
                if (s2_cp_mrc_fit_carriers(hcr, hci, tr, ti, dc_fill, e->g_re[a], e->g_im[a], e->a2[a],
                                           poll_cb, poll_ctx)) return;
            }
            if (poll_cb && poll_cb(poll_ctx)) return;

            /* 3. Half-band sign safety verification vs strongest chain */
            uint32_t ref_ant = 0u;
            float best_snr = -1.0f;
            for (uint32_t a = 0u; a < ants; a++) {
                if (!(active_mask & (1u << a))) {
                    e->agree[a][0] = 1.0f;
                    e->agree[a][1] = 1.0f;
                    continue;
                }
                float psum = 0.0f;
                for (int i = 0; i < 24; i++) {
                    int j = (int)k_s2_ofdm_pilots[i] + 444;
                    psum += e->a2[a][j];
                }
                float snr = psum * e->wn[a];
                if (snr > best_snr) {
                    best_snr = snr;
                    ref_ant  = a;
                }
            }

            float share_num[S2_CP_MRC_MAX_ANTS] = { 0.0f, 0.0f, 0.0f, 0.0f };
            float share_den = 1e-30f;
            float min_coh = 1.0f;
            e->agree[ref_ant][0] = 1.0f;
            e->agree[ref_ant][1] = 1.0f;
            for (uint32_t a = 0u; a < ants; a++) {
                if (!(active_mask & (1u << a))) continue;
                for (int i = 0; i < 24; i++) {
                    int j = (int)k_s2_ofdm_pilots[i] + 444;
                    share_num[a] += e->a2[a][j] * e->wn[a];
                }
                share_den += share_num[a];
                if (a == ref_ant) continue;
                for (int half = 0; half < 2; half++) {
                    float dot = 0.0f, mag = 0.0f;
                    for (int i = half * 12; i < half * 12 + 12; i++) {
                        int j = (int)k_s2_ofdm_pilots[i] + 444;
                        float z0r = pil_r[ref_ant][i] * e->g_re[ref_ant][j] - pil_i[ref_ant][i] * e->g_im[ref_ant][j];
                        float z0i = pil_r[ref_ant][i] * e->g_im[ref_ant][j] + pil_i[ref_ant][i] * e->g_re[ref_ant][j];
                        float z1r = pil_r[a][i] * e->g_re[a][j] - pil_i[a][i] * e->g_im[a][j];
                        float z1i = pil_r[a][i] * e->g_im[a][j] + pil_i[a][i] * e->g_re[a][j];
                        float qv  = e->wn[ref_ant] * e->wn[a];
                        float v   = (z0r * z1r + z0i * z1i) * qv;
                        dot += v;
                        mag += s2_fabsf(v);
                    }
                    e->agree[a][half] = (dot < 0.0f) ? -1.0f : 1.0f;
                    float c_h = s2_fabsf(dot) / (mag + 1e-30f);
                    if (c_h < min_coh) min_coh = c_h;
                }
            }
            e->agree_coh = min_coh;
            for (uint32_t a = 0u; a < S2_CP_MRC_MAX_ANTS; a++) {
                e->share[a] = (a < ants && (active_mask & (1u << a))) ? (share_num[a] / share_den) : 0.0f;
            }
        }
        if (poll_cb && poll_cb(poll_ctx)) return;
    }

    /* 5. Compute mean combined channel power & SNR-adaptive MMSE regularization (clamped to [1e-3, 0.06] * mean_q)
     * so deep shared notches never amplify noise or crush Q15 dynamic range, while clean signals stay exact.
     * On 4-antenna streams, shrinkage-gated sub-band MMSE-IRC replaces diagonal MRC automatically when
     * spatially coherent interference is present (beta=0 -> sub-band diagonal MRC in clean AWGN). */
    if (ants == 4u) s2_cp_irc_prepare(&e->irc, active_mask, noise_in);
    const int use_irc_4 = (ants == 4u && e->irc.active_irc) ? 1 : 0;

    float sn0, cs0, dsn, dcs;
    s2_sincosf_fast(wph * (-443.0f) - g_cur * (-444.0f), &sn0, &cs0);
    s2_sincosf_fast(wph - g_cur, &dsn, &dcs);
    float max_mag = 1e-30f;
    float m_bin[S2_DEMOD_NB];
    for (int j = 0; j < S2_DEMOD_NB; j++) m_bin[j] = 0.0f;

    if (use_irc_4) {
        float top_wn = 1e-30f;
        for (uint32_t a = 0u; a < 4u; a++) {
            if (e->wn[a] > top_wn) top_wn = e->wn[a];
        }
        float sum_q_all = 0.0f;
        uint32_t cnt_q_all = 0u;
        for (int j = 0; j < S2_DEMOD_NB; j += 4) {
            if (j >= 436 && j <= 447) continue;
            const int half = (j < 444) ? 0 : 1;
            const struct s2_irc_h4 *pb = &e->irc.p[s2_irc_carrier_band(j)];
            float hr[4], hi[4], ur[4], ui[4];
            for (int a = 0; a < 4; a++) {
                const float ag = e->agree[a][half];
                hr[a] =  e->g_re[a][j] * ag;
                hi[a] = -e->g_im[a][j] * ag;
            }
            float q_s = s2_cp_irc_apply(pb, hr, hi, ur, ui);
            if (q_s > 0.0f) sum_q_all += q_s;
            cnt_q_all++;
        }
        const float mean_q = (cnt_q_all > 0u) ? (sum_q_all / (float)cnt_q_all) : 1.0f;
        const float reg_lo = 0.001f * mean_q;
        const float reg_hi = 0.060f * mean_q;
        float reg = 0.89f * (nmax / top_wn);
        if (reg < reg_lo) reg = reg_lo;
        if (reg > reg_hi) reg = reg_hi;
        const float inv_mean_q = 1.0f / (mean_q + 1e-30f);

        float cs = cs0, sn = sn0;
        for (int j = 0; j < S2_DEMOD_NB; j++) {
            if (((j & 127) == 0) && j > 0 && poll_cb && poll_cb(poll_ctx)) return;
            const int half = (j < 444) ? 0 : 1;
            const struct s2_irc_h4 *pb = &e->irc.p[s2_irc_carrier_band(j)];
            float hr[4], hi[4], ur[4], ui[4];
            for (int a = 0; a < 4; a++) {
                const float ag = e->agree[a][half];
                hr[a] =  e->g_re[a][j] * ag;
                hi[a] = -e->g_im[a][j] * ag;
            }
            float q_sum = s2_cp_irc_apply(pb, hr, hi, ur, ui);
            if (q_sum < 0.0f) q_sum = 0.0f;
            float inv_q = 1.0f / (q_sum + reg);
            if (j >= 433 && j <= 435) inv_q = s2_fminf(inv_mean_q, 4.0f * inv_q);
            const int track_mag = (j < 436 || j > 447) ? 1 : 0;
            for (int a = 0; a < 4; a++) {
                float ra =  ur[a] * inv_q;
                float ia = -ui[a] * inv_q;
                float cr = ra * cs - ia * sn;
                float ci = ra * sn + ia * cs;
                e->c_re[a][j] = cr;
                e->c_im[a][j] = ci;
                if (track_mag) {
                    float acr = s2_fabsf(cr), aci = s2_fabsf(ci);
                    float am  = s2_fmaxf(acr, aci);
                    if (am > max_mag) max_mag = am;
                    float l1 = acr + aci;
                    if (l1 > m_bin[j]) m_bin[j] = l1;
                }
            }
            float ncs = cs * dcs - sn * dsn;
            sn = cs * dsn + sn * dcs;
            cs = ncs;
        }
        if (poll_cb && poll_cb(poll_ctx)) return;
    } else {
        float sum_q_all = 0.0f;
        uint32_t cnt_q_all = 0u;
        float top_wn = 1e-30f;
        if (ants == 4u) {
            for (uint32_t a = 0u; a < 4u; a++) {
                if (e->wn[a] > top_wn) top_wn = e->wn[a];
            }
            for (int j = 0; j < S2_DEMOD_NB; j += 4) {
                if (j >= 436 && j <= 447) continue;
                const float *pd = e->irc.p[s2_irc_carrier_band(j)].d;
                float q_s = e->a2[0][j] * pd[0] + e->a2[1][j] * pd[1]
                          + e->a2[2][j] * pd[2] + e->a2[3][j] * pd[3];
                sum_q_all += q_s;
                cnt_q_all++;
            }
        } else {
            for (int j = 0; j < S2_DEMOD_NB; j += 4) {
                if (j >= 436 && j <= 447) continue;
                float q_s = 0.0f;
                for (uint32_t a = 0u; a < ants; a++) q_s += e->a2[a][j] * e->wn[a];
                sum_q_all += q_s;
                cnt_q_all++;
            }
        }
        const float mean_q = (cnt_q_all > 0u) ? (sum_q_all / (float)cnt_q_all) : 1.0f;
        const float reg_lo = 0.001f * mean_q;
        const float reg_hi = 0.060f * mean_q;
        float reg = (ants == 4u) ? (0.89f * (nmax / top_wn)) : (0.89f * nmax);
        if (reg < reg_lo) reg = reg_lo;
        if (reg > reg_hi) reg = reg_hi;
        const float inv_mean_q = 1.0f / (mean_q + 1e-30f);

        /* Combine per-subcarrier MMSE-regularized MRC weights + bake slope exp(+j*(wph*(k+1) - g_cur*k)).
         * Datalink carriers (K=-11..-9 -> j=433..435) use true per-carrier H with matched-filter SNR
         * weighting (|H|^2 / mean_q) so faded/notched OSD symbols attenuate cleanly into Viterbi! */
        static const uint16_t k_jb[5] = { 0u, 212u, 444u, 684u, (uint16_t)S2_DEMOD_NB };
        float inv_q[S2_DEMOD_NB];
        if (ants == 4u) {
            const float *a0 = e->a2[0], *a1 = e->a2[1], *a2p = e->a2[2], *a3 = e->a2[3];
            for (int b = 0; b < 4; b++) {
                if (b > 0 && poll_cb && poll_cb(poll_ctx)) return;
                const float w0 = e->irc.p[b].d[0], w1 = e->irc.p[b].d[1];
                const float w2 = e->irc.p[b].d[2], w3 = e->irc.p[b].d[3];
                const int j0 = (int)k_jb[b], j1 = (int)k_jb[b + 1];
                for (int j = j0; j < j1; j++) {
                    inv_q[j] = 1.0f / (a0[j] * w0 + a1[j] * w1 + a2p[j] * w2 + a3[j] * w3 + reg);
                }
            }
        } else if (ants == 2u) {
            const float w0 = e->wn[0], w1 = e->wn[1];
            const float *a0 = e->a2[0], *a1 = e->a2[1];
            for (int j = 0; j < S2_DEMOD_NB; j++) {
                if (((j & 255) == 0) && j > 0 && poll_cb && poll_cb(poll_ctx)) return;
                inv_q[j] = 1.0f / (a0[j] * w0 + a1[j] * w1 + reg);
            }
        } else {
            const float w0 = e->wn[0];
            const float *a0 = e->a2[0];
            for (int j = 0; j < S2_DEMOD_NB; j++) {
                if (((j & 255) == 0) && j > 0 && poll_cb && poll_cb(poll_ctx)) return;
                inv_q[j] = 1.0f / (a0[j] * w0 + reg);
            }
        }
        for (int j = 433; j <= 435; j++) {
            inv_q[j] = s2_fminf(inv_mean_q, 4.0f * inv_q[j]);
        }
        if (poll_cb && poll_cb(poll_ctx)) return;

        for (uint32_t a = 0u; a < ants; a++) {
            const float wa_legacy = e->wn[a];
            const float *gr = e->g_re[a], *gi = e->g_im[a];
            float *cr_a = e->c_re[a], *ci_a = e->c_im[a];
            float cs = cs0, sn = sn0;
            for (int b = 0; b < 4; b++) {
                if (b > 0 && poll_cb && poll_cb(poll_ctx)) return;
                const float wh = ((ants == 4u) ? e->irc.p[b].d[a] : wa_legacy) * e->agree[a][b >> 1];
                const int j0 = (int)k_jb[b], j1 = (int)k_jb[b + 1];
                for (int j = j0; j < j1; j++) {
                    float fa = wh * inv_q[j];
                    float ra = gr[j] * fa;
                    float ia = gi[j] * fa;
                    float cr = ra * cs - ia * sn;
                    float ci = ra * sn + ia * cs;
                    cr_a[j] = cr;
                    ci_a[j] = ci;
                    if (j < 436 || j > 447) {
                        float acr = s2_fabsf(cr), aci = s2_fabsf(ci);
                        float am  = s2_fmaxf(acr, aci);
                        if (am > max_mag) max_mag = am;
                        float l1 = acr + aci;
                        if (l1 > m_bin[j]) m_bin[j] = l1;
                    }
                    float ncs = cs * dcs - sn * dsn;
                    sn = cs * dsn + sn * dcs;
                    cs = ncs;
                }
            }
            if (poll_cb && poll_cb(poll_ctx)) return;
        }
    }

    float sum_mag = 0.0f;
    for (int j = 0; j < 436; j++) sum_mag += m_bin[j];
    for (int j = 448; j < S2_DEMOD_NB; j++) sum_mag += m_bin[j];
    const uint32_t cnt_mag = (uint32_t)(S2_DEMOD_NB - 12);

    /* 6. Quantize conjugated Q15 weights into contiguous 4 KiB-strided W0..W(ants-1) in 2 linear spans */
    float mean_mag = (cnt_mag > 0u) ? (sum_mag / (float)cnt_mag) : max_mag;
    float ref_mag  = s2_fminf(max_mag, 3.0f * mean_mag);
    if (ref_mag < 1e-30f) ref_mag = 1.0f;
    float sc = 28672.0f / ref_mag;
    const float clip_thr = (e->slip_mode ? 22627.0f : 1e30f) / sc; /* 32000 / sqrt(2) -> skips sqrtf on >99% bins */
    const int f0 = s2_demod_fft_bin(0, sh);
    const int n_lo = (f0 + S2_DEMOD_NB <= 1024) ? S2_DEMOD_NB : (1024 - f0);

    for (uint32_t a = 0u; a < ants; a++) {
        if (poll_cb && poll_cb(poll_ctx)) return;
        uint32_t *pa = (uint32_t *)(void *)(w_out_base + a * 2048u);
        const float *cr_a = e->c_re[a];
        const float *ci_a = e->c_im[a];
        for (int j = 0; j < n_lo; j++) {
            if (((j & 127) == 0) && j > 0 && poll_cb && poll_cb(poll_ctx)) return;
            float cr = cr_a[j], ci = ci_a[j], ka = sc;
            if (s2_fabsf(cr) > clip_thr || s2_fabsf(ci) > clip_thr) {
                float m2 = (cr * cr + ci * ci) * sc * sc;
                if (m2 > 32000.0f * 32000.0f) ka = sc * 32000.0f / s2_sqrtf(m2);
            }
            uint32_t qr = (uint16_t)s2_clamp_i16((int32_t)(cr * ka));
            uint32_t qi = (uint16_t)s2_clamp_i16((int32_t)(-ci * ka));
            pa[f0 + j] = qr | (qi << 16);
        }
        if (poll_cb && poll_cb(poll_ctx)) return;
        for (int j = n_lo; j < S2_DEMOD_NB; j++) {
            if (((j & 127) == 0) && poll_cb && poll_cb(poll_ctx)) return;
            float cr = cr_a[j], ci = ci_a[j], ka = sc;
            if (s2_fabsf(cr) > clip_thr || s2_fabsf(ci) > clip_thr) {
                float m2 = (cr * cr + ci * ci) * sc * sc;
                if (m2 > 32000.0f * 32000.0f) ka = sc * 32000.0f / s2_sqrtf(m2);
            }
            uint32_t qr = (uint16_t)s2_clamp_i16((int32_t)(cr * ka));
            uint32_t qi = (uint16_t)s2_clamp_i16((int32_t)(-ci * ka));
            pa[j - n_lo] = qr | (qi << 16);
        }
    }

    /* Post-MRC amplitude scales strictly with Q15 quantization scale `sc` (sum_a W_a*H_a == 1).
     * Do NOT substitute (sc*mean_mag)/(prev_sc*prev_mean_mag): when ref_mag == 3*mean_mag,
     * sc*mean_mag is constant (28672/3), leaving sc jitter uncancelled (-4.4 dB EVM at 16-sym refresh)!
     * Instant RFIC gain steps are handled in <=2 symbols by S2_DEMOD_LEVEL's >3 dB pow_avg snap. */
    e->last_w_ratio = (e->last_w_sc > 0.0f) ? (sc / e->last_w_sc) : 1.0f;
    e->last_w_sc     = sc;
    e->g_baked       = g_cur;
    e->weights_valid = 1u;
}

/*
 * Publish unweighted per-antenna comb-pilot CSI `H[a][0..111]` into `snap` with seqlock framing.
 * Preserves exact relative amplitude and phase across all active antennas and all 112 comb bins
 * (`K = -444 + 8*n`), scaled uniformly by `h_scale = 32000.0f / max(|Hr|, |Hi|)`.
 */
static S2_DEMOD_NOINLINE void s2_cp_mrc_write_csi_snap(volatile struct s2_csi_snap *snap,
                                                       const struct s2_cp_mrc_engine *e,
                                                       uint32_t new_w_gen,
                                                       uint32_t sym_idx,
                                                       uint32_t freq_khz,
                                                       int32_t  nco_hz,
                                                       uint32_t clip_mask,
                                                       const int32_t  gain_db[4],
                                                       const float    noise[4],
                                                       const uint32_t rms[4])
{
    if (!snap) return;
    snap->magic     = S2_CSI_SNAP_MAGIC;
    snap->version   = S2_CSI_SNAP_VERSION;
    snap->gen_start = new_w_gen;
#if defined(__arm__) && !defined(__linux__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    snap->w_gen     = new_w_gen;
    snap->sym_idx   = sym_idx;
    snap->freq_khz  = freq_khz;
    snap->nco_hz    = nco_hz;
    snap->sh        = e->sh;
    snap->ants      = e->ants;
    snap->clip_mask = clip_mask;
    snap->g_baked   = e->g_baked;
    for (uint32_t a = 0u; a < S2_CP_MRC_MAX_ANTS; a++) {
        snap->gain_db[a] = gain_db[a];
        snap->noise[a]   = noise[a];
        snap->rms[a]     = rms[a];
    }

    float max_h = 1e-30f;
    for (uint32_t a = 0u; a < e->ants; a++) {
        for (int n = 0; n < 112; n++) {
            float ar = s2_fabsf(e->g_re[a][n << 3]);
            float ai = s2_fabsf(e->g_im[a][n << 3]);
            float m  = s2_fmaxf(ar, ai);
            if (m > max_h) max_h = m;
        }
    }
    float h_sc = 32000.0f / max_h;
    snap->h_scale = h_sc;

    for (uint32_t a = 0u; a < S2_CP_MRC_MAX_ANTS; a++) {
        if (a < e->ants) {
            for (int n = 0; n < 112; n++) {
                float k = e->agree[a][(n < 56) ? 0 : 1] * h_sc;
                uint32_t qr = (uint16_t)s2_clamp_i16((int32_t)(e->g_re[a][n << 3] * k));
                uint32_t qi = (uint16_t)s2_clamp_i16((int32_t)(-e->g_im[a][n << 3] * k));
                snap->h_comb_q15[a][n] = qr | (qi << 16);
            }
        } else {
            for (int n = 0; n < 112; n++) snap->h_comb_q15[a][n] = 0u;
        }
    }
#if defined(__arm__) && !defined(__linux__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    snap->gen_end = new_w_gen;
#if defined(__arm__) && !defined(__linux__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

#ifdef __cplusplus
}
#endif

#endif /* S2_CP_MRC_H */
