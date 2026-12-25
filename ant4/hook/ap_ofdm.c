/* SPDX-License-Identifier: MIT */
/*
 * targets/ap_usb/main.c — Standalone bare-metal Sparrow2 AP USB 3.0 SDR firmware.
 *
 * Replaces stock ap.img completely (links @ 0x00000400, zero stock ap/cp/dsp or
 * dji_sdrs_agent required). Brings up Sparrow2's Synopsys DWC3 USB 3.0 SuperSpeed
 * controller (0x49000000 + PHY 0x49310000) via s2_dwc3.h, kicks standalone cp_sdr
 * (0x70000000) automatically at boot, bridges control commands to cp_sdr via CP DTCM
 * mailbox (0x70200000), and streams live 5.8 GHz RXDFE I/Q zero-copy straight from
 * SHARERAM (0x73280000) over USB 3.0 EP1 IN (0x81).
 */
#include <stdint.h>
#include "s2/s2_crt0.h"
#include "s2/s2_vfp_aeabi.h"
#include "s2/s2_hw.h"
#include "s2/s2_cm7.h"
#include "s2/s2_uart.h"
#include "s2/s2_rxdfe.h"
#include "s2/s2_l1c_amt.h"
#include "s2/s2_l1c_amt_lite.h"
#include "s2/s2_dwc3.h"
#include "s2/s2_usb_proto.h"
#include "s2/s2_dsp_rpc.h"
#include "s2/s2_auto_fe.h"
#include "s2/s2_ofdm_demod.h"
#include "s2/s2_cp_mrc.h"
#include "s2/s2_restart.h"
#ifdef S2_AP_RELOCK
#include "s2/s2_relock.h"
static struct s2_relock g_relock;
#endif
#include "s2/s2_track_guard.h"
#include "s2/s2_cp_follow.h"
#include "s2/s2_rxlog.h"
#ifdef S2_AP_REFINE             /* the image of "Correct after combining": each bank by its own pilots */
#include "s2/s2_ofdm_refine.h"
#endif
#include "s2/s2_build_info.h"

__attribute__((used))
static const char g_ap_build_tag[] = "S2BUILD:" S2_BUILD_ID;

static struct s2_dwc3_dev g_usb;
static uint32_t           g_cp_seq;
static uint32_t           g_stream_status, g_stream_chunks, g_stream_us, g_stream_overruns, g_stream_max_tx_us;
static uint32_t           g_stream_agc_updates;
static uint32_t           g_fft_status, g_fft_chunks, g_fft_us, g_fft_overruns, g_fft_max_proc_us;
static uint32_t           g_fft_avg_copy_us, g_fft_avg_dsp_us;
static struct s2_ofdm_demod g_ofdm_dem;
static uint32_t           g_demod_status, g_demod_chunks, g_demod_us, g_demod_overruns, g_demod_max_proc_us;
static uint32_t           g_demod_avg_ap_us, g_demod_avg_dsp_us, g_demod_avg_proc_us;

/* Non-blocking full-duplex mid-stream RFIC AGC gain latch + FFT symbol slip over EP1 OUT while EP1 IN streams. */
struct midstream_agc {
    uint32_t strobe_active;
    uint32_t strobe_t0;
    uint32_t strobe_cyc;
    uint32_t updates;
    uint32_t shots0;
    int32_t  pending_slip;
    uint32_t stop_req;
    uint32_t reacq_req;     /* S2_USB_OP_REACQ: DEMOD_STREAM searches anew at its next chunk */
};

static inline void midstream_ctl_init(struct midstream_agc *agc)
{
    agc->strobe_active = 0u;
    agc->strobe_t0     = 0u;
    agc->strobe_cyc    = 0u;
    agc->updates       = 0u;
    agc->shots0        = s2_amt_lite_active() ? 0u : S2_REG32(S2_L1C_AMT_TRAMP_SHOTS);
    agc->pending_slip  = 0;
    agc->stop_req      = 0u;
    agc->reacq_req     = 0u;
    g_usb.ep1_out_done = 0u;
    if (!g_usb.ep1_out_busy) {
        (void)s2_dwc3_bulk_rx_arm(&g_usb, 1024u);
    }
}

static inline void midstream_ctl_poll(struct midstream_agc *agc)
{
    if (!s2_amt_lite_active() && agc->strobe_active &&
        (uint32_t)(cm7_cycles() - agc->strobe_t0) >= agc->strobe_cyc) {
        s2_l1c_tramp_set_ctl(0xadu);
        agc->strobe_active = 0u;
    }
    if (g_usb.ep1_out_done) {
        g_usb.ep1_out_done = 0u;
        if (g_usb.ep1_out_len >= sizeof(struct s2_usb_cmd)) {
            struct s2_usb_cmd mc;
            const volatile uint8_t *src = g_usb.dma->bulk_rx_buf;
            uint8_t *dst = (uint8_t *)&mc;
            for (uint32_t i = 0u; i < sizeof(mc); i++) dst[i] = src[i];
            if (mc.magic == S2_USB_PROTO_MAGIC && mc.op == S2_USB_OP_SET_GAIN) {
                uint32_t ant_mask  = mc.a0 & 0xffu;
                int16_t  gain_db   = (int16_t)(int32_t)mc.a1;
                uint32_t strobe_ms = mc.a2; /* 0 = hardware one-shot 0x000100ac (recommended!), 1..50 = timed */
                if (s2_amt_lite_active()) {
                    (void)s2_amt_lite_rpc_fast(S2_AMT_LITE_SET_GAIN, ant_mask,
                                               (uint32_t)(int32_t)gain_db, (uint32_t)(int32_t)gain_db);
                } else {
                    s2_l1c_set_ant_gain_db(ant_mask, gain_db);
                    if (S2_REG32(S2_L1C_AMT_SCHED_HOOK) == S2_L1C_AMT_SCHED_BR) {
                        if (strobe_ms == 0u) {
                            s2_l1c_tramp_set_ctl(S2_L1C_AMT_CTL_ONESHOT_AC);
                            agc->strobe_active = 0u;
                        } else {
                            if (strobe_ms > 50u) strobe_ms = 50u;
                            s2_l1c_tramp_set_ctl(0xacu);
                            agc->strobe_active = 1u;
                            agc->strobe_t0     = cm7_cycles();
                            agc->strobe_cyc    = strobe_ms * 416000u;
                        }
                    }
                }
                agc->updates++;
            } else if (mc.magic == S2_USB_PROTO_MAGIC && mc.op == S2_USB_OP_FFT_SLIP) {
                int32_t slip = (int32_t)mc.a0;
                if (slip > -2048 && slip < 2048) {
                    agc->pending_slip += slip;
                }
            } else if (mc.magic == S2_USB_PROTO_MAGIC && mc.op == S2_USB_OP_DSP_HALT) {
                agc->stop_req = 1u;
            } else if (mc.magic == S2_USB_PROTO_MAGIC && mc.op == S2_USB_OP_REACQ) {
                agc->reacq_req = 1u;
            }
        }
        (void)s2_dwc3_bulk_rx_arm(&g_usb, 1024u);
    }
}

static inline uint32_t midstream_ctl_finish(struct midstream_agc *agc)
{
    if (s2_amt_lite_active()) {
        agc->strobe_active = 0u;
        return agc->updates;
    }
    if (agc->strobe_active || S2_REG32(S2_L1C_AMT_TRAMP_CTL) == S2_L1C_AMT_CTL_ONESHOT_AC) {
        s2_l1c_tramp_set_ctl(0xadu);
        agc->strobe_active = 0u;
    }
    return S2_REG32(S2_L1C_AMT_TRAMP_SHOTS) - agc->shots0;
}

/* Kick a DSP RPC asynchronously (non-blocking) so AP can overlap copies & USB polling with DSP execution. */
static inline void dsp_kick_async4(volatile struct s2_dsp_rpc_mbox *mb, uint32_t op,
                                   uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3)
{
    mb->a0     = a0;
    mb->a1     = a1;
    mb->a2     = a2;
    mb->a3     = a3;
    mb->a4     = 0u;
    mb->status = 0u;
    cm7_dsb();
    mb->cmd_op = op;
    cm7_dsb();
}

static inline int dsp_wait_done_poll_usb(volatile struct s2_dsp_rpc_mbox *mb)
{
    uint32_t spins = 2000000u;
    while (mb->cmd_op != 0u && --spins) {
        (void)s2_dwc3_poll(&g_usb);
    }
    cm7_dsb();
    if (mb->cmd_op != 0u) return -3;
    return (mb->status == S2_DSP_RPC_STATUS_OK) ? 0 : -4;
}

static inline int dsp_rpc_usb(volatile struct s2_dsp_rpc_mbox *mb, uint32_t op,
                              uint32_t a0, uint32_t a1, uint32_t a2)
{
    dsp_kick_async4(mb, op, a0, a1, a2, 0u);
    return dsp_wait_done_poll_usb(mb);
}

static inline int dsp_rpc_usb4(volatile struct s2_dsp_rpc_mbox *mb, uint32_t op,
                               uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3)
{
    dsp_kick_async4(mb, op, a0, a1, a2, a3);
    return dsp_wait_done_poll_usb(mb);
}

/*
 * Phase D Unified 1/2/4-Antenna Async Overlapped DSP + CP + AP OpenOFDM Demodulation Engine!
 *
 * Stage D0.3 verified 240 KiB CEVA-XC DMEM map (0x20000..0x5BFFF, 140 KiB free) &
 * 60 KiB WB-WA SHARERAM map (0x73310000..0x7331EFFF <= 64 KiB, strict single-writer per buffer):
 *   - CEVA-XC DSP (780 MHz): 1 async OP_EXEC_BATCH per 4-sym bank (UNPACK_4ANT -> 2x NCO ->
 *     2x FFT1024_2ANT -> 4x GATHER(GPRE) -> MRC4_COMBINE -> GATHER(GPST) -> ROT_SLICE -> DDMA_OUT)
 *   - CP (416 MHz CM7, FPv5-SP): async 4-ant comb accumulation + 2-state Viterbi unwrap_pilots +
 *     mean_turn + clipping-aware MRC weight synthesis into double-buffered W_BUF[0..1] + CSI snap
 *   - AP (416 MHz CM7, FPv5-SP): RXDMA pacing, continual pilots + MOVE_MAX=6.0 guard, prep_slice_dg,
 *     4-chain AGC + clipping exclusion hysteresis, USB 3.0 TX.
 */
#define DEM_DMEM_W0          0x00020000u /* 16 KiB: contiguous Q15 conj W0..W3 (+0x1000 stride) */
#define DEM_DMEM_W(a)        (DEM_DMEM_W0 + ((a) << 12))
#define DEM_DMEM_ROTSCR      0x00024000u /*  8 KiB: sub_ofdm_rot_slice 6 KiB contiguous scratch */
#define DEM_DMEM_FFT2ANT_SCR 0x00026000u /* 16 KiB: FFT1024_2ANT scratch (also 4 KiB 1-ant FFT scr) */
#define DEM_DMEM_SCR         DEM_DMEM_FFT2ANT_SCR
#define DEM_DMEM_GTBL_FULL   0x0002a000u /* 592 B : 148-bin pre-MRC full gather table */
#define DEM_DMEM_GTBL_FAST   0x0002a280u /* 1024 B: 4 x 64-bin pre-MRC fast gather tables (stride 0x100) */
#define DEM_DMEM_GTBL_POST   0x0002a680u /* 368 B : 68-bin post-MRC gather table */
#define DEM_DMEM_GTBL_TOTAL  0x00000800u /*  2 KiB: total gather table block */
#define DEM_BATCH_OFF_MRC    0x00000700u /* 128 B: 4 x mrc_p (after up to 89 cmds @ +0x000..+0x6ff) */
#define DEM_BATCH_OFF_ROT    0x00000780u /* 128 B: 4 x rot_p */
#define DEM_BATCH_OFF_NCO    0x00000800u /* 128 B: vbase0 (+0x00) + vbase1 (+0x40) */
#define DEM_BATCH_OFF_DC     0x00000880u /* 128 B: dc02 (+0x00) + dc13 (+0x40) for UNPACK_4ANT / ZIP_4ANT */
#define DEM_DMEM_BATCH       0x0002a800u /* 2304 B: cmds[89](+0x000), mrc(+0x700), rot(+0x780), nco(+0x800), dc(+0x880) */
#define DEM_DMEM_BATCH_MRC   (DEM_DMEM_BATCH + DEM_BATCH_OFF_MRC)
#define DEM_DMEM_BATCH_ROT   (DEM_DMEM_BATCH + DEM_BATCH_OFF_ROT)
#define DEM_DMEM_BATCH_NCO   (DEM_DMEM_BATCH + DEM_BATCH_OFF_NCO)
#define DEM_DMEM_BATCH_DC    (DEM_DMEM_BATCH + DEM_BATCH_OFF_DC)
#ifdef S2_AP_REFINE
/* cmds may run on into mrc_p, which 4 antennas do not use: 96 of them (Door 2 wrap + refine needs <= 76). */
#define DEM_BATCH_CMDS_4ANT  (DEM_BATCH_OFF_ROT / (uint32_t)sizeof(struct s2_dsp_batch_cmd))
_Static_assert(DEM_BATCH_CMDS_4ANT >= 13u + 8u + 4u * 9u + 1u + 1u + 4u + 4u * 3u + 1u, "a bank's commands do not fit");
#define DEM_BATCH_OFF_FIX    0x00000900u /* 240 B: factors of s2_ofdm_refine.h, 16 bins each */
#define DEM_DMEM_BATCH_FIX   (DEM_DMEM_BATCH + DEM_BATCH_OFF_FIX)
#define DEM_DMEM_BATCH_SZ    0x00000a00u
#define DEM_DMEM_FIX_IDX     0x0003b000u /*  4 KiB: gather table in unused top of DEM_DMEM_RAW (0x3a400..0x3bfff) */
#define DEM_DMEM_FIX_RAMP    DEM_DMEM_FFT2ANT_SCR /* free until the batch's first FFT */
#else
#define DEM_DMEM_BATCH_SZ    0x00000900u
#endif
#define DEM_DMEM_SLIP_RAMP(i) (0x0002c000u + (i) * 0x1000u) /* 8 KiB: +-2 sample phase ramps */
#define DEM_DMEM_UNPACK_02   0x0002e000u /*  8 KiB: 1024 x {ANT0,ANT2} int16 */
#define DEM_DMEM_UNPACK_13   0x00030000u /*  8 KiB: 1024 x {ANT1,ANT3} int16 */
#define DEM_DMEM_RAW         0x00032000u /* 40 KiB: 4 x 1056 x 8 B raw IQ (33,792 B = 0x8400 -> ends 0x3a400) */
#define DEM_DMEM_Y(f, a)     (0x0003c000u + ((f) << 14) + ((a) << 12)) /* 64 KiB: 4 syms x 4 ants x 4 KiB */

/* Two disjoint 32 KiB DSP DMEM banks (Bank 0 @ 0x4C000, Bank 1 @ 0x54000; 140 KiB free above!) */
#define DEM_BANK_BASE(b)     (0x0004c000u + ((b) * 0x00008000u))
#define DEM_BANK_Z(b)        (DEM_BANK_BASE(b) + 0x0000u) /* 16 KiB: 4 x 4 KiB Z_MRC */
#define DEM_BANK_GPRE(b)     (DEM_BANK_BASE(b) + 0x4000u) /* 10 KiB: 4 x 2560 B (4 ants x 640 B) */
#define DEM_BANK_GPST(b)     (DEM_BANK_BASE(b) + 0x6800u) /*  2 KiB: 4 x 320 B (68 bins = 272 B) */
#define DEM_BANK_NIB(b)      (DEM_BANK_BASE(b) + 0x7000u) /*  2 KiB: 4 x 448 B nibbles */
/* Door 2 planar 16-bit 4-ant staging in free upper DMEM (68 KiB = 4 x 17,408 B):
 *   S2_DEM_DELAY=0: 0x5c000..0x6cfff (default); S2_DEM_DELAY=2: 0x6c000..0x7cfff (above place 1, below stack).
 *   S2_DEM_DELAY=3 fills 0x5c000..0x7bfff with held spectra and opts out to 8-bit DUMP_DMA (NO_DOOR2). */
#define DEM_DMEM_P16_STRIDE  0x00004400u /* 17,408 B = 4,352 samples/ant (>= 4*1056 + 4 align pad) */
#if defined(S2_DEM_DELAY) && S2_DEM_DELAY == 2
#define DEM_DMEM_P16_BASE    0x0006c000u
#define DEM_DOOR2_SUPPORTED  1
#elif defined(S2_DEM_DELAY) && S2_DEM_DELAY >= 3
#define DEM_DMEM_P16_BASE    0x0005c000u
#define DEM_DOOR2_SUPPORTED  0
#else
#define DEM_DMEM_P16_BASE    0x0005c000u
#define DEM_DOOR2_SUPPORTED  1
#endif
#define DEM_DMEM_P16_RAW(a)  (DEM_DMEM_P16_BASE + ((a) * DEM_DMEM_P16_STRIDE))
_Static_assert(!DEM_DOOR2_SUPPORTED || (DEM_DMEM_P16_RAW(4u) <= 0x0007d000u), "Door 2 staging ends below DSP stack");
#define DEM_GPRE_ANT_OFF     S2_DEM_GPRE_ANT_OFF          /* 0x280 = 640 B per antenna */
#ifdef S2_AP_REFINE
#define DEM_GPST_SYM_STRIDE  0x00000180u /* 68 bins, 28 scattered pilots */
#else
#define DEM_GPST_SYM_STRIDE  0x00000140u
#endif
#define DEM_NIB_SYM_STRIDE   0x000001c0u
#ifdef S2_AP_DOUBT
/* The slicer's doubts (dsp_rpc4d.bin, OP_OFDM_ROT_SLICE_DOUBT): 112 B a symbol, after the chunk's 32 packets. Its scratch
 * lies in FFT2ANT_SCR, which only holds anything while an FFT runs (FIX_RAMP of the refine images is gone by then, but
 * those are not built with it). */
#ifdef S2_AP_REFINE
#error "S2_AP_DOUBT is built without S2_AP_REFINE"
#endif
#define DEM_BANK_DBT(b)      (DEM_BANK_BASE(b) + 0x7800u) /* 448 B: 4 x 64 B (words 0..15), then 4 x 48 B (16..27) */
#define DEM_DMEM_DBTSCR      (DEM_DMEM_FFT2ANT_SCR + 0x2000u - 0x880u) /* index 0; bins at +0x880..+0x177f, read to +0x197f */
_Static_assert(DEM_DMEM_DBTSCR + 0x1980u <= DEM_DMEM_FFT2ANT_SCR + 0x4000u, "doubt scratch");
_Static_assert(DEM_BANK_DBT(0u) + 4u * S2_OFDM_DOUBT_BYTES <= DEM_BANK_BASE(1u), "doubts in the bank");
#define DEM_DBT_D(thr)       ((uint32_t)(thr) / 10u) /* D = thr / 10: the doubt band, as sim/ DL=0.1 */
#define DEM_TX_SLOT          0x00005000u /* 20 KiB: 32 x 480 B + 32 x 112 B = 18,944 B */
#endif

/* Cacheable MPU R11 SHARERAM (0x73310000..0x7331EFFF = 60 KiB <= 64 KiB, WB-WA):
 *   GPRE[0..1] @ 0x73310000/0x73312800 (10K ea), GPST[0..1] @ 0x73315000/0x73315800 (2K ea),
 *   NIB [0..1] @ 0x73316000/0x73316800 (2K ea),  WBUF[0..1] @ 0x73317000/0x7331B000 (16K ea).
 *   LOCK_Y0 reuses WBUF[0..1] (0x73317000, 32 KiB) ONLY once on initial detect_shift! */
#define DEM_SRAM_GPRE(b)     S2_DEM_SRAM_GPRE(b)
#define DEM_SRAM_GPST(b)     S2_DEM_SRAM_GPST(b)
#define DEM_SRAM_W(slot)     S2_DEM_SRAM_WBUF(slot)
#define DEM_SRAM_LOCK_Y0     S2_DEM_SRAM_WBUF(0u)

/* Uncacheable SHARERAM (0x73320000..0x7332FFFF): small control blocks + init-only slip ramps */
#define DEM_SRAM_GTBLS       0x73322000u /*  2 KiB: gather index tables */
#define DEM_SRAM_BATCH       0x73323000u /* 1664 B: OP_EXEC_BATCH cmds[64] + mrc_p + rot_p + nco */
#define DEM_SRAM_SLIP_RAMP(i) (0x73324000u + (i) * 0x1000u) /* 8 KiB: uploaded once at startup */
#ifdef S2_AP_REFINE
#define DEM_SRAM_FIX_IDX      DEM_SRAM_SLIP_RAMP(0u)        /* uploaded once at startup too, before the ramps */
#endif

struct s2_dem_bank_meta {
    uint32_t n_syms;
    uint32_t ap_pending;        /* number of symbols in this bank not yet processed by AP */
    uint32_t has_mrc;           /* 1 if MRC_COMBINE + GATHER_POST already ran for this bank */
    uint32_t need_rot_slice;    /* 1 if rot_p[0..n_syms-1] ready for DSP ROT_SLICE */
    float    w_sc_ratio;        /* pending Q15 weight scale ratio applied when this bank entered MRC */
    float    g_used;            /* exact g_baked value in W0..W3 when this bank ran MRC_COMBINE */
    int32_t  acc;               /* S2_DEMOD_SLIP: g_dem_acc when its samples were taken */
    int32_t  ref;               /* g_dem_ref when its samples were taken */
    int8_t   cp_ref_shift;      /* +-2 sample CP-centering ref shift applied to this bank */
    uint8_t  gpre_slot;         /* triple-buffered SHARERAM GPRE slot (0..2) owned by this bank */
    int      use_full[4];
    uint8_t  pred_ph[4];
    uint32_t pkt_axi[4];        /* destination SHARERAM address of struct s2_ofdm_sym_pkt */
    struct s2_ofdm_rot_slice_params rot_p[4];
#ifdef S2_AP_REFINE
    uint32_t has_comb;          /* the scattered pilots were gathered after combining */
    uint32_t need_fix;          /* fix[] goes before ROT_SLICE */
    uint32_t fix[S2_REFINE_STEPS];
#endif
};

#ifdef S2_AP_REFINE
static struct s2_ofdm_refine   g_dem_refine;
#endif
static uint8_t                 g_dem_post_half[S2_OFDM_POST_DATA_N];
static uint32_t                g_dem_gtbls_uploaded;
static uint32_t                g_dem_w_dirty;
static uint32_t                g_dem_w_slot;      /* 0 or 1: active W_BUF slot to DDMA into DSP */
static int32_t                 g_dem_w_step;      /* -1 = idle (kept for compat; CP builds async) */
static float                   g_dem_w_sc_ratio;  /* deferred pow_avg scale ratio until DSP consumes W */
static float                   g_dem_w_dsp_g;     /* exact g_baked currently loaded in DSP DEM_DMEM_W0..W3 */
static uint32_t                g_dem_g_jumped_cnt;
static uint32_t                g_dem_idx_off;     /* symbols skipped by catch-up/skip-ahead since reset */
static uint8_t                 g_dem_skip_note;   /* S2_OFDM_SYM_FLAG_SKIP for first packet after skip */
static uint32_t                g_dem_flush_ring_req; /* 1: flush CP ring before next ingest (LNA switch) */
static struct s2_dem_bank_meta g_dem_bank[2];

/* CP async 4-ant Viterbi MRC offload state + inline fallback engine (when CP not loaded) */
static struct s2_cp_mrc_engine g_ap_mrc_fb;
static uint32_t                g_ap_cp_mrc_on;
static uint32_t                g_ap_cp_req_seq;
static uint32_t                g_ap_cp_bank_seq[S2_DEM_GPRE_SLOTS];
static uint32_t                g_ap_cp_gpre_next;
static uint32_t                g_ap_cp_seen_w_gen;
static uint32_t                g_ap_cp_init_build_sent;
static uint32_t                g_ap_csi_freq_khz;
static int32_t                 g_ap_csi_nco_hz;
static int32_t                 g_ap_csi_gain_db[4];
static uint32_t                g_ap_csi_rms[4];
static uint32_t                g_ap_share_q8;
#ifdef S2_AP_LEVEL
#include "s2/s2_snr.h"
/* for S2_LEVEL_PUT(): the front end's last reading of each antenna */
static inline void s2_level_note(const struct s2_auto_fe *fe)
{
    const uint32_t rms[4] = { fe->rms_a0, fe->rms_a1, fe->rms_a2, fe->rms_a3 };
    const int32_t  g[4]  = { fe->agc_a0.gain_db, fe->agc_a1.gain_db, fe->agc_a2.gain_db, fe->agc_a3.gain_db };
    for (uint32_t a = 0u; a < 4u; a++) {
        uint32_t p = fe->fmt_4x8b ? g_s2_level_rms16[a] : rms[a];
        if (p > 0xffffu) p = 0xffffu;
        float sig = 0.0f;
        for (int i = 0; i < 24; i++)
            sig += g_ofdm_dem.pref_re[a][i] * g_ofdm_dem.pref_re[a][i] + g_ofdm_dem.pref_im[a][i] * g_ofdm_dem.pref_im[a][i];
        const uint32_t snr = s2_snr_db(sig * (1.0f / 24.0f), g_ofdm_dem.noise[a]);
        g_s2_level_w[a] = 0x80000000u | (snr << 26) | (a << 24) | (((uint32_t)g[a] & 0xffu) << 16) | p;
    }
}
#endif
static uint32_t                g_ap_t_inv, g_ap_t_pre, g_ap_t_slc, g_ap_t_cpw;

#define DEM_SLIP_G(d)          ((float)(d) * 0.006135923151542565f)
static int32_t g_dem_acc, g_dem_bake_acc, g_dem_wd_acc, g_dem_ap_acc;

/*
 * CP centering moves the window and turns the pilot reference along, so the slope g does not tell of it. Weights that
 * the CP made from banks before such a step still arrive after it, and are 2 samples off then: 5 rad at the edges of
 * the band, until the next ones. So every request says where the reference was, next to g_dem_acc; the CP hands both
 * back with the weights, and the DSP turns them by the rest, as after a slip.
 */
static int32_t g_dem_ref, g_dem_bake_ref;
#define DEM_FRAME(ref)         ((int32_t)(((uint32_t)(ref) << 16) | ((uint32_t)g_dem_acc & 0xffffu)))

static inline void s2_dem_frame_of_weights(int32_t frame)
{
    g_dem_bake_acc = g_dem_acc + (int16_t)(uint16_t)((uint32_t)frame - (uint32_t)g_dem_acc);
    g_dem_bake_ref = g_dem_ref + (int16_t)(uint16_t)(((uint32_t)frame >> 16) - (uint32_t)g_dem_ref);
}

/* The window moves by d samples and the pilot reference with it */
static inline void s2_demod_centered(int32_t d)
{
    g_dem_ref     += d;
    g_dem_w_dsp_g -= DEM_SLIP_G(d);
    g_dem_wd_acc  -= d;
}

/* The newest weights are on their way into the DSP */
static inline void s2_dem_weights_loaded(void)
{
    const int32_t old = g_dem_ref - g_dem_bake_ref;
    g_dem_w_dsp_g = g_ofdm_dem.g_baked - DEM_SLIP_G(old);
    g_dem_wd_acc  = g_dem_bake_acc - old;
}

#ifndef S2_DEM_DELAY
#define S2_DEM_DELAY 0      /* banks of 4 symbols that wait for their weights: 0, or 2..3 ("Steadier picture in motion") */
#endif
#if S2_DEM_DELAY
/*
 * Symbols that wait. The CP needs about three banks from the pilots to the weights. Here the spectra of the 4 antennas
 * stay in DSP memory for S2_DEM_DELAY banks before they are combined, so the weights are made from pilots of the same
 * time, and no longer told far ahead. Everything that steers the receiver (pilots, timing, NCO, gain) still runs on the
 * newest bank; only combining and slicing come later. A step of the loop combines the oldest bank first and then puts the
 * new one into its place, so it takes as many places as banks wait: the usual one, and those in the DSP memory that nobody
 * uses. The packets keep the numbers of their symbols. Places without a symbol yet go out with no magic; the host skips them.
 */
_Static_assert(S2_DEM_DELAY >= 2 && S2_DEM_DELAY <= 3, "a bank's pilots are read one step later; DSP memory holds three banks");
struct s2_dem_held {
    uint32_t ready;             /* the pilots have been read */
    uint32_t n_syms;
    int32_t  acc, ref;          /* samples the window had moved by: by the timing loop, towards the middle of the prefix */
    float    c[4], g[4], bp[4];
    int      good[4];
    uint32_t idx[4];
    uint8_t  ph[4], pred_ph[4], note;
};
static struct s2_dem_held g_dem_held[S2_DEM_DELAY];     /* by place */
static struct s2_dem_held g_dem_out[2];                 /* what a DSP bank combined */
static uint32_t g_dem_place[2];                         /* where its new spectra went */
static uint32_t g_dem_held_next, g_dem_delay;           /* oldest place; this stream delays */
static float    g_dem_bake_g;                           /* the slope the newest weights were made with */
static const uint32_t k_dem_place_off[3] = { 0u, 0x00020000u, 0x00030000u };   /* 0x3c000, 0x5c000, 0x6c000..0x7bfff */
_Static_assert(DEM_DMEM_Y(3u, 3u) + 0x1000u + 0x00030000u <= 0x0007d000u, "the last place ends below the DSP's stack");
#define DEM_DELAYED          (g_dem_delay != 0u)
#define DEM_Y(b, f, a)       (DEM_DMEM_Y(f, a) + (DEM_DELAYED ? k_dem_place_off[g_dem_place[b]] : 0u))
static inline void s2_demod_held_clear(void)
{
    for (uint32_t i = 0u; i < S2_DEM_DELAY; i++) g_dem_held[i].ready = 0u;
    g_dem_out[0].ready = g_dem_out[1].ready = 0u;
}
#else
#define DEM_DELAYED          0
#define DEM_Y(b, f, a)       DEM_DMEM_Y(f, a)
#endif

static inline uint32_t s2_pack_share_q8(const float sh[4])
{
    uint32_t out = 0u;
    for (uint32_t a = 0u; a < 4u; a++) {
        float v = sh[a] * 255.0f + 0.5f;
        uint32_t q = (v <= 0.0f) ? 0u : ((v >= 255.0f) ? 255u : (uint32_t)v);
        out |= (q << (a << 3));
    }
    return out;
}

static inline int s2_cp_mrc_probe(void)
{
    volatile struct s2_cp_mrc_ctrl *mc = s2_cp_mrc_ctrl_ap();
    return (mc->magic == S2_CP_MRC_MAGIC && mc->ready == 1u) ? 1 : 0;
}

static inline void s2_cp_mrc_wait_gpre(uint32_t slot)
{
    if (!g_ap_cp_mrc_on) return;
    if (slot >= S2_DEM_GPRE_SLOTS) slot = 0u;
    uint32_t need = g_ap_cp_bank_seq[slot];
    if (need == 0u) return;
    volatile struct s2_cp_mrc_ctrl *mc = s2_cp_mrc_ctrl_ap();
    uint32_t spins = 5000000u;
    while ((int32_t)(mc->gpre_done_seq - need) < 0 && --spins) {
        (void)s2_dwc3_poll(&g_usb);
    }
}

static inline void s2_cp_mrc_pull_weights(void)
{
    if (!g_ap_cp_mrc_on) return;
    volatile struct s2_cp_mrc_ctrl *mc = s2_cp_mrc_ctrl_ap();
    uint32_t wg = mc->w_gen;
    if (wg == g_ap_cp_seen_w_gen) return;
    cm7_dsb();
    g_ap_cp_seen_w_gen      = wg;
    S2_RXLOG_BUILT(g_ofdm_dem.sym_in, mc->last_build_cyc);
    g_dem_w_slot            = mc->w_slot & 1u;
    g_ofdm_dem.g_baked      = mc->w_g_baked;
    s2_dem_frame_of_weights(mc->w_bake_acc);
#if S2_DEM_DELAY
    g_dem_bake_g            = mc->w_g_baked;
#endif
    float wr                = mc->w_sc_ratio;
    g_dem_w_sc_ratio       *= (wr > 0.0f) ? wr : 1.0f;
    g_ofdm_dem.w_mean_last  = mc->w_mean_last;
    g_ofdm_dem.w_agree_coh  = mc->w_agree_coh;
    g_ofdm_dem.w_share0     = mc->w_share[0];
    g_ofdm_dem.known_mode   = mc->w_known_mode;
    float sh[4];
    for (uint32_t a = 0u; a < 4u; a++) sh[a] = mc->w_share[a];
    g_ap_share_q8           = s2_pack_share_q8(sh);
    if (!g_ofdm_dem.weights_valid) g_ofdm_dem.need_lock_flag = 1u;
    g_ofdm_dem.weights_valid = 1u;
    g_dem_w_dirty           = 1u;
}

/* The tracking bits asked for. S2_AP_NO_FOLLOW: the image for "DSP 4 antennas" without a setting (../assets/ap_ofdm4.bin),
 * where the view asks for 15 as for every 4-antenna image; its weights do not follow, as upstream's. */
static inline uint32_t s2_ap_track_of(uint32_t a0, uint32_t ants)
{
    uint32_t t = (a0 >> S2_DEMOD_TRACK_SHIFT) & S2_DEMOD_TRACK_MASK;
#ifdef S2_AP_NO_FOLLOW
    if (ants == 4u) t &= ~S2_DEMOD_TRACK_FOLLOW;
#else
    (void)ants;
#endif
    return t;
}

static void s2_cp_mrc_send_reset(uint32_t ants)
{
    g_ap_cp_mrc_on = (uint32_t)s2_cp_mrc_probe();
    for (uint32_t s = 0u; s < S2_DEM_GPRE_SLOTS; s++) g_ap_cp_bank_seq[s] = 0u;
    g_ap_cp_gpre_next = 0u;
    if (g_ap_cp_mrc_on) {
        volatile struct s2_cp_mrc_ctrl *mc = s2_cp_mrc_ctrl_ap();
        /* Wait for any previous request's GPRE read to finish before writing req_* */
        uint32_t spins = 5000000u;
        while (mc->gpre_done_seq != mc->req_seq && --spins) (void)s2_dwc3_poll(&g_usb);
        mc->active         = 1u;
        mc->req_flags      = S2_CP_MRC_REQ_RESET;
        mc->req_ants       = ants;
        mc->req_sh         = g_ofdm_dem.sh;
        mc->req_track      = g_ofdm_dem.track;
        mc->req_slip_mode  = g_ofdm_dem.slip;
        mc->req_level_mode = g_ofdm_dem.level;
        cm7_dsb();
        uint32_t seq = mc->req_seq + 1u;
        mc->req_seq = seq;
        cm7_dsb();
        g_ap_cp_req_seq = seq;
        spins = 5000000u;
        while (mc->ack_seq != seq && --spins) (void)s2_dwc3_poll(&g_usb);
        g_ap_cp_seen_w_gen = mc->w_gen;
    } else {
        s2_cp_mrc_engine_reset(&g_ap_mrc_fb, ants, g_ofdm_dem.sh,
                               g_ofdm_dem.track, g_ofdm_dem.slip, g_ofdm_dem.level);
    }
}

static void s2_cp_mrc_send_shift_ref(int32_t delta_samps)
{
    if (g_ap_cp_mrc_on) {
        volatile struct s2_cp_mrc_ctrl *mc = s2_cp_mrc_ctrl_ap();
        uint32_t spins = 5000000u;
        while (mc->gpre_done_seq != mc->req_seq && --spins) (void)s2_dwc3_poll(&g_usb);
        mc->req_flags       = S2_CP_MRC_REQ_SHIFT_REF;
        mc->req_shift_samps = delta_samps;
        cm7_dsb();
        uint32_t seq = mc->req_seq + 1u;
        mc->req_seq = seq;
        cm7_dsb();
        g_ap_cp_req_seq = seq;
        spins = 5000000u;
        while (mc->ack_seq != seq && --spins) (void)s2_dwc3_poll(&g_usb);
        /* Discard any pre-shift weight gen that completed racing just before SHIFT_REF */
        g_ap_cp_seen_w_gen = mc->w_gen;
        g_dem_w_dirty      = 0u;
    } else {
        s2_cp_mrc_engine_shift_ref(&g_ap_mrc_fb, delta_samps);
    }
}

static inline void s2_cp_mrc_set_idle(void)
{
    if (g_ap_cp_mrc_on) {
        volatile struct s2_cp_mrc_ctrl *mc = s2_cp_mrc_ctrl_ap();
        mc->active = 0u;
        cm7_dsb();
    }
}

static inline float s2_dem_bake_to_now(void)
{
    return g_ofdm_dem.slip ? DEM_SLIP_G(g_dem_acc - g_dem_bake_acc) : 0.0f;
}

static inline uint32_t s2_q15_pack(float re, float im)
{
    const int32_t r = (int32_t)(re * 32767.0f);
    const int32_t i = (int32_t)(im * 32767.0f);
    return (uint32_t)(uint16_t)s2_clamp_i16(r) | ((uint32_t)(uint16_t)s2_clamp_i16(i) << 16);
}

static inline void s2_demod_moved(int32_t d)
{
    if (!g_ofdm_dem.slip) {
        if (g_ofdm_dem.weights_valid && g_dem_w_step < 0) g_dem_w_step = 13;
        return;
    }
    g_dem_acc += d;
}

/* Phase-continuous CEVA-XC DSP complex NCO state (0.0625 Hz resolution, +-200 kHz range, 0 HW resets!) */
static int32_t                 g_dsp_nco_hz_q4;       /* mixer freq in 1/16 Hz (+f mixes by exp(-j*2pi*f*n/fs)) */
static uint32_t                g_dsp_nco_fs_hz;       /* ring sample rate (27 MHz wide or 17 MHz narrow) */
static uint32_t                g_dsp_nco_step;        /* Q0.32 turns/sample */
static uint32_t                g_dsp_nco_phase;       /* Q0.32 continuous phase accumulator */
static uint32_t                g_dsp_nco_step16_q15;  /* cached Q15 exp(-j*16*dphi) */
static uint32_t                g_dsp_nco_vbase_step;  /* step for which DEM_SRAM_BATCH+0x600 vbase is valid */
static uint32_t                g_dem_dc_on;           /* 1: UNPACK_4ANT subtracts DEM_DMEM_BATCH_DC before NCO */

static inline void s2_demod_set_dc_4ant(const int16_t dc_q4[4][2], uint32_t unpack_sh)
{
    uint32_t rsh = (unpack_sh < 4u) ? (4u - unpack_sh) : 0u;
    uint32_t p0 = ((uint32_t)(uint16_t)(int16_t)(dc_q4[0][0] >> rsh)) |
                  (((uint32_t)(uint16_t)(int16_t)(dc_q4[0][1] >> rsh)) << 16);
    uint32_t p1 = ((uint32_t)(uint16_t)(int16_t)(dc_q4[1][0] >> rsh)) |
                  (((uint32_t)(uint16_t)(int16_t)(dc_q4[1][1] >> rsh)) << 16);
    uint32_t p2 = ((uint32_t)(uint16_t)(int16_t)(dc_q4[2][0] >> rsh)) |
                  (((uint32_t)(uint16_t)(int16_t)(dc_q4[2][1] >> rsh)) << 16);
    uint32_t p3 = ((uint32_t)(uint16_t)(int16_t)(dc_q4[3][0] >> rsh)) |
                  (((uint32_t)(uint16_t)(int16_t)(dc_q4[3][1] >> rsh)) << 16);
    volatile uint32_t *dc02 = (volatile uint32_t *)(uintptr_t)(DEM_SRAM_BATCH + DEM_BATCH_OFF_DC);
    volatile uint32_t *dc13 = (volatile uint32_t *)(uintptr_t)(DEM_SRAM_BATCH + DEM_BATCH_OFF_DC + 0x40u);
    for (uint32_t m = 0u; m < 8u; m++) {
        dc02[2u * m + 0u] = p0; dc02[2u * m + 1u] = p2;
        dc13[2u * m + 0u] = p1; dc13[2u * m + 1u] = p3;
    }
    g_dem_dc_on = 1u;
}

/* Live-FE replay state for S2_USB_OP_DEMOD_BATCH (bit 15 = do_live_fe) */
static int32_t                 g_batch_cp_vote_dir;
static uint32_t                g_batch_cp_vote_cnt;
static uint32_t                g_batch_cp_cd;
static int32_t                 g_batch_cp_slip_tot;
static uint32_t                g_batch_cp_slip_cnt;

/* Measure per-antenna Q4 DC offset on staged 4x8b batch and upload to UNPACK_4ANT pre-NCO DC subtractor */
static void s2_batch_update_dc_4ant(uint32_t ring_base, uint32_t n_samps, uint32_t unpack_sh)
{
    const volatile uint32_t *ring = (const volatile uint32_t *)(uintptr_t)ring_base;
    int32_t si[4] = { 0, 0, 0, 0 }, sq[4] = { 0, 0, 0, 0 };
    uint32_t step = (n_samps >= 2048u) ? ((n_samps >> 11) | 1u) : 1u; /* odd stride coprime to T_SYM=1056 */
    uint32_t cnt = 0u;
    for (uint32_t k = 0u; k < n_samps && cnt < 2048u; k += step, cnt++) {
        uint32_t w0 = ring[(k << 1) + 0u];
        uint32_t w1 = ring[(k << 1) + 1u];
        si[0] += (int8_t)(w0 & 0xffu);          sq[0] += (int8_t)((w0 >> 8) & 0xffu);
        si[1] += (int8_t)((w0 >> 16) & 0xffu);  sq[1] += (int8_t)((w0 >> 24) & 0xffu);
        si[2] += (int8_t)(w1 & 0xffu);          sq[2] += (int8_t)((w1 >> 8) & 0xffu);
        si[3] += (int8_t)((w1 >> 16) & 0xffu);  sq[3] += (int8_t)((w1 >> 24) & 0xffu);
    }
    if (cnt == 0u) return;
    int32_t icnt = (int32_t)cnt;
    int16_t dc_q4[4][2];
    for (uint32_t a = 0u; a < 4u; a++) {
        dc_q4[a][0] = (int16_t)((si[a] * 16) / icnt);
        dc_q4[a][1] = (int16_t)((sq[a] * 16) / icnt);
    }
    s2_demod_set_dc_4ant(dc_q4, unpack_sh);
}

/* Evaluate DC-free CP correlation across 7 interior symbols of a 16-symbol staged batch (safe for delta in [-6..+6]) */
static void s2_batch_cp_corr(uint32_t ring_base, uint32_t fmt_4x8b, uint32_t aw, int32_t delta,
                             int64_t *out_re, int64_t *out_im)
{
    const volatile uint32_t *ring = (const volatile uint32_t *)(uintptr_t)ring_base;
    int32_t mi = 0, mq = 0;
    if (fmt_4x8b) {
        int32_t si = 0, sq = 0;
        for (uint32_t s = 1u; s < 15u; s += 2u) {
            uint32_t sbase = (uint32_t)((int32_t)(s * S2_OFDM_TSYM) + delta);
            for (uint32_t k = 0u; k < S2_OFDM_CP; k += 2u) {
                int32_t a0, b0;
                s2_ring_read_iq(ring, sbase + k, 1u, aw, &a0, &b0);
                si += a0; sq += b0;
            }
        }
        mi = si / 112;
        mq = sq / 112;
    }
    int64_t sr = 0LL, si = 0LL;
    for (uint32_t s = 1u; s < 15u; s += 2u) {
        uint32_t sbase = (uint32_t)((int32_t)(s * S2_OFDM_TSYM) + delta);
        for (uint32_t k = 0u; k < S2_OFDM_CP; k += 2u) {
            int32_t a0, b0, a1, b1;
            s2_ring_read_iq(ring, sbase + k, fmt_4x8b, aw, &a0, &b0);
            s2_ring_read_iq(ring, sbase + k + S2_OFDM_NFFT, fmt_4x8b, aw, &a1, &b1);
            a0 -= mi; b0 -= mq; a1 -= mi; b1 -= mq;
            sr += (int64_t)(a0 * a1 + b0 * b1);
            si += (int64_t)(a0 * b1 - b0 * a1);
        }
    }
    *out_re = sr;
    *out_im = si;
}

static inline uint32_t s2_q15_phasor_sc(float ang, float scale)
{
    float sn, cs;
    s2_sincosf_fast(ang, &sn, &cs);
    int32_t r = (int32_t)(cs * scale + ((cs >= 0.0f) ? 0.5f : -0.5f));
    int32_t i = (int32_t)(sn * scale + ((sn >= 0.0f) ? 0.5f : -0.5f));
    if (r >  32767) r =  32767;
    if (r < -32768) r = -32768;
    if (i >  32767) i =  32767;
    if (i < -32768) i = -32768;
    return ((uint32_t)(uint16_t)(int16_t)r) | (((uint32_t)(uint16_t)(int16_t)i) << 16);
}

static inline void s2_dsp_nco_reset(void)
{
    g_dsp_nco_hz_q4      = 0;
    g_dsp_nco_fs_hz      = 27000000u;
    g_dsp_nco_step       = 0u;
    g_dsp_nco_phase      = 0u;
    g_dsp_nco_step16_q15 = 0x00007fffu;
    g_dsp_nco_vbase_step = 0xffffffffu;
}

static inline void s2_dsp_nco_set_hz_q4(int32_t hz_q4)
{
    if (hz_q4 >  3200000) hz_q4 =  3200000; /* +200 kHz (covers -92 kHz DC-hole shift + +-100 kHz CFO) */
    if (hz_q4 < -3200000) hz_q4 = -3200000; /* -200 kHz */
    g_dsp_nco_hz_q4 = hz_q4;
    if (hz_q4 == 0) {
        g_dsp_nco_step = 0u;
    } else {
        int64_t fs = (int64_t)(g_dsp_nco_fs_hz ? g_dsp_nco_fs_hz : 27000000u);
        int64_t num = ((int64_t)hz_q4) << 28;
        int64_t half = fs >> 1;
        int64_t st = (num >= 0LL) ? s2_sdiv64(num + half, fs)
                                  : s2_sdiv64(num - half, fs);
        g_dsp_nco_step = (uint32_t)(int32_t)st;
    }
}

static inline void s2_demod_reset_weights_state(uint32_t ants)
{
    uint32_t *w0 = (uint32_t *)(uintptr_t)DEM_SRAM_W(0u);
    uint32_t *w1 = (uint32_t *)(uintptr_t)DEM_SRAM_W(1u);
    uint32_t words = (ants == 4u) ? 4096u : 2048u; /* >= 2 ants so W1 is zeroed in 1-ant mode too */
    for (uint32_t i = 0u; i < words; i++) { w0[i] = 0u; w1[i] = 0u; }
    cm7_dcache_clean_range(DEM_SRAM_W(0u), words << 2);
    cm7_dcache_clean_range(DEM_SRAM_W(1u), words << 2);
    g_dem_w_dirty    = 0u;
    g_dem_w_slot     = 0u;
    g_dem_w_step     = -1;
    g_dem_w_sc_ratio = 1.0f;
    g_dem_w_dsp_g    = 0.0f;
    g_dem_bake_acc   = g_dem_wd_acc = g_dem_ap_acc = g_dem_acc;
    g_dem_bake_ref   = g_dem_ref;
#if S2_DEM_DELAY
    g_dem_bake_g     = 0.0f;
    s2_demod_held_clear();                  /* what still waits belongs to the lock that was given up */
#endif
    g_dem_flush_ring_req    = 0u;
    g_ap_cp_init_build_sent = 0u;
    s2_cp_mrc_send_reset(ants);
}

static inline void s2_demod_bank_clear(uint32_t b)
{
    g_dem_bank[b].n_syms         = 0u;
    g_dem_bank[b].ap_pending     = 0u;
    g_dem_bank[b].has_mrc        = 0u;
    g_dem_bank[b].need_rot_slice = 0u;
    g_dem_bank[b].w_sc_ratio     = 1.0f;
    g_dem_bank[b].cp_ref_shift   = 0;
    g_dem_bank[b].g_used         = 0.0f;
#ifdef S2_AP_REFINE
    g_dem_bank[b].has_comb       = 0u;
    g_dem_bank[b].need_fix       = 0u;
#endif
}

static inline void dem_batch_push(struct s2_dsp_batch_cmd *cmds, uint32_t *nc,
                                  uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3)
{
    uint32_t i = (*nc)++;
    cmds[i].op = op;
    cmds[i].a0 = a0;
    cmds[i].a1 = a1;
    cmds[i].a2 = a2;
    cmds[i].a3 = a3;
}

#ifdef S2_AP_DOUBT
static uint32_t g_dem_doubt;    /* 1: 4 antennas, every ROT_SLICE also gives the symbol's doubts */
/* 4 antennas: 8 + 8 + 4 x 9 + 1 + 14 = 67 commands a bank, + 1 for the doubts; cmds may run on into mrc_p (unused then) */
_Static_assert(DEM_BATCH_OFF_ROT / (uint32_t)sizeof(struct s2_dsp_batch_cmd) >= 67u + 1u, "a bank's commands do not fit");

/* Where symbol pkt_axi's doubts go: after its chunk's 32 packets, 112 B a symbol (a bank's 4 as DEM_BANK_DBT) */
static inline uint32_t dem_dbt_axi(uint32_t pkt_axi)
{
    const uint32_t off = pkt_axi - 0x73300000u;
    return 0x73300000u + (off / DEM_TX_SLOT) * DEM_TX_SLOT + 32u * (uint32_t)sizeof(struct s2_ofdm_sym_pkt) +
           ((off % DEM_TX_SLOT) / (uint32_t)sizeof(struct s2_ofdm_sym_pkt)) * S2_OFDM_DOUBT_BYTES;
}

/* ROT_SLICE of symbol f of bank b (its params at rp, in the batch) + its nibbles into the packet, + the doubts */
static void dem_batch_push_slice(struct s2_dsp_batch_cmd *cmds, uint32_t *nc, struct s2_ofdm_rot_slice_params *rp,
                                 uint32_t b, uint32_t f, uint32_t pkt_axi)
{
    if (g_dem_doubt) {
        struct s2_ofdm_sym_pkt *pkt = (struct s2_ofdm_sym_pkt *)(uintptr_t)pkt_axi;
        rp->thr_i32 = (rp->thr_i32 & 0xffffu) | (DEM_DBT_D(rp->thr_i32 & 0xffffu) << 16);
        pkt->ph     = (uint8_t)((pkt->ph & 3u) | ((rp->base_f & 15u) << 4));
        pkt->flags |= S2_OFDM_SYM_FLAG_DOUBT;
        dem_batch_push(cmds, nc, S2_DSP_OP_OFDM_ROT_SLICE_DOUBT,
                       DEM_DMEM_BATCH_ROT + f * (uint32_t)sizeof(struct s2_ofdm_rot_slice_params),
                       DEM_BANK_DBT(b) + 64u * f, DEM_DMEM_DBTSCR, DEM_BANK_DBT(b) + 256u + 48u * f);
        dem_batch_push(cmds, nc, S2_DSP_OP_DDMA_OUT, DEM_BANK_NIB(b) + f * DEM_NIB_SYM_STRIDE, pkt_axi + 32u, 448u, 0u);
        return;
    }
    dem_batch_push(cmds, nc, S2_DSP_OP_OFDM_ROT_SLICE,
                   DEM_DMEM_BATCH_ROT + f * (uint32_t)sizeof(struct s2_ofdm_rot_slice_params), 0u, 0u, 0u);
    dem_batch_push(cmds, nc, S2_DSP_OP_DDMA_OUT, DEM_BANK_NIB(b) + f * DEM_NIB_SYM_STRIDE, pkt_axi + 32u, 448u, 0u);
}
#endif

#ifdef S2_AP_REFINE
/* The bank's factors, 16 bins each, spread over all bins by GATHER, then onto every symbol */
static void dem_batch_push_fix(struct s2_dsp_batch_cmd *cmds, uint32_t *nc, struct s2_dem_bank_meta *bm, uint32_t b)
{
    if (!bm->need_fix) return;
    uint32_t *to = (uint32_t *)(uintptr_t)(DEM_SRAM_BATCH + DEM_BATCH_OFF_FIX);
    for (uint32_t i = 0u; i < S2_REFINE_STEPS; i++) to[i] = bm->fix[i];
    dem_batch_push(cmds, nc, S2_DSP_OP_OFDM_GATHER, DEM_DMEM_BATCH_FIX, DEM_DMEM_FIX_RAMP, 1024u, DEM_DMEM_FIX_IDX);
    for (uint32_t f = 0u; f < bm->n_syms; f++) {
        dem_batch_push(cmds, nc, S2_DSP_OP_CMUL_CONJ, DEM_DMEM_FIX_RAMP, DEM_BANK_Z(b) + (f << 12), 1024u, 0u);
    }
    bm->need_fix = 0u;
}
#endif

static int s2_demod_upload_gather_tables(volatile struct s2_dsp_rpc_mbox *mb)
{
    uint32_t *t_full = (uint32_t *)(uintptr_t)(DEM_SRAM_GTBLS + 0x000u);
    uint32_t (*t_fast)[S2_OFDM_GATHER_PRE_FAST_N] =
        (uint32_t (*)[S2_OFDM_GATHER_PRE_FAST_N])(uintptr_t)(DEM_SRAM_GTBLS + 0x280u);
    uint32_t *t_post = (uint32_t *)(uintptr_t)(DEM_SRAM_GTBLS + 0x680u);
    s2_ofdm_demod_build_gather_tables(&g_ofdm_dem, t_full, t_fast, t_post, g_dem_post_half);
    cm7_dsb();
    int drc = dsp_rpc_usb(mb, S2_DSP_OP_DDMA_IN, DEM_SRAM_GTBLS, DEM_DMEM_GTBL_FULL, DEM_DMEM_GTBL_TOTAL);
#ifdef S2_AP_REFINE
    s2_ofdm_refine_init(&g_dem_refine, g_ofdm_dem.sh, t_post);
    if (drc == 0) {
        uint32_t *t = (uint32_t *)(uintptr_t)DEM_SRAM_FIX_IDX;
        for (uint32_t k = 0u; k < 1024u; k++) t[k] = s2_refine_step(k) * 4u;
        cm7_dsb();
        drc = dsp_rpc_usb(mb, S2_DSP_OP_DDMA_IN, DEM_SRAM_FIX_IDX, DEM_DMEM_FIX_IDX, 4096u);
    }
#endif
    for (uint32_t i = 0u; drc == 0 && i < 2u && g_ofdm_dem.slip; i++) {
        /* Carrier K's bin is (K + 1 + sh) & 1023; CMUL_CONJ turns W0..W3 by exp(+j * dg * K). */
        uint32_t *t = (uint32_t *)(uintptr_t)DEM_SRAM_SLIP_RAMP(i);
        const float dg = DEM_SLIP_G(i ? -2 : 2);
        float sn, cs, dsn, dcs;
        s2_sincosf_fast(512.0f * dg, &sn, &cs);
        s2_sincosf_fast(-dg, &dsn, &dcs);
        for (int k = -512; k < 512; k++) {
            t[(uint32_t)(k + 1 + g_ofdm_dem.sh) & 1023u] = s2_q15_pack(cs, sn);
            const float nc = cs * dcs - sn * dsn;
            sn = cs * dsn + sn * dcs;
            cs = nc;
        }
        cm7_dsb();
        drc = dsp_rpc_usb(mb, S2_DSP_OP_DDMA_IN, DEM_SRAM_SLIP_RAMP(i), DEM_DMEM_SLIP_RAMP(i), 4096u);
    }
    if (drc == 0) g_dem_gtbls_uploaded = 1u;
    return drc;
}

#if S2_DEM_DELAY
/* Combine the oldest bank that waits into Bank `b`, with the newest weights there are. Its place is free afterwards. */
static void s2_demod_held_combine(struct s2_dsp_batch_cmd *cmds, uint32_t *nc, uint32_t b)
{
    struct s2_dem_bank_meta *bm = &g_dem_bank[b];
    struct s2_dem_held *out = &g_dem_out[b];
    const uint32_t at = g_dem_held_next;
    /* by hand: there is no memcpy here */
    const uint32_t __attribute__((may_alias)) *from = (const void *)&g_dem_held[at];
    uint32_t __attribute__((may_alias)) *to = (void *)out;
    for (uint32_t i = 0u; i < (uint32_t)(sizeof *out / 4u); i++) to[i] = from[i];
    g_dem_held[at].ready = 0u;
    g_dem_held_next = (at + 1u < S2_DEM_DELAY) ? (at + 1u) : 0u;
    g_dem_place[b]  = at;
    if (!out->ready || !g_dem_gtbls_uploaded || !g_ofdm_dem.weights_valid) return;

    if (g_dem_w_dirty) {
        dem_batch_push(cmds, nc, S2_DSP_OP_DDMA_IN, DEM_SRAM_W(g_dem_w_slot), DEM_DMEM_W0, 16384u, 0u);
        g_dem_w_dirty    = 0u;
        bm->w_sc_ratio   = g_dem_w_sc_ratio;
        g_dem_w_sc_ratio = 1.0f;
        g_dem_w_dsp_g    = g_dem_bake_g - DEM_SLIP_G(g_dem_ref - g_dem_bake_ref);   /* as s2_dem_weights_loaded */
        g_dem_wd_acc     = g_dem_bake_acc - (g_dem_ref - g_dem_bake_ref);
    }
    /* The weights are turned to where the window was when these symbols were taken; that may well be back again.
     * g_dem_wd_acc is told against the reference of now (s2_demod_centered), the bank's against its own. */
    const int32_t behind = (out->acc + out->ref) - (g_dem_wd_acc + g_dem_ref);
    if (g_ofdm_dem.slip && (behind >= 2 || behind <= -2)) {
        const int32_t s = (behind > 0) ? 2 : -2;
        const uint32_t ramp = DEM_DMEM_SLIP_RAMP(s > 0 ? 0u : 1u);
        for (uint32_t a = 0u; a < 4u; a++) {
            dem_batch_push(cmds, nc, S2_DSP_OP_CMUL_CONJ, ramp, DEM_DMEM_W(a), 1024u, 0u);
        }
        g_dem_wd_acc  += s;
        g_dem_w_dsp_g += DEM_SLIP_G(s);
    }
    for (uint32_t f = 0u; f < out->n_syms; f++) {
        const uint32_t z_sym = DEM_BANK_Z(b) + (f << 12);
        dem_batch_push(cmds, nc, S2_DSP_OP_OFDM_MRC4_COMBINE, DEM_Y(b, f, 0u), DEM_DMEM_W0, z_sym, 1024u);
        dem_batch_push(cmds, nc, S2_DSP_OP_OFDM_GATHER, z_sym, DEM_BANK_GPST(b) + f * DEM_GPST_SYM_STRIDE,
                       S2_OFDM_GATHER_POST_N, DEM_DMEM_GTBL_POST);
#ifdef S2_AP_REFINE
        /* its scattered pilots, as in s2_demod_kick_bank_async, with the phase that was foreseen for this symbol */
        if (g_ofdm_dem.track & S2_DEMOD_TRACK_FOLLOW) {
            dem_batch_push(cmds, nc, S2_DSP_OP_OFDM_GATHER,
                           z_sym, DEM_BANK_GPST(b) + f * DEM_GPST_SYM_STRIDE + S2_REFINE_COMB_AT * 4u, S2_REFINE_COMB_N,
                           DEM_DMEM_GTBL_FAST + ((uint32_t)out->pred_ph[f] << 8) + 36u * 4u);
            bm->has_comb = 1u;
        }
#endif
    }
    dem_batch_push(cmds, nc, S2_DSP_OP_DDMA_OUT, DEM_BANK_GPST(b), DEM_SRAM_GPST(b), out->n_syms * DEM_GPST_SYM_STRIDE, 0u);
    bm->has_mrc = 1u;
    /* a slope is told against a reference; the reference turns with every step towards the middle of the prefix */
    bm->g_used  = g_dem_w_dsp_g + DEM_SLIP_G(g_dem_ref - out->ref);
}

/* The pilots of the bank that came in with Bank `b` have been read: they wait with its spectra */
static void s2_demod_held_keep(uint32_t b, const float c[4], const float g[4], const int good[4],
                               const uint8_t ph[4], const float bp[4], const uint32_t idx[4])
{
    const struct s2_dem_bank_meta *bm = &g_dem_bank[b];
    struct s2_dem_held *h = &g_dem_held[g_dem_place[b]];
    h->n_syms = bm->n_syms;
    h->acc    = bm->acc;
    h->ref    = bm->ref;
    for (uint32_t f = 0u; f < bm->n_syms; f++) {
        h->c[f]    = c[f];
        h->g[f]    = g[f];
        h->bp[f]   = bp[f];
        h->good[f] = good[f];
        h->ph[f]   = ph[f];
        h->pred_ph[f] = bm->pred_ph[f];
        h->idx[f]  = idx[f] + g_dem_idx_off;
    }
    h->note = g_dem_skip_note;
    g_dem_skip_note = 0u;
    h->ready = 1u;
}

/* Packet headers and slicing for the bank that waited and was combined into Bank `b` */
static void s2_demod_held_slice(uint32_t b)
{
    struct s2_dem_bank_meta *bm = &g_dem_bank[b];
    const struct s2_dem_held *o = &g_dem_out[b];
    if (bm->w_sc_ratio != 1.0f) {
        if (g_ofdm_dem.pow_avg > 1.0f) g_ofdm_dem.pow_avg *= bm->w_sc_ratio * bm->w_sc_ratio;
        bm->w_sc_ratio = 1.0f;
    }
#ifdef S2_AP_REFINE
    /* What the bank that waited is off by its own pilots: less than without waiting, but not nothing */
    const int fix = o->ready && bm->has_mrc && bm->has_comb;
    if (fix) {
        const int16_t *z[4];
        float dg[4];
        uint8_t comb[4];
        for (uint32_t f = 0u; f < 4u; f++) {
            z[f]    = (const int16_t *)(uintptr_t)(DEM_SRAM_GPST(b) + f * DEM_GPST_SYM_STRIDE);
            dg[f]   = (f < o->n_syms) ? o->g[f] - bm->g_used : 0.0f;
            comb[f] = (f < o->n_syms && o->ph[f] == o->pred_ph[f]) ? o->ph[f] : 0xffu;
        }
        (void)s2_ofdm_refine_bank(&g_dem_refine, o->n_syms, z, o->c, dg, o->good, comb, bm->fix);
        bm->need_fix = 1u;
    }
#endif
    for (uint32_t f = 0u; f < 4u; f++) {
        struct s2_ofdm_sym_pkt *pkt = (struct s2_ofdm_sym_pkt *)(uintptr_t)bm->pkt_axi[f];
        if (!o->ready || f >= o->n_syms) {
            pkt->magic = 0u;                /* nothing has waited long enough yet */
        } else if (!bm->has_mrc) {          /* no weights: the symbol counts, its cells do not */
            pkt->magic     = S2_OFDM_SYM_PKT_MAGIC;
            pkt->sym_idx   = o->idx[f];
            pkt->ph        = o->ph[f];
            pkt->flags     = 0u;
            pkt->inner_q15 = 0;
            pkt->evm_q15   = 65535u;
            pkt->band_pwr  = o->bp[f];
            S2_LEVEL_PUT(pkt);
            pkt->dl_iq[0]  = 0; pkt->dl_iq[1] = 0; pkt->dl_iq[2] = 0;
        } else {
            struct s2_ofdm_rot_slice_params *rp = &bm->rot_p[f];
            rp->z_mrc_dmem   = DEM_BANK_Z(b) + (f << 12);
            rp->nib_out_dmem = DEM_BANK_NIB(b) + f * DEM_NIB_SYM_STRIDE;
            rp->scratch_dmem = DEM_DMEM_ROTSCR;
            const int16_t *zp = (const int16_t *)(uintptr_t)(DEM_SRAM_GPST(b) + f * DEM_GPST_SYM_STRIDE);
            int done = 0;
#ifdef S2_AP_REFINE
            uint32_t zf[S2_OFDM_GATHER_POST_N];
            if (fix) {
                done = o->good[f] && s2_ofdm_refine_prep(&g_dem_refine, &g_ofdm_dem, f, zp, bm->fix, o->ph[f], o->bp[f],
                                                         o->idx[f], pkt, rp);
                if (!done) {
                    s2_ofdm_refine_post(&g_dem_refine, zp, bm->fix, zf);
                    zp = (const int16_t *)(const void *)zf;
                }
            }
#endif
            if (!done) {
                s2_ofdm_demod_prep_slice_dg(&g_ofdm_dem, zp, g_dem_post_half, o->c[f], o->g[f] - bm->g_used, o->good[f],
                                            o->ph[f], o->bp[f], o->idx[f], pkt, rp);
            }
        }
        if (f == 0u && o->ready && o->note) pkt->flags |= o->note;
    }
    bm->need_rot_slice = bm->has_mrc;
    cm7_dsb();
}
#endif

/*
 * Kick ONE async OP_EXEC_BATCH on DSP Bank `b` (unified 1-, 2-, and 4-antenna pipeline!):
 *   (a) If Bank `b` still holds Z_MRC awaiting ROT_SLICE (`need_rot_slice == 1`), run 4x ROT_SLICE
 *       + DDMA_OUT nibbles directly into `pkt_axi[f] + 32` BEFORE overwriting Bank `b`!
 *   (b) Run FE on `n_syms` (1..4):
 *         - 4-ant (4x8b): DDMA_IN(RAW) -> 4x(UNPACK_4ANT -> 2x NCO_MIX_2ANT -> 2x FFT1024_2ANT -> 4x GATHER)
 *         - 2-ant (2x16b): DDMA_IN(RAW) -> [NCO_MIX_2ANT] -> FFT1024_2ANT (or DEINT+FFT) -> 2x GATHER
 *         - 1-ant (2x16b): DDMA_IN(RAW) -> [NCO_MIX_2ANT] -> DEINT_W0 + [VSHL3] + FFT1024 -> 1x GATHER
 *       Wait for CP to finish reading prior `S2_DEM_SRAM_GPRE(b)` before kicking `DDMA_OUT(GPRE)`.
 *   (c) Pull any newly published CP weights (`w_gen`), then if `run_mrc && weights_valid`, run
 *       [opt DDMA_IN W0..W(ants-1)] + [opt SLIP_RAMP] + MRC4/MRC2 + GATHER_POST(68) + DDMA_OUT(GPST).
 */
static void s2_demod_kick_bank_async(volatile struct s2_dsp_rpc_mbox *mb, uint32_t b,
                                     uint32_t src_axi0, uint32_t len0,
                                     uint32_t src_axi1, uint32_t len1,
                                     uint32_t n_syms, uint32_t stride, uint32_t cp_skip,
                                     uint32_t ants, uint32_t ant_word_off, uint32_t do_shl3,
                                     uint32_t run_mrc, uint32_t pkt_base_axi,
                                     uint32_t p16_lane_stride, uint32_t p16_pad)
{
    struct s2_dsp_batch_cmd *cmds = (struct s2_dsp_batch_cmd *)(uintptr_t)DEM_SRAM_BATCH;
    struct s2_dsp_mrc_params *mp  = (struct s2_dsp_mrc_params *)(uintptr_t)(DEM_SRAM_BATCH + DEM_BATCH_OFF_MRC);
    struct s2_ofdm_rot_slice_params *rp = (struct s2_ofdm_rot_slice_params *)(uintptr_t)(DEM_SRAM_BATCH + DEM_BATCH_OFF_ROT);
    uint32_t nc = 0u;
    struct s2_dem_bank_meta *bm = &g_dem_bank[b];
    const uint32_t gpre_stride = s2_dem_gpre_sym_stride(ants);

    /* Allocate next triple-buffered SHARERAM GPRE slot (0..2); its prior submit was 2+ banks ago (~250 us -> 0 us wait!) */
    uint32_t gs = g_ap_cp_gpre_next;
    g_ap_cp_gpre_next = (gs + 1u < S2_DEM_GPRE_SLOTS) ? (gs + 1u) : 0u;
    s2_cp_mrc_wait_gpre(gs);
    /* Harvest any newly finished async CP weight build before kicking this batch */
    s2_cp_mrc_pull_weights();

    /* (a) Drain pending ROT_SLICE on Bank `b` (from step k-2) BEFORE reusing Bank `b`! */
    if (bm->need_rot_slice) {
#ifdef S2_AP_REFINE
        dem_batch_push_fix(cmds, &nc, bm, b);
#endif
#ifdef S2_AP_DOUBT
        for (uint32_t f = 0u; f < bm->n_syms; f++) {
            rp[f] = bm->rot_p[f];
            dem_batch_push_slice(cmds, &nc, &rp[f], b, f, bm->pkt_axi[f]);
        }
        if (g_dem_doubt) {    /* the bank's symbols start at a multiple of 4 in the chunk */
            dem_batch_push(cmds, &nc, S2_DSP_OP_DDMA_OUT, DEM_BANK_DBT(b), dem_dbt_axi(bm->pkt_axi[0]), 4u * S2_OFDM_DOUBT_BYTES, 0u);
        }
#else
        for (uint32_t f = 0u; f < bm->n_syms; f++) {
            rp[f] = bm->rot_p[f];
            dem_batch_push(cmds, &nc, S2_DSP_OP_OFDM_ROT_SLICE,
                           DEM_DMEM_BATCH_ROT + f * (uint32_t)sizeof(struct s2_ofdm_rot_slice_params), 0u, 0u, 0u);
            dem_batch_push(cmds, &nc, S2_DSP_OP_DDMA_OUT,
                           DEM_BANK_NIB(b) + f * DEM_NIB_SYM_STRIDE,
                           bm->pkt_axi[f] + 32u, 448u, 0u);
        }
#endif
        bm->need_rot_slice = 0u;
    }

    /* Record metadata for the NEW `n_syms` entering Bank `b` */
    bm->n_syms     = n_syms;
    bm->ap_pending = n_syms;
    bm->acc        = g_dem_acc;
    bm->ref        = g_dem_ref;
    bm->has_mrc    = 0u;
#ifdef S2_AP_REFINE
    bm->has_comb   = 0u;
#endif
    bm->w_sc_ratio = 1.0f;
    bm->gpre_slot  = (uint8_t)gs;
    for (uint32_t f = 0u; f < n_syms; f++) {
        bm->pkt_axi[f] = pkt_base_axi + f * (uint32_t)sizeof(struct s2_ofdm_sym_pkt);
        uint32_t look = f + g_dem_bank[b ^ 1u].ap_pending;
        s2_ofdm_demod_predict_gather(&g_ofdm_dem, look, &bm->use_full[f], &bm->pred_ph[f]);
    }

#if S2_DEM_DELAY
    if (DEM_DELAYED) s2_demod_held_combine(cmds, &nc, b);
#endif

    /* (b) Front-end: DDMA_IN -> [ZIP/UNPACK/NCO] -> FFT -> GATHER_PRE -> DDMA_OUT */
    if (p16_lane_stride != 0u) {
        for (uint32_t a = 0u; a < 4u; a++) {
            uint32_t dst_a = DEM_DMEM_P16_RAW(a);
            if (len0 > 0u) {
                dem_batch_push(cmds, &nc, S2_DSP_OP_DDMA_IN, src_axi0 + a * p16_lane_stride, dst_a, len0, 0u);
            }
            if (len1 > 0u) {
                dem_batch_push(cmds, &nc, S2_DSP_OP_DDMA_IN, src_axi1 + a * p16_lane_stride, dst_a + len0, len1, 0u);
            }
        }
    } else {
        if (len0 > 0u) {
            dem_batch_push(cmds, &nc, S2_DSP_OP_DDMA_IN, src_axi0, DEM_DMEM_RAW, len0, 0u);
        }
        if (len1 > 0u) {
            dem_batch_push(cmds, &nc, S2_DSP_OP_DDMA_IN, src_axi1, DEM_DMEM_RAW + len0, len1, 0u);
        }
    }

    /* Update NCO vbase table when frequency changed */
    const int nco_on = (g_dsp_nco_step != 0u && (ants == 4u || ((stride & 7u) == 0u && (cp_skip & 7u) == 0u)));
    if (nco_on && g_dsp_nco_vbase_step != g_dsp_nco_step) {
        volatile uint32_t *vb = (volatile uint32_t *)(uintptr_t)(DEM_SRAM_BATCH + DEM_BATCH_OFF_NCO);
        float dphi = (float)(int32_t)g_dsp_nco_step * (6.283185307f / 4294967296.0f);
        for (uint32_t m = 0u; m < 16u; m++) {
            uint32_t w = s2_q15_phasor_sc((float)m * dphi, 32766.0f);
            vb[2u * m + 0u] = w;
            vb[2u * m + 1u] = w;
        }
        g_dsp_nco_step16_q15 = s2_q15_phasor_sc(-16.0f * dphi, 32766.0f);
        g_dsp_nco_vbase_step = g_dsp_nco_step;
    }

    if (ants == 4u) {
        const uint32_t unpack_sh = do_shl3 ? 4u : 3u;
        const uint32_t unpack_a3 = g_dem_dc_on ? (DEM_DMEM_BATCH_DC | unpack_sh) : unpack_sh;
        const uint32_t zip_dc    = g_dem_dc_on ? DEM_DMEM_BATCH_DC : 0u;
        for (uint32_t f = 0u; f < n_syms; f++) {
            if (p16_lane_stride != 0u) {
                uint32_t sym_byte = (p16_pad + f * stride + cp_skip) << 2;
                dem_batch_push(cmds, &nc, S2_DSP_OP_OFDM_ZIP_4ANT,
                               DEM_DMEM_P16_RAW(0u) + sym_byte, DEM_DMEM_UNPACK_02, DEM_DMEM_UNPACK_13, zip_dc);
            } else {
                uint32_t sym_byte = (f * stride + cp_skip) << 3;
                dem_batch_push(cmds, &nc, S2_DSP_OP_OFDM_UNPACK_4ANT,
                               DEM_DMEM_RAW + sym_byte, DEM_DMEM_UNPACK_02, DEM_DMEM_UNPACK_13, unpack_a3);
            }
            if (nco_on) {
                uint32_t phi_f    = g_dsp_nco_phase + cp_skip * g_dsp_nco_step;
                float    ang0     = -(float)(int32_t)phi_f * (6.283185307f / 4294967296.0f);
                uint32_t rot0_q15 = s2_q15_phasor_sc(ang0, 32640.0f);
                dem_batch_push(cmds, &nc, S2_DSP_OP_OFDM_NCO_MIX_2ANT,
                               DEM_DMEM_UNPACK_02, DEM_DMEM_BATCH_NCO, rot0_q15, g_dsp_nco_step16_q15);
                dem_batch_push(cmds, &nc, S2_DSP_OP_OFDM_NCO_MIX_2ANT,
                               DEM_DMEM_UNPACK_13, DEM_DMEM_BATCH_NCO, rot0_q15, g_dsp_nco_step16_q15);
                g_dsp_nco_phase += stride * g_dsp_nco_step;
            }
            /* PAIR02 -> Y0, Y2; PAIR13 -> Y1, Y3 (contiguous 4 KiB stride per sym for MRC4_COMBINE!) */
            dem_batch_push(cmds, &nc, S2_DSP_OP_OFDM_FFT1024_2ANT,
                           DEM_DMEM_UNPACK_02, DEM_Y(b, f, 0u), DEM_Y(b, f, 2u), DEM_DMEM_FFT2ANT_SCR);
            dem_batch_push(cmds, &nc, S2_DSP_OP_OFDM_FFT1024_2ANT,
                           DEM_DMEM_UNPACK_13, DEM_Y(b, f, 1u), DEM_Y(b, f, 3u), DEM_DMEM_FFT2ANT_SCR);
            if (g_dem_gtbls_uploaded) {
                uint32_t gcnt = bm->use_full[f] ? S2_OFDM_GATHER_PRE_FULL_N : S2_OFDM_GATHER_PRE_FAST_N;
                uint32_t gtbl = bm->use_full[f] ? DEM_DMEM_GTBL_FULL : (DEM_DMEM_GTBL_FAST + ((uint32_t)bm->pred_ph[f] << 8));
                uint32_t gdst = DEM_BANK_GPRE(b) + f * gpre_stride;
                for (uint32_t a = 0u; a < 4u; a++) {
                    dem_batch_push(cmds, &nc, S2_DSP_OP_OFDM_GATHER,
                                   DEM_Y(b, f, a), gdst + a * DEM_GPRE_ANT_OFF, gcnt, gtbl);
                }
            }
        }
        if (g_dem_gtbls_uploaded) {
            dem_batch_push(cmds, &nc, S2_DSP_OP_DDMA_OUT,
                           DEM_BANK_GPRE(b), DEM_SRAM_GPRE(gs), n_syms * gpre_stride, 0u);
        } else {
            /* Dump 8 FFTs (32 KiB in WBUF[0..1]) across ALL 4 antennas (2 syms x 4 ants) for notch-proof detect_shift */
            const uint32_t lock_syms = (n_syms >= 2u) ? 2u : n_syms;
            for (uint32_t f = 0u; f < lock_syms; f++) {
                for (uint32_t a = 0u; a < 4u; a++) {
                    dem_batch_push(cmds, &nc, S2_DSP_OP_DDMA_OUT,
                                   DEM_Y(b, f, a), DEM_SRAM_LOCK_Y0 + ((f * 4u + a) << 12), 4096u, 0u);
                }
            }
        }
    } else {
        if (nco_on) {
            for (uint32_t f = 0u; f < n_syms; f++) {
                uint32_t sym_byte = (f * stride + cp_skip) << 3;
                uint32_t phi_f    = g_dsp_nco_phase + cp_skip * g_dsp_nco_step;
                float    ang0     = -(float)(int32_t)phi_f * (6.283185307f / 4294967296.0f);
                uint32_t rot0_q15 = s2_q15_phasor_sc(ang0, 32640.0f);
                dem_batch_push(cmds, &nc, S2_DSP_OP_OFDM_NCO_MIX_2ANT,
                               DEM_DMEM_RAW + sym_byte, DEM_DMEM_BATCH_NCO, rot0_q15, g_dsp_nco_step16_q15);
                g_dsp_nco_phase += stride * g_dsp_nco_step;
            }
        }
        if (ants == 2u) {
            if (do_shl3 && (stride & 7u) == 0u && (cp_skip & 7u) == 0u) {
                for (uint32_t f = 0u; f < n_syms; f++) {
                    uint32_t sym_byte = (f * stride + cp_skip) << 3;
                    dem_batch_push(cmds, &nc, S2_DSP_OP_OFDM_FFT1024_2ANT,
                                   DEM_DMEM_RAW + sym_byte,
                                   DEM_DMEM_Y(f, 0u), DEM_DMEM_Y(f, 1u), DEM_DMEM_FFT2ANT_SCR);
                }
            } else {
                for (uint32_t f = 0u; f < n_syms; f++) {
                    uint32_t sym_byte = (f * stride + cp_skip) << 3;
                    dem_batch_push(cmds, &nc, S2_DSP_OP_DEINT_2ANT,
                                   DEM_DMEM_RAW + sym_byte,
                                   DEM_DMEM_UNPACK_02, 1024u, DEM_DMEM_UNPACK_13);
                    if (do_shl3) {
                        dem_batch_push(cmds, &nc, S2_DSP_OP_VSHL3_16, DEM_DMEM_UNPACK_02, DEM_DMEM_UNPACK_02, 1024u, 0u);
                        dem_batch_push(cmds, &nc, S2_DSP_OP_VSHL3_16, DEM_DMEM_UNPACK_13, DEM_DMEM_UNPACK_13, 1024u, 0u);
                    }
                    dem_batch_push(cmds, &nc, S2_DSP_OP_FFT1024, DEM_DMEM_UNPACK_02, DEM_DMEM_Y(f, 0u), DEM_DMEM_SCR, 0u);
                    dem_batch_push(cmds, &nc, S2_DSP_OP_FFT1024, DEM_DMEM_UNPACK_13, DEM_DMEM_Y(f, 1u), DEM_DMEM_SCR, 0u);
                }
            }
        } else {
            for (uint32_t f = 0u; f < n_syms; f++) {
                uint32_t sym_byte = (f * stride + cp_skip) << 3;
                dem_batch_push(cmds, &nc, S2_DSP_OP_DEINT_W0,
                               DEM_DMEM_RAW + sym_byte + (ant_word_off << 2),
                               DEM_DMEM_UNPACK_02, 1024u, 0u);
                if (do_shl3) {
                    dem_batch_push(cmds, &nc, S2_DSP_OP_VSHL3_16, DEM_DMEM_UNPACK_02, DEM_DMEM_UNPACK_02, 1024u, 0u);
                }
                dem_batch_push(cmds, &nc, S2_DSP_OP_FFT1024, DEM_DMEM_UNPACK_02, DEM_DMEM_Y(f, 0u), DEM_DMEM_SCR, 0u);
            }
        }
        if (g_dem_gtbls_uploaded) {
            for (uint32_t f = 0u; f < n_syms; f++) {
                uint32_t gcnt = bm->use_full[f] ? S2_OFDM_GATHER_PRE_FULL_N : S2_OFDM_GATHER_PRE_FAST_N;
                uint32_t gtbl = bm->use_full[f] ? DEM_DMEM_GTBL_FULL : (DEM_DMEM_GTBL_FAST + ((uint32_t)bm->pred_ph[f] << 8));
                uint32_t gdst = DEM_BANK_GPRE(b) + f * gpre_stride;
                dem_batch_push(cmds, &nc, S2_DSP_OP_OFDM_GATHER, DEM_DMEM_Y(f, 0u), gdst, gcnt, gtbl);
                if (ants == 2u) {
                    dem_batch_push(cmds, &nc, S2_DSP_OP_OFDM_GATHER,
                                   DEM_DMEM_Y(f, 1u), gdst + DEM_GPRE_ANT_OFF, gcnt, gtbl);
                }
            }
            dem_batch_push(cmds, &nc, S2_DSP_OP_DDMA_OUT,
                           DEM_BANK_GPRE(b), DEM_SRAM_GPRE(gs), n_syms * gpre_stride, 0u);
        } else {
            const uint32_t lock_ants = (ants >= 2u && n_syms <= 4u) ? 2u : 1u;
            for (uint32_t f = 0u; f < n_syms; f++) {
                dem_batch_push(cmds, &nc, S2_DSP_OP_DDMA_OUT,
                               DEM_DMEM_Y(f, 0u), DEM_SRAM_LOCK_Y0 + (f << 12), 4096u, 0u);
                if (lock_ants == 2u) {
                    dem_batch_push(cmds, &nc, S2_DSP_OP_DDMA_OUT,
                                   DEM_DMEM_Y(f, 1u), DEM_SRAM_LOCK_Y0 + ((n_syms + f) << 12), 4096u, 0u);
                }
            }
        }
    }

    /* (c) Speculative MRC_COMBINE + GATHER_POST(68) in the SAME batch when weights are already valid! */
    if (!DEM_DELAYED && run_mrc && g_dem_gtbls_uploaded && g_ofdm_dem.weights_valid) {
        if (g_dem_w_dirty) {
            uint32_t w_bytes = (ants == 4u) ? 16384u : 8192u; /* 1-ant also loads zeroed W1 for MRC_COMBINE */
            dem_batch_push(cmds, &nc, S2_DSP_OP_DDMA_IN, DEM_SRAM_W(g_dem_w_slot), DEM_DMEM_W0, w_bytes, 0u);
            g_dem_w_dirty    = 0u;
            bm->w_sc_ratio   = g_dem_w_sc_ratio;
            g_dem_w_sc_ratio = 1.0f;
            s2_dem_weights_loaded();
        }
        const int32_t behind = g_dem_acc - g_dem_wd_acc;
        if (g_ofdm_dem.slip && (behind >= 2 || behind <= -2)) {
            const int32_t s = (behind > 0) ? 2 : -2;
            const uint32_t ramp = DEM_DMEM_SLIP_RAMP(s > 0 ? 0u : 1u);
            for (uint32_t a = 0u; a < ants; a++) {
                dem_batch_push(cmds, &nc, S2_DSP_OP_CMUL_CONJ, ramp, DEM_DMEM_W(a), 1024u, 0u);
            }
            g_dem_wd_acc  += s;
            g_dem_w_dsp_g += DEM_SLIP_G(s);
        }
        for (uint32_t f = 0u; f < n_syms; f++) {
            uint32_t z_sym = DEM_BANK_Z(b) + (f << 12);
            if (ants == 4u) {
                dem_batch_push(cmds, &nc, S2_DSP_OP_OFDM_MRC4_COMBINE,
                               DEM_DMEM_Y(f, 0u), DEM_DMEM_W0, z_sym, 1024u);
            } else {
                mp[f].y0_dmem = DEM_DMEM_Y(f, 0u);
                mp[f].w0_dmem = DEM_DMEM_W(0u);
                mp[f].y1_dmem = (ants == 2u) ? DEM_DMEM_Y(f, 1u) : DEM_DMEM_Y(f, 0u);
                mp[f].w1_dmem = DEM_DMEM_W(1u); /* zeroed in 1-ant mode! */
                mp[f].z_dmem  = z_sym;
                mp[f].n_bins  = 1024u;
                dem_batch_push(cmds, &nc, S2_DSP_OP_OFDM_MRC_COMBINE,
                               DEM_DMEM_BATCH_MRC + f * (uint32_t)sizeof(struct s2_dsp_mrc_params), 0u, 0u, 0u);
            }
            dem_batch_push(cmds, &nc, S2_DSP_OP_OFDM_GATHER,
                           z_sym, DEM_BANK_GPST(b) + f * DEM_GPST_SYM_STRIDE,
                           S2_OFDM_GATHER_POST_N, DEM_DMEM_GTBL_POST);
#ifdef S2_AP_REFINE
            /* The symbol's scattered pilots: the table made for before the combining, from its second one on because GATHER
             * wants 8-byte steps; its pad makes it 28. */
            if (ants == 4u && (g_ofdm_dem.track & S2_DEMOD_TRACK_FOLLOW)) {
                dem_batch_push(cmds, &nc, S2_DSP_OP_OFDM_GATHER,
                               z_sym, DEM_BANK_GPST(b) + f * DEM_GPST_SYM_STRIDE + S2_REFINE_COMB_AT * 4u, S2_REFINE_COMB_N,
                               DEM_DMEM_GTBL_FAST + ((uint32_t)bm->pred_ph[f] << 8) + 36u * 4u);
                bm->has_comb = 1u;
            }
#endif
        }
        dem_batch_push(cmds, &nc, S2_DSP_OP_DDMA_OUT,
                       DEM_BANK_GPST(b), DEM_SRAM_GPST(b), n_syms * DEM_GPST_SYM_STRIDE, 0u);
        bm->has_mrc = 1u;
        bm->g_used  = g_dem_w_dsp_g;
    }

    cm7_dsb();
    dsp_kick_async4(mb, S2_DSP_OP_EXEC_BATCH, DEM_DMEM_BATCH, nc, DEM_SRAM_BATCH, DEM_DMEM_BATCH_SZ);
}

/* Flush any pending ROT_SLICE on Bank `b` synchronously (used at end of DEMOD_BATCH or before USB TX) */
static int s2_demod_flush_rot_slice(volatile struct s2_dsp_rpc_mbox *mb, uint32_t b)
{
    struct s2_dem_bank_meta *bm = &g_dem_bank[b];
    if (!bm->need_rot_slice) return 0;
    struct s2_dsp_batch_cmd *cmds = (struct s2_dsp_batch_cmd *)(uintptr_t)DEM_SRAM_BATCH;
    struct s2_ofdm_rot_slice_params *rp = (struct s2_ofdm_rot_slice_params *)(uintptr_t)(DEM_SRAM_BATCH + DEM_BATCH_OFF_ROT);
    uint32_t nc = 0u;
#ifdef S2_AP_REFINE
    dem_batch_push_fix(cmds, &nc, bm, b);
#endif
#ifdef S2_AP_DOUBT
    for (uint32_t f = 0u; f < bm->n_syms; f++) {
        rp[f] = bm->rot_p[f];
        dem_batch_push_slice(cmds, &nc, &rp[f], b, f, bm->pkt_axi[f]);
    }
    if (g_dem_doubt) {
        dem_batch_push(cmds, &nc, S2_DSP_OP_DDMA_OUT, DEM_BANK_DBT(b), dem_dbt_axi(bm->pkt_axi[0]), 4u * S2_OFDM_DOUBT_BYTES, 0u);
    }
#else
    for (uint32_t f = 0u; f < bm->n_syms; f++) {
        rp[f] = bm->rot_p[f];
        dem_batch_push(cmds, &nc, S2_DSP_OP_OFDM_ROT_SLICE,
                       DEM_DMEM_BATCH_ROT + f * (uint32_t)sizeof(struct s2_ofdm_rot_slice_params), 0u, 0u, 0u);
        dem_batch_push(cmds, &nc, S2_DSP_OP_DDMA_OUT,
                       DEM_BANK_NIB(b) + f * DEM_NIB_SYM_STRIDE,
                       bm->pkt_axi[f] + 32u, 448u, 0u);
    }
#endif
    bm->need_rot_slice = 0u;
    cm7_dsb();
    return dsp_rpc_usb4(mb, S2_DSP_OP_EXEC_BATCH, DEM_DMEM_BATCH, nc, DEM_SRAM_BATCH, DEM_DMEM_BATCH_SZ);
}

/* Hand a bank to the CP for following (s2_cp_follow.h): its pilots are in GPRE(gs), the rest goes into the request */
static void s2_cp_follow_request(uint32_t gs, const struct s2_dem_bank_meta *bm, int32_t shift, float avg_g,
                                 const float c[4], const float g[4], const int good[4],
                                 const uint8_t ph[4], const uint32_t idx[4])
{
    volatile struct s2_cp_mrc_ctrl *mc = s2_cp_mrc_ctrl_ap();
    uint32_t spins = 5000000u;
    while (mc->gpre_done_seq != mc->req_seq && --spins) (void)s2_dwc3_poll(&g_usb);

    mc->req_flags       = S2_CP_MRC_REQ_INGEST | S2_CP_MRC_REQ_FOLLOW | (shift ? S2_CP_MRC_REQ_SHIFT_REF : 0u);
    mc->req_bank        = gs;
    mc->req_n_syms      = bm->n_syms;
    mc->req_shift_samps = shift;
    mc->req_clip_mask   = g_ofdm_dem.clip_mask;
    mc->req_avg_g       = avg_g;
    mc->req_bake_acc    = DEM_FRAME(bm->ref);
    mc->req_sym_in_end  = g_ofdm_dem.sym_in;
    for (uint32_t f = 0u; f < bm->n_syms; f++) {
        mc->req_sym_idx[f]  = idx[f];
        mc->req_use_full[f] = (uint8_t)bm->use_full[f];
        mc->req_pred_ph[f]  = bm->pred_ph[f];
        mc->req_ph[f]       = ph[f];
        mc->req_good[f]     = (uint8_t)good[f];
        mc->req_c[f]        = c[f];
        mc->req_g[f]        = g[f];
    }
    for (uint32_t a = 0u; a < S2_DEMOD_MAX_ANTS; a++) mc->req_noise[a] = g_ofdm_dem.noise[a];
    cm7_dsb();
    const uint32_t seq = mc->req_seq + 1u;
    mc->req_seq = seq;
    cm7_dsb();
    g_ap_cp_req_seq      = seq;
    g_ap_cp_bank_seq[gs] = seq;
}

/*
 * Run AP processing on Bank `b` (runs CONCURRENTLY with DSP operating on Bank `b^1`!):
 *   - Invalidates GPRE(b) + GPST(b) cache lines
 *   - Runs 1/2/4-ant `pre_mrc_gathered_n` (skip_comb_ring=1 -> CP owns comb ring!)
 *   - Runs `prep_slice_dg` (writes 32 B pkt headers + fills `rot_p[0..3]`)
 *   - Submits Bank `b` asynchronously to CP (or runs fallback `g_ap_mrc_fb` if CP not loaded)!
 *   - Returns 1 if `has_mrc == 0` (cold-start bootstrap bank needs synchronous MRC_PREP after DSP finishes).
 */
static int s2_demod_ap_process_bank(uint32_t b, uint32_t ants, int allow_sync_wait,
                                    float c_out[4], float g_out[4], int good_out[4],
                                    uint8_t ph_out[4], float bp_out[4], uint32_t idx_out[4],
                                    int32_t *slip_sum_io, uint32_t *ap_cyc_io)
{
    struct s2_dem_bank_meta *bm = &g_dem_bank[b];
    if (bm->ap_pending == 0u) {
        for (uint32_t f = 0u; f < 4u; f++) good_out[f] = 0;
        return 0;
    }
    bm->ap_pending = 0u;

    uint32_t ta0 = cm7_cycles();
    const uint32_t gs = bm->gpre_slot;
    const uint32_t gpre_stride = s2_dem_gpre_sym_stride(ants);
    cm7_dcache_invalidate_range(DEM_SRAM_GPRE(gs), bm->n_syms * gpre_stride);
    if (bm->has_mrc) {
        cm7_dcache_invalidate_range(DEM_SRAM_GPST(b), bm->n_syms * DEM_GPST_SYM_STRIDE);
    }
    uint32_t ta1 = cm7_cycles();
    g_ap_t_inv += ta1 - ta0;

    int cp_shifted = 0;
    int32_t cp_shift_samps = 0;
    if (bm->cp_ref_shift != 0) {
        cp_shift_samps = (int32_t)bm->cp_ref_shift;
        s2_ofdm_demod_shift_ref(&g_ofdm_dem, (int)cp_shift_samps);
        bm->cp_ref_shift = 0;
        cp_shifted = 1;
    }

    float old_gb = g_ofdm_dem.g_baked + s2_dem_bake_to_now();
    const int slip = (g_ofdm_dem.slip != 0u);
    if (slip) {
        g_ofdm_dem.g_frame = DEM_SLIP_G(bm->acc - g_dem_bake_acc);
        if (bm->acc != g_dem_ap_acc) {
            float dg_sl = DEM_SLIP_G(bm->acc - g_dem_ap_acc);
            g_ofdm_dem.last_g += dg_sl;
            if (g_ofdm_dem.g_filt_valid) g_ofdm_dem.g_filt += dg_sl;
            g_dem_ap_acc = bm->acc;
        }
    }
    int any_need_w = 0;
    float g_sum = 0.0f;
    uint32_t g_cnt = 0u;
    for (uint32_t f = 0u; f < bm->n_syms; f++) {
        uint32_t gbase = DEM_SRAM_GPRE(gs) + f * gpre_stride;
        const int16_t *g_ptrs[S2_DEMOD_MAX_ANTS];
        for (uint32_t a = 0u; a < S2_DEMOD_MAX_ANTS; a++) {
            g_ptrs[a] = (a < ants) ? (const int16_t *)(uintptr_t)(gbase + a * DEM_GPRE_ANT_OFF) : (const int16_t *)0;
        }
        int need_w = 0, slip_f = 0;
        s2_ofdm_demod_pre_mrc_gathered_n(&g_ofdm_dem, g_ptrs, bm->use_full[f], bm->pred_ph[f], 1,
                                         &c_out[f], &g_out[f], &good_out[f], &ph_out[f], &bp_out[f],
                                         &need_w, &slip_f, &idx_out[f]);
        *slip_sum_io += slip_f;
        if (good_out[f]) { g_sum += g_out[f]; g_cnt++; }
        if (need_w) { any_need_w = 1; }
    }
    for (uint32_t f = bm->n_syms; f < 4u; f++) good_out[f] = 0;
    float avg_g = (g_cnt > 0u) ? (g_sum / (float)g_cnt) : g_out[bm->n_syms - 1u];
    if (slip) avg_g += DEM_SLIP_G(g_dem_acc - bm->acc);
    uint32_t ta2 = cm7_cycles();
    g_ap_t_pre += ta2 - ta1;

    /* Following: the CP gets the bank before the slicing is prepared, so it has fetched it when the DSP wants the
     * buffer back. It corrects and publishes by itself; there are no builds on request any more. */
    const int follow = (ants == 4u && g_ap_cp_mrc_on && g_ofdm_dem.weights_valid &&
                        (g_ofdm_dem.track & S2_DEMOD_TRACK_FOLLOW)) ? 1 : 0;
    if (follow) s2_cp_follow_request(gs, bm, cp_shift_samps, avg_g, c_out, g_out, good_out, ph_out, idx_out);

#if S2_DEM_DELAY
    if (DEM_DELAYED) {
        s2_demod_held_keep(b, c_out, g_out, good_out, ph_out, bp_out, idx_out);
        s2_demod_held_slice(b);
    } else
#endif
    if (bm->has_mrc) {
        if (bm->w_sc_ratio != 1.0f) {
            if (g_ofdm_dem.pow_avg > 1.0f) {
                g_ofdm_dem.pow_avg *= bm->w_sc_ratio * bm->w_sc_ratio;
            }
            if (g_ofdm_dem.pil_q8_avg > 1.0f) {
                g_ofdm_dem.pil_q8_avg *= bm->w_sc_ratio;
            }
            bm->w_sc_ratio = 1.0f;
        }
#ifdef S2_AP_REFINE
        /* What this bank is off by its own pilots, after a forecast that is three to five banks old */
        const int fix = follow && bm->has_comb;
        if (fix) {
            const int16_t *z[4];
            float dg[4];
            uint8_t comb[4];
            for (uint32_t f = 0u; f < 4u; f++) {
                z[f]    = (const int16_t *)(uintptr_t)(DEM_SRAM_GPST(b) + f * DEM_GPST_SYM_STRIDE);
                dg[f]   = (f < bm->n_syms) ? g_out[f] - bm->g_used : 0.0f;
                comb[f] = (f < bm->n_syms && ph_out[f] == bm->pred_ph[f]) ? ph_out[f] : 0xffu;
            }
            (void)s2_ofdm_refine_bank(&g_dem_refine, bm->n_syms, z, c_out, dg, good_out, comb, bm->fix);
            bm->need_fix = 1u;
        }
#endif
        for (uint32_t f = 0u; f < bm->n_syms; f++) {
            const int16_t *zp = (const int16_t *)(uintptr_t)(DEM_SRAM_GPST(b) + f * DEM_GPST_SYM_STRIDE);
            struct s2_ofdm_sym_pkt *pkt = (struct s2_ofdm_sym_pkt *)(uintptr_t)bm->pkt_axi[f];
            struct s2_ofdm_rot_slice_params *rp = &bm->rot_p[f];
            rp->z_mrc_dmem   = DEM_BANK_Z(b) + (f << 12);
            rp->nib_out_dmem = DEM_BANK_NIB(b) + f * DEM_NIB_SYM_STRIDE;
            rp->scratch_dmem = DEM_DMEM_ROTSCR;
            float dg = g_out[f] - bm->g_used;
#ifdef S2_AP_REFINE
            uint32_t zf[S2_OFDM_GATHER_POST_N];
            if (fix) {
                if (good_out[f] && s2_ofdm_refine_prep(&g_dem_refine, &g_ofdm_dem, f, zp, bm->fix, ph_out[f], bp_out[f],
                                                       idx_out[f] + g_dem_idx_off, pkt, rp)) {
                    continue;
                }
                s2_ofdm_refine_post(&g_dem_refine, zp, bm->fix, zf);
                zp = (const int16_t *)(const void *)zf;
            }
#endif
            s2_ofdm_demod_prep_slice_dg(&g_ofdm_dem, zp, g_dem_post_half,
                                        c_out[f], dg, good_out[f], ph_out[f], bp_out[f],
                                        idx_out[f] + g_dem_idx_off, pkt, rp);
        }
        if (g_dem_skip_note) {
            ((struct s2_ofdm_sym_pkt *)(uintptr_t)bm->pkt_axi[0])->flags |= g_dem_skip_note;
            g_dem_skip_note = 0u;
        }
        bm->need_rot_slice = 1u;
        cm7_dsb();
    } else if (!allow_sync_wait) {
        /* Async mid-stream recovery while CP builds fresh weights: emit clean unlocked headers, 0 stall! */
        for (uint32_t f = 0u; f < bm->n_syms; f++) {
            struct s2_ofdm_sym_pkt *pkt = (struct s2_ofdm_sym_pkt *)(uintptr_t)bm->pkt_axi[f];
            pkt->magic     = S2_OFDM_SYM_PKT_MAGIC;
            pkt->sym_idx   = idx_out[f] + g_dem_idx_off;
            pkt->ph        = ph_out[f];
            pkt->flags     = 0u;
            pkt->inner_q15 = 0;
            pkt->evm_q15   = 65535u;
            pkt->band_pwr  = bp_out[f];
            S2_LEVEL_PUT(pkt);
            pkt->dl_iq[0]  = 0u; pkt->dl_iq[1] = 0u; pkt->dl_iq[2] = 0u;
        }
        cm7_dsb();
    }
    S2_RXLOG_PUT(bm->pkt_axi, bm->n_syms);
    uint32_t ta3 = cm7_cycles();
    g_ap_t_slc += ta3 - ta2;

    /* Decide weight build action and dispatch asynchronously to CP (or inline fallback if no CP).
     * Only block synchronously during offline batch / pre-stream / relock warm-start (`allow_sync_wait=1`),
     * NEVER inside the live streaming loop (where a 1.7 ms CP build wait would lap the 2.43 ms RXDFE ring!). */
    int sync_wait  = (allow_sync_wait && !g_ofdm_dem.weights_valid) ? 1 : 0;
    const int cp_busy = (g_ap_cp_mrc_on && s2_cp_mrc_ctrl_ap()->active_build != 0u) ? 1 : 0;
    uint32_t rflags = S2_CP_MRC_REQ_INGEST;
    if (cp_shifted) rflags |= S2_CP_MRC_REQ_SHIFT_REF;
    if (g_dem_flush_ring_req) {
        rflags |= S2_CP_MRC_REQ_FLUSH_RING;
        g_dem_flush_ring_req = 0u;
    }
    if (!g_ofdm_dem.weights_valid) {
        if (sync_wait || !g_ap_cp_init_build_sent) {
            rflags |= S2_CP_MRC_REQ_BUILD;
            g_ap_cp_init_build_sent = 1u;
        }
    } else if (cp_shifted) {
        rflags |= S2_CP_MRC_REQ_BUILD;
    } else if (any_need_w && !cp_busy) {
        rflags |= S2_CP_MRC_REQ_BUILD;
    } else if (g_cnt >= 2u && s2_fabsf(avg_g - old_gb) > 0.0035f && !cp_busy) {
        rflags |= S2_CP_MRC_REQ_REBAKE;
    }

    if (follow) {
        /* the CP has its request already */
    } else if (g_ap_cp_mrc_on) {
        volatile struct s2_cp_mrc_ctrl *mc = s2_cp_mrc_ctrl_ap();
        /* Wait only for CP's fast GPRE ingest on the prior request (typically already done!) */
        uint32_t spins = 5000000u;
        while (mc->gpre_done_seq != mc->req_seq && --spins) (void)s2_dwc3_poll(&g_usb);

        uint32_t old_w_gen = mc->w_gen;
        mc->req_flags       = rflags;
        mc->req_bank        = gs;
        mc->req_n_syms      = bm->n_syms;
        mc->req_ants        = ants;
        mc->req_sh          = g_ofdm_dem.sh;
        mc->req_track       = g_ofdm_dem.track;
        mc->req_slip_mode   = g_ofdm_dem.slip;
        mc->req_level_mode  = g_ofdm_dem.level;
        mc->req_shift_samps = cp_shift_samps;
        mc->req_clip_mask   = g_ofdm_dem.clip_mask;
        mc->req_freq_khz    = g_ap_csi_freq_khz;
        mc->req_nco_hz      = g_ap_csi_nco_hz;
        mc->req_avg_g       = avg_g;
        mc->req_bake_acc    = DEM_FRAME(bm->ref);
        mc->req_sym_in_end  = g_ofdm_dem.sym_in;
        for (uint32_t f = 0u; f < bm->n_syms; f++) {
            mc->req_sym_idx[f]  = idx_out[f];
            mc->req_use_full[f] = (uint8_t)bm->use_full[f];
            mc->req_pred_ph[f]  = bm->pred_ph[f];
            mc->req_ph[f]       = ph_out[f];
            mc->req_good[f]     = (uint8_t)good_out[f];
            mc->req_c[f]        = c_out[f];
            mc->req_g[f]        = g_out[f];
        }
        for (uint32_t a = 0u; a < S2_DEMOD_MAX_ANTS; a++) {
            mc->req_gain_db[a] = g_ap_csi_gain_db[a];
            mc->req_rms[a]     = g_ap_csi_rms[a];
            mc->req_noise[a]   = g_ofdm_dem.noise[a];
        }
        if (rflags & S2_CP_MRC_REQ_BUILD) {
            for (uint32_t a = 0u; a < ants; a++) {
                for (int i = 0; i < 24; i++) {
                    mc->req_pref_re[a][i] = g_ofdm_dem.pref_re[a][i];
                    mc->req_pref_im[a][i] = g_ofdm_dem.pref_im[a][i];
                }
            }
        }
        cm7_dsb();
        uint32_t seq = mc->req_seq + 1u;
        mc->req_seq = seq;
        cm7_dsb();
        g_ap_cp_req_seq      = seq;
        g_ap_cp_bank_seq[gs] = seq;

        if (sync_wait) {
            /* Cold-start ONLY (sym 0 & sym 4): wait ~240 us for initial CP weights */
            uint32_t ws = 10000000u;
            while (mc->w_gen == old_w_gen && --ws) (void)s2_dwc3_poll(&g_usb);
            s2_cp_mrc_pull_weights();
        }
    } else {
        /* Fallback when CP image is not staged: run identical Viterbi/MRC4 engine inline on AP */
        if (cp_shifted) s2_cp_mrc_engine_shift_ref(&g_ap_mrc_fb, cp_shift_samps);
        if (rflags & S2_CP_MRC_REQ_FLUSH_RING) s2_cp_mrc_engine_flush_ring(&g_ap_mrc_fb);
        uint8_t uf[4], pph[4], gd[4];
        for (uint32_t f = 0u; f < bm->n_syms; f++) {
            uf[f]  = (uint8_t)bm->use_full[f];
            pph[f] = bm->pred_ph[f];
            gd[f]  = (uint8_t)good_out[f];
        }
        s2_cp_mrc_engine_ingest_bank_g(&g_ap_mrc_fb, (const uint8_t *)(uintptr_t)DEM_SRAM_GPRE(gs),
                                       bm->n_syms, idx_out, uf, pph, ph_out, gd, c_out, g_out);
        if (rflags & (S2_CP_MRC_REQ_BUILD | S2_CP_MRC_REQ_REBAKE)) {
            uint32_t next_slot = g_ofdm_dem.weights_valid ? (g_dem_w_slot ^ 1u) : 0u;
            uint32_t w_addr    = DEM_SRAM_W(next_slot);
            uint32_t w_bytes   = (ants == 4u) ? 16384u : 8192u;
            int rebake = ((rflags & S2_CP_MRC_REQ_BUILD) == 0u) ? 1 : 0;
            {
                float fs_f = (float)(g_dsp_nco_fs_hz ? g_dsp_nco_fs_hz : 27000000u);
                float f_dc = (float)g_ap_csi_nco_hz * (1024.0f / fs_f);
                float k_dc = f_dc - 1.0f - (float)g_ap_mrc_fb.sh;
                while (k_dc >=  512.0f) k_dc -= 1024.0f;
                while (k_dc <  -512.0f) k_dc += 1024.0f;
                g_ap_mrc_fb.dc_bin = (g_ap_csi_nco_hz != 0) ? k_dc : 999.0f;
            }
            s2_cp_mrc_engine_build_weights(&g_ap_mrc_fb, rebake, avg_g, g_ofdm_dem.clip_mask,
                                           g_ofdm_dem.noise, g_ofdm_dem.pref_re, g_ofdm_dem.pref_im,
                                           (int16_t *)(uintptr_t)w_addr, (s2_cp_mrc_poll_fn)0, (void *)0);
            cm7_dcache_clean_range(w_addr, w_bytes);
            g_dem_w_slot            = next_slot;
            g_ofdm_dem.g_baked      = g_ap_mrc_fb.g_baked;
            g_dem_bake_acc          = g_dem_acc;
            g_dem_bake_ref          = bm->ref;
#if S2_DEM_DELAY
            g_dem_bake_g            = g_ap_mrc_fb.g_baked;
#endif
            g_dem_w_sc_ratio       *= (g_ap_mrc_fb.last_w_ratio > 0.0f) ? g_ap_mrc_fb.last_w_ratio : 1.0f;
            g_ofdm_dem.w_mean_last  = g_ap_mrc_fb.w_mean_last;
            g_ofdm_dem.w_agree_coh  = g_ap_mrc_fb.agree_coh;
            g_ofdm_dem.w_share0     = g_ap_mrc_fb.share[0];
            g_ofdm_dem.known_mode   = (uint32_t)g_ap_mrc_fb.known_mode;
            g_ap_share_q8           = s2_pack_share_q8(g_ap_mrc_fb.share);
            g_ofdm_dem.weights_valid = 1u;
            g_dem_w_dirty           = 1u;
        }
    }

    uint32_t ta4 = cm7_cycles();
    g_ap_t_cpw += ta4 - ta3;
    *ap_cyc_io += ta4 - ta0;
    return (!DEM_DELAYED && !bm->has_mrc && allow_sync_wait && g_ofdm_dem.weights_valid) ? 1 : 0;
}

/* Cold-start helper: runs MRC_PREP synchronously on Bank `b` (ONLY on very first bank after init/relock!) */
static int s2_demod_finish_bootstrap_bank(volatile struct s2_dsp_rpc_mbox *mb, uint32_t b, uint32_t ants,
                                          const float c_in[4], const int good_in[4],
                                          const uint8_t ph_in[4], const float bp_in[4], const uint32_t idx_in[4],
                                          uint32_t *dsp_cyc_io, uint32_t *ap_cyc_io)
{
    struct s2_dem_bank_meta *bm = &g_dem_bank[b];
    struct s2_dsp_batch_cmd *cmds = (struct s2_dsp_batch_cmd *)(uintptr_t)DEM_SRAM_BATCH;
    struct s2_dsp_mrc_params *mp  = (struct s2_dsp_mrc_params *)(uintptr_t)(DEM_SRAM_BATCH + DEM_BATCH_OFF_MRC);
    uint32_t nc = 0u;
    s2_cp_mrc_pull_weights();
    if (g_dem_w_dirty) {
        uint32_t w_bytes = (ants == 4u) ? 16384u : 8192u;
        dem_batch_push(cmds, &nc, S2_DSP_OP_DDMA_IN, DEM_SRAM_W(g_dem_w_slot), DEM_DMEM_W0, w_bytes, 0u);
        g_dem_w_dirty    = 0u;
        bm->w_sc_ratio   = g_dem_w_sc_ratio;
        g_dem_w_sc_ratio = 1.0f;
        s2_dem_weights_loaded();
    }
    for (uint32_t f = 0u; f < bm->n_syms; f++) {
        uint32_t z_sym = DEM_BANK_Z(b) + (f << 12);
        if (ants == 4u) {
            dem_batch_push(cmds, &nc, S2_DSP_OP_OFDM_MRC4_COMBINE,
                           DEM_DMEM_Y(f, 0u), DEM_DMEM_W0, z_sym, 1024u);
        } else {
            mp[f].y0_dmem = DEM_DMEM_Y(f, 0u);
            mp[f].w0_dmem = DEM_DMEM_W(0u);
            mp[f].y1_dmem = (ants == 2u) ? DEM_DMEM_Y(f, 1u) : DEM_DMEM_Y(f, 0u);
            mp[f].w1_dmem = DEM_DMEM_W(1u);
            mp[f].z_dmem  = z_sym;
            mp[f].n_bins  = 1024u;
            dem_batch_push(cmds, &nc, S2_DSP_OP_OFDM_MRC_COMBINE,
                           DEM_DMEM_BATCH_MRC + f * (uint32_t)sizeof(struct s2_dsp_mrc_params), 0u, 0u, 0u);
        }
        dem_batch_push(cmds, &nc, S2_DSP_OP_OFDM_GATHER,
                       z_sym, DEM_BANK_GPST(b) + f * DEM_GPST_SYM_STRIDE,
                       S2_OFDM_GATHER_POST_N, DEM_DMEM_GTBL_POST);
    }
    dem_batch_push(cmds, &nc, S2_DSP_OP_DDMA_OUT,
                   DEM_BANK_GPST(b), DEM_SRAM_GPST(b), bm->n_syms * DEM_GPST_SYM_STRIDE, 0u);
    cm7_dsb();

    uint32_t td = cm7_cycles();
    int drc = dsp_rpc_usb4(mb, S2_DSP_OP_EXEC_BATCH, DEM_DMEM_BATCH, nc, DEM_SRAM_BATCH, DEM_DMEM_BATCH_SZ);
    *dsp_cyc_io += cm7_cycles() - td;
    if (drc != 0) return drc;

    uint32_t ta = cm7_cycles();
    cm7_dcache_invalidate_range(DEM_SRAM_GPST(b), bm->n_syms * DEM_GPST_SYM_STRIDE);
    if (bm->w_sc_ratio != 1.0f) {
        if (g_ofdm_dem.pow_avg > 1.0f) {
            g_ofdm_dem.pow_avg *= bm->w_sc_ratio * bm->w_sc_ratio;
        }
        bm->w_sc_ratio = 1.0f;
    }
    for (uint32_t f = 0u; f < bm->n_syms; f++) {
        const int16_t *zp = (const int16_t *)(uintptr_t)(DEM_SRAM_GPST(b) + f * DEM_GPST_SYM_STRIDE);
        struct s2_ofdm_sym_pkt *pkt = (struct s2_ofdm_sym_pkt *)(uintptr_t)bm->pkt_axi[f];
        struct s2_ofdm_rot_slice_params *rp = &bm->rot_p[f];
        rp->z_mrc_dmem   = DEM_BANK_Z(b) + (f << 12);
        rp->nib_out_dmem = DEM_BANK_NIB(b) + f * DEM_NIB_SYM_STRIDE;
        rp->scratch_dmem = DEM_DMEM_ROTSCR;
        s2_ofdm_demod_prep_slice(&g_ofdm_dem, zp, g_dem_post_half,
                                 c_in[f], good_in[f], ph_in[f], bp_in[f],
                                 idx_in[f] + g_dem_idx_off, pkt, rp);
    }
    if (g_dem_skip_note) {
        ((struct s2_ofdm_sym_pkt *)(uintptr_t)bm->pkt_axi[0])->flags |= g_dem_skip_note;
        g_dem_skip_note = 0u;
    }
    bm->has_mrc        = 1u;
    bm->need_rot_slice = 1u;
    cm7_dsb();
    *ap_cyc_io += cm7_cycles() - ta;
    return 0;
}

/* Drain pending bank + flush ROT_SLICE so no bank stays in flight; returns drained bank's slip! */
static int32_t s2_demod_drain(volatile struct s2_dsp_rpc_mbox *mb, uint32_t pend_b, uint32_t ants)
{
    float    c_tmp[4], g_tmp[4], bp_tmp[4];
    int      good_tmp[4];
    uint8_t  ph_tmp[4];
    uint32_t idx_tmp[4];
    int32_t  sl_ret   = 0;
    uint32_t dummy_ap = 0u, dummy_dsp = 0u;
    /* Never synchronously wait on CP during drain (avoids 1.8-2.3 ms restart stall that wraps RXDFE ring!) */
    int nb_p = s2_demod_ap_process_bank(pend_b, ants, 0, c_tmp, g_tmp, good_tmp,
                                        ph_tmp, bp_tmp, idx_tmp, &sl_ret, &dummy_ap);
    if (nb_p) {
        (void)s2_demod_finish_bootstrap_bank(mb, pend_b, ants, c_tmp, good_tmp,
                                             ph_tmp, bp_tmp, idx_tmp, &dummy_dsp, &dummy_ap);
    }
    (void)s2_demod_flush_rot_slice(mb, 0u);
    (void)s2_demod_flush_rot_slice(mb, 1u);
    s2_demod_bank_clear(0u);
    s2_demod_bank_clear(1u);
    return sl_ret;
}

static void s2_demod_restart(volatile struct s2_dsp_rpc_mbox *mb, uint32_t pend_b, uint32_t ants, int keep)
{
    (void)s2_demod_drain(mb, pend_b, ants);
    s2_ofdm_demod_relock(&g_ofdm_dem);
    if (!keep) g_dem_gtbls_uploaded = 0u;
    s2_demod_reset_weights_state(ants);
    g_dem_idx_off   = 0u;
    g_dem_skip_note = 0u;
}

static int s2_stream_restart(volatile struct s2_dsp_rpc_mbox *mb, uint32_t pend_b, uint32_t ants,
                             struct s2_keep *kp, struct s2_auto_fe *fe)
{
    int32_t moved = 0;
    int at_limit  = 0;
    if (fe) {
        int32_t lo, hi;
        s2_auto_nco_limits(fe, &lo, &hi);
        moved    = fe->nco_hz - kp->nco_at;
        at_limit = (fe->nco_hz <= lo || fe->nco_hz >= hi);
    }
    const int keep = s2_keep_ok(kp, moved, at_limit);
    if (fe) (void)s2_agc_back(fe);   /* first, so the demodulator starts with the new gain */
    s2_demod_restart(mb, pend_b, ants, keep);
    return keep;
}

/* S2_DEMOD_DC_HOLE: receiver DC bin * 256 where the NCO moved it at the ring's sample rate */
static __attribute__((noinline)) int32_t s2_dc_q8(int32_t nco_hz)
{
    uint32_t fs = 27000000u;
    if (s2_amt_lite_active()) {
        const volatile struct s2_amt_lite_mailbox *amb =
            (const volatile struct s2_amt_lite_mailbox *)(uintptr_t)S2_AMT_LITE_MAILBOX_GLOBAL;
        if (amb->tune.resampler_step > 0x30000000u) fs = 17000000u;
    } else if (S2_REG32(0x71015db8u) == 61440000u && S2_REG32(0x71015dc0u) == 15360000u) {
        const uint32_t hz = S2_REG32(0x71015dbcu);
        if (hz >= 15000000u && hz <= 40000000u) fs = hz;
    }
    if (nco_hz >  2000000) nco_hz =  2000000;
    if (nco_hz < -2000000) nco_hz = -2000000;
    return (nco_hz * 1024) / (int32_t)(fs / 256u);
}

/* Cold-start helper: detect integer `sh`, upload gather tables, and gather already-computed Y0..Y(ants-1) */
static int s2_demod_lock_and_gather_bank(volatile struct s2_dsp_rpc_mbox *mb, uint32_t b, uint32_t ants,
                                         uint32_t *dsp_cyc_io, uint32_t *ap_cyc_io)
{
    struct s2_dem_bank_meta *bm = &g_dem_bank[b];
    uint32_t ta = cm7_cycles();
    const uint32_t lock_ffts = (ants == 4u)
                             ? (((bm->n_syms >= 2u) ? 2u : bm->n_syms) * 4u)
                             : ((ants >= 2u && bm->n_syms <= 4u) ? (bm->n_syms * 2u) : bm->n_syms);
    cm7_dcache_invalidate_range(DEM_SRAM_LOCK_Y0, lock_ffts << 12);
    if (ants == 4u && bm->n_syms > 2u) {
        /* Accumulate all 4 symbols x 4 ants (16 FFTs, +3 dB detect_shift SNR!) across two 32 KiB dumps */
        (void)s2_ofdm_demod_detect_shift_ex(&g_ofdm_dem, (const int16_t *)(uintptr_t)DEM_SRAM_LOCK_Y0,
                                            lock_ffts, 1, 0);
        *ap_cyc_io += cm7_cycles() - ta;
        uint32_t td2 = cm7_cycles();
        struct s2_dsp_batch_cmd *cmds2 = (struct s2_dsp_batch_cmd *)(uintptr_t)DEM_SRAM_BATCH;
        uint32_t nc2 = 0u;
        const uint32_t rem_syms = (bm->n_syms > 4u) ? 2u : (bm->n_syms - 2u);
        for (uint32_t f = 0u; f < rem_syms; f++) {
            for (uint32_t a = 0u; a < 4u; a++) {
                dem_batch_push(cmds2, &nc2, S2_DSP_OP_DDMA_OUT,
                               DEM_DMEM_Y(2u + f, a), DEM_SRAM_LOCK_Y0 + ((f * 4u + a) << 12), 4096u, 0u);
            }
        }
        cm7_dsb();
        int drc2 = dsp_rpc_usb4(mb, S2_DSP_OP_EXEC_BATCH, DEM_DMEM_BATCH, nc2, DEM_SRAM_BATCH, DEM_DMEM_BATCH_SZ);
        *dsp_cyc_io += cm7_cycles() - td2;
        if (drc2 != 0) return drc2;
        ta = cm7_cycles();
        cm7_dcache_invalidate_range(DEM_SRAM_LOCK_Y0, (rem_syms * 4u) << 12);
        (void)s2_ofdm_demod_detect_shift_ex(&g_ofdm_dem, (const int16_t *)(uintptr_t)DEM_SRAM_LOCK_Y0,
                                            rem_syms * 4u, 0, 1);
    } else {
        (void)s2_ofdm_demod_detect_shift(&g_ofdm_dem, (const int16_t *)(uintptr_t)DEM_SRAM_LOCK_Y0, lock_ffts);
    }
    /* Sync newly detected `sh` into CP MRC engine before first bank ingest */
    s2_cp_mrc_send_reset(ants);
    *ap_cyc_io += cm7_cycles() - ta;

    uint32_t td = cm7_cycles();
    int drc = s2_demod_upload_gather_tables(mb);
    if (drc != 0) { *dsp_cyc_io += cm7_cycles() - td; return drc; }

    struct s2_dsp_batch_cmd *cmds = (struct s2_dsp_batch_cmd *)(uintptr_t)DEM_SRAM_BATCH;
    uint32_t nc = 0u;
    const uint32_t gpre_stride = s2_dem_gpre_sym_stride(ants);
    for (uint32_t f = 0u; f < bm->n_syms; f++) {
        bm->use_full[f] = 1;
        bm->pred_ph[f]  = 0u;
        uint32_t gdst = DEM_BANK_GPRE(b) + f * gpre_stride;
        for (uint32_t a = 0u; a < ants; a++) {
            dem_batch_push(cmds, &nc, S2_DSP_OP_OFDM_GATHER,
                           DEM_Y(b, f, a), gdst + a * DEM_GPRE_ANT_OFF,
                           S2_OFDM_GATHER_PRE_FULL_N, DEM_DMEM_GTBL_FULL);
        }
    }
    dem_batch_push(cmds, &nc, S2_DSP_OP_DDMA_OUT,
                   DEM_BANK_GPRE(b), DEM_SRAM_GPRE(bm->gpre_slot), bm->n_syms * gpre_stride, 0u);
    cm7_dsb();
    drc = dsp_rpc_usb4(mb, S2_DSP_OP_EXEC_BATCH, DEM_DMEM_BATCH, nc, DEM_SRAM_BATCH, DEM_DMEM_BATCH_SZ);
    *dsp_cyc_io += cm7_cycles() - td;
    return drc;
}

static inline volatile struct s2_cp_mailbox *cp_mbox(void)
{
    return (volatile struct s2_cp_mailbox *)(uintptr_t)S2_CP_MAILBOX_GLOBAL;
}

static int cp_mbox_call(uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3,
                        uint32_t *st, uint32_t *v0, uint32_t *v1, uint32_t *v2, uint32_t *v3)
{
    volatile struct s2_cp_mailbox *mb = cp_mbox();
    if (mb->magic != S2_CP_MAILBOX_MAGIC) {
        if (st) *st = 0xe00000f0u;
        return -1;
    }
    uint32_t seq = g_cp_seq++;
    mb->cmd_op   = op;
    mb->cmd_arg0 = a0;
    mb->cmd_arg1 = a1;
    mb->cmd_arg2 = a2;
    mb->cmd_arg3 = a3;
    cm7_dsb();
    mb->cmd_seq  = seq;
    cm7_dsb();

    /* Keep polling DWC3 events while waiting on CP so USB3 link stays responsive */
    uint32_t spins = 30000000u;
    while (mb->rsp_seq != seq && --spins) {
        (void)s2_dwc3_poll(&g_usb);
    }
    if (mb->rsp_seq != seq) {
        if (st) *st = 0xe00000f1u;
        return -2;
    }
    if (st) *st = mb->rsp_status;
    if (v0) *v0 = mb->rsp_val0;
    if (v1) *v1 = mb->rsp_val1;
    if (v2) *v2 = mb->rsp_val2;
    if (v3) *v3 = mb->rsp_val3;
    return 0;
}

static void amt_lite_mbox_call(const struct s2_usb_cmd *cmd, struct s2_usb_rsp *rsp)
{
    volatile struct s2_amt_lite_mailbox *mb =
        (volatile struct s2_amt_lite_mailbox *)(uintptr_t)S2_AMT_LITE_MAILBOX_GLOBAL;
    rsp->v3 = UINT32_MAX;
    if (mb->magic != S2_AMT_LITE_MAGIC || mb->version != S2_AMT_LITE_VERSION ||
        mb->state == S2_AMT_LITE_FAULT) {
        rsp->status = S2_AMT_LITE_UNAVAILABLE;
        return;
    }
    uint32_t seq = mb->req_seq;
    if (seq != mb->rsp_seq) {
        rsp->status = S2_AMT_LITE_BUSY;
        return;
    }
    seq++;
    if (seq == 0u) seq = 1u;
    mb->req_op = cmd->a0;
    mb->req_args[0] = cmd->a1;
    mb->req_args[1] = cmd->a2;
    mb->req_args[2] = cmd->a3;
    cm7_dmb();
    mb->req_seq = seq;
    cm7_dsb();

    uint32_t spins = 30000000u;
    while (mb->rsp_seq != seq && mb->state != S2_AMT_LITE_FAULT && --spins) {
        (void)s2_dwc3_poll(&g_usb);
    }
    if (mb->rsp_seq != seq) {
        rsp->status = mb->state == S2_AMT_LITE_FAULT ? S2_AMT_LITE_UNAVAILABLE : S2_AMT_LITE_TIMEOUT;
        return;
    }
    cm7_dmb();
    rsp->status = mb->rsp_status;
    rsp->v0 = mb->state;
    rsp->v1 = mb->tune.lo_khz;
    rsp->v2 = mb->tune.nco_step;
    rsp->v3 = mb->calibration_valid ? mb->rc_code : UINT32_MAX;
    if (rsp->status == S2_AMT_LITE_OK && mb->tune.lo_khz > 0u) {
        g_ap_csi_freq_khz = mb->tune.lo_khz;
    }
}

/* Synchronous zero-copy bulk IN transfer on EP1 IN (0x81) from AXI address `addr`. */
static int usb_send_sync(uint32_t axi_addr, uint32_t len)
{
    uint32_t off = 0u;
    while (off < len) {
        uint32_t chunk = len - off;
        if (chunk > 0x00040000u) chunk = 0x00040000u; /* 256 KiB per DWC3 burst */
        if (s2_dwc3_bulk_tx_start(&g_usb, axi_addr + off, chunk) != 0) return -1;
        uint32_t spins = 40000000u;
        while (g_usb.ep1_in_busy && g_usb.configured && --spins) {
            (void)s2_dwc3_poll(&g_usb);
        }
        if (g_usb.ep1_in_busy || !g_usb.configured) return -2;
        off += chunk;
    }
    return 0;
}

static void send_rsp(const struct s2_usb_rsp *rsp)
{
    volatile uint8_t *dst = g_usb.dma->bulk_tx_buf;
    const uint8_t *src = (const uint8_t *)rsp;
    for (uint32_t i = 0u; i < sizeof(*rsp); i++) dst[i] = src[i];
    cm7_dsb();
    (void)usb_send_sync((uint32_t)(uintptr_t)dst, (uint32_t)sizeof(*rsp));
}

static int mem_range_valid(uint32_t addr, uint32_t len, int is_write)
{
    if (len < 4u || len > 0x00040000u || (addr & 3u) != 0u || (len & 3u) != 0u) return 0;
    uint32_t end = addr + len;
    if (end < addr) return 0;
    if (s2_addr_is_tx_forbidden(addr) || s2_addr_is_tx_forbidden(end - 1u)) return 0;
    /* DSP DMEM (512 KiB) */
    if (addr >= S2_DSP_MEM_GLOBAL && end <= S2_DSP_MEM_GLOBAL + S2_DSP_MEM_SIZE) return 1;
    /* CP DTCM (read-only: allows host to read s2_cp_mrc_ctrl @ 0x70200100 & s2_csi_snap @ 0x70201000!) */
    if (!is_write && addr >= S2_CP_DTCM_GLOBAL && end <= S2_CP_DTCM_GLOBAL + 0x0006e000u) return 1;
    /* SHARERAM: writes restricted to staging/ring tail [0x73200000..0x73400000], reads full 4 MiB */
    uint32_t sram_lo = is_write ? 0x73200000u : S2_SHARERAM_BASE;
    if (addr >= sram_lo && end <= S2_SHARERAM_BASE + S2_SHARERAM_SIZE) return 1;
    return 0;
}

static int usb_recv_sync(uint32_t axi_addr, uint32_t len)
{
    uint32_t got = 0u;
    while (got < len) {
        uint32_t rem = len - got;
        uint32_t chunk = (rem > 16384u) ? 16384u : rem;
        if (s2_dwc3_bulk_rx_start(&g_usb, axi_addr + got, chunk) != 0) return -1;
        uint32_t spins = 40000000u;
        while (g_usb.ep1_out_busy && g_usb.configured && --spins) {
            (void)s2_dwc3_poll(&g_usb);
        }
        if (g_usb.ep1_out_busy || !g_usb.configured || !g_usb.ep1_out_done) return -2;
        g_usb.ep1_out_done = 0u;
        uint32_t n = g_usb.ep1_out_len;
        if (n == 0u) return -3;
        got += (n > rem) ? rem : n;
    }
    cm7_dsb();
    return 0;
}

static void handle_usb_cmd(const struct s2_usb_cmd *c)
{
    struct s2_usb_rsp rsp;
    rsp.magic     = S2_USB_PROTO_MAGIC;
    rsp.op        = c->op;
    rsp.status    = 0u;
    rsp.v0        = 0u;
    rsp.v1        = 0u;
    rsp.v2        = 0u;
    rsp.v3        = 0u;
    rsp.extra_len = 0u;

    if (c->magic != S2_USB_PROTO_MAGIC) {
        rsp.status = 0xe0000001u;
        send_rsp(&rsp);
        return;
    }

    switch (c->op) {
    case S2_USB_OP_PING: {
        volatile struct s2_cp_mailbox *mb = cp_mbox();
        rsp.v0 = S2_REG32(CM7_SCB_CPUID);
        rsp.v1 = g_usb.gsnpsid;
        rsp.v2 = (g_usb.speed << 16) | ((mb->magic == S2_CP_MAILBOX_MAGIC) ? mb->ipc_ready : 0u);
        rsp.v3 = (mb->magic == S2_CP_MAILBOX_MAGIC) ? mb->heartbeat : 0u;
        send_rsp(&rsp);
        break;
    }

    case S2_USB_OP_BENCH_TX: {
        uint32_t total = c->a0 ? c->a0 : (8u * 1024u * 1024u);
        if (total > 32u * 1024u * 1024u) total = 32u * 1024u * 1024u;
        total &= ~1023u;
        if (total < 4096u) total = 4096u;

        /* Seed 256 KiB SHARERAM source block with deterministic pattern */
        uint32_t blk = 0x40000u;
        S2_REG32(S2_IQ_RING_SAFE_BASE + 0u) = 0x53325533u;
        S2_REG32(S2_IQ_RING_SAFE_BASE + 4u) = total;
        S2_REG32(S2_IQ_RING_SAFE_BASE + blk - 4u) = 0xa5a55a5au;
        cm7_dsb();

        rsp.v0        = S2_IQ_RING_SAFE_BASE;
        rsp.v1        = g_usb.speed;
        rsp.extra_len = total;
        send_rsp(&rsp);

        uint32_t rem = total;
        while (rem > 0u) {
            uint32_t chunk = (rem > blk) ? blk : rem;
            if (usb_send_sync(S2_IQ_RING_SAFE_BASE, chunk) != 0) break;
            rem -= chunk;
        }
        break;
    }

    case S2_USB_OP_CP_KICK: {
        volatile struct s2_cp_mailbox *mb = cp_mbox();
        if (mb->magic != S2_CP_MAILBOX_MAGIC) {
            s2_kick_cp_from_reset();
            for (uint32_t w = 0u; w < 50u && mb->magic != S2_CP_MAILBOX_MAGIC; w++) {
                (void)s2_dwc3_poll(&g_usb);
                cm7_delay_cycles(400000u);
            }
        }
        rsp.v0 = mb->magic;
        rsp.v1 = mb->ipc_ready;
        rsp.v2 = mb->heartbeat;
        rsp.status = (mb->magic == S2_CP_MAILBOX_MAGIC) ? 0u : 0xe00000f2u;
        send_rsp(&rsp);
        break;
    }

    case S2_USB_OP_AMT_MODE:
        (void)cp_mbox_call(S2_CP_CMD_AMT_MODE, c->a0, 0u, 0u, 0u,
                           &rsp.status, &rsp.v0, &rsp.v1, &rsp.v2, &rsp.v3);
        send_rsp(&rsp);
        break;

    case S2_USB_OP_AMT_TUNE:
        (void)cp_mbox_call(S2_CP_CMD_AMT_RX_TUNE, c->a0, c->a1, c->a2, c->a3,
                           &rsp.status, &rsp.v0, &rsp.v1, &rsp.v2, &rsp.v3);
        if (rsp.status == 0u) {
            g_ap_csi_freq_khz = 5470000u + c->a0 * 1000u;
        }
        send_rsp(&rsp);
        break;

    case S2_USB_OP_AMT_LITE:
        amt_lite_mbox_call(c, &rsp);
        send_rsp(&rsp);
        break;

    case S2_USB_OP_SET_GAIN:
        if (s2_amt_lite_active()) {
            int rc = s2_amt_lite_rpc_fast(S2_AMT_LITE_SET_GAIN, c->a0, c->a1, c->a1);
            rsp.status = (rc == 0) ? 0u : 0xe0000142u;
            rsp.v0     = c->a0;
            rsp.v1     = c->a1;
        } else {
            (void)cp_mbox_call(S2_CP_CMD_SET_GAIN, c->a0, c->a1, 0u, 0u,
                               &rsp.status, &rsp.v0, &rsp.v1, &rsp.v2, &rsp.v3);
        }
        send_rsp(&rsp);
        break;

    case S2_USB_OP_IQ_CAPTURE: {
        uint32_t ant_mask = (c->a0 & 0x0fu) ? (c->a0 & 0x0fu) : 0x04u;
        uint32_t tap      = (c->a1 == 0u) ? 0u : 1u;
        uint32_t nbytes   = c->a2 ? (c->a2 & ~0xfffu) : 0x40000u;
        if (nbytes < 0x10000u) nbytes = 0x10000u;
        if (nbytes > 0x100000u) nbytes = 0x100000u;

        if (s2_amt_lite_active()) {
            s2_rxdfe_arm_ring(S2_IQ_RING_SAFE_BASE, nbytes, ant_mask, tap);
            uint32_t t0 = cm7_cycles();
            uint32_t wr0 = 0u, wr_last = 0u;
            uint32_t wraps = 0u;
            while ((uint32_t)(cm7_cycles() - t0) < 250u * 416000u) {
                (void)s2_dwc3_poll(&g_usb);
                uint32_t cur = s2_rxdfe_write_ptr();
                if (cur >= S2_IQ_RING_SAFE_BASE && cur < S2_IQ_RING_SAFE_BASE + nbytes) {
                    if (wr0 == 0u) wr0 = cur;
                    else if (cur < wr_last) { wraps++; if (wraps >= 1u) break; }
                    wr_last = cur;
                }
            }
            s2_rxdfe_stop();
            rsp.status = (wraps >= 1u) ? 0u : 0xe0000008u;
            rsp.v0 = wr0;
            rsp.v1 = wr_last;
            rsp.v2 = nbytes;
            rsp.v3 = wraps;
        } else {
            (void)cp_mbox_call(S2_CP_CMD_RXDFE_CAP, ant_mask, tap, nbytes, c->a3,
                               &rsp.status, &rsp.v0, &rsp.v1, &rsp.v2, &rsp.v3);
        }
        if (rsp.status == 0u) {
            rsp.extra_len = nbytes;
            send_rsp(&rsp);
            /* Zero-copy USB 3.0 DMA straight from SHARERAM 0x73280000! */
            (void)usb_send_sync(S2_IQ_RING_SAFE_BASE, nbytes);
        } else {
            send_rsp(&rsp);
        }
        break;
    }

    case S2_USB_OP_READ32:
        if ((c->a0 & 3u) != 0u || s2_addr_is_tx_forbidden(c->a0)) {
            rsp.status = 0xe0000005u;
        } else {
            rsp.v0 = S2_REG32(c->a0);
            rsp.v1 = c->a0;
        }
        send_rsp(&rsp);
        break;

    case S2_USB_OP_SET_RX_FILTER:
        (void)cp_mbox_call(S2_CP_CMD_SET_RX_FILTER, c->a0, c->a1, 0u, 0u,
                           &rsp.status, &rsp.v0, &rsp.v1, &rsp.v2, &rsp.v3);
        send_rsp(&rsp);
        break;

    case S2_USB_OP_DSP_BOOT: {
        /* Host uploads assets/dsp_boot.bin -> 0x73340000 and assets/dsp_rpc.bin -> 0x73350000 via MEM_WRITE */
        uint32_t boot_cyc = 0u;
        int rc = s2_dsp_rpc_boot((const uint8_t *)0, 0u, (const uint8_t *)0, 0u, &boot_cyc);
        rsp.status = (rc == 0) ? 0u : 0xe0000100u;
        rsp.v0     = s2_dsp_rpc_mbox()->magic;
        rsp.v1     = boot_cyc;
        rsp.v2     = S2_REG32(0x61001400u);
        rsp.v3     = S2_REG32(S2_PMU_DSP_PLL_CTRL);
        send_rsp(&rsp);
        break;
    }

    case S2_USB_OP_DSP_CALL: {
        uint32_t exec_cyc = 0u;
        uint32_t dsp_a1   = c->a1;
        uint32_t dsp_a2   = c->a2;
        uint32_t dsp_a3   = c->a3;
        uint32_t dsp_a4   = 0u;
        if (c->a0 == S2_DSP_OP_CP_PROD) {
            dsp_a4 = c->a1 + 4096u;
        } else if (c->a0 == S2_DSP_OP_DEINT_2ANT || c->a0 == S2_DSP_OP_OFDM_GATHER) {
            dsp_a4 = c->a2 + (c->a3 << 2);
        } else if (c->a0 == S2_DSP_OP_OFDM_FFT1024_2ANT) {
            dsp_a4 = c->a3 + 4096u;
        } else if (c->a0 == S2_DSP_OP_OFDM_UNPACK_4ANT) {
            dsp_a3 = c->a2 + 0x2000u; /* out13 = out02 + 8 KiB */
            dsp_a4 = c->a3;           /* shift (0..8) */
        } else if (c->a0 == S2_DSP_OP_OFDM_MRC4_COMBINE) {
            dsp_a4 = 1024u;
        }
        int rc = s2_dsp_rpc_call(c->a0, dsp_a1, dsp_a2, dsp_a3, dsp_a4, 0u, &exec_cyc);
        rsp.status = (rc == 0) ? 0u : (0xe0000110u | (uint32_t)(-rc));
        rsp.v0     = exec_cyc;
        rsp.v1     = s2_dsp_rpc_mbox()->status;
        rsp.v2     = s2_dsp_rpc_mbox()->magic;
        rsp.v3     = s2_dsp_rpc_mbox()->a4; /* scalar d0 return value saved by DSP dispatcher */
        send_rsp(&rsp);
        break;
    }

    case S2_USB_OP_DSP_HALT:
        s2_dsp_halt();
        rsp.v0 = S2_REG32(S2_DSP_STALL_REG);
        send_rsp(&rsp);
        break;

    case S2_USB_OP_MEM_WRITE: {
        uint32_t dst_addr = c->a0;
        uint32_t len      = c->a1;
        if (!mem_range_valid(dst_addr, len, 1)) {
            rsp.status = 0xe0000005u;
            send_rsp(&rsp);
            break;
        }
        /* Stage 1: ACK ready for bulk OUT payload */
        rsp.v0 = dst_addr;
        rsp.v1 = len;
        send_rsp(&rsp);

        /* Stage 2: Receive bulk OUT into DMA-visible scratch SRAM (0x61180000) and copy to target */
        int rc = usb_recv_sync(S2_SDK_SCRATCH_SRAM, len);
        if (rc == 0) {
            volatile const uint32_t *src = (volatile const uint32_t *)(uintptr_t)S2_SDK_SCRATCH_SRAM;
            volatile uint32_t *dst       = (volatile uint32_t *)(uintptr_t)dst_addr;
            for (uint32_t i = 0u; i < (len >> 2); i++) {
                dst[i] = src[i];
            }
            if (dst_addr < 0x73320000u && (dst_addr + len) > 0x73310000u) {
                cm7_dcache_clean_range(dst_addr, len);
            }
            cm7_dsb();
            rsp.status = 0u;
            rsp.v0     = len;
            rsp.v1     = dst_addr;
        } else {
            rsp.status = 0xe0000120u | (uint32_t)(-rc);
            rsp.v0     = 0u;
            rsp.v1     = dst_addr;
        }
        send_rsp(&rsp);
        break;
    }

    case S2_USB_OP_MEM_READ: {
        uint32_t src_addr = c->a0;
        uint32_t len      = c->a1;
        if (!mem_range_valid(src_addr, len, 0)) {
            rsp.status = 0xe0000005u;
            send_rsp(&rsp);
            break;
        }
        if (src_addr < 0x73320000u && (src_addr + len) > 0x73310000u) {
            cm7_dcache_invalidate_range(src_addr, len);
        }
        volatile const uint32_t *src = (volatile const uint32_t *)(uintptr_t)src_addr;
        volatile uint32_t *dst       = (volatile uint32_t *)(uintptr_t)S2_SDK_SCRATCH_SRAM;
        for (uint32_t i = 0u; i < (len >> 2); i++) {
            dst[i] = src[i];
        }
        cm7_dsb();
        rsp.v0        = src_addr;
        rsp.v1        = len;
        rsp.extra_len = len;
        send_rsp(&rsp);
        (void)usb_send_sync(S2_SDK_SCRATCH_SRAM, len);
        break;
    }

    case S2_USB_OP_AFE_PLL_WRITE: {
        uint32_t off    = c->a0;
        uint32_t val    = c->a1;
        uint32_t relock = c->a2;
        /* Strictly bound writes to AFE_PLL register bank 0x48058100..0x4805817c;
         * never allow disabling 0x104 (1-bit PLL master enable) which kills USB/clocks. */
        if ((off & 3u) != 0u || off < 0x100u || off > 0x17cu || (off == 0x104u && val != 1u)) {
            rsp.status = 0xe0000005u;
            send_rsp(&rsp);
            break;
        }
        uint32_t lock_us = 0u;
        if (relock) {
            S2_REG32(S2_AFE_BASE + 0x100u) = 0u;
            cm7_dsb();
            uint32_t d0 = cm7_cycles();
            while ((cm7_cycles() - d0) < 10u * 416u) {}
        }
        S2_REG32(S2_AFE_BASE + off) = val;
        cm7_dsb();
        if (relock) {
            uint32_t d1 = cm7_cycles();
            while ((cm7_cycles() - d1) < 10u * 416u) {}
            uint32_t t0 = cm7_cycles();
            S2_REG32(S2_AFE_BASE + 0x100u) = 1u;
            cm7_dsb();
            uint32_t locked = 0u;
            while ((cm7_cycles() - t0) < 20000u * 416u) {
                if ((S2_REG32(S2_AFE_BASE + 0x180u) & 1u) != 0u) {
                    locked = 1u;
                    break;
                }
            }
            lock_us = (cm7_cycles() - t0) / 416u;
            if (!locked) rsp.status = 0xe0000130u;
        } else {
            uint32_t d2 = cm7_cycles();
            while ((cm7_cycles() - d2) < 20u * 416u) {}
        }
        rsp.v0 = S2_REG32(S2_AFE_BASE + 0x180u);
        rsp.v1 = lock_us;
        rsp.v2 = S2_REG32(S2_AFE_BASE + off);
        rsp.v3 = S2_REG32(S2_PMU_BB_PLL_CTRL);
        send_rsp(&rsp);
        break;
    }

    case S2_USB_OP_RXDFE_RESAMP_WRITE: {
        uint32_t fs_hz = (c->a0 == 0u) ? 30720000u : c->a0;
        /* Signature-verify adjacent fixed L1C ITCM literals around 0x71015dbc (Goggles 3):
         *   0x71015db8 = 61440000 (bw=4), 0x71015dbc = 30720000 (bw=5), 0x71015dc0 = 15360000 (bw=6) */
        if (S2_REG32(0x71015db8u) != 61440000u || S2_REG32(0x71015dc0u) != 15360000u) {
            rsp.status = 0xe0000140u;
            send_rsp(&rsp);
            break;
        }
        if (fs_hz < 15000000u || fs_hz > 40000000u) {
            rsp.status = 0xe0000005u;
            send_rsp(&rsp);
            break;
        }
        S2_REG32(0x71015dbcu) = fs_hz;
        cm7_dsb();
        rsp.v0 = S2_REG32(0x71015dbcu);
        rsp.v1 = S2_REG32(0x71211600u); /* ANT2 desc slot 0 +0x80 (RXDFE_STEP) */
        rsp.v2 = S2_REG32(0x71211598u); /* ANT2 desc slot 0 +0x18 (RXDFE_CTL) */
        rsp.v3 = S2_REG32(0x7121160cu); /* ANT2 desc slot 0 +0x8c */
        send_rsp(&rsp);
        break;
    }

    case S2_USB_OP_IQ_STREAM: {
        /* a2 == 0 queries telemetry from the most recent completed stream (clean OUT->IN RPC!) */
        if (c->a2 == 0u) {
            rsp.status = g_stream_status;
            rsp.v0     = g_stream_chunks;
            rsp.v1     = g_stream_us;
            rsp.v2     = g_stream_overruns;
            rsp.v3     = ((g_stream_agc_updates & 0xffffu) << 16) | (g_stream_max_tx_us & 0xffffu);
            send_rsp(&rsp);
            break;
        }
        uint32_t ant_mask   = (c->a0 & 0x0fu) ? (c->a0 & 0x0fu) : 0x04u;
        uint32_t tap        = (c->a1 == 0u) ? 0u : 1u;
        uint32_t num_chunks = c->a2;
        if (num_chunks > 20000u) num_chunks = 20000u;

        const uint32_t ring_base = S2_IQ_RING_SAFE_BASE; /* 0x73280000 */
        const uint32_t ring_len  = 0x00100000u;          /* exact 1 MiB (fits inside 1,248 KiB safe window) */
        const uint32_t half      = ring_len >> 1;        /* exact 512 KiB (0x80000) per ping-pong half */
        const uint32_t mid_addr  = ring_base + half;

        s2_rxdfe_arm_ring(ring_base, ring_len, ant_mask, tap);

        /* Wait up to 200 ms for RXDFE DMA write pointer to move inside ring */
        uint32_t wr0 = 0u, wr1 = 0u;
        uint32_t t_arm = cm7_cycles();
        while ((uint32_t)(cm7_cycles() - t_arm) < 200u * 416000u) {
            (void)s2_dwc3_poll(&g_usb);
            uint32_t cur = s2_rxdfe_write_ptr();
            if (cur >= ring_base && cur < ring_base + ring_len) {
                if (wr0 == 0u) wr0 = cur;
                else if (cur != wr0) { wr1 = cur; break; }
            }
        }
        if (wr1 == 0u) {
            s2_rxdfe_stop();
            rsp.status = 0xe0000008u;
            rsp.v0 = wr0;
            rsp.v1 = s2_rxdfe_write_ptr();
            send_rsp(&rsp);
            break;
        }

        /* Stage 1: Send stream-start ACK so host launches continuous async URB pipeline */
        rsp.status = 0u;
        rsp.v0     = num_chunks;
        rsp.v1     = half;
        rsp.v2     = wr1;
        rsp.v3     = (tap << 8) | ant_mask;
        send_rsp(&rsp);

        /* Stage 2: Double-buffered zero-copy SHARERAM -> USB 3.0 ping-pong loop
         * with full-duplex non-blocking EP1 OUT mid-stream RFIC AGC gain control */
        struct midstream_agc agc;
        midstream_ctl_init(&agc);
        uint32_t next_half   = (s2_rxdfe_write_ptr() >= mid_addr) ? 1u : 0u;
        uint32_t sent_chunks = 0u;
        uint32_t overruns    = 0u;
        uint32_t max_tx_us   = 0u;
        uint32_t total_us    = 0u;
        uint32_t rem_cyc     = 0u;
        uint32_t prev_cyc    = cm7_cycles();
        int      stream_err  = 0;

        for (uint32_t k = 0u; k < num_chunks; k++) {
            /* Wait for RXDFE DMA to finish filling `next_half` and cross into the other half */
            uint32_t t_wait = cm7_cycles();
            int timed_out = 1;
            while ((uint32_t)(cm7_cycles() - t_wait) < 100u * 416000u) {
                (void)s2_dwc3_poll(&g_usb);
                midstream_ctl_poll(&agc);
                if (!g_usb.configured) { stream_err = -10; break; }
                if (agc.stop_req) { timed_out = 0; break; }
                uint32_t cur_half = (s2_rxdfe_write_ptr() >= mid_addr) ? 1u : 0u;
                if (cur_half != next_half) {
                    timed_out = 0;
                    break;
                }
            }
            if (agc.stop_req) break;
            if (stream_err != 0 || timed_out) {
                if (stream_err == 0) stream_err = -11;
                break;
            }

            uint32_t now_cyc = cm7_cycles();
            if (k == 0u) {
                prev_cyc = now_cyc;
            } else {
                uint32_t dt = (uint32_t)(now_cyc - prev_cyc) + rem_cyc;
                total_us += dt / 416u;
                rem_cyc   = dt % 416u;
                prev_cyc  = now_cyc;
            }

            uint32_t tx_addr = (next_half == 0u) ? ring_base : mid_addr;
            uint32_t t_tx0   = cm7_cycles();
            int rc = usb_send_sync(tx_addr, half);
            midstream_ctl_poll(&agc);
            uint32_t tx_us = (uint32_t)(cm7_cycles() - t_tx0) / 416u;
            if (tx_us > max_tx_us) max_tx_us = tx_us;
            if (rc != 0) {
                stream_err = rc;
                break;
            }

            /* Overrun check: if RXDFE already wrapped back into `next_half` during TX, count it */
            uint32_t after_half = (s2_rxdfe_write_ptr() >= mid_addr) ? 1u : 0u;
            if (after_half == next_half) {
                overruns++;
            }

            sent_chunks++;
            next_half ^= 1u;
            if (agc.stop_req) break;
        }
        uint32_t agc_shots = midstream_ctl_finish(&agc);
        uint32_t end_dt = (uint32_t)(cm7_cycles() - prev_cyc) + rem_cyc;
        total_us += end_dt / 416u;
        s2_rxdfe_stop();

        /* Save stream telemetry for host's follow-up query (a2 == 0) — zero unsolicited IN packets!
         * Pack agc_updates (bits 16..23) and hardware one-shot fires (bits 24..31) in v3 high half. */
        g_stream_status      = (stream_err == 0) ? 0u : (0xe0000150u | (uint32_t)(-stream_err));
        g_stream_chunks      = sent_chunks;
        g_stream_us          = total_us;
        g_stream_overruns    = overruns;
        g_stream_max_tx_us   = max_tx_us;
        g_stream_agc_updates = ((agc_shots & 0xffu) << 8) | (agc.updates & 0xffu);
        break;
    }

    case S2_USB_OP_FFT_STREAM: {
        /* a2 == 0 queries telemetry from the most recent completed FFT stream */
        if (c->a2 == 0u) {
            rsp.status = g_fft_status;
            rsp.v0     = g_fft_chunks;
            rsp.v1     = g_fft_us;
            rsp.v2     = ((g_fft_overruns & 0xffffu) << 16) | (g_fft_max_proc_us & 0xffffu);
            rsp.v3     = ((g_fft_avg_copy_us & 0xffffu) << 16) | (g_fft_avg_dsp_us & 0xffffu);
            send_rsp(&rsp);
            break;
        }
        volatile struct s2_dsp_rpc_mbox *mb = s2_dsp_rpc_mbox();
        if (mb->magic != S2_DSP_RPC_MAGIC || mb->cmd_op != 0u) {
            rsp.status = 0xe0000160u;
            rsp.v0     = mb->magic;
            rsp.v1     = mb->cmd_op;
            send_rsp(&rsp);
            break;
        }

        uint32_t ant_mask     = (c->a0 & 0x0fu) ? (c->a0 & 0x0fu) : 0x04u;
        uint32_t ant_word_off = (c->a0 & 0x10u) ? 1u : 0u; /* 0=W0 (ANT2), 1=W1 (ANT3) */
        uint32_t do_cmul      = (c->a0 & S2_FFT_FLAG_CMUL)    ? 1u : 0u;
        uint32_t do_shl3      = (c->a0 & S2_FFT_FLAG_SHL3)    ? 1u : 0u;
        uint32_t do_auto_fe   = (c->a0 & S2_FFT_FLAG_AUTO_FE) ? 1u : 0u;
        uint32_t tap          = (c->a1 == 0u) ? 0u : 1u;
        uint32_t num_chunks   = c->a2;
        uint32_t stride       = (c->a3 & 0xffffu) ? (c->a3 & 0xffffu) : 1024u;
        uint32_t cp_skip      = (c->a3 >> 16) & 0xffu;
        if (num_chunks > 20000u) num_chunks = 20000u;
        if (stride < 1024u || stride > 1152u || (stride & 3u) != 0u || cp_skip + 1024u > stride) {
            rsp.status = 0xe0000005u;
            send_rsp(&rsp);
            break;
        }

        /* Collision-free 3-stage ZERO-AP-COPY hardware pipeline layout:
         *   RXDFE IQ ring:  0x73280000..0x73300000 (512 KiB = 65,536 complex samples, circular cursor)
         *   FFT TX buffers: 0x73300000..0x73340000 (256 KiB = 2 x 128 KiB ping-pong, below sec 44 @ 0x73340000)
         *   DSP DMEM:       IN=0x30000 (32K), SCR=0x38000 (4K), EQW=0x3c000 (4K), RAW=0x40000 (72K), OUT=0x54000 (32K) */
        const uint32_t rx_ring_base = S2_IQ_RING_SAFE_BASE;  /* 0x73280000 */
        const uint32_t rx_ring_len  = 0x00080000u;           /* 512 KiB = 65,536 samples */
        const uint32_t ring_samps   = 65536u;
        const uint32_t ring_mask    = ring_samps - 1u;
        const uint32_t tx_buf[2]    = { 0x73300000u, 0x73320000u };
        const uint32_t tx_chunk_sz  = 0x00020000u;           /* 128 KiB = 32 x 4096 B FFT frames */
        const uint32_t dmem_in      = 0x00030000u;           /* 32 KiB = 8 x 4096 B */
        const uint32_t dmem_scr     = 0x00038000u;           /*  4 KiB */
        const uint32_t dmem_eqw     = 0x0003c000u;           /*  4 KiB */
        const uint32_t dmem_raw     = 0x00040000u;           /* up to 72 KiB = 8 * 1152 * 8 B */
        const uint32_t dmem_out     = 0x00054000u;           /* 32 KiB = 8 x 4096 B FFT bins */
        const uint32_t batch_samps  = 8u * stride;           /* 8192 (T=1024) or 8448 (T=1056) */

        /* If chained OP_CMUL_CONJ requested, initialize unity Q15 weight (+32767, 0) at dmem_eqw */
        if (do_cmul) {
            uint32_t *eq = (uint32_t *)(uintptr_t)(S2_DSP_MEM_GLOBAL + dmem_eqw);
            for (uint32_t i = 0u; i < 1024u; i++) eq[i] = 0x00007fffu; /* (I=+32767, Q=0) -> conj(1)*X = X */
            cm7_dsb();
        }

        s2_rxdfe_arm_ring(rx_ring_base, rx_ring_len, ant_mask, tap);

        uint32_t wr0 = 0u, wr1 = 0u;
        uint32_t t_arm = cm7_cycles();
        while ((uint32_t)(cm7_cycles() - t_arm) < 200u * 416000u) {
            (void)s2_dwc3_poll(&g_usb);
            uint32_t cur = s2_rxdfe_write_ptr();
            if (cur >= rx_ring_base && cur < rx_ring_base + rx_ring_len) {
                if (wr0 == 0u) wr0 = cur;
                else if (cur != wr0) { wr1 = cur; break; }
            }
        }
        if (wr1 == 0u) {
            s2_rxdfe_stop();
            rsp.status = 0xe0000008u;
            rsp.v0 = wr0;
            rsp.v1 = s2_rxdfe_write_ptr();
            send_rsp(&rsp);
            break;
        }

        /* Stage 1: ACK stream start so host arms continuous async USB 3.0 URB pipeline */
        rsp.status = 0u;
        rsp.v0     = num_chunks;
        rsp.v1     = tx_chunk_sz; /* 128 KiB per chunk (32 x 1024-pt FFT frames) */
        rsp.v2     = wr1;
        rsp.v3     = (stride << 16) | (do_cmul << 12) | (tap << 8) | ant_mask;
        send_rsp(&rsp);

        /* Stage 2: Wrap-seamless circular 3-stage ZERO-AP-COPY hardware pipeline:
         *   RXDFE DMA -> CEVA-XC (128-bit DDMA IN -> DEINT/SLICE -> [VSHL3] -> 32x FFT1024 -> 128-bit DDMA OUT) -> Async USB 3.0 */
        struct midstream_agc agc;
        midstream_ctl_init(&agc);
        struct s2_auto_fe fe;
        uint32_t rd_samp      = (((s2_rxdfe_write_ptr() - rx_ring_base) >> 3) & ring_mask) & ~3u;
        if (do_auto_fe) {
            s2_auto_fe_init(&fe, ant_mask);
            fe.use_dsp_nco = 1u; /* Phase C: keep HW RXDFE NCO frozen; CEVA-XC DSP NCO tracks CFO cleanly */
            fe.tick_stride = 4u; /* Run SHARERAM RMS+CP FE tick every 4 chunks (5 ms) -> saves ~120 us/chunk! */
            /* Wait ~0.23 ms for 6 symbols in SHARERAM, then lock even-aligned CP boundary + NCO (<0.18 ms) */
            uint32_t t_acq = cm7_cycles();
            while ((uint32_t)(cm7_cycles() - t_acq) < 50u * 416000u) {
                (void)s2_dwc3_poll(&g_usb);
                uint32_t wr_p = s2_rxdfe_write_ptr();
                if (wr_p >= rx_ring_base && wr_p < rx_ring_base + rx_ring_len) {
                    uint32_t wr_s = ((wr_p - rx_ring_base) >> 3) & ring_mask;
                    if (((wr_s - rd_samp) & ring_mask) >= 6u * S2_OFDM_TSYM) {
                        cm7_dsb();
                        if (s2_auto_cp_acquire(&fe, rx_ring_base, ring_mask, rd_samp, &rd_samp, wr_s)) {
                            /* Wait 4 ms so L1C latches snapped NCO, then re-acquire fresh CP boundary
                             * cleanly without wrapping the 65,536-sample ring (65536 % 1056 == 64)! */
                            uint32_t t_nco = cm7_cycles();
                            while ((uint32_t)(cm7_cycles() - t_nco) < 4u * 416000u) {
                                (void)s2_dwc3_poll(&g_usb);
                            }
                            uint32_t wr_p2 = s2_rxdfe_write_ptr();
                            if (wr_p2 >= rx_ring_base && wr_p2 < rx_ring_base + rx_ring_len) {
                                uint32_t base2 = (((wr_p2 - rx_ring_base) >> 3) & ring_mask) & ~3u;
                                uint32_t t_w2 = cm7_cycles();
                                while ((uint32_t)(cm7_cycles() - t_w2) < 10u * 416000u) {
                                    (void)s2_dwc3_poll(&g_usb);
                                    uint32_t wp3 = s2_rxdfe_write_ptr();
                                    if (wp3 >= rx_ring_base && wp3 < rx_ring_base + rx_ring_len) {
                                        uint32_t ws3 = ((wp3 - rx_ring_base) >> 3) & ring_mask;
                                        if (((ws3 - base2) & ring_mask) >= 6u * S2_OFDM_TSYM) {
                                            cm7_dsb();
                                            (void)s2_auto_cp_acquire(&fe, rx_ring_base, ring_mask, base2, &rd_samp, ws3);
                                            break;
                                        }
                                    }
                                }
                            }
                        }
                        break;
                    }
                }
            }
        }
        uint32_t tx_idx       = 0u;
        uint32_t sent_chunks  = 0u;
        uint32_t overruns     = 0u;
        uint32_t max_proc_us  = 0u;
        uint32_t total_us     = 0u;
        uint32_t rem_cyc      = 0u;
        uint32_t sum_ddma_us  = 0u;
        uint32_t sum_dsp_us   = 0u;
        uint32_t prev_cyc     = cm7_cycles();
        int      stream_err   = 0;

        for (uint32_t k = 0u; k < num_chunks; k++) {
            uint32_t tx_addr   = tx_buf[tx_idx];
            uint32_t chunk_start_samp = rd_samp;
            uint32_t ddma_cyc  = 0u;
            uint32_t dsp_cyc   = 0u;
            uint32_t proc_cyc  = 0u;

            /* 4 sub-batches of 8 symbols (32 symbols = 128 KiB FFT output) */
            for (uint32_t b = 0u; b < 4u; b++) {
                /* Apply any pending host mid-stream sample slip cleanly before waiting for batch */
                if (agc.pending_slip != 0) {
                    int32_t s = agc.pending_slip;
                    agc.pending_slip = 0;
                    rd_samp = (uint32_t)((int32_t)rd_samp + s) & ring_mask;
                }
                /* Wait until RXDFE DMA has written at least `batch_samps` ahead of `rd_samp` */
                uint32_t t_wait = cm7_cycles();
                int timed_out = 1;
                uint32_t avail_samps = 0u;
                while ((uint32_t)(cm7_cycles() - t_wait) < 100u * 416000u) {
                    (void)s2_dwc3_poll(&g_usb);
                    midstream_ctl_poll(&agc);
                    if (!g_usb.configured) { stream_err = -10; break; }
                    uint32_t wr_ptr = s2_rxdfe_write_ptr();
                    if (wr_ptr >= rx_ring_base && wr_ptr < rx_ring_base + rx_ring_len) {
                        uint32_t wr_samp = ((wr_ptr - rx_ring_base) >> 3) & ring_mask;
                        avail_samps = (wr_samp - rd_samp) & ring_mask;
                        if (avail_samps >= batch_samps) {
                            timed_out = 0;
                            break;
                        }
                    }
                }
                if (stream_err != 0 || timed_out) {
                    if (stream_err == 0) stream_err = -11;
                    break;
                }
                cm7_dsb();

                if (b == 0u) {
                    uint32_t now_cyc = cm7_cycles();
                    if (k == 0u) {
                        prev_cyc = now_cyc;
                    } else {
                        uint32_t dt = (uint32_t)(now_cyc - prev_cyc) + rem_cyc;
                        total_us += dt / 416u;
                        rem_cyc   = dt % 416u;
                        prev_cyc  = now_cyc;
                    }
                }

                uint32_t t_sub0 = cm7_cycles();
                /* Pull `batch_samps` 8B samples via 128-bit HW DDMA (1 or 2 segments across ring wrap) */
                uint32_t t0 = cm7_cycles();
                int drc = 0;
                uint32_t tail_samps = ring_samps - rd_samp;
                if (tail_samps >= batch_samps) {
                    drc = dsp_rpc_usb(mb, S2_DSP_OP_DDMA_IN,
                                      rx_ring_base + (rd_samp << 3), dmem_raw, batch_samps << 3);
                } else {
                    uint32_t tail_bytes = tail_samps << 3;
                    uint32_t head_bytes = (batch_samps - tail_samps) << 3;
                    drc = dsp_rpc_usb(mb, S2_DSP_OP_DDMA_IN,
                                      rx_ring_base + (rd_samp << 3), dmem_raw, tail_bytes);
                    if (drc == 0 && head_bytes > 0u) {
                        drc = dsp_rpc_usb(mb, S2_DSP_OP_DDMA_IN,
                                          rx_ring_base, dmem_raw + tail_bytes, head_bytes);
                    }
                }
                ddma_cyc += cm7_cycles() - t0;
                if (drc != 0) { stream_err = drc; break; }

                /* Check overrun after DDMA IN: did RXDFE wrap around and approach rd_samp? */
                {
                    uint32_t wr_ptr2 = s2_rxdfe_write_ptr();
                    if (wr_ptr2 >= rx_ring_base && wr_ptr2 < rx_ring_base + rx_ring_len) {
                        uint32_t wr_samp2 = ((wr_ptr2 - rx_ring_base) >> 3) & ring_mask;
                        uint32_t lag = (wr_samp2 - rd_samp) & ring_mask;
                        if (lag > ring_samps - 4096u || lag < batch_samps) {
                            overruns++;
                        }
                    }
                }
                rd_samp = (rd_samp + batch_samps) & ring_mask;

                /* De-interleave / slice 8 symbols (skipping CP when stride > 1024) + 8x FFT1024 */
                t0 = cm7_cycles();
                if (stride == 1024u && cp_skip == 0u) {
                    drc = dsp_rpc_usb(mb, S2_DSP_OP_DEINT_W0,
                                      dmem_raw + (ant_word_off << 2), dmem_in, 8192u);
                } else {
                    for (uint32_t f = 0u; f < 8u && drc == 0; f++) {
                        uint32_t sym_byte = (f * stride + cp_skip) << 3;
                        drc = dsp_rpc_usb(mb, S2_DSP_OP_DEINT_W0,
                                          dmem_raw + sym_byte + (ant_word_off << 2),
                                          dmem_in + (f << 12), 1024u);
                    }
                }
                if (drc == 0 && do_shl3) {
                    /* 16-bit SIMD <<3 (3x vadd16, ~7 us for 8 symbols): lifts 12-bit linear IQ (+-2047)
                     * to Q15 (+-16376, zero overflow possible) for +18 dB FFT SQNR! */
                    drc = dsp_rpc_usb(mb, S2_DSP_OP_VSHL3_16, dmem_in, dmem_in, 8192u);
                }
                if (drc == 0) {
                    for (uint32_t f = 0u; f < 8u; f++) {
                        drc = dsp_rpc_usb(mb, S2_DSP_OP_FFT1024,
                                          dmem_in + (f << 12), dmem_out + (f << 12), dmem_scr);
                        if (drc != 0) break;
                        if (do_cmul) {
                            drc = dsp_rpc_usb(mb, S2_DSP_OP_CMUL_CONJ,
                                              dmem_eqw, dmem_out + (f << 12), 1024u);
                            if (drc != 0) break;
                        }
                    }
                }
                dsp_cyc += cm7_cycles() - t0;
                if (drc != 0) { stream_err = drc; break; }

                t0 = cm7_cycles();
                drc = dsp_rpc_usb(mb, S2_DSP_OP_DDMA_OUT, dmem_out, tx_addr + (b << 15), 32768u);
                ddma_cyc += cm7_cycles() - t0;
                proc_cyc += cm7_cycles() - t_sub0;
                if (drc != 0) { stream_err = drc; break; }
            }
            if (stream_err != 0) break;

            uint32_t proc_us = proc_cyc / 416u;
            if (proc_us > max_proc_us) max_proc_us = proc_us;
            sum_ddma_us += ddma_cyc / 416u;
            sum_dsp_us  += dsp_cyc / 416u;

            if (do_auto_fe) {
                /* Autonomous Sparrow2 front-end control tick (~25 us): joint AGC + CP slip + NCO + re-acq + telemetry */
                uint32_t wr_p_fe = s2_rxdfe_write_ptr();
                uint32_t wr_s_fe = (wr_p_fe >= rx_ring_base && wr_p_fe < rx_ring_base + rx_ring_len)
                                   ? (((wr_p_fe - rx_ring_base) >> 3) & ring_mask) : rd_samp;
                s2_auto_fe_tick(&fe, rx_ring_base, ring_mask, chunk_start_samp, &rd_samp, wr_s_fe,
                                overruns, proc_us, sent_chunks + 1u);
            }

            /* Ensure previous async USB 3.0 TX finished, then kick new 128 KiB FFT chunk asynchronously */
            uint32_t u_spins = 40000000u;
            while (g_usb.ep1_in_busy && g_usb.configured && --u_spins) {
                (void)s2_dwc3_poll(&g_usb);
            }
            if (g_usb.ep1_in_busy || !g_usb.configured) {
                stream_err = -2;
                break;
            }
            cm7_dsb();
            if (s2_dwc3_bulk_tx_start(&g_usb, tx_addr, tx_chunk_sz) != 0) {
                stream_err = -1;
                break;
            }

            sent_chunks++;
            tx_idx ^= 1u;
        }

        /* Drain final in-flight async USB 3.0 TX chunk cleanly */
        (void)midstream_ctl_finish(&agc);
        uint32_t drain_spins = 40000000u;
        while (g_usb.ep1_in_busy && g_usb.configured && --drain_spins) {
            (void)s2_dwc3_poll(&g_usb);
        }
        if (stream_err == 0 && (g_usb.ep1_in_busy || !g_usb.configured)) {
            stream_err = -2;
        }
        uint32_t end_dt = (uint32_t)(cm7_cycles() - prev_cyc) + rem_cyc;
        total_us += end_dt / 416u;
        s2_rxdfe_stop();

        g_fft_status      = (stream_err == 0) ? 0u : (0xe0000160u | (uint32_t)(-stream_err));
        g_fft_chunks      = sent_chunks;
        g_fft_us          = total_us;
        g_fft_overruns    = overruns;
        g_fft_max_proc_us = max_proc_us;
        g_fft_avg_copy_us = (sent_chunks > 0u) ? (sum_ddma_us / sent_chunks) : 0u;
        g_fft_avg_dsp_us  = (sent_chunks > 0u) ? (sum_dsp_us / sent_chunks) : 0u;
        break;
    }

    case S2_USB_OP_RXDFE_NCO_WRITE: {
        uint32_t nco_step = c->a0;
        if (s2_amt_lite_active()) {
            int rc = s2_amt_lite_rpc_fast(S2_AMT_LITE_SET_NCO, nco_step, 0u, 0u);
            const volatile struct s2_amt_lite_mailbox *mb =
                (const volatile struct s2_amt_lite_mailbox *)(uintptr_t)S2_AMT_LITE_MAILBOX_GLOBAL;
            rsp.status = (rc == 0) ? 0u : 0xe0000141u;
            rsp.v0 = nco_step;
            rsp.v1 = mb->tune.nco_step;
            rsp.v2 = mb->state;
            rsp.v3 = mb->heartbeat;
            send_rsp(&rsp);
            break;
        }
        /* Lock-free atomic SHARERAM NCO step @ 0x730689bc (installed by LK before L1C boots!) */
        if (!s2_auto_nco_sig_ok()) {
            rsp.status = 0xe0000141u;
            rsp.v0 = S2_REG32(0x7101685cu);
            send_rsp(&rsp);
            break;
        }
        S2_REG32(S2_L1C_NCO_STEP_ADDR) = nco_step;
        cm7_dsb();
        rsp.v0 = nco_step;
        rsp.v1 = S2_REG32(S2_L1C_NCO_STEP_ADDR);
        rsp.v2 = S2_REG32(0x7101685cu);
        rsp.v3 = S2_REG32(0x71016864u);
        send_rsp(&rsp);
        break;
    }

    case S2_USB_OP_SET_IQMC: {
        uint32_t enable = c->a0 ? 1u : 0u;
        uint16_t w5     = (uint16_t)(c->a1 & 0xffffu);       /* I->Q phase cross-term */
        uint16_t w6     = (uint16_t)((c->a1 >> 16) & 0xffffu); /* Q->Q gain (0x0800 = 1.0) */
        uint16_t w4     = (uint16_t)(c->a2 & 0xffffu);       /* I center tap (0x01ff = 1.0) */
        uint8_t  w0     = (uint8_t)((c->a2 >> 16) & 0xffu);  /* shift (4) */
        if (w4 == 0u) w4 = 0x01ffu;
        if (w6 == 0u) w6 = 0x0800u;
        if (w0 == 0u) w0 = 4u;
        /* Program L1C's RX IQMC table @ 0x731948f0 (3 bands x 4 ants) read by stock L1C @ 0x71034a34.
         * a3 == 0 programs all 4 antennas; nonzero a3 is a bitmask (e.g. 0x04=ANT2, 0x08=ANT3). */
        uint32_t iqmc_ant_mask = (c->a3 & 0x0fu) ? (c->a3 & 0x0fu) : 0x0fu;
        for (uint32_t band = 0u; band < 3u; band++) {
            for (uint32_t ant = 0u; ant < 4u; ant++) {
                if (!(iqmc_ant_mask & (1u << ant))) continue;
                uint32_t e = 0x731948f0u + band * 0x120u + ant * 0x24u;
                S2_REG32(e + 0x90u) = (uint32_t)w0;
                S2_REG32(e + 0x94u) = 0u;
                S2_REG32(e + 0x98u) = 0u;
                S2_REG32(e + 0x9cu) = 0u;
                S2_REG32(e + 0xa0u) = (uint32_t)w4;
                S2_REG32(e + 0xa4u) = (uint32_t)w5;
                S2_REG32(e + 0xa8u) = (uint32_t)w6;
                S2_REG32(e + 0xacu) = 0u;
                S2_REG16(e + 0xb0u) = (uint16_t)enable;
            }
        }
        cm7_dsb();
        rsp.v0 = enable;
        rsp.v1 = ((uint32_t)w6 << 16) | w5;
        rsp.v2 = ((uint32_t)w0 << 16) | w4;
        rsp.v3 = S2_REG32(0x731948f0u + 2u * 0x120u + 2u * 0x24u + 0xa8u);
        send_rsp(&rsp);
        break;
    }

    case S2_USB_OP_TELEM: {
        const volatile uint32_t *src = (const volatile uint32_t *)(uintptr_t)S2_OFDM_TELEM_ADDR;
        volatile uint32_t *dst       = (volatile uint32_t *)(uintptr_t)S2_SDK_SCRATCH_SRAM;
        for (uint32_t i = 0u; i < (sizeof(struct s2_ofdm_telem) >> 2); i++) {
            dst[i] = src[i];
        }
        cm7_dsb();
        const volatile struct s2_ofdm_telem *tm = (const volatile struct s2_ofdm_telem *)(uintptr_t)S2_SDK_SCRATCH_SRAM;
        rsp.v0        = tm->magic;
        rsp.v1        = tm->seq;
        rsp.v2        = tm->state;
        rsp.v3        = tm->cp_coh_q10;
        rsp.extra_len = (uint32_t)sizeof(struct s2_ofdm_telem);
        send_rsp(&rsp);
        (void)usb_send_sync(S2_SDK_SCRATCH_SRAM, (uint32_t)sizeof(struct s2_ofdm_telem));
        break;
    }

    case S2_USB_OP_AUTO_IQMC: {
        uint32_t ant_mask = (c->a0 & 0x0fu) ? (c->a0 & 0x0fu) : 0x0cu;
        uint32_t nsamps   = c->a1 ? c->a1 : 16384u;
        if (nsamps < 1024u)  nsamps = 1024u;
        if (nsamps > 65536u) nsamps = 65536u;
        uint32_t nbytes = (nsamps << 3) & ~0xfffu;
        if (nbytes < 0x10000u) nbytes = 0x10000u;
        if (nbytes > 0x100000u) nbytes = 0x100000u;

        (void)cp_mbox_call(S2_CP_CMD_RXDFE_CAP, ant_mask, 1u, nbytes, 0u,
                           &rsp.status, &rsp.v0, &rsp.v1, &rsp.v2, &rsp.v3);
        if (rsp.status == 0u) {
            uint32_t a2_pack = 0x08000000u, a3_pack = 0x08000000u;
            s2_auto_iqmc_cal_shareram(S2_IQ_RING_SAFE_BASE, nsamps, &a2_pack, &a3_pack);
            rsp.v0 = a2_pack;
            rsp.v1 = a3_pack;
            rsp.v2 = nsamps;
            rsp.v3 = ant_mask;
        }
        send_rsp(&rsp);
        break;
    }

    case S2_USB_OP_DEMOD_BATCH: {
        /* Phase C/D zero-VTX live silicon loopback:
         * Host stages `n_syms` (1..24) x `stride` (1056) x 8 B IQ (2x16b or 4x8b) at SHARERAM 0x73280000 via MEM_WRITE.
         * a0: bits[0..2]=ants (1, 2, or 4), bit4=ant_word_off, bit9=do_shl3, bit12=init_demod, bit13=relock_demod
         * a1: n_syms (1..24)
         * a2: (stride << 16) | cp_skip  (0 -> stride=1056, cp_skip=24)
         * a3: optional sh override: bit8=1 -> force sh = (int8_t)(a3 & 0xff) */
        volatile struct s2_dsp_rpc_mbox *mb = s2_dsp_rpc_mbox();
        if (mb->magic != S2_DSP_RPC_MAGIC || mb->cmd_op != 0u) {
            rsp.status = 0xe0000170u;
            rsp.v0 = mb->magic; rsp.v1 = mb->cmd_op;
            send_rsp(&rsp);
            break;
        }
        uint32_t ants_raw     = c->a0 & 7u;
        uint32_t ants         = (ants_raw == 4u) ? 4u : ((ants_raw == 2u) ? 2u : 1u);
        uint32_t fmt_4x8b     = (ants == 4u) ? 1u : 0u;
        uint32_t ant_word_off = (c->a0 & 0x10u) ? 1u : 0u;
        uint32_t do_shl3      = (c->a0 & S2_FFT_FLAG_SHL3) ? 1u : 0u;
        uint32_t do_init      = (c->a0 & (1u << 12)) ? 1u : 0u;
#ifdef S2_AP_DOUBT
        g_dem_doubt = 0u;     /* the doubts have a place only in DEMOD_STREAM's chunks */
#endif
        uint32_t do_relock    = (c->a0 & (1u << 13)) ? 1u : 0u;
        uint32_t do_wrap_test = (c->a0 & (1u << 14)) ? 1u : 0u;
        uint32_t do_live_fe   = (c->a0 & (1u << 15)) ? 1u : 0u;
        uint32_t n_syms       = c->a1;
        uint32_t cp_skip      = (c->a2 & 0xffffu) ? (c->a2 & 0xffffu) : 24u;
        uint32_t stride       = (c->a2 >> 16) ? (c->a2 >> 16) : 1056u;
        if (n_syms < 1u || n_syms > 24u || stride < 1024u || stride > 1152u || cp_skip + 1024u > stride) {
            rsp.status = 0xe0000005u;
            send_rsp(&rsp);
            break;
        }
        const uint32_t ring_base  = S2_IQ_RING_SAFE_BASE;
        const uint32_t cp_aw      = (ants == 4u) ? 0u : ((ants == 2u) ? 1u : ant_word_off);
#if S2_DEM_DELAY
        g_dem_delay     = 0u;
#endif
        g_dem_idx_off   = 0u;
        g_dem_skip_note = 0u;
        if (do_init) {
            s2_ofdm_demod_init(&g_ofdm_dem, (int)ants);
            g_ofdm_dem.track   = s2_ap_track_of(c->a0, ants);
            g_ofdm_dem.slip    = (c->a0 & S2_DEMOD_SLIP) ? 1u : 0u;
            g_ofdm_dem.level   = (c->a0 & S2_DEMOD_LEVEL) ? 1u : 0u;
            g_ofdm_dem.dc_skip = (c->a0 & S2_DEMOD_DC_HOLE) ? 1u : 0u;
            g_dem_acc = g_dem_bake_acc = g_dem_wd_acc = g_dem_ap_acc = 0;
            g_dem_dc_on = 0u;
            s2_dsp_nco_reset();
            g_dem_gtbls_uploaded = 0u;
            s2_demod_reset_weights_state(ants);
            g_batch_cp_vote_dir = 0;
            g_batch_cp_vote_cnt = 0u;
            g_batch_cp_cd       = 0u;
            g_batch_cp_slip_tot = 0;
            g_batch_cp_slip_cnt = 0u;
            if (do_live_fe && n_syms >= 16u && !do_wrap_test) {
                int64_t on_r = 0LL, on_i = 0LL;
                s2_batch_cp_corr(ring_base, fmt_4x8b, cp_aw, 0, &on_r, &on_i);
                int32_t base_hz = (int32_t)(int8_t)((c->a3 >> 16) & 0xffu) * 1000;
                int32_t raw_q4  = s2_atan2_cfo_q4_fs(on_r, on_i, 27000000u);
                int32_t cfo_est = s2_unwrap_cp_cfo_hz(raw_q4, base_hz, 27000000u);
                s2_dsp_nco_set_hz_q4((base_hz + cfo_est) << 4);
            }
        } else if (do_relock) {
            s2_ofdm_demod_relock(&g_ofdm_dem);
            s2_demod_reset_weights_state(ants);
            if (do_live_fe && n_syms >= 16u && !do_wrap_test) {
                int64_t on_r = 0LL, on_i = 0LL;
                s2_batch_cp_corr(ring_base, fmt_4x8b, cp_aw, 0, &on_r, &on_i);
                int32_t base_hz = (int32_t)(int8_t)((c->a3 >> 16) & 0xffu) * 1000;
                int32_t raw_q4  = s2_atan2_cfo_q4_fs(on_r, on_i, 27000000u);
                int32_t cfo_est = s2_unwrap_cp_cfo_hz(raw_q4, base_hz, 27000000u);
                g_dsp_nco_phase = 0u;
                s2_dsp_nco_set_hz_q4((base_hz + cfo_est) << 4);
            }
        }
        if (c->a3 & 0x100u) {
            g_ofdm_dem.sh     = (int32_t)(int8_t)(c->a3 & 0xffu);
            g_ofdm_dem.locked = 1;
            if (!g_dem_gtbls_uploaded) {
                s2_cp_mrc_send_reset(ants);
                (void)s2_demod_upload_gather_tables(mb);
            }
        }
        s2_demod_bank_clear(0u);
        s2_demod_bank_clear(1u);
        if (ants == 4u && do_live_fe && !do_wrap_test) {
            s2_batch_update_dc_4ant(ring_base, n_syms * stride, do_shl3 ? 4u : 3u);
            g_ofdm_dem.dc_skip = 1u;
            g_ofdm_dem.dc_q8   = s2_dc_q8(-(g_dsp_nco_hz_q4 >> 4));
        }

        const uint32_t out_axi = 0x73300000u;
        const uint32_t ring_samps = 65536u;
        const uint32_t ring_mask  = ring_samps - 1u;
        uint32_t rd_samp_w = 0u;
        if (do_wrap_test) {
            uint32_t total_samps = n_syms * stride;
            rd_samp_w = ring_samps - 4u * stride - 2002u;
            volatile uint64_t *r64 = (volatile uint64_t *)(uintptr_t)ring_base;
            const volatile uint64_t *s64 = (const volatile uint64_t *)(uintptr_t)(ring_base + 0x40000u);
            for (uint32_t i = 0u; i < total_samps; i++) {
                r64[(rd_samp_w + i) & ring_mask] = s64[i];
            }
            cm7_dsb();
        }
        uint32_t total_t0 = cm7_cycles();
        uint32_t dsp_cyc = 0u, ap_cyc = 0u;
        g_ap_t_inv = g_ap_t_pre = g_ap_t_slc = g_ap_t_cpw = 0u;
        uint32_t gj_start = g_dem_g_jumped_cnt, nb_cnt = 0u;
        int32_t  slip_sum = 0;
        int      drc = 0;

        uint32_t done = 0u, cur_b = 0u;
        float    c_tmp[4], g_tmp[4], bp_tmp[4];
        int      good_tmp[4];
        uint8_t  ph_tmp[4];
        uint32_t idx_tmp[4];

        while (done < n_syms && drc == 0) {
            uint32_t sub = n_syms - done;
            if (sub > 4u) sub = 4u;
            uint32_t prev_b  = cur_b ^ 1u;
            uint32_t pkt_axi = out_axi + done * (uint32_t)sizeof(struct s2_ofdm_sym_pkt);
            uint32_t src0, len0, src1, len1;
            if (do_wrap_test) {
                uint32_t sub_samps = sub * stride;
                uint32_t tail_samps = ring_samps - rd_samp_w;
                src0 = ring_base + (rd_samp_w << 3);
                len0 = (tail_samps >= sub_samps) ? (sub_samps << 3) : (tail_samps << 3);
                src1 = ring_base;
                len1 = (tail_samps >= sub_samps) ? 0u : ((sub_samps - tail_samps) << 3);
                rd_samp_w = (rd_samp_w + sub_samps) & ring_mask;
            } else {
                src0 = ring_base + (done * stride * 8u);
                len0 = sub * stride * 8u;
                src1 = 0u;
                len1 = 0u;
            }

            uint32_t td0 = cm7_cycles();
            s2_demod_kick_bank_async(mb, cur_b, src0, len0, src1, len1,
                                     sub, stride, cp_skip, ants, ant_word_off, do_shl3,
                                     1u, pkt_axi, 0u, 0u);

            int need_boot = s2_demod_ap_process_bank(prev_b, ants, 1, c_tmp, g_tmp, good_tmp,
                                                     ph_tmp, bp_tmp, idx_tmp, &slip_sum, &ap_cyc);

            drc = dsp_wait_done_poll_usb(mb);
            dsp_cyc += cm7_cycles() - td0;
            if (drc != 0) break;

            if (!g_dem_gtbls_uploaded) {
                drc = s2_demod_lock_and_gather_bank(mb, cur_b, ants, &dsp_cyc, &ap_cyc);
                if (drc != 0) break;
            }
            if (need_boot) {
                nb_cnt++;
                drc = s2_demod_finish_bootstrap_bank(mb, prev_b, ants, c_tmp, good_tmp,
                                                     ph_tmp, bp_tmp, idx_tmp, &dsp_cyc, &ap_cyc);
                if (drc != 0) break;
            }
            if (!g_ofdm_dem.weights_valid) {
                int nb0 = s2_demod_ap_process_bank(cur_b, ants, 1, c_tmp, g_tmp, good_tmp,
                                                   ph_tmp, bp_tmp, idx_tmp, &slip_sum, &ap_cyc);
                if (nb0) {
                    nb_cnt++;
                    drc = s2_demod_finish_bootstrap_bank(mb, cur_b, ants, c_tmp, good_tmp,
                                                         ph_tmp, bp_tmp, idx_tmp, &dsp_cyc, &ap_cyc);
                    if (drc != 0) break;
                }
            }

            done  += sub;
            cur_b ^= 1u;
        }

        if (drc == 0) {
            uint32_t last_b = cur_b ^ 1u;
            int nb = s2_demod_ap_process_bank(last_b, ants, 1, c_tmp, g_tmp, good_tmp,
                                              ph_tmp, bp_tmp, idx_tmp, &slip_sum, &ap_cyc);
            if (nb) {
                nb_cnt++;
                drc = s2_demod_finish_bootstrap_bank(mb, last_b, ants, c_tmp, good_tmp,
                                                     ph_tmp, bp_tmp, idx_tmp, &dsp_cyc, &ap_cyc);
            }
        }
        if (drc == 0) {
            uint32_t td = cm7_cycles();
            drc = s2_demod_flush_rot_slice(mb, 0u);
            if (drc == 0) drc = s2_demod_flush_rot_slice(mb, 1u);
            dsp_cyc += cm7_cycles() - td;
        }
        uint32_t total_cyc = cm7_cycles() - total_t0;
        if (drc == 0 && do_live_fe) {
            int32_t pi_slip = slip_sum;
            if (g_ofdm_dem.locked && g_ofdm_dem.bad_streak == 0u && g_ofdm_dem.sym_in >= 32u) {
                float cfo = g_ofdm_dem.cfo_hz;
                if (s2_fabsf(cfo) >= 8.0f && s2_fabsf(cfo) <= 12000.0f) {
                    int32_t dq4 = (int32_t)(cfo * 0.64f);
                    if (dq4 == 0) dq4 = (cfo > 0.0f) ? 1 : -1;
                    s2_dsp_nco_set_hz_q4(g_dsp_nco_hz_q4 + dq4);
                }
            }
            if (g_batch_cp_cd > 0u) g_batch_cp_cd--;
            if (n_syms >= 16u && !do_wrap_test && g_ofdm_dem.locked && g_ofdm_dem.weights_valid &&
                g_ofdm_dem.bad_streak == 0u) {
                int64_t er = 0LL, ei = 0LL, lr = 0LL, li = 0LL;
                s2_batch_cp_corr(ring_base, fmt_4x8b, cp_aw, -6, &er, &ei);
                s2_batch_cp_corr(ring_base, fmt_4x8b, cp_aw, +6, &lr, &li);
                er >>= 4; ei >>= 4; lr >>= 4; li >>= 4;
                uint64_t m2_e = (uint64_t)(er * er + ei * ei);
                uint64_t m2_l = (uint64_t)(lr * lr + li * li);
                int32_t vote = 0;
                if (m2_e * 20ULL > m2_l * 27ULL)      vote = -1;
                else if (m2_l * 20ULL > m2_e * 27ULL) vote = +1;
                if (vote != 0 && vote == g_batch_cp_vote_dir) {
                    g_batch_cp_vote_cnt++;
                } else {
                    g_batch_cp_vote_dir = vote;
                    g_batch_cp_vote_cnt = (vote != 0) ? 1u : 0u;
                }
                if (g_batch_cp_vote_cnt >= 6u && g_batch_cp_cd == 0u && slip_sum == 0 &&
                    g_dem_w_step < 0 && g_dem_w_dirty == 0u) {
                    int32_t cp_s = (g_batch_cp_vote_dir > 0) ? 2 : -2;
                    s2_ofdm_demod_shift_ref(&g_ofdm_dem, cp_s);
                    s2_cp_mrc_send_shift_ref(cp_s);
                    g_dem_w_dsp_g -= (float)cp_s * (6.283185307f / 1024.0f);
                    slip_sum      += cp_s;
                    g_batch_cp_slip_tot += cp_s;
                    g_batch_cp_slip_cnt++;
                    g_batch_cp_vote_cnt = 0u;
                    g_batch_cp_cd       = 128u;
                }
            }
            if (pi_slip != 0) {
                s2_demod_moved(pi_slip);
            }
            if (slip_sum != 0) {
                g_dsp_nco_phase += (uint32_t)slip_sum * g_dsp_nco_step;
            }
        }
        {
            volatile uint32_t *fr = (volatile uint32_t *)(uintptr_t)0x733f0200u;
            fr[0]  = total_cyc;
            fr[1]  = dsp_cyc;
            fr[2]  = ap_cyc;
            fr[3]  = g_dem_g_jumped_cnt - gj_start;
            fr[4]  = nb_cnt;
            fr[5]  = (uint32_t)(int32_t)(g_ofdm_dem.g_baked * 1000000.0f);
            fr[6]  = (uint32_t)(int32_t)(g_ofdm_dem.timing_err_samps * 1000.0f);
            fr[7]  = g_ofdm_dem.sym_in;
            fr[8]  = (uint32_t)g_dsp_nco_hz_q4;
            fr[9]  = (uint32_t)(int32_t)(g_ofdm_dem.cfo_hz * 16.0f);
            fr[10] = (uint32_t)g_batch_cp_slip_tot;
            fr[11] = g_batch_cp_slip_cnt;
            fr[12] = g_ap_cp_mrc_on ? s2_cp_mrc_ctrl_ap()->last_build_cyc : 0u;
            fr[13] = g_ap_cp_mrc_on ? s2_cp_mrc_ctrl_ap()->build_cnt : 0u;
            fr[14] = g_ap_t_inv;
            fr[15] = g_ap_t_pre;
            fr[16] = g_ap_t_slc;
            fr[17] = g_ap_t_cpw;
            fr[18] = g_ap_cp_mrc_on ? s2_cp_mrc_ctrl_ap()->last_ingest_cyc : 0u;
        }
        cm7_dsb();

        if (drc == 0) {
            uint32_t out_bytes = n_syms * (uint32_t)sizeof(struct s2_ofdm_sym_pkt);
            rsp.status    = 0u;
            rsp.v0        = total_cyc;
            rsp.v1        = dsp_cyc;
            rsp.v2        = (uint32_t)slip_sum;
            rsp.v3        = ((g_ofdm_dem.bad_streak & 0xffffu) << 16) |
                            (((uint32_t)g_ofdm_dem.sh & 0xffu) << 8) |
                            ((uint32_t)(g_ofdm_dem.locked & 1));
            rsp.extra_len = out_bytes;
            send_rsp(&rsp);
            (void)usb_send_sync(out_axi, out_bytes);
        } else {
            rsp.status = 0xe0000170u | (uint32_t)(-drc);
            rsp.v0     = done;
            rsp.v1     = ap_cyc;
            send_rsp(&rsp);
        }
        break;
    }

    case S2_USB_OP_DEMOD_STREAM: {
        /* Phase C/D autonomous live 1/2/4-ant MRC Sparrow2 receiver -> 12.27 MB/s packed cells over USB 3.0!
         * a2 == 0 queries telemetry from the most recent completed demod stream. */
        if (c->a2 == 0u) {
            rsp.status = g_demod_status;
            rsp.v0     = g_demod_chunks;
            rsp.v1     = g_demod_avg_proc_us;
            rsp.v2     = ((g_demod_overruns & 0xffffu) << 16) | (g_demod_max_proc_us & 0xffffu);
            rsp.v3     = ((g_demod_avg_ap_us & 0xffffu) << 16) | (g_demod_avg_dsp_us & 0xffffu);
            send_rsp(&rsp);
            break;
        }
        volatile struct s2_dsp_rpc_mbox *mb = s2_dsp_rpc_mbox();
        if (mb->magic != S2_DSP_RPC_MAGIC || mb->cmd_op != 0u) {
            rsp.status = 0xe0000180u;
            rsp.v0 = mb->magic; rsp.v1 = mb->cmd_op;
            send_rsp(&rsp);
            break;
        }
        uint32_t ant_mask     = (c->a0 & 0x0fu) ? (c->a0 & 0x0fu) : 0x0cu;
        uint32_t ants         = (ant_mask == 0x0fu) ? 4u : (((ant_mask & 0x0cu) == 0x0cu) ? 2u : 1u);
        uint32_t two_ant      = (ants >= 2u) ? 1u : 0u;
        uint32_t ant_word_off = (c->a0 & 0x10u) ? 1u : 0u;
        uint32_t do_shl3      = (c->a0 & S2_FFT_FLAG_SHL3)    ? 1u : 0u;
        uint32_t do_auto_fe   = (c->a0 & S2_FFT_FLAG_AUTO_FE) ? 1u : 0u;
        uint32_t tap          = (c->a1 == 0u) ? 0u : 1u;
        uint32_t num_chunks   = c->a2;
        uint32_t stride       = (c->a3 & 0xffffu) ? (c->a3 & 0xffffu) : 1056u;
        uint32_t cp_skip      = ((c->a3 >> 16) & 0xffu) ? ((c->a3 >> 16) & 0xffu) : 24u;
        uint32_t track        = s2_ap_track_of(c->a0, ants);
        const uint32_t catchup   = (c->a0 & S2_DEMOD_CATCHUP) ? 1u : 0u;
        const uint32_t ahead     = (c->a0 & S2_DEMOD_SKIP_AHEAD) ? 1u : 0u;
        const uint32_t keepsh    = (c->a0 & S2_DEMOD_KEEP_SHIFT) ? 1u : 0u;
        const uint32_t hold      = (c->a0 & S2_DEMOD_GAIN_HOLD) ? 1u : 0u;
        const uint32_t agc_peaks = (c->a0 & S2_DEMOD_AGC_PEAKS) ? 1u : 0u;
        int32_t hold_db          = (int32_t)(int8_t)((c->a3 >> S2_DEMOD_HOLD_SHIFT) & 0xffu);
        if (hold_db < S2_DEMOD_HOLD_MIN) hold_db = S2_DEMOD_HOLD_MIN;
        if (hold_db > S2_DEMOD_HOLD_MAX) hold_db = S2_DEMOD_HOLD_MAX;
        {
            const int32_t top = (int32_t)(int8_t)((c->a3 >> S2_DEMOD_HOLD_SHIFT) & 0xffu);
            g_s2_agc_cut_db = (!hold && top >= 20 && top < S2_AGC_MAX_DB) ? S2_AGC_MAX_DB - top : 0;
        }
        if (num_chunks > 0xfffffffeu) num_chunks = 0xfffffffeu;
        if (stride < 1024u || stride > 1152u || (stride & 3u) != 0u || cp_skip + 1024u > stride) {
            rsp.status = 0xe0000005u;
            send_rsp(&rsp);
            break;
        }

        const int      is_door2     = (DEM_DOOR2_SUPPORTED && ants == 4u && s2_door2_active()) ? 1 : 0;
        const uint32_t rx_ring_base = is_door2 ? S2_DOOR2_RING_BASE : S2_IQ_RING_SAFE_BASE;
        const uint32_t rx_ring_len  = is_door2 ? (S2_DOOR2_LANE_STRIDE * 4u) : 0x00080000u;
        const uint32_t ring_samps   = 65536u;
        const uint32_t ring_mask    = ring_samps - 1u;
#ifdef S2_AP_DOUBT
        g_dem_doubt = (ants == 4u) ? 1u : 0u;
        const uint32_t tx_buf[3]    = { 0x73300000u, 0x73300000u + DEM_TX_SLOT, 0x73300000u + 2u * DEM_TX_SLOT };
        const uint32_t tx_chunk_sz  = 32u * ((uint32_t)sizeof(struct s2_ofdm_sym_pkt) + (g_dem_doubt ? S2_OFDM_DOUBT_BYTES : 0u));
        _Static_assert(0x73300000u + 3u * DEM_TX_SLOT <= 0x73310000u, "TX slots end below GPRE");
#else
        const uint32_t tx_buf[3]    = { 0x73300000u, 0x73304000u, 0x73308000u };
        const uint32_t tx_chunk_sz  = 32u * (uint32_t)sizeof(struct s2_ofdm_sym_pkt);
#endif
        const uint32_t batch_samps  = 4u * stride;

        s2_ofdm_demod_init(&g_ofdm_dem, (int)ants);
        g_ofdm_dem.track   = track;
        g_ofdm_dem.slip    = (c->a0 & S2_DEMOD_SLIP) ? 1u : 0u;
        g_ofdm_dem.level   = (c->a0 & S2_DEMOD_LEVEL) ? 1u : 0u;
        g_ofdm_dem.dc_skip = (c->a0 & S2_DEMOD_DC_HOLE) ? 1u : 0u;
        if (g_ofdm_dem.dc_skip) {
            const uint32_t f_adc = ((S2_REG32(S2_AFE_BASE + 0x120u) & 0xffu) == 0x21u) ? 221000000u : 247000000u;
            g_ofdm_dem.dc_q8 = s2_dc_q8(s2_auto_nco_read_hz(f_adc));
        }
#if S2_DEM_DELAY
        g_dem_delay     = (ants == 4u) ? 1u : 0u;
        g_dem_held_next = 0u;
#endif
        g_dem_acc = g_dem_bake_acc = g_dem_wd_acc = g_dem_ap_acc = 0;
        g_dem_idx_off   = 0u;
        g_dem_skip_note = 0u;
        g_dem_dc_on     = 0u;
        s2_dsp_nco_reset();
        s2_dsp_nco_set_hz_q4(16);
        g_dem_gtbls_uploaded = 0u;
        s2_demod_reset_weights_state(ants);
        s2_demod_bank_clear(0u);
        s2_demod_bank_clear(1u);
        if (!is_door2) {
            s2_rxdfe_arm_ring(rx_ring_base, rx_ring_len, ant_mask, tap);
        }

        uint32_t wr0 = 0u, wr1 = 0u;
        uint32_t t_arm = cm7_cycles();
        while ((uint32_t)(cm7_cycles() - t_arm) < 200u * 416000u) {
            (void)s2_dwc3_poll(&g_usb);
            if (is_door2) {
                uint32_t cur = S2_REG32(S2_DOOR2_WR_CNT);
                if (wr0 == 0u) wr0 = cur;
                else if (cur != wr0) { wr1 = cur; break; }
            } else {
                uint32_t cur = s2_rxdfe_write_ptr();
                if (cur >= rx_ring_base && cur < rx_ring_base + rx_ring_len) {
                    if (wr0 == 0u) wr0 = cur;
                    else if (cur != wr0) { wr1 = cur; break; }
                }
            }
        }
        if (wr1 == 0u) {
            if (!is_door2) s2_rxdfe_stop();
            s2_cp_mrc_set_idle();
            rsp.status = 0xe0000008u;
            rsp.v0 = wr0; rsp.v1 = is_door2 ? S2_REG32(S2_DOOR2_WR_CNT) : s2_rxdfe_write_ptr();
            send_rsp(&rsp);
            break;
        }

        /* Stage 1: ACK stream start */
        rsp.status = 0u;
        rsp.v0     = num_chunks;
        rsp.v1     = tx_chunk_sz;
        rsp.v2     = (wr1 & ~7u) | (g_ofdm_dem.dc_skip ? S2_DEMOD_RSP2_DC_HOLE : 0u) |
                                   (ahead ? S2_DEMOD_RSP2_SKIP_AHEAD : 0u) |
                                   (is_door2 ? S2_DEMOD_RSP2_DOOR2 : 0u);
        rsp.v3     = (track << 27) | (stride << 16) | (two_ant << 12) | (tap << 8) | ((track & 0x0fu) << 4) | ant_mask |
                     (catchup ? S2_DEMOD_RSP_CATCHUP : 0u) | (keepsh ? S2_DEMOD_RSP_KEEP_SHIFT : 0u) |
                     (g_ofdm_dem.slip ? S2_DEMOD_RSP_SLIP : 0u) | (g_ofdm_dem.level ? S2_DEMOD_RSP_LEVEL : 0u) |
                     (hold ? S2_DEMOD_RSP_GAIN_HOLD : 0u);
        send_rsp(&rsp);

        /* Stage 2: Pre-stream autonomous warm-start */
        struct midstream_agc agc;
        midstream_ctl_init(&agc);
        struct s2_auto_fe fe;
        float    c_tmp[4], g_tmp[4], bp_tmp[4];
        int      good_tmp[4];
        uint8_t  ph_tmp[4];
        uint32_t idx_tmp[4];
        uint32_t rd_samp = 0u;
        (void)s2_rxdfe_read_wr_samp(rx_ring_base, rx_ring_len, ring_mask, is_door2, &rd_samp);
        rd_samp &= ~3u;
        if (do_auto_fe) {
            s2_auto_fe_init(&fe, ant_mask);
            fe.use_dsp_nco  = 1u;
            fe.tick_stride  = 4u;
            fe.agc_peaks    = agc_peaks;
            fe.gain_hold    = hold;
            fe.gain_hold_db = hold_db;
            g_dsp_nco_fs_hz = fe.fs_hz;
            if (fe.dsp_nco_base_hz != 0) {
                s2_dsp_nco_set_hz_q4(fe.dsp_nco_base_hz << 4);
            }
            if (hold) {
                fe.agc_a0.gain_db = fe.agc_a1.gain_db = fe.agc_a2.gain_db = fe.agc_a3.gain_db = hold_db;
                fe.agc_a0.lna_high = fe.agc_a1.lna_high = fe.agc_a2.lna_high = fe.agc_a3.lna_high =
                    (hold_db >= S2_AGC_LNA_HI_MIN) ? 1u : 0u;
                s2_auto_apply_gain(fe.ant_mask, hold_db);
                fe.agc_updates++;
            } else {
                for (uint32_t ag = 0u; ag < 12u; ag++) {
                    uint32_t base_a = 0u;
                    (void)s2_rxdfe_read_wr_samp(rx_ring_base, rx_ring_len, ring_mask, is_door2, &base_a);
                    base_a &= ~3u;
                    uint32_t ta_w = cm7_cycles();
                    while ((uint32_t)(cm7_cycles() - ta_w) < 8u * 416000u) {
                        (void)s2_dwc3_poll(&g_usb);
                        uint32_t ws = 0u;
                        if (s2_rxdfe_read_wr_samp(rx_ring_base, rx_ring_len, ring_mask, is_door2, &ws)) {
                            if (((ws - base_a) & ring_mask) >= 4u * S2_OFDM_TSYM) break;
                        }
                    }
                    cm7_dsb();
                    s2_auto_fe_measure_rms(&fe, rx_ring_base, ring_mask, base_a, 4u * S2_OFDM_TSYM);
                    uint32_t rms_c = 0u, pk_c = 0u, ov_lo = 0u, ov_hi = 0u;
                    if (fe.fmt_4x8b || fe.fmt_4x16p) {
                        const uint32_t rm[4] = { fe.rms_a0, fe.rms_a1, fe.rms_a2, fe.rms_a3 };
                        const uint32_t pk[4] = { fe.peak_a0, fe.peak_a1, fe.peak_a2, fe.peak_a3 };
                        const uint32_t ov[4] = { fe.over_a0, fe.over_a1, fe.over_a2, fe.over_a3 };
                        for (uint32_t a = 0u; a < 4u; a++) {
                            if (rm[a] > rms_c) rms_c = rm[a];
                            if (pk[a] > pk_c)  pk_c  = pk[a];
                            if ((ov[a] & 0xffffu) > ov_lo) ov_lo = ov[a] & 0xffffu;
                            if ((ov[a] >> 16) > ov_hi)     ov_hi = ov[a] >> 16;
                        }
                        if (fe.fmt_4x8b) {
                            rms_c *= S2_AGC_8B_RMS_MUL;
                            pk_c  *= S2_AGC_8B_PK_MUL;
                        }
                    } else {
                        rms_c = (fe.rms_a3 > fe.rms_a2) ? fe.rms_a3 : fe.rms_a2;
                        pk_c  = (fe.peak_a3 > fe.peak_a2) ? fe.peak_a3 : fe.peak_a2;
                        ov_lo = ((fe.over_a3 & 0xffffu) > (fe.over_a2 & 0xffffu)) ? (fe.over_a3 & 0xffffu) : (fe.over_a2 & 0xffffu);
                        ov_hi = ((fe.over_a3 >> 16) > (fe.over_a2 >> 16)) ? (fe.over_a3 >> 16) : (fe.over_a2 >> 16);
                    }
                    int changed = 0;
                    if ((fe.fmt_4x8b || fe.fmt_4x16p) && s2_amt_lite_active()) {
                        struct s2_agc_ch *chs[4] = { &fe.agc_a0, &fe.agc_a1, &fe.agc_a2, &fe.agc_a3 };
                        const uint32_t rm[4] = { fe.rms_a0, fe.rms_a1, fe.rms_a2, fe.rms_a3 };
                        const uint32_t pk[4] = { fe.peak_a0, fe.peak_a1, fe.peak_a2, fe.peak_a3 };
                        const uint32_t ov[4] = { fe.over_a0, fe.over_a1, fe.over_a2, fe.over_a3 };
                        const uint32_t rm_mul = fe.fmt_4x8b ? S2_AGC_8B_RMS_MUL : 1u;
                        const uint32_t pk_mul = fe.fmt_4x8b ? S2_AGC_8B_PK_MUL  : 1u;
                        int chg[4] = { 0, 0, 0, 0 };
                        for (uint32_t a = 0u; a < 4u; a++) {
                            chs[a]->settle_hold  = 0u;
                            chs[a]->lna_cd       = 0u;
                            chs[a]->panic_streak = 3u;
                            chg[a] = agc_peaks
                                   ? s2_agc_ch_tick_peaks_dt(chs[a], rm[a] * rm_mul, ov[a], 1u)
                                   : s2_agc_ch_tick(chs[a], rm[a] * rm_mul, pk[a] * pk_mul);
                        }
                        if (chg[0] || chg[1]) {
                            s2_auto_apply_gain_pair(0x03u, fe.agc_a0.gain_db, fe.agc_a1.gain_db);
                            fe.agc_updates++;
                            changed = 1;
                        }
                        if (chg[2] || chg[3]) {
                            s2_auto_apply_gain_pair(0x0cu, fe.agc_a2.gain_db, fe.agc_a3.gain_db);
                            fe.agc_updates++;
                            changed = 1;
                        }
                    } else {
                        fe.agc_a2.settle_hold  = 0u;
                        fe.agc_a2.lna_cd       = 0u;
                        fe.agc_a2.panic_streak = 3u;
                        changed = agc_peaks
                                ? s2_agc_ch_tick_peaks_dt(&fe.agc_a2, rms_c, ov_lo | (ov_hi << 16), 1u)
                                : s2_agc_ch_tick(&fe.agc_a2, rms_c, pk_c);
                        if (changed) {
                            fe.agc_a0.gain_db = fe.agc_a1.gain_db = fe.agc_a3.gain_db = fe.agc_a2.gain_db;
                            fe.agc_a0.lna_high = fe.agc_a1.lna_high = fe.agc_a3.lna_high = fe.agc_a2.lna_high;
                            s2_auto_apply_gain(fe.ant_mask, fe.agc_a2.gain_db);
                            fe.agc_updates++;
                        }
                    }
                    if (!changed) break;
                    uint32_t t_set = cm7_cycles();
                    while ((uint32_t)(cm7_cycles() - t_set) < 12u * 416000u) {
                        (void)s2_dwc3_poll(&g_usb);
                    }
                }
            }
            (void)s2_rxdfe_read_wr_samp(rx_ring_base, rx_ring_len, ring_mask, is_door2, &rd_samp);
            rd_samp &= ~3u;
            uint32_t t_acq = cm7_cycles();
            while ((uint32_t)(cm7_cycles() - t_acq) < 50u * 416000u) {
                (void)s2_dwc3_poll(&g_usb);
                uint32_t wr_s = 0u;
                if (s2_rxdfe_read_wr_samp(rx_ring_base, rx_ring_len, ring_mask, is_door2, &wr_s)) {
                    if (((wr_s - rd_samp) & ring_mask) >= 18u * S2_OFDM_TSYM) {
                        cm7_dsb();
                        if (s2_auto_cp_acquire(&fe, rx_ring_base, ring_mask, rd_samp, &rd_samp, wr_s)) {
                            s2_dsp_nco_set_hz_q4((fe.hw_nco_hz - fe.nco_hz) << 4);
                        }
                        break;
                    }
                }
            }
            g_ofdm_dem.clip_mask = fe.clip_mask;
            g_ap_csi_nco_hz      = fe.nco_hz;
            g_ap_csi_gain_db[0]  = fe.agc_a0.gain_db; g_ap_csi_gain_db[1] = fe.agc_a1.gain_db;
            g_ap_csi_gain_db[2]  = fe.agc_a2.gain_db; g_ap_csi_gain_db[3] = fe.agc_a3.gain_db;
#ifdef S2_AP_LEVEL
            s2_level_note(&fe);
#endif
            g_ap_csi_rms[0]      = fe.rms_a0; g_ap_csi_rms[1] = fe.rms_a1;
            g_ap_csi_rms[2]      = fe.rms_a2; g_ap_csi_rms[3] = fe.rms_a3;
            if (ants == 4u && fe.dc_q4_valid) {
                s2_demod_set_dc_4ant(fe.dc_q4, is_door2 ? 0u : (do_shl3 ? 4u : 3u));
            }
            if (g_ofdm_dem.dc_skip) g_ofdm_dem.dc_q8 = s2_dc_q8(fe.nco_hz);
        }

        /* (c) Zero-stall stream entry: do NOT block 2.36 ms in a synchronous warm-start inside the
         * 2.43 ms RXDFE ring (which lapped the ring and destroyed s2_auto_cp_acquire's mod-1056 lock!).
         * Instead, enter the streaming loop immediately on the exact acquired CP boundary; bank 0
         * detects `sh` (~450 us) and CP builds initial weights asynchronously (~1.76 ms) in parallel! */
        s2_demod_bank_clear(0u);
        s2_demod_bank_clear(1u);
        g_ofdm_dem.need_lock_flag = 1u;
        struct s2_catchup     cu = { catchup, 1u };
        struct s2_keep        kp = { keepsh, 0u, 0u, 0 };
#ifdef S2_AP_RELOCK
        s2_relock_stop(&g_relock);
        g_relock.on    = (ants == 4u && do_auto_fe && !(c->a0 & S2_DEMOD_NO_RELOCK)) ? 1u : 0u;
        g_relock.known = g_relock.used = g_relock.good_run = 0u;
        g_relock.found = g_relock.moved = g_relock.held = 0u;
        g_s2_shift_hint = 0;
#endif
        struct s2_track_guard tg = { 0u, 0u, 0u, 0u, 0u, 0u };
        const uint32_t        track_asked = track;     /* what the host asked: the guard's dropped bits come back to it */
        {
            uint32_t ws = 0u;
            if (s2_rxdfe_read_wr_samp(rx_ring_base, rx_ring_len, ring_mask, is_door2, &ws)) {
                uint32_t lag = (ws - rd_samp) & ring_mask;
                if (lag >= ring_samps - 2048u) {
                    rd_samp = ((ws - 2u * stride) & ring_mask) & ~3u;
                    g_dsp_nco_phase = 0u;
                } else if (lag > 3u * stride) {
                    uint32_t adv = ((lag - 2u * stride) / stride) * stride;
                    rd_samp = (rd_samp + adv) & ring_mask;
                    g_dsp_nco_phase += adv * g_dsp_nco_step;
                }
            }
        }

        uint32_t cur_b        = 0u;
        uint32_t sent_chunks  = 0u;
        uint32_t usb_drops    = 0u;
        uint32_t overruns     = 0u;
        uint32_t dma_slot     = 3u; /* 0..2 while DWC3 TX DMA owns tx_buf[dma_slot], 3=idle */
        uint32_t prev_slot    = 3u; /* completed chunk k-1 slot awaiting USB TX at b==1 */
        uint32_t cur_slot     = 0u; /* active chunk k slot */
        uint32_t max_proc_us  = 0u;
        uint32_t total_us     = 0u;
        uint32_t rem_cyc      = 0u;
        uint64_t sum_ap_us    = 0ULL;
        uint64_t sum_dsp_us   = 0ULL;
        uint64_t sum_proc_us  = 0ULL;
        uint32_t relock_cd    = 0u;
        uint32_t low_cp_chunks = 0u;
        uint32_t no_good_chunks = 0u;
        int32_t  pi_slip_pend = 0;
        int32_t  cp_anchor_pend = 0;
        uint32_t cp_anchor_cd   = 0u;
        uint32_t prev_cyc      = cm7_cycles();
        uint32_t last_bank_cyc = prev_cyc;
        int      stream_err    = 0;
        int      ring_lapped   = 0;
        volatile uint32_t *fr = (volatile uint32_t *)(uintptr_t)0x733f0200u;
        fr[0] = 0x53324652u; /* "S2FR" */
        fr[1] = 0xffffffffu; /* first_ovr_k */
        fr[2] = 0u;          /* first_ovr_b */
        fr[3] = 0u;          /* first_ovr_lag */
        fr[4] = 0u;          /* first_ovr_rd */
        fr[5] = 0u;          /* first_ovr_wr */
        fr[6] = 0u;          /* total_g_jumped */
        fr[7] = 0u;          /* total_pi_slips */
        fr[8] = 0u;          /* total_skip_ahead */
        fr[9] = 0u;          /* total_restarts */
        fr[10] = 0u;         /* total_usb_drops */
        uint32_t gj_stream0   = g_dem_g_jumped_cnt;
        uint32_t pi_slip_cnt  = 0u;
        uint32_t skip_ah_cnt  = 0u;
        uint32_t restart_cnt  = 0u;
        uint32_t chunks_done  = 0u;
        S2_RXLOG_RESET();

        for (uint32_t k = 0u; k < num_chunks; k++) {
            (void)s2_dwc3_poll(&g_usb);
            if (!g_usb.ep1_in_busy) dma_slot = 3u;
            /* Always pick a tx_buf slot not currently owned by USB DMA or pending prev_slot. */
            cur_slot = 0u;
            for (uint32_t s = 0u; s < 3u; s++) {
                if (s != prev_slot && s != dma_slot) {
                    cur_slot = s;
                    break;
                }
            }
            uint32_t tx_addr          = tx_buf[cur_slot];
            uint32_t chunk_start_samp = rd_samp;
            uint32_t dsp_cyc          = 0u;
            uint32_t ap_cyc           = 0u;
            uint32_t proc_cyc         = 0u;
            uint32_t gj_k0            = g_dem_g_jumped_cnt;
            uint32_t nb_k             = 0u;
            uint32_t good_k           = 0u;

            for (uint32_t b = 0u; b < 8u; b++) {
                /* Apply even-sample slips from demod PI loop, CP-center anchor, or host */
                int32_t s_tot = agc.pending_slip + pi_slip_pend;
                agc.pending_slip = 0;
                pi_slip_pend     = 0;
                s_tot &= ~1; /* keep 16-byte DDMA alignment */
                g_dem_bank[cur_b].cp_ref_shift = 0;
                if (s_tot != 0) {
                    rd_samp = (uint32_t)((int32_t)rd_samp + s_tot) & ring_mask;
                    g_dsp_nco_phase += (uint32_t)s_tot * g_dsp_nco_step;
                    pi_slip_cnt++;
                    s2_demod_moved(s_tot);
                    S2_RXLOG_MOVED(s_tot, g_ofdm_dem.sym_in + g_dem_idx_off + 4u);
                } else if (cp_anchor_pend != 0 && g_ofdm_dem.weights_valid &&
                           g_dem_w_step < 0 && g_dem_w_dirty == 0u &&
                           (!g_ap_cp_mrc_on || !s2_cp_mrc_ctrl_ap()->active_build)) {
                    int32_t cp_s = cp_anchor_pend;
                    cp_anchor_pend = 0;
                    rd_samp = (uint32_t)((int32_t)rd_samp + cp_s) & ring_mask;
                    g_dsp_nco_phase += (uint32_t)cp_s * g_dsp_nco_step;
                    s2_demod_centered(cp_s);
                    g_dem_bank[cur_b].cp_ref_shift = (int8_t)cp_s;
                    pi_slip_cnt++;
                    S2_RXLOG_MOVED(cp_s, g_ofdm_dem.sym_in + g_dem_idx_off + 4u);
                }

                uint32_t t_wait = cm7_cycles();
                int timed_out = 1;
                while ((uint32_t)(cm7_cycles() - t_wait) < 100u * 416000u) {
                    (void)s2_dwc3_poll(&g_usb);
                    midstream_ctl_poll(&agc);
                    if (!g_usb.configured) { stream_err = -10; break; }
                    uint32_t wr_samp = 0u;
                    if (s2_rxdfe_read_wr_samp(rx_ring_base, rx_ring_len, ring_mask, is_door2, &wr_samp)) {
                        uint32_t avail   = (wr_samp - rd_samp) & ring_mask;
                        if (avail >= ring_samps - 4096u) {
                            /* Ring overrun or rd wrapped ahead of wr: immediately resync behind live wr_samp
                             * so we NEVER blast through stale ring memory ahead of the hardware DMA! */
                            if (fr[1] == 0xffffffffu) {
                                fr[1] = k;
                                fr[2] = b;
                                fr[3] = 0x40000000u | avail;
                                fr[4] = rd_samp;
                                fr[5] = wr_samp;
                            }
                            overruns++;
                            ring_lapped = 1;
                            rd_samp = ((wr_samp - 2u * stride) & ring_mask) & ~3u;
                            g_dsp_nco_phase = 0u;
                            last_bank_cyc = cm7_cycles();
                        } else if (avail >= batch_samps + (is_door2 ? 4u : 0u)) {
                            timed_out = 0;
                            break;
                        }
                    }
                }
                if (stream_err != 0 || timed_out) {
                    if (stream_err == 0) stream_err = -11;
                    break;
                }
                cm7_dsb();

                if (b == 0u) {
                    uint32_t now_cyc = cm7_cycles();
                    if (k == 0u) {
                        prev_cyc = now_cyc;
                    } else {
                        uint32_t dt = (uint32_t)(now_cyc - prev_cyc) + rem_cyc;
                        total_us += dt / 416u;
                        rem_cyc   = dt % 416u;
                        prev_cyc  = now_cyc;
                    }
                }

                uint32_t t_sub0 = cm7_cycles();
                uint32_t src0, len0, src1, len1, p16_pad = 0u;
                if (is_door2) {
                    /* Door 2 planar 16-bit is 4 B/sample: align DDMA_IN down to 4 samples (16 B) and
                     * pass pad (0 or 2 samples) to OP_OFDM_ZIP_4ANT so +-2 sample slips stay 16B aligned! */
                    uint32_t rd_aln = rd_samp & ~3u;
                    p16_pad         = rd_samp - rd_aln;
                    uint32_t copy_s = (batch_samps + p16_pad + 3u) & ~3u;
                    uint32_t tail_s = ring_samps - rd_aln;
                    src0 = rx_ring_base + (rd_aln << 2);
                    len0 = (tail_s >= copy_s) ? (copy_s << 2) : (tail_s << 2);
                    src1 = rx_ring_base;
                    len1 = (tail_s >= copy_s) ? 0u : ((copy_s - tail_s) << 2);
                } else {
                    uint32_t tail_samps = ring_samps - rd_samp;
                    src0 = rx_ring_base + (rd_samp << 3);
                    len0 = (tail_samps >= batch_samps) ? (batch_samps << 3) : (tail_samps << 3);
                    src1 = rx_ring_base;
                    len1 = (tail_samps >= batch_samps) ? 0u : ((batch_samps - tail_samps) << 3);
                }

                /* Check ring overrun & full-lap (>2.04 ms elapsed since prev bank) before advancing rd_samp */
                {
                    uint32_t bank_dt_cyc = (uint32_t)(t_sub0 - last_bank_cyc);
                    last_bank_cyc = t_sub0;
                    uint32_t wr_samp2 = 0u;
                    if (s2_rxdfe_read_wr_samp(rx_ring_base, rx_ring_len, ring_mask, is_door2, &wr_samp2)) {
                        uint32_t lag = (wr_samp2 - rd_samp) & ring_mask;
                        int is_lap = (k > 0u || b > 0u) && (bank_dt_cyc > 850000u); /* >2.04 ms vs 2.43 ms ring */
                        if (is_lap || lag > ring_samps - 4096u || lag < batch_samps) {
                            if (fr[1] == 0xffffffffu) {
                                fr[1] = k;
                                fr[2] = b;
                                fr[3] = is_lap ? (0x80000000u | (bank_dt_cyc / 416u)) : lag;
                                fr[4] = rd_samp;
                                fr[5] = wr_samp2;
                            }
                            overruns++;
                            if (is_lap || lag > ring_samps - 4096u) {
                                ring_lapped = 1;
                            }
                        }
                    }
                }
                rd_samp = (rd_samp + batch_samps) & ring_mask;

                uint32_t prev_b  = cur_b ^ 1u;
                uint32_t pkt_axi = tx_addr + (b * 4u) * (uint32_t)sizeof(struct s2_ofdm_sym_pkt);
                uint32_t td0 = cm7_cycles();
                s2_demod_kick_bank_async(mb, cur_b, src0, len0, src1, len1,
                                         4u, stride, cp_skip, ants, ant_word_off, do_shl3,
                                         1u, pkt_axi,
                                         is_door2 ? S2_DOOR2_LANE_STRIDE : 0u, p16_pad);

                /* CONCURRENTLY on AP: process Bank `prev_b` while DSP executes Bank `cur_b`!
                 * Never block on CP weight build inside the live streaming loop (allow_sync_wait=0). */
                int32_t slip_sub = 0;
                if (b == 1u) {      /* the bank worked on next is the chunk's first */
                    S2_RXLOG_TAKE(&g_ofdm_dem, do_auto_fe ? &fe : 0, k, g_dem_idx_off, c->a0 >> S2_DEMOD_TRACK_SHIFT, track,
                                  tg.prev_bad, g_ap_cp_mrc_on, g_ap_share_q8, overruns, restart_cnt, skip_ah_cnt,
                                  (uint32_t)sum_proc_us, (uint32_t)sum_ap_us, (uint32_t)sum_dsp_us);
                }
                (void)s2_demod_ap_process_bank(prev_b, ants, 0, c_tmp, g_tmp, good_tmp,
                                               ph_tmp, bp_tmp, idx_tmp, &slip_sub, &ap_cyc);
                pi_slip_pend += slip_sub;
                for (uint32_t gi = 0u; gi < 4u; gi++) if (good_tmp[gi]) good_k++;

                int drc = dsp_wait_done_poll_usb(mb);
                dsp_cyc += cm7_cycles() - td0;
                if (drc != 0) { stream_err = drc; break; }

                if (!g_dem_gtbls_uploaded) {
#ifdef S2_AP_RELOCK
                    g_s2_shift_hint = s2_relock_shift(&g_relock, &fe);
#endif
                    drc = s2_demod_lock_and_gather_bank(mb, cur_b, ants, &dsp_cyc, &ap_cyc);
                    if (drc != 0) { stream_err = drc; break; }
                    s2_keep_detected(&kp, do_auto_fe ? fe.nco_hz : 0);
                }

                /* At b == 1 of chunk k >= 1, DSP just finished the final ROT_SLICE (b=7) of chunk k-1
                 * directly into tx_buf[prev_slot] -> kick async USB 3.0 TX with bounded wait so a
                 * host scheduling / SD-card stall never freezes AP, wraps RXDFE, or drops PHY lock! */
                if (k >= 1u && b == 1u && prev_slot < 3u) {
                    uint32_t t_u0 = cm7_cycles();
                    while (g_usb.ep1_in_busy && g_usb.configured &&
                           (uint32_t)(cm7_cycles() - t_u0) < 250u * 416u) {
                        (void)s2_dwc3_poll(&g_usb);
                    }
                    if (!g_usb.configured) {
                        stream_err = -2;
                        break;
                    }
                    if (!g_usb.ep1_in_busy) {
                        dma_slot = 3u;
                        cm7_dsb();
                        if (s2_dwc3_bulk_tx_start(&g_usb, tx_buf[prev_slot], tx_chunk_sz) != 0) {
                            stream_err = -1;
                            break;
                        }
                        dma_slot = prev_slot;
                        sent_chunks++;
                    } else {
                        /* Host USB IN stalled >250 us: drop this chunk and keep demodulator locked! */
                        usb_drops++;
                        g_dem_skip_note |= S2_OFDM_SYM_FLAG_SKIP;
                    }
                }

                cur_b ^= 1u;
                proc_cyc += cm7_cycles() - t_sub0;
            }
            if (stream_err != 0) break;

            uint32_t proc_us = proc_cyc / 416u;
            /* Exclude chunk 0 cold-start lock/bootstrap from steady-state max_proc_us */
            if (k >= 1u && proc_us > max_proc_us) max_proc_us = proc_us;
            sum_proc_us += proc_us;
            sum_ap_us   += ap_cyc / 416u;
            sum_dsp_us  += dsp_cyc / 416u;

            const uint32_t cp_acq_thr  = s2_cp_coh_acq_thr(ants);
            const uint32_t cp_lock_thr = s2_cp_coh_lock_thr(ants);
            const int shift_wrong = s2_keep_chunk(&kp, good_k, !do_auto_fe || fe.cp_coh_q10 >= cp_lock_thr);
            if (good_k >= 4u) {
                no_good_chunks = 0u;
            } else if (no_good_chunks < 60000u) {
                no_good_chunks++;
            }
            int ck_restarted = 0;
            const int ck_was_lapped = ring_lapped;
            if (relock_cd > 0u) relock_cd--;
            if (cp_anchor_cd > 0u) cp_anchor_cd--;
            /* S2_USB_OP_REACQ (the host's watchdog, view/reacq.h): what a restart of the stream would do, without the tune
             * and without stopping: the demodulator anew (no kept shift, no weights), the gain back towards the last good
             * one, and a CP acquisition from the ring right in this chunk instead of the next 80 ms try. */
            int host_reacq = 0;
            if (agc.reacq_req) {
                agc.reacq_req = 0u;
                host_reacq    = do_auto_fe ? 1 : 0;
                if (do_auto_fe) {
                    (void)s2_agc_back(&fe);
                    fe.over_lock = 0u;
                    fe.state     = 1u;
                    fe.acq_cd    = 0u;
                }
                s2_demod_restart(mb, cur_b ^ 1u, ants, 0);
                kp.verified     = 0u;
                kp.pending      = 0u;
                ck_restarted    = 1;
                s2_demod_bank_clear(0u);
                s2_demod_bank_clear(1u);
                g_ofdm_dem.need_lock_flag = 1u;
                relock_cd      = 0u;
                low_cp_chunks  = 400u;          /* as a lost boundary: the searching branch below */
                no_good_chunks = 0u;
                cp_anchor_pend = 0;
                cp_anchor_cd   = 0u;
            }
            if (do_auto_fe) {
                if (ring_lapped) {
                    uint32_t wr_s_fe = rd_samp;
                    (void)s2_rxdfe_read_wr_samp(rx_ring_base, rx_ring_len, ring_mask, is_door2, &wr_s_fe);
                    if (relock_cd == 0u) {
                        /* Force reacquire after a DMA ring lap once cooldown allows */
                        fe.state       = 1u;
                        fe.acq_cd      = 0u;
                        cp_anchor_pend = 0;
                    } else {
                        /* Inside relock cooldown: resync rd_samp cleanly behind live wr_samp without thrashing.
                         * Note: when lag >= ring_samps/2 (rd wrapped ahead of wr!), we MUST pull rd_samp back
                         * behind wr_s_fe immediately — otherwise every subsequent bank exits wait immediately
                         * and trips overruns++ in an infinite death spiral! */
                        uint32_t lag = (wr_s_fe - rd_samp) & ring_mask;
                        if (lag >= (ring_mask >> 1)) {
                            rd_samp = ((wr_s_fe - 2u * stride) & ring_mask) & ~3u;
                            g_dsp_nco_phase = 0u;
                        } else if (lag > 4u * stride) {
                            uint32_t skip = (lag - 2u * stride) / stride;
                            rd_samp = (rd_samp + skip * stride) & ring_mask;
                            g_dsp_nco_phase += (skip * stride) * g_dsp_nco_step;
                        }
                        last_bank_cyc = cm7_cycles();
                        ring_lapped   = 0;
                    }
                }
                /* Pilot-driven phase-continuous CEVA-XC DSP NCO runs every chunk (< 1 us, zero SHARERAM reads!)
                 * Require >= 4 good symbols in chunk AND active TRACK state + valid CP coherence so failed
                 * ACQ scans (which write max-of-528-offsets peak into cp_coh_q10) never walk NCO away! */
                if (!ring_lapped && g_ofdm_dem.locked && g_ofdm_dem.bad_streak == 0u &&
                    good_k >= 4u && g_ofdm_dem.sym_in >= 32u &&
                    (!do_auto_fe || (fe.state == 2u && fe.cp_coh_q10 >= cp_lock_thr))) {
                    float cfo = g_ofdm_dem.cfo_hz;
                    if (s2_fabsf(cfo) >= 8.0f && s2_fabsf(cfo) <= 12000.0f) {
                        /* Damped closed-loop phase-continuous DSP NCO (0.08/chunk, 0 HW resets!) */
                        int32_t dq4 = (int32_t)(cfo * 1.28f);
                        if (dq4 == 0) dq4 = (cfo > 0.0f) ? 1 : -1;
                        s2_dsp_nco_set_hz_q4(g_dsp_nco_hz_q4 + dq4);
                    }
                    fe.nco_hz       = fe.hw_nco_hz - (g_dsp_nco_hz_q4 >> 4);
                    fe.cfo_resid_hz = (int32_t)cfo;
                }
                /* Stage D0.4 MOVE_MAX = 6.0 gap guard: large post-gap timing jump forces immediate CP re-anchor */
                int jump_reanchor = 0;
                if (g_ofdm_dem.timing_jump_req) {
                    g_ofdm_dem.timing_jump_req = 0u;
                    if (relock_cd == 0u) {
                        fe.state       = 1u;
                        fe.acq_cd      = 0u;
                        low_cp_chunks  = 80u;
                        cp_anchor_pend = 0;
                        jump_reanchor  = 1;
                    }
                }
                int relock_found = 0;
#ifdef S2_AP_RELOCK
                s2_relock_note(&g_relock, good_k, fe.cp_coh_q10 >= cp_lock_thr && g_ofdm_dem.evm_avg < 0.30f,
                               g_ofdm_dem.sh, &fe);
                if (ring_lapped || host_reacq) {
                    s2_relock_stop(&g_relock);
                } else {
                    uint32_t wr_look = 0u;
                    if (s2_rxdfe_read_wr_samp(rx_ring_base, rx_ring_len, ring_mask, is_door2, &wr_look))
                        relock_found = s2_relock_chunk(&g_relock, &fe, rx_ring_base, ring_mask, wr_look, rd_samp,
                                                       &low_cp_chunks, no_good_chunks, g_ofdm_dem.evm_avg,
                                                       g_ofdm_dem.locked);
                }
                g_s2_relock_counts = s2_relock_counts(&g_relock);
#endif
                /* SHARERAM RMS + CP coherence/early-late tick runs every 4 chunks (5 ms) or on ring_lapped / jump! */
                if (relock_found || ring_lapped || jump_reanchor || host_reacq || ((k & 3u) == 0u)) {
                    if (g_ap_cp_mrc_on) {
                        volatile struct s2_cp_mrc_ctrl *mc = s2_cp_mrc_ctrl_ap();
                        fe.cp_build_us = mc->last_build_cyc / 416u;
                        fe.cp_builds   = mc->build_cnt;
                    }
                    fe.share_q8 = g_ap_share_q8;
                    uint32_t prev_lna_mask = (fe.agc_a0.lna_high ? 1u : 0u) |
                                             (fe.agc_a1.lna_high ? 2u : 0u) |
                                             (fe.agc_a2.lna_high ? 4u : 0u) |
                                             (fe.agc_a3.lna_high ? 8u : 0u);
                    (void)s2_agc_over_note(&fe, g_ofdm_dem.evm_avg, g_ofdm_dem.lost_ref || !g_ofdm_dem.locked);
                    uint32_t wr_s_fe = rd_samp;
                    (void)s2_rxdfe_read_wr_samp(rx_ring_base, rx_ring_len, ring_mask, is_door2, &wr_s_fe);
                    const uint32_t max_no_good = (g_ofdm_dem.weights_valid && g_ofdm_dem.sym_in >= 2048u) ? 400u : 24u;
                    /* Allow coasting up to 500 ms through snowy -8..-4.5 dB video (matching host snow-through);
                     * only trigger fast 40 ms relock on severe off-boundary ISI (> -4.5 dB EVM, or > -6 dB with
                     * >= 8 consecutive no-good chunks)! */
                    const int severe_isi = (g_ofdm_dem.evm_avg > 0.35f) ||
                                           (g_ofdm_dem.evm_avg > 0.25f && no_good_chunks >= 8u);
                    const uint32_t max_low_cp  = (g_ofdm_dem.weights_valid && g_ofdm_dem.sym_in >= 2048u)
                                               ? (severe_isi ? 32u : 400u) : 24u;
                    if (!relock_found && !ring_lapped && !jump_reanchor && !host_reacq && g_ofdm_dem.locked &&
                        no_good_chunks < max_no_good && low_cp_chunks < max_low_cp) {
                        uint32_t dummy_rd = rd_samp;
                        fe.allow_acq = 0u; /* Never waste CP-acq time while locked/coasting! */
                        s2_auto_fe_tick(&fe, rx_ring_base, ring_mask, chunk_start_samp, &dummy_rd, wr_s_fe,
                                        overruns, proc_us, sent_chunks + 1u);
                        uint32_t cur_lna_mask = (fe.agc_a0.lna_high ? 1u : 0u) |
                                                (fe.agc_a1.lna_high ? 2u : 0u) |
                                                (fe.agc_a2.lna_high ? 4u : 0u) |
                                                (fe.agc_a3.lna_high ? 8u : 0u);
                        /* Following takes the step with the next bank; a new reference would turn its frame */
                        if (cur_lna_mask != prev_lna_mask &&
                            !(ants == 4u && g_ap_cp_mrc_on && (g_ofdm_dem.track & S2_DEMOD_TRACK_FOLLOW))) {
                            /* LNA regime switch shifts carrier phase: slope-preserving pref reseed + flush
                             * pre-switch CP ring slots; normal VGA gain steps scale smoothly without reseeding! */
                            g_ofdm_dem.reseed_pending = 1u;
                            g_ofdm_dem.need_rec_build = 4u;
                            g_dem_flush_ring_req      = 1u;
                        }
                        if (fe.cp_coh_q10 < cp_lock_thr) {
                            low_cp_chunks += 4u;
                        } else {
                            /* Leaky decay so one noisy 4-sym CP spike never wipes out a real CP-loss count */
                            low_cp_chunks = (low_cp_chunks > 8u) ? (low_cp_chunks - 8u) : 0u;
                        }
                        if (dummy_rd != rd_samp && cp_anchor_cd == 0u && cp_anchor_pend == 0 &&
                            g_ofdm_dem.weights_valid && g_ofdm_dem.bad_streak == 0u &&
                            g_dem_w_step < 0 && g_dem_w_dirty == 0u) {
                            int32_t d = (int32_t)((dummy_rd - rd_samp) & ring_mask);
                            if (d > (int32_t)(ring_samps >> 1)) d -= (int32_t)ring_samps;
                            if (d == 2 || d == -2) {
                                cp_anchor_pend = d;
                                cp_anchor_cd   = 64u; /* >= 80 ms spacing between +-2 CP-centering steps */
                            }
                        }
                    } else {
                        /* Always anchor fe_base 18 symbols behind live wr_s_fe (19,008 < ring_samps/2),
                         * guaranteeing full 16-symbol (+6 dB) tone-cancelled CP acquire AND clean mod-1056
                         * advance without ever lapping the 65,536-sample RXDFE ring! Keep AGC/tap tick
                         * strictly behind wr_s_fe (34 syms back) so RMS never reads ahead of live DMA. */
                        uint32_t tick_base = ((wr_s_fe - 34u * stride) & ring_mask) & ~3u;
                        uint32_t fe_base   = ((wr_s_fe - 18u * stride) & ring_mask) & ~3u;
                        uint32_t dummy_rd  = rd_samp;
                        fe.allow_acq = 0u;
                        s2_auto_fe_tick(&fe, rx_ring_base, ring_mask, tick_base, &dummy_rd, wr_s_fe,
                                        overruns, proc_us, sent_chunks + 1u);
                        int acq_ok = 0;
                        int did_acq = 0;
                        uint32_t t_acq_done = 0u;
#ifdef S2_AP_RELOCK
                        if (relock_found) {
                            rd_samp       = g_relock.at;
                            fe.nco_hz     = fe.nco_init_hz - g_relock.cfo_hz;
                            fe.cfo_resid_hz = g_relock.cfo_hz;
                            fe.cp_coh_q10 = cp_acq_thr;
                            fe.state      = 2u;
                            fe.loss_ticks = 0u;
                            fe.lock_ticks = 2u;
                            fe.acq_cd     = 64u;
                            relock_cd     = 0u;
                            acq_ok        = 1;
                            t_acq_done    = cm7_cycles();
                        } else
#endif
                        if (relock_cd == 0u && (ring_lapped || jump_reanchor || host_reacq || fe.acq_cd == 0u)) {
                            fe.state = 1u;
                            acq_ok   = s2_auto_cp_acquire(&fe, rx_ring_base, ring_mask, fe_base, &rd_samp, wr_s_fe);
                            t_acq_done = cm7_cycles();
                            fe.acq_cd = 64u; /* retry 2-stage 16-sym CP acquire every 80 ms while searching (~450 us, 0 overruns!) */
                            did_acq  = 1;
                            s2_auto_fe_publish_telem(&fe, overruns, proc_us, sent_chunks + 1u);
                        }
                        /* Relock demod whenever 16-sym CP acquire locks: always re-detect integer shift `sh`
                         * cleanly (stale pre-drop/drifted `sh` must never stick) and preserve mod-1056 boundary! */
                        if (acq_ok && fe.cp_coh_q10 >= cp_acq_thr && relock_cd == 0u) {
                            s2_demod_restart(mb, cur_b ^ 1u, ants, 0);
                            kp.verified     = 0u;
                            kp.pending      = 0u;
                            ck_restarted    = 1;
                            g_dsp_nco_phase = 0u;
                            s2_dsp_nco_set_hz_q4((fe.hw_nco_hz - fe.nco_hz) << 4);
                            s2_demod_bank_clear(0u);
                            s2_demod_bank_clear(1u);
                            g_ofdm_dem.need_lock_flag = 1u;
                            int boundary_lost = 0;
                            {
                                uint32_t dt_us = (cm7_cycles() - t_acq_done) / 416u;
                                uint32_t ws = 0u;
                                if (s2_rxdfe_read_wr_samp(rx_ring_base, rx_ring_len, ring_mask, is_door2, &ws)) {
                                    uint32_t lag = (ws - rd_samp) & ring_mask;
                                    if (dt_us >= 2000u || lag >= ring_samps - 1024u) {
                                        /* Extreme stall wrapped RXDFE ring: snap safely and retry acquire immediately */
                                        rd_samp = ((ws - 2u * stride) & ring_mask) & ~3u;
                                        g_dsp_nco_phase = 0u;
                                        boundary_lost = 1;
                                    } else if (lag > 3u * stride) {
                                        uint32_t adv = ((lag - 2u * stride) / stride) * stride;
                                        rd_samp = (rd_samp + adv) & ring_mask;
                                        g_dsp_nco_phase += adv * g_dsp_nco_step;
                                    }
                                }
                            }
                            last_bank_cyc  = cm7_cycles();
                            relock_cd      = boundary_lost ? 0u : 120u; /* >= 150 ms between clean full relocks */
                            if (boundary_lost) fe.acq_cd = 0u;
                            low_cp_chunks  = boundary_lost ? 400u : 0u;
                            no_good_chunks = 0u;
                            cp_anchor_pend = 0;
                            cp_anchor_cd   = 0u;
                            ring_lapped    = 0;
                        } else {
                            if (ring_lapped || did_acq) {
                                /* Refresh last_bank_cyc after an acquire scan so the next bank never trips the
                                 * 2.04 ms lap timer, and only resync rd_samp on an actual lap or near-lap
                                 * (>57,344 samps) so valid buffered samples are never discarded! */
                                uint32_t ws = 0u;
                                if (s2_rxdfe_read_wr_samp(rx_ring_base, rx_ring_len, ring_mask, is_door2, &ws)) {
                                    uint32_t lag = (ws - rd_samp) & ring_mask;
                                    if (ring_lapped || lag > ring_samps - 8192u) {
                                        rd_samp = ((ws - 2u * stride) & ring_mask) & ~3u;
                                        g_dsp_nco_phase = 0u;
                                    }
                                }
                                last_bank_cyc = cm7_cycles();
                                ring_lapped   = 0;
                            }
                        }
                    }
                    /* Sync clipping mask & CSI snapshot metadata for CP */
                    g_ofdm_dem.clip_mask = fe.clip_mask;
                    if (g_ofdm_dem.weights_valid && !g_ofdm_dem.lost_ref) s2_agc_good_note(&fe, g_ofdm_dem.evm_avg);
                    g_ap_csi_nco_hz      = fe.nco_hz;
                    g_ap_csi_gain_db[0]  = fe.agc_a0.gain_db; g_ap_csi_gain_db[1] = fe.agc_a1.gain_db;
                    g_ap_csi_gain_db[2]  = fe.agc_a2.gain_db; g_ap_csi_gain_db[3] = fe.agc_a3.gain_db;
#ifdef S2_AP_LEVEL
                    s2_level_note(&fe);
#endif
                    g_ap_csi_rms[0]      = fe.rms_a0; g_ap_csi_rms[1] = fe.rms_a1;
                    g_ap_csi_rms[2]      = fe.rms_a2; g_ap_csi_rms[3] = fe.rms_a3;
                    if (ants == 4u && fe.dc_q4_valid) {
                        s2_demod_set_dc_4ant(fe.dc_q4, is_door2 ? 0u : (do_shl3 ? 4u : 3u));
                    }
                }
                if (g_ofdm_dem.dc_skip) g_ofdm_dem.dc_q8 = s2_dc_q8(fe.nco_hz);
            }
            /* Tracking overrun guard: drop heavy refresh level if overrunning repeatedly (first following, if it is on) */
            if (!ck_restarted) {
                const uint32_t fol  = (ants == 4u) ? (track & S2_DEMOD_TRACK_FOLLOW) : 0u;
                const uint32_t kept = s2_track_guard_of(&tg, k, overruns, track, fol ? fol : S2_TRACK_HEAVY);
                if (kept == track && track != track_asked &&
                    s2_track_guard_back(&tg, k, overruns, !g_ofdm_dem.lost_ref) && good_k >= 4u) {
                    tg               = (struct s2_track_guard){ k, overruns, 0u, 0u, k, overruns };
                    track            = track_asked;
                    g_ofdm_dem.track = track;
                    (void)s2_stream_restart(mb, cur_b ^ 1u, ants, &kp, do_auto_fe ? &fe : 0);
                    ck_restarted     = 1;
                } else if (kept != track) {
                    if (fol) tg = (struct s2_track_guard){ k, overruns, 0u, 0u, k, overruns };
                    track            = kept;
                    g_ofdm_dem.track = track;
                    (void)s2_stream_restart(mb, cur_b ^ 1u, ants, &kp, do_auto_fe ? &fe : 0);
                    ck_restarted     = 1;
                }
            }
            /* RECOVER: fast demod restart when pilots return cleanly after losing ref (3.8 ms vs 32 ms) */
            if ((track & S2_DEMOD_TRACK_RECOVER) && g_ofdm_dem.lost_ref &&
                g_ofdm_dem.bad_streak == 0u && good_k >= 16u && !ck_restarted) {
                (void)s2_stream_restart(mb, cur_b ^ 1u, ants, &kp, do_auto_fe ? &fe : 0);
                ck_restarted = 1;
            }
            /* KEEP_SHIFT fallback: if kept shift failed to confirm on a coherent signal, re-detect */
            if (shift_wrong && !ck_restarted) {
                (void)s2_stream_restart(mb, cur_b ^ 1u, ants, &kp, do_auto_fe ? &fe : 0);
                ck_restarted = 1;
            }
            /* Catch-up after reset + skip-ahead before ring overrun mark (preserves frame alignment via sym_idx!) */
            if (catchup || ahead) {
                uint32_t ws = 0u;
                if (s2_rxdfe_read_wr_samp(rx_ring_base, rx_ring_len, ring_mask, is_door2, &ws)) {
                    const uint32_t lag = (ws - rd_samp) & ring_mask;
                    const int ready    = (g_dem_gtbls_uploaded && g_ofdm_dem.weights_valid) ? 1 : 0;
                    const int lapped   = (ring_lapped || ck_was_lapped) ? 1 : 0;
                    uint32_t sk = s2_catchup_end(&cu, ck_restarted, ready, lapped, lag, batch_samps);
                    if (!sk) sk = s2_ahead_skip(ahead, ck_restarted, ready, lapped, lag, ring_samps, batch_samps);
                    if (sk) {
                        pi_slip_pend    += s2_demod_drain(mb, cur_b ^ 1u, ants);
                        rd_samp          = (rd_samp + sk) & ring_mask;
                        g_dsp_nco_phase += sk * g_dsp_nco_step;
                        g_dem_idx_off   += sk / stride;
                        g_dem_skip_note  = S2_OFDM_SYM_FLAG_SKIP;
                        last_bank_cyc    = cm7_cycles();
                        skip_ah_cnt++;
                    }
                }
            }
            if (ck_restarted) restart_cnt++;
            if (k < 16u) {
                volatile uint32_t *fk = fr + 12u + k * 8u;
                fk[0] = proc_us;
                fk[1] = dsp_cyc / 416u;
                fk[2] = ap_cyc / 416u;
                fk[3] = overruns;
                fk[4] = rd_samp;
                fk[5] = ((g_dem_g_jumped_cnt - gj_k0) << 16) | ((nb_k & 0xffu) << 8) | (good_k & 0xffu);
                fk[6] = do_auto_fe ? fe.cp_coh_q10 : 0u;
                fk[7] = (uint32_t)(int32_t)(g_ofdm_dem.timing_err_samps * 1000.0f);
            }
            fr[6] = g_dem_g_jumped_cnt - gj_stream0;
            fr[7] = pi_slip_cnt;
            fr[8] = skip_ah_cnt;
            fr[9] = restart_cnt;
            fr[10] = usb_drops;
            prev_slot = cur_slot;
            chunks_done = k + 1u;
            if (agc.stop_req) break;
        }

        /* Drain the single final chunk (chunks_done - 1) ONCE at end of stream */
        if (stream_err == 0 && chunks_done > 0u && prev_slot < 3u) {
            uint32_t last_b = cur_b ^ 1u;
            int32_t slip_last = 0;
            uint32_t dummy_ap = 0u, dummy_dsp = 0u;
            int nb = s2_demod_ap_process_bank(last_b, ants, 0, c_tmp, g_tmp, good_tmp,
                                              ph_tmp, bp_tmp, idx_tmp, &slip_last, &dummy_ap);
            int drc = 0;
            if (nb) {
                drc = s2_demod_finish_bootstrap_bank(mb, last_b, ants, c_tmp, good_tmp,
                                                     ph_tmp, bp_tmp, idx_tmp, &dummy_dsp, &dummy_ap);
            }
            if (drc == 0) {
                drc = s2_demod_flush_rot_slice(mb, 0u);
                if (drc == 0) drc = s2_demod_flush_rot_slice(mb, 1u);
            }
            if (drc != 0) {
                stream_err = drc;
            } else {
                uint32_t u_spins = 40000000u;
                while (g_usb.ep1_in_busy && g_usb.configured && --u_spins) {
                    (void)s2_dwc3_poll(&g_usb);
                }
                if (g_usb.ep1_in_busy || !g_usb.configured) {
                    stream_err = -2;
                } else {
                    cm7_dsb();
                    if (s2_dwc3_bulk_tx_start(&g_usb, tx_buf[prev_slot], tx_chunk_sz) != 0) {
                        stream_err = -1;
                    } else {
                        sent_chunks++;
                    }
                }
            }
        }

        (void)midstream_ctl_finish(&agc);
        uint32_t drain_spins = 40000000u;
        while (g_usb.ep1_in_busy && g_usb.configured && --drain_spins) {
            (void)s2_dwc3_poll(&g_usb);
        }
        if (stream_err == 0 && (g_usb.ep1_in_busy || !g_usb.configured)) {
            stream_err = -2;
        }
        uint32_t end_dt = (uint32_t)(cm7_cycles() - prev_cyc) + rem_cyc;
        total_us += end_dt / 416u;
        if (!is_door2) s2_rxdfe_stop();
        s2_cp_mrc_set_idle();

        g_demod_status      = (stream_err == 0) ? 0u : (0xe0000180u | (uint32_t)(-stream_err));
        g_demod_chunks      = sent_chunks;
        g_demod_us          = total_us;
        g_demod_overruns    = overruns;
        g_demod_max_proc_us = max_proc_us;
        g_demod_avg_proc_us = (sent_chunks > 0u) ? (uint32_t)s2_udiv64(sum_proc_us, (uint64_t)sent_chunks) : 0u;
        g_demod_avg_ap_us   = (sent_chunks > 0u) ? (uint32_t)s2_udiv64(sum_ap_us, (uint64_t)sent_chunks) : 0u;
        g_demod_avg_dsp_us  = (sent_chunks > 0u) ? (uint32_t)s2_udiv64(sum_dsp_us, (uint64_t)sent_chunks) : 0u;
        break;
    }

    case S2_USB_OP_RFIC_DUMP: {
        uint32_t port = c->a0 & 1u;
        uint32_t bank = c->a1 & 0x0fu;
        uint32_t addr = 0x52008800u + port * 0x800u;
        uint32_t comp = 0x52100000u + port * 0x1000u;
        uint32_t ctrl = (comp >> 8) << 1;
        volatile uint8_t *out = (volatile uint8_t *)(uintptr_t)S2_SDK_SCRATCH_SRAM;
        S2_REG32(comp + 0xf0u) = 1u;
        /* Select requested bank via reg 0x7c */
        S2_REG32(addr + 0x10u) = 0x00000780u;
        S2_REG32(addr + 0x14u) = 0x7c00u | bank;
        S2_REG32(addr + 0x1cu) = ctrl | 1u;
        for (uint32_t t = 0u; t < 4096u && !(S2_REG32(addr + 0x44u) & 2u); t++) cm7_nop();
        S2_REG32(addr + 0x50u) = 2u;
        uint32_t errs = 0u;
        for (uint32_t r = 0u; r < 128u; r++) {
            S2_REG32(addr + 0x10u) = 0x00c00781u;
            S2_REG32(addr + 0x14u) = 0x8000u | (r << 8);
            S2_REG32(addr + 0x1cu) = ctrl | 1u;
            uint32_t ok = 0u;
            for (uint32_t t = 0u; t < 4096u; t++) {
                if (S2_REG32(addr + 0x44u) & 4u) { ok = 1u; break; }
                cm7_nop();
            }
            out[r] = ok ? S2_REG8(addr + 0x18u) : 0xeeu;
            if (!ok) errs++;
            S2_REG32(addr + 0x50u) = 4u;
        }
        /* Restore bank 0 */
        S2_REG32(addr + 0x10u) = 0x00000780u;
        S2_REG32(addr + 0x14u) = 0x7c00u;
        S2_REG32(addr + 0x1cu) = ctrl | 1u;
        for (uint32_t t = 0u; t < 4096u && !(S2_REG32(addr + 0x44u) & 2u); t++) cm7_nop();
        S2_REG32(addr + 0x50u) = 2u;
        cm7_dsb();
        rsp.status    = errs ? 0xe0000008u : 0u;
        rsp.extra_len = 128u;
        rsp.v0        = port;
        rsp.v1        = bank;
        rsp.v2        = errs;
        send_rsp(&rsp);
        (void)usb_send_sync(S2_SDK_SCRATCH_SRAM, 128u);
        break;
    }

    default:
        rsp.status = 0xffffffffu;
        send_rsp(&rsp);
        break;
    }
}

int main(void)
{
    g_cp_seq = 1u;
    s2_ap_mpu_init_sdk();
    cm7_dwt_init();

    s2_uart_puts("\n=== tinkerglass-mod-open-ofdm ap_usb (standalone USB 3.0 DWC3 SDR) ===\n");
    s2_uart_puts("[ap_usb] ");
    s2_uart_puts(g_ap_build_tag);
    s2_uart_puts("\n");

    /* Publish build/fork stamp into SHARERAM (0x733f0180, 128 B) for host discovery on connect */
    {
        volatile uint8_t *dst = (volatile uint8_t *)(uintptr_t)S2_BUILD_INFO_ADDR;
        uint32_t i = 0u;
        for (; i + 1u < S2_BUILD_INFO_LEN && g_ap_build_tag[i] != '\0'; i++) {
            dst[i] = (uint8_t)g_ap_build_tag[i];
        }
        for (; i < S2_BUILD_INFO_LEN; i++) dst[i] = 0u;
        cm7_dsb();
    }

    /* Auto-kick standalone CP if a valid Cortex-M7 vector table is staged at 0x70000000 */
    uint32_t cp_sp = S2_REG32(S2_CP_ITCM_GLOBAL);
    uint32_t cp_pc = S2_REG32(S2_CP_ITCM_GLOBAL + 4u);
    if ((cp_sp & 0xff000000u) == 0x20000000u && (cp_pc & 1u) != 0u) {
        s2_uart_puts("[ap_usb] kicking CP @ 0x70000000...\n");
        s2_kick_cp_from_reset();
    }

    int rc = s2_dwc3_init(&g_usb, S2_DWC3_DMA_POOL_BASE);
    s2_uart_puts("[ap_usb] dwc3_init rc=");
    s2_uart_puthex32((uint32_t)rc);
    s2_uart_puts(" gsnpsid=");
    s2_uart_puthex32(g_usb.gsnpsid);
    s2_uart_puts(" dsts=");
    s2_uart_puthex32(S2_REG32(DWC3_DSTS));
    s2_uart_puts("\n");

    uint32_t last_cfg = 0u;
    uint32_t last_con = 0u;
    uint32_t last_rst = 0u;

    for (;;) {
        (void)s2_dwc3_poll(&g_usb);

        if (g_usb.n_resets != last_rst) {
            last_rst = g_usb.n_resets;
            s2_uart_puts("[usb] USBRST #");
            s2_uart_puthex32(last_rst);
            s2_uart_puts("\n");
        }
        if (g_usb.n_connects != last_con) {
            last_con = g_usb.n_connects;
            s2_uart_puts("[usb] CONNECTDONE speed=");
            s2_uart_puthex32(g_usb.speed);
            s2_uart_puts(" (4=SuperSpeed, 0=HighSpeed)\n");
        }
        if (g_usb.configured != last_cfg) {
            last_cfg = g_usb.configured;
            s2_uart_puts("[usb] configured=");
            s2_uart_puthex32(last_cfg);
            s2_uart_puts(" speed=");
            s2_uart_puthex32(g_usb.speed);
            s2_uart_puts(" mps=");
            s2_uart_puthex32(g_usb.bulk_mps);
            s2_uart_puts("\n");
        }

        if (g_usb.configured) {
            if (!g_usb.ep1_out_busy && !g_usb.ep1_out_done) {
                (void)s2_dwc3_bulk_rx_arm(&g_usb, 1024u);
            }
            if (g_usb.ep1_out_done) {
                g_usb.ep1_out_done = 0u;
                uint32_t rxlen = g_usb.ep1_out_len;
                if (rxlen >= sizeof(struct s2_usb_cmd)) {
                    struct s2_usb_cmd cmd;
                    const volatile uint8_t *src = g_usb.dma->bulk_rx_buf;
                    uint8_t *dst = (uint8_t *)&cmd;
                    for (uint32_t i = 0u; i < sizeof(cmd); i++) dst[i] = src[i];
                    handle_usb_cmd(&cmd);
                }
                /* Re-arm immediately for next host command */
                (void)s2_dwc3_bulk_rx_arm(&g_usb, 1024u);
            }
        }

        /* Optional UART0 debug key 's' for live DWC3/CP status */
        uint8_t ch = 0u;
        if (s2_uart_getc_nonblock(&ch) && ch == 's') {
            volatile struct s2_cp_mailbox *mb = cp_mbox();
            s2_uart_puts("[usb] cfg=");
            s2_uart_puthex32(g_usb.configured);
            s2_uart_puts(" spd=");
            s2_uart_puthex32(g_usb.speed);
            s2_uart_puts(" ev=");
            s2_uart_puthex32(g_usb.n_events);
            s2_uart_puts(" setup=");
            s2_uart_puthex32(g_usb.n_setups);
            s2_uart_puts(" dsts=");
            s2_uart_puthex32(S2_REG32(DWC3_DSTS));
            s2_uart_puts(" cp_ipc=");
            s2_uart_puthex32(mb->ipc_ready);
            s2_uart_puts("\n");
        }
    }
}
