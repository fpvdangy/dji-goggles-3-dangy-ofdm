/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * s2_radio.h — USB 3.0 (1209:5332) client for standalone Sparrow2 Phase C demodulator (ap_ofdm + cp_ofdm).
 *
 * Streams 480 B/symbol `struct s2_ofdm_sym_pkt` (~12.27 MB/s @ 27 MS/s) from Sparrow2 AP + CEVA-XC DSP,
 * leaving the host CPU to perform only lightweight frame timing, Viterbi OSD, and NV12 IDCT.
 */
#ifndef OFDM_S2_RADIO_H
#define OFDM_S2_RADIO_H

#include <stddef.h>
#include <stdint.h>
/* The 4-antenna firmware's headers: its telemetry is the 2-antenna one's (80 bytes) with more behind it */
#include "../fw/ant4/hook/s2/s2_usb_proto.h"
#include "../fw/ant4/hook/s2/s2_cp_mrc.h"

#define S2_DEMOD_CHUNK_SYMS      32u
#define S2_DEMOD_FAST_SYMS       8u
#define S2_DEMOD_ULTRA_SYMS      4u
#define S2_DEMOD_CHUNK_SZ        (S2_DEMOD_CHUNK_SYMS * sizeof(struct s2_ofdm_sym_pkt)) /* 15,360 B */
#define S2_DEMOD_FAST_SZ         (S2_DEMOD_FAST_SYMS  * sizeof(struct s2_ofdm_sym_pkt)) /*  3,840 B */
#define S2_DEMOD_ULTRA_SZ        (S2_DEMOD_ULTRA_SYMS * sizeof(struct s2_ofdm_sym_pkt)) /*  1,920 B */
/* The doubt images (ap_ofdm4fd2/4sd2 + dsp_rpc4d): 4, 8 or 32 packets, then N x 112 B of the slicer's doubts */
#define S2_DEMOD_CHUNK_DBT_SZ    (S2_DEMOD_CHUNK_SZ + S2_DEMOD_CHUNK_SYMS * S2_OFDM_DOUBT_BYTES) /* 18,944 B */
#define S2_DEMOD_FAST_DBT_SZ     (S2_DEMOD_FAST_SZ  + S2_DEMOD_FAST_SYMS  * S2_OFDM_DOUBT_BYTES) /*  4,736 B */
#define S2_DEMOD_ULTRA_DBT_SZ    (S2_DEMOD_ULTRA_SZ + S2_DEMOD_ULTRA_SYMS * S2_OFDM_DOUBT_BYTES) /*  2,368 B */

typedef struct {
    uint64_t chunks;
    uint64_t syms;
    uint32_t ring_drops;
    uint32_t ap_overruns;
    uint32_t ap_avg_proc_us;
    uint32_t ap_max_proc_us;
    uint32_t ap_avg_dsp_us;
    uint32_t ap_avg_ap_us;
    uint32_t usb_speed;    /* 4 = SuperSpeed, 0 = HighSpeed */
    int      failed;
} s2_radio_stats_t;

#define S2_GAIN_HOLD_OFF (-128)

typedef struct {
    int track;         /* -1 = Auto (13 for 2-ant, 15 for 4-ant, 10 for 1-ant), or 0..15 */
    int slip;          /* S2_DEMOD_SLIP (default 1) */
    int level;         /* S2_DEMOD_LEVEL (default 1) */
    int catchup;       /* S2_DEMOD_CATCHUP (default 1) */
    int keep_shift;    /* S2_DEMOD_KEEP_SHIFT (default 1) */
    int skip_ahead;    /* S2_DEMOD_SKIP_AHEAD (default 1) */
    int agc_peaks;     /* S2_DEMOD_AGC_PEAKS (default 1) */
    int no_relock;     /* S2_DEMOD_NO_RELOCK: the Goggles N3's images without their background search (default 0) */
    int gain_hold_db;  /* S2_GAIN_HOLD_OFF or -15..45 */
    int agc_max_db;    /* 0: the firmware's top (45 dB); else the AGC goes no higher (4 antennas, fw/ant4/ images; S2_DEMOD_AGC_MAX_SHIFT) */
    int iqmc_mode;     /* 2 = neutral/valid=0 (default), 1 = AUTO_IQMC, 0 = leave L1C untouched */
} s2_stream_opts_t;

/* Configure standalone Phase C demod/tune feature switches (defaults applied if never called). */
void s2_radio_get_opts(s2_stream_opts_t *out);
void s2_radio_set_opts(const s2_stream_opts_t *opts);

/* Non-intrusive sysfs probe: returns 1 if standalone ap_ofdm (1209:5332) is currently enumerated. */
int s2_radio_present(void);

/* Whether the standalone firmware answers, without configuring or starting the receiver: the L1C's mailbox and QUERY,
 * and that it and the CP keep running. One line into the log; 0 = all of that holds */
int s2_radio_probe(void);

/* Open USB 3.0 device, verify CP IPC ready, upload clean-room dsp_boot.bin & dsp_rpc.bin,
 * boot the CEVA-XC DSP, and enter strictly RX-only AMT mode. */
int s2_radio_open(const char *dsp_boot_path, const char *dsp_rpc_path);

/* Tune Sparrow2 RFIC + RXDFE (27 MS/s Wide or 17 MS/s Narrow, 33 MHz LPF + ChFIR bypass + HW DCOC,
 * optional Gram-Schmidt HW IQMC, and +500 kHz lock-free atomic RXDFE NCO). Call while stopped. */
int s2_radio_tune(int freq_mhz, int band_narrow, int two_ant, int gain_db, int use_nco, int do_iqmc);

/* Start continuous Phase C demodulation streaming (`struct s2_ofdm_sym_pkt` x 32 per URB). */
int s2_radio_start(int two_ant, int auto_fe);

/* 1: the images are those of fw/ant4w/, which say in the start's answer whether the samples come as 16 bits (for the log). */
void s2_radio_set_bits16(int on);
/* Which antennas the left and the right receiver use, from the next tune on (S2_ANT_SIDES_* of fw/ant4/hook/s2/
 * s2_l1c_amt_lite.h: bit 0 left headband, bit 1 right headband, 4 as before); -1: not asked for, for images without it */
void s2_radio_set_ant_sides(int sides);
/* 0: 32-symbol radio chunks (as released), 1: 8 (DSP race), 2: 4 (DSP ultra). Images without them answer 32 */
void s2_radio_set_chunk(int mode);

/* Non-blocking mid-stream gain latch (when auto_fe == 0 or manual override). */
int s2_radio_gain(int gain_db, int two_ant);

/* Mid-stream: the radio searches anew in the samples it has, without a tune and without stopping the stream (reacq.h).
 * 0 sent; an image that does not know the command ignores it. */
int s2_radio_reacq(void);

/* Pop next 32-symbol chunk (returns pointer to S2_DEMOD_CHUNK_SYMS packets, or NULL on timeout).
 * Pointer stays valid until s2_radio_done(). */
const struct s2_ofdm_sym_pkt *s2_radio_next(int timeout_ms, size_t *out_count);

/* The doubt block of the chunk that s2_radio_next() gave (32 x 112 B as ap_ofdm.c S2_AP_DOUBT lays them), or NULL when
 * the AP sends none */
const uint8_t *s2_radio_doubts(void);
void s2_radio_done(void);
/* When the chunk that s2_radio_next() gave came in over USB, us; before s2_radio_done() */
uint64_t s2_radio_came(void);
/* Number of queued chunks currently buffered in the USB reader ring (lock-free). */
uint32_t s2_radio_depth(void);

/* Read current host + AP telemetry snapshot (128 B including 4-ant RMS/peak/gain/clip/CP stats). */
void s2_radio_stats(s2_radio_stats_t *out);
int  s2_radio_telem(struct s2_ofdm_telem *out);

/* Read seqlock-stamped 4-antenna unweighted comb-pilot CSI snapshot from CP DTCM (0x70201000). */
int  s2_radio_csi_snap(struct s2_csi_snap *out);

/* Stop streaming cleanly (mid-stream stop + URB reap + final AP stats query). */
void s2_radio_stop(void);

/* Stop streaming, restore stock NCO/resampler/filter, exit AMT mode, halt DSP, and close USB. */
void s2_radio_close(void);
/* Close without a word to a radio that no longer answers (each call would wait for seconds); it has to be reset next. */
void s2_radio_drop(void);
/* Once *stop is set, no call waits longer than S2_STOP_MS for an answer: whoever stops us kills us 3 s later, and the stock
 * firmware has to be on its way back by then. */
void s2_radio_set_stop(const volatile int *stop);
/* 1: tune as earlynerd's view of 1d34efe does with his L1C firmware (fw/ant4u/): RC code per RFIC, factory gain trims, analog
 * DC offset. Only for that firmware; ours does not know the commands. Default 0. */
void s2_radio_set_upstream_cal(int on);

typedef struct {
    const char *iq_path;
    const char *out_path;     /* file path or "-" for stdout */
    const char *boot_path;
    const char *rpc_path;
    int         ants;         /* 1, 2, or 4 (4 = 4x8-bit packed IQ) */
    double      offset_hz;    /* coarse capture LO offset (default -487000.0) */
    uint32_t    max_syms;     /* 0 = auto from dur_sec or full file */
    uint32_t    loop_syms;    /* exact symbol count per loop wrap (0 = full file) */
    double      dur_sec;      /* duration in seconds (overrides max_syms if > 0) */
    double      loop_sec;     /* limit file length in seconds */
    int         wrap_test;    /* exercise SHARERAM ring wrap path */
    int         live_fe;      /* enable on-chip closed-loop DSP NCO + CP-center anchor */
    double      inj_cfo_hz;   /* injected initial CFO (Hz) when live_fe != 0 */
    double      drift_hz_s;   /* injected linear frequency drift (Hz/s) when live_fe != 0 */
    int         cp_off;       /* initial CP timing offset (even samples) */
} s2_demod_batch_cfg_t;

/* Zero-VTX silicon replay: feeds a saved 2-ant 27 MS/s IQ capture through real Sparrow2 AP + CEVA-XC DSP
 * via S2_USB_OP_DEMOD_BATCH and writes 480 B/sym `struct s2_ofdm_sym_pkt` packets to cfg->out_path ("-" = stdout). */
int s2_radio_demod_batch(const s2_demod_batch_cfg_t *cfg);

/* Direct CEVA-XC DSP memory + RPC access (while s2_radio_open() is active and not streaming). */
int s2_radio_dsp_write(uint32_t dmem_off, const void *buf, uint32_t len);
int s2_radio_dsp_read(uint32_t dmem_off, void *buf, uint32_t len);
int s2_radio_dsp_call(uint32_t op, uint32_t in_dmem, uint32_t out_dmem, uint32_t scratch_dmem,
                      uint32_t *exec_cyc);

/* Capture a single snapshot of 16-bit I/Q samples (pairs of int16) on antenna `ant` (0..3) while stopped.
 * Returns number of int16 I/Q pairs captured, or -1 on error. */
int s2_radio_iq_capture(int8_t *out, size_t max_samples);
int s2_radio_rc_codes(uint32_t *rc0, uint32_t *rc1, uint32_t *mask);
void s2_radio_set_rf_pins(int on);             /* N3 builds only */
void s2_radio_set_adc_dji(int on);             /* N3 builds only */
void s2_radio_set_lna(int v);                  /* N3 builds only */

#endif /* OFDM_S2_RADIO_H */
