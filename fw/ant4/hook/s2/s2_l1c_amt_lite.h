/* SPDX-License-Identifier: MIT */
#ifndef S2_L1C_AMT_LITE_H
#define S2_L1C_AMT_LITE_H

#include <stddef.h>
#include <stdint.h>
#include "s2_hw.h"

#define S2_AMT_LITE_MAGIC 0x5332414cu /* S2AL */
#define S2_AMT_LITE_VERSION 1u
#define S2_AMT_LITE_MAILBOX_GLOBAL S2_L1C_DTCM_GLOBAL

/* Optional flag in S2_AMT_LITE_CONFIGURE arg1 (bit 15, keeping bits 16..31 free for full 16-bit signed lo_off_khz):
 * select 17.0 MS/s narrowband resampler (RXDFE_RESAMPLER_STEP_17M) for 540p60 Race Mode 2. */
#define S2_AMT_LITE_CFG_NARROW (1u << 15)

enum s2_amt_lite_command {
    S2_AMT_LITE_QUERY = 1,
    S2_AMT_LITE_SET_CALIBRATION = 2, /* args: signed reference trim, RC result, 0 */
    S2_AMT_LITE_CONFIGURE = 3,       /* args: center kHz, Band 4 RX mask | flags | (lo_off_khz<<16), signed gain dB */
    S2_AMT_LITE_START = 4,           /* args: 0, 0, 0 */
    S2_AMT_LITE_STOP = 5,            /* args: 0, 0, 0 */
    S2_AMT_LITE_MEASURE_RC = 6,      /* args: RFIC port (0/1, or 2=both), signed reference trim, 0 */
    S2_AMT_LITE_SET_GAIN = 7,        /* args: ant_mask, signed gain_ant2_db, signed gain_ant3_db */
    S2_AMT_LITE_SET_NCO = 8,         /* args: nco_step, 0, 0 */
    S2_AMT_LITE_SET_RX_TRIM = 9,     /* args: packed 4 x int8 Band 4 LUT step trims (A0..A3), 0, 0 */
    S2_AMT_LITE_CAL_DCOC = 10,       /* args: ant_mask (0=active), mode (0=cal, 1=reset 0x08), 0 */
    /* 20..23 are the N3's (ant4u/) */
    S2_AMT_LITE_ANT_SIDES = 24,      /* ours. args: S2_ANT_SIDES_*, 0, 0. Kept until the image is loaded anew */
};

/* The Goggles 3 have six antennas for four receivers: ANT2 (left) and ANT3 (right) each have a switch between a fold-out
 * antenna and one in the headband. RF GPIO 16 high: the left headband one; 17 low: the right headband one (the two are
 * wired the other way round, as tinkerglass-mod-analog found, hook/hook.c hb_pin). */
#define S2_ANT_SIDES_FOLD_OUT 0u
#define S2_ANT_SIDES_LEFT_HB  1u   /* bit 0: left on the headband */
#define S2_ANT_SIDES_RIGHT_HB 2u   /* bit 1: right on the headband */
#define S2_ANT_SIDES_AS_WAS   4u   /* what the image did before this command */
static inline uint32_t s2_ant_sides_pins(uint32_t sides) /* 0x5200c818 bits 0 and 1 */
{
    return ((sides & S2_ANT_SIDES_LEFT_HB) ? 1u : 0u) | ((sides & S2_ANT_SIDES_RIGHT_HB) ? 0u : 2u);
}

enum s2_amt_lite_state {
    S2_AMT_LITE_IDLE = 0,
    S2_AMT_LITE_PREPARED = 1, /* RF settings computed, capture hardware idle */
    S2_AMT_LITE_FAULT = 2,
    S2_AMT_LITE_RUNNING = 3,  /* RFIC locked, RXDFE descriptors active, I/Q DMA streaming */
};

enum s2_amt_lite_status {
    S2_AMT_LITE_OK = 0,
    S2_AMT_LITE_BAD_COMMAND = 1,
    S2_AMT_LITE_BAD_ARGUMENT = 2,
    S2_AMT_LITE_NO_CALIBRATION = 3,
    S2_AMT_LITE_NOT_PREPARED = 4,
    S2_AMT_LITE_RF_BRINGUP_PENDING = 5,
    S2_AMT_LITE_UNAVAILABLE = 6,
    S2_AMT_LITE_BUSY = 7,
    S2_AMT_LITE_TIMEOUT = 8,
    S2_AMT_LITE_CLOCK_UNLOCKED = 9,
};

struct s2_amt_lite_tune {
    uint32_t center_khz;
    uint32_t lo_khz;
    uint32_t nf;
    uint32_t ant_mask;
    int32_t gain_db;
    uint32_t pll_integer;
    uint32_t pll_fraction;
    uint32_t nco_step;
    uint32_t resampler_step;
    uint32_t lpf_cap;
    uint32_t pll_words[4]; /* Divider and fraction writes within RFIC event 0x65 */
    uint32_t lpf_words[6]; /* RX LPF event 0x68 */
};

/* A single AP/CP writer publishes nonzero req_seq after the three arguments.
 * L1C publishes rsp_seq last. Wait for that sequence before reusing the slot.
 * Read the tune and calibration data after the response barrier, before the next request. */
struct s2_amt_lite_mailbox {
    uint32_t magic;
    uint32_t version;
    uint32_t heartbeat;
    uint32_t state;
    uint32_t req_seq;
    uint32_t req_op;
    uint32_t req_args[3];
    uint32_t rsp_seq;
    uint32_t rsp_status;
    uint32_t calibration_valid;
    int32_t reference_trim;
    uint32_t rc_code;
    struct s2_amt_lite_tune tune;
    uint32_t fault_cfsr;
    uint32_t fault_hfsr;
    uint32_t rxdfe_done_ant2;
    uint32_t rxdfe_done_ant3;
    uint32_t dma_cursor;
    uint32_t rf_reg_check;
    /* Phase E3 calibration extensions (append-only after +0xa0 for ABI compatibility) */
    uint32_t rc_code_port[2];    /* +0xa0: per-port RC cal result (port0=RFIC0, port1=RFIC1) */
    uint32_t rc_valid_mask;      /* +0xa8: bit0=RFIC0 valid, bit1=RFIC1 valid */
    int8_t   rx_gain_trim[4];    /* +0xac: per-antenna Band 4 factory AMT LUT step trim */
    uint8_t  dcoc_cal[4][4];     /* +0xb0: per-antenna RFIC B5/B6 analog DCOC regs [4e..51] */
    uint32_t dcoc_valid_mask;    /* +0xc0: bit a = antenna a analog DCOC calibrated */
    uint32_t dcoc_before_rms;    /* +0xc4: packed 4 x uint8 pre-cal |DC_I|+|DC_Q| residual */
    uint32_t dcoc_after_rms;     /* +0xc8: packed 4 x uint8 post-cal |DC_I|+|DC_Q| residual */
    uint32_t reserved_ext;       /* +0xcc: pad to 0xd0 */
};

_Static_assert(offsetof(struct s2_amt_lite_mailbox, req_seq) == 0x10u, "AMT Lite request layout");
_Static_assert(offsetof(struct s2_amt_lite_mailbox, rsp_seq) == 0x24u, "AMT Lite response layout");
_Static_assert(offsetof(struct s2_amt_lite_mailbox, tune) == 0x38u, "AMT Lite tune layout");
_Static_assert(offsetof(struct s2_amt_lite_mailbox, rc_code_port) == 0xa0u, "AMT Lite ext layout");
_Static_assert(sizeof(struct s2_amt_lite_mailbox) == 0xd0u, "AMT Lite mailbox size");

/* CONFIGURE's second argument: the Band 4 RX mask in bits 0..14, optional S2_AMT_LITE_CFG_NARROW (17 MS/s) in bit 15,
 * and the LO's offset from the channel in signed kHz in bits 16..31 (earlynerd's L1C of 67d9f44 in ant4u/ takes 0..500
 * in bits 16..30 only). */
static inline uint32_t s2_amt_lite_cfg_arg_ex(uint32_t ant_mask, int32_t lo_off_khz, int narrow)
{
    return (ant_mask & 0x7fffu) | (narrow ? S2_AMT_LITE_CFG_NARROW : 0u) | (((uint32_t)lo_off_khz & 0xffffu) << 16);
}
static inline uint32_t s2_amt_lite_cfg_arg(uint32_t ant_mask, int32_t lo_off_khz)
{
    return s2_amt_lite_cfg_arg_ex(ant_mask, lo_off_khz, 0);
}
static inline int32_t s2_amt_lite_cfg_lo_off(uint32_t arg)
{
    return (int32_t)(int16_t)(uint16_t)(arg >> 16);
}

#endif
