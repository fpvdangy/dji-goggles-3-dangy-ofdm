/* SPDX-License-Identifier: MIT */
/* Standalone, command-driven Sparrow2 L1C receive firmware. */
#define S2_CUSTOM_HARDFAULT 1
#include "s2/s2_crt0.h"
#include "s2/s2_cm7.h"
#include "s2/s2_build_info.h"
#include "s2/s2_l1c_amt.h"
#include "s2/s2_l1c_amt_lite.h"
#include "l1c/rfic.h"
#include "l1c/rxdfe.h"
#include "l1c/rfic.c"
#include "l1c/rxdfe.c"

__attribute__((used))
static const char g_l1c_build_tag[] = "S2BUILD:" S2_BUILD_ID;

#define BAND4_LO_MIN_KHZ 5469500u
#define BAND4_LO_MAX_KHZ 5970500u
#define BAND4_RX_MASK 0x0fu
#define ADC_CLOCK_HZ 247000000u
#define RXDFE_RESAMPLER_STEP 0x2497b425u /* 27 MSPS from the 247 MHz, /8 path */
#define PLL_FRAC_ONE (1u << 21)
#define PLL_INT_MAX 0x3ffu

__attribute__((section(".mailbox")))
static volatile struct s2_amt_lite_mailbox mailbox;
static uint32_t g_cfg_no_door2; /* 0 = Door 2 enabled by default in 4-ant mode (zero-init for .bss!) */

static void clear_bytes(volatile uint8_t *data, size_t size)
{
    for (size_t i = 0u; i < size; i++) data[i] = 0u;
}

/* Convert offset / ADC clock to rounded Q0.32 without compiler-rt division. */
static uint32_t nco_step(int32_t offset_hz)
{
    uint32_t remainder = (uint32_t)(offset_hz < 0 ? -offset_hz : offset_hz);
    uint32_t step = 0u;
    for (unsigned bit = 0u; bit < 32u; bit++) {
        remainder <<= 1;
        step <<= 1;
        if (remainder >= ADC_CLOCK_HZ) {
            remainder -= ADC_CLOCK_HZ;
            step |= 1u;
        }
    }
    step += remainder >= ADC_CLOCK_HZ / 2u;
    return offset_hz < 0 ? 0u - step : step;
}

static uint32_t configure(uint32_t center_khz, uint32_t ant_arg, int32_t gain_db)
{
    uint32_t ant_mask   = ant_arg & 0x0fu;
    uint32_t no_d2      = (ant_arg & S2_AMT_LITE_CFG_NO_DOOR2) ? 1u : 0u;
    /* LO offset from the channel, signed kHz in bits 16..31: the receiver's own DC (its spur) lands this far from the
     * middle. Below zero moves it deeper into the DC hole (view/load.h). Our encoding (s2_amt_lite_cfg_arg), not
     * upstream's 15 bits with NARROW in bit 31: this L1C receives the wide band only. */
    int32_t lo_off_khz = s2_amt_lite_cfg_lo_off(ant_arg);
    if (lo_off_khz > 500 || lo_off_khz < -500) return S2_AMT_LITE_BAD_ARGUMENT;
    uint32_t lo_khz = (uint32_t)((int32_t)center_khz + lo_off_khz);
    if (lo_khz < BAND4_LO_MIN_KHZ || lo_khz > BAND4_LO_MAX_KHZ ||
        ant_mask == 0u || (ant_arg & 0x0000fef0u) != 0u || gain_db < -33 || gain_db > 45) {
        return S2_AMT_LITE_BAD_ARGUMENT;
    }
    if (!mailbox.calibration_valid) return S2_AMT_LITE_NO_CALIBRATION;
    g_cfg_no_door2 = no_d2;

    uint32_t channel = (lo_khz >= 5470000u) ? ((lo_khz - 5470000u) / 1000u) : 0u;

    /* Band 4 arm at 0x7301a38c. Keep the two shifts separate to match the
     * firmware's independent truncation of the LO and reference terms. */
    uint64_t lo_scaled = (uint64_t)(lo_khz - 10000u) * 0x0142a386u;
    uint32_t divider = (uint32_t)(lo_scaled >> 40) - 64u;
    uint32_t ref = (uint32_t)(10000000 + (int64_t)mailbox.reference_trim);
    uint32_t frac = (uint32_t)((lo_scaled & ((UINT64_C(1) << 40) - 1u)) >> 19)
                  + (uint32_t)(((uint64_t)ref * 0x5298u) >> 19);
    uint32_t carry = frac == 0u ? 0u : (frac - 1u) >> 21;
    divider += carry;
    frac = (frac - carry * PLL_FRAC_ONE) | 1u;
    if (divider > PLL_INT_MAX) return S2_AMT_LITE_BAD_ARGUMENT;

    /* Live-verified against stock 5917 MHz 33 MHz wideband capture (0x5200e938 = 0x7774 -> cap=0x74). */
    const uint32_t cap = ((S2_L1C_RFIC_LPF_MULT_33M * (mailbox.rc_code + 34u)) >> 15) - 9u;
    volatile struct s2_amt_lite_tune *tune = &mailbox.tune;
    tune->center_khz = center_khz;
    tune->lo_khz = lo_khz;
    tune->nf = S2_BAND4_NF_MIN_EXP + channel;
    tune->ant_mask = ant_mask;
    tune->gain_db = gain_db;
    tune->pll_integer = divider;
    tune->pll_fraction = frac;
    /* Keep RXDFE NCO at 0 Hz for small LO offsets (|lo_off| <= 150 kHz, e.g. -92/-58 kHz DC-hole
     * centering): RXDFE's d[29] NCO runs BEFORE HW DCOC, so keeping d[29]=0 lets HW DCOC crush
     * raw RFIC LO leakage at 0 Hz, and AP's phase-continuous CEVA-XC DSP NCO applies -lo_off_khz
     * after SHARERAM (moving BOTH the cancelled LO spur and the HW DCOC notch cleanly to K=-3.5!). */
    int32_t eff_lo_off_khz = (int32_t)lo_khz - (int32_t)center_khz;
    tune->nco_step = (eff_lo_off_khz >= -150 && eff_lo_off_khz <= 150)
                   ? 0u : nco_step(eff_lo_off_khz * 1000);
    tune->resampler_step = RXDFE_RESAMPLER_STEP;
    tune->lpf_cap = cap;
    tune->pll_words[0] = 0x0700u | (divider & 0xffu);
    tune->pll_words[1] = 0x0600u | ((divider >> 8) & 3u) | (((frac >> 16) & 0x3fu) << 2);
    tune->pll_words[2] = 0x0500u | ((frac >> 8) & 0xffu);
    tune->pll_words[3] = 0x0400u | (frac & 0xffu);
    tune->lpf_words[0] = 0x0780u;
    tune->lpf_words[1] = 0x783cu;
    tune->lpf_words[2] = 0x7c04u;
    tune->lpf_words[3] = 0x7700u | cap;
    tune->lpf_words[4] = 0x7c00u;
    tune->lpf_words[5] = 0x7800u;
    mailbox.state = S2_AMT_LITE_PREPARED;
    return S2_AMT_LITE_OK;
}

static void discard_tune(void)
{
    clear_bytes((volatile uint8_t *)&mailbox.tune, sizeof(mailbox.tune));
    mailbox.door2_en          = 0u;
    mailbox.door2_ring_base   = 0u;
    mailbox.door2_lane_stride = 0u;
    mailbox.door2_ring_words  = 0u;
    mailbox.door2_wr0         = 0u;
    mailbox.state = S2_AMT_LITE_IDLE;
}

static void set_calibration(int32_t reference_trim, uint32_t rc_code)
{
    mailbox.reference_trim = reference_trim;
    mailbox.rc_code = rc_code;
    mailbox.calibration_valid = 1u;
    discard_tune();
}

static uint32_t dispatch(uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2)
{
    switch (op) {
    case S2_AMT_LITE_QUERY:
        return S2_AMT_LITE_OK;
    case S2_AMT_LITE_SET_CALIBRATION:
        /* The RC calibration reads the low five RFIC result bits. The reference
         * term must fit the input of the stock unsigned multiply. */
        if (a1 > 31u || a2 != 0u || (int32_t)a0 < -10000000) return S2_AMT_LITE_BAD_ARGUMENT;
        set_calibration((int32_t)a0, a1);
        return S2_AMT_LITE_OK;
    case S2_AMT_LITE_MEASURE_RC: {
        if (a0 >= 2u || (int32_t)a1 < -10000000 || a2 != 0u) return S2_AMT_LITE_BAD_ARGUMENT;
        uint32_t rc_code;
        enum s2_amt_lite_status status = s2_amt_lite_measure_rc(a0, &rc_code);
        if (status == S2_AMT_LITE_OK) {
            set_calibration((int32_t)a1, rc_code);
        } else if (status == S2_AMT_LITE_TIMEOUT) {
            /* An incomplete hardware calibration invalidates earlier settings. */
            mailbox.calibration_valid = 0u;
            discard_tune();
        }
        return status;
    }
    case S2_AMT_LITE_CONFIGURE:
        if (mailbox.state == S2_AMT_LITE_RUNNING) {
            s2_amt_lite_rxdfe_stop();
            s2_amt_lite_rf_stop(mailbox.tune.ant_mask);
        }
        return configure(a0, a1, (int32_t)a2);
    case S2_AMT_LITE_START: {
        if (mailbox.state != S2_AMT_LITE_PREPARED) return S2_AMT_LITE_NOT_PREPARED;
        uint32_t rf_chk = 0u;
        enum s2_amt_lite_status st = s2_amt_lite_rf_start(&mailbox.tune, &rf_chk);
        mailbox.rf_reg_check = rf_chk;
        if (st != S2_AMT_LITE_OK) return st;
        st = s2_amt_lite_rxdfe_start(mailbox.tune.ant_mask, mailbox.tune.nco_step,
                                     mailbox.tune.resampler_step, g_cfg_no_door2 ? 0u : 1u);
        if (st != S2_AMT_LITE_OK) {
            s2_amt_lite_rf_stop(mailbox.tune.ant_mask);
            return st;
        }
        uint32_t d2_base = 0u, d2_stride = 0u, d2_words = 0u, d2_wr0 = 0u;
        mailbox.door2_en          = s2_amt_lite_rxdfe_door2_info(&d2_base, &d2_stride, &d2_words, &d2_wr0);
        mailbox.door2_ring_base   = d2_base;
        mailbox.door2_lane_stride = d2_stride;
        mailbox.door2_ring_words  = d2_words;
        mailbox.door2_wr0         = d2_wr0;
        cm7_dmb();
        mailbox.state = S2_AMT_LITE_RUNNING;
        return S2_AMT_LITE_OK;
    }
    case S2_AMT_LITE_STOP:
        if (mailbox.state == S2_AMT_LITE_RUNNING) {
            s2_amt_lite_rxdfe_stop();
            s2_amt_lite_rf_stop(mailbox.tune.ant_mask);
        }
        discard_tune();
        return S2_AMT_LITE_OK;
    case S2_AMT_LITE_SET_GAIN:
        if (mailbox.state != S2_AMT_LITE_RUNNING) return S2_AMT_LITE_NOT_PREPARED;
        return s2_amt_lite_rf_set_gain(a0, (int32_t)a1, (int32_t)a2);
    case S2_AMT_LITE_SET_NCO:
        if (mailbox.state != S2_AMT_LITE_RUNNING) return S2_AMT_LITE_NOT_PREPARED;
        mailbox.tune.nco_step = a0;
        s2_amt_lite_rxdfe_set_nco(a0);
        return S2_AMT_LITE_OK;
    case S2_AMT_LITE_ANT_SIDES:
        if (a0 > S2_ANT_SIDES_AS_WAS || a1 != 0u || a2 != 0u) return S2_AMT_LITE_BAD_ARGUMENT;
        s2_amt_lite_rf_set_sides(a0, mailbox.state == S2_AMT_LITE_RUNNING);
        return S2_AMT_LITE_OK;
    default:
        return S2_AMT_LITE_BAD_COMMAND;
    }
}

void HardFault_Handler(void)
{
    mailbox.fault_cfsr = S2_REG32(0xe000ed28u);
    mailbox.fault_hfsr = S2_REG32(0xe000ed2cu);
    mailbox.state = S2_AMT_LITE_FAULT;
    cm7_dsb();
    for (;;) cm7_wfi();
}

int main(void)
{
    clear_bytes((volatile uint8_t *)&mailbox, sizeof(mailbox));
    mailbox.version = S2_AMT_LITE_VERSION;
    s2_amt_lite_rf_set_sides(S2_ANT_SIDES_AS_WAS, 0);
    (void)s2_amt_lite_init_afe();
    cm7_dmb();
    mailbox.magic = S2_AMT_LITE_MAGIC;

    for (;;) {
        mailbox.heartbeat++;
        if (mailbox.state == S2_AMT_LITE_RUNNING) {
            uint32_t d2 = 0u, d3 = 0u, cur = 0u;
            s2_amt_lite_rxdfe_poll(&d2, &d3, &cur);
            mailbox.rxdfe_done_ant2 = d2;
            mailbox.rxdfe_done_ant3 = d3;
            mailbox.dma_cursor = cur;
        }
        uint32_t seq = mailbox.req_seq;
        if (seq == 0u || seq == mailbox.rsp_seq) continue;

        cm7_dmb();
        uint32_t op = mailbox.req_op;
        uint32_t a0 = mailbox.req_args[0];
        uint32_t a1 = mailbox.req_args[1];
        uint32_t a2 = mailbox.req_args[2];
        cm7_dmb();
        if (mailbox.req_seq != seq) continue;
        mailbox.rsp_status = dispatch(op, a0, a1, a2);
        cm7_dmb();
        mailbox.rsp_seq = seq;
    }
}
