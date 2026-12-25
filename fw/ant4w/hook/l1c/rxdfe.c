/* SPDX-License-Identifier: MIT */
/* Standalone RXDFE 27 MSPS descriptor ring & circular I/Q DMA driver for L1C AMT Lite. */
#include "../s2/s2_cm7.h"
#include "../s2/s2_hw.h"
#include "rxdfe.h"
#include "rfic.h"

#define RXDFE_GLOB_BASE   0x52040000u
#define RXDFE_LANE0_BASE  0x52041000u
#define RXDFE_LANE_STRIDE 0x00001000u
#define RXDFE_NUM_LANES   4u
#define MDM_TMR_BASE      0x52000000u
#define MDM_SEQ0_CTRL     0x52000800u
#define MDM_SEQ0_RAM      0x5200d000u
#define MDM_CLK_BASE      0x5200cc50u
#define MDM_RST_BASE      0x50013000u
#define DUMP_DMA_BASE     0x50020000u
#define DOOR2_BASE        0x52110000u
#define DOOR2_WR_CNT      (DOOR2_BASE + 0xe4u)
#define DTCM_TO_GLOBAL    0x51200000u /* 0x200xxxxx -> 0x712xxxxx */

#define DESC_RING_SLOTS   32u
#define STAT_RING_SLOTS   16u
#define DESC_WORDS        40u
#define STAT_WORDS        36u
#define QUEUE_TARGET      4u

#define IQ_RING_ADDR      S2_IQ_RING_SAFE_BASE /* 0x73280000 (512 KiB DUMP_DMA ring) */
#define IQ_RING_LEN       0x00080000u          /* 512 KiB circular I/Q ring */
#define DOOR2_RING_BASE   0x73200000u          /* 4 x 256 KiB planar 16-bit rings (0x73200000..0x732fffff) */
#define DOOR2_LANE_STRIDE 0x00040000u          /* 256 KiB = 65,536 complex 16-bit samples/lane */
#define DOOR2_RING_WORDS  0x00010000u          /* power-of-2 65,536 samples (2.43 ms @ 27 MS/s, & 0xffff wrap) */

/* Door 2 (0x52110000) Raw Time-Domain descriptor fields (silicon-verified in fpvos + G3 sweeps):
 *   d[0] = (8 << 13):                        N_fft=4096, cp=0, cp0=0 (zero CP stripping)
 *   d[1] = (15 << 28)|(3 << 26)|(1023 << 16): 62,853,120 samples/desc (~2.33 s @ 27 MS/s)
 *   d[5] = 0x4000:                            bit 14=1 continuous chaining, bit 13=0 (clear stop)
 *   d[28] bit 29 = 1:                         NCO phase continuity across descriptor boundaries */
#define RXDFE_DOOR2_D0           (8u << 13)
#define RXDFE_DOOR2_D1           ((15u << 28) | (3u << 26) | (1023u << 16))
#define RXDFE_DOOR2_D5           0x00004000u
#define RXDFE_DOOR2_D28_NCO_CONT (1u << 29)
#define RXDFE_DOOR2_BURST_20M    0x0400u

__attribute__((aligned(64)))
static uint32_t g_desc_ring[RXDFE_NUM_LANES][DESC_RING_SLOTS][DESC_WORDS];

__attribute__((aligned(64)))
static uint32_t g_stat_ring[RXDFE_NUM_LANES][STAT_RING_SLOTS][STAT_WORDS];

static uint32_t g_active_mask = 0u;
static uint32_t g_resamp_step;
static uint32_t g_submitted[RXDFE_NUM_LANES] = { 0u, 0u, 0u, 0u };
static uint32_t g_seq[RXDFE_NUM_LANES] = { 0u, 0u, 0u, 0u };
static uint32_t g_door2_en = 0u;
static uint32_t g_door2_wr0 = 0u;

/* RXDFE per-lane descriptor bitfield definitions (OpenOFDM continuous raw-IQ dump mode).
 * See docs/SPARROW2_RXDFE.md for the full silicon-verified register & descriptor map.
 * Unused symbol-framer (d[0..5]), DCOC/pre-gain overrides (d[14..16]), HW power meters
 * (d[17..24]), and disabled clipper/notch (d[25..28]) words stay zero. */
#define RXDFE_D6_BYPASS_WINRAM  (1u << 0)     /* bypass +0x800 Hann window RAM (required for raw IQ) */
#define RXDFE_D6_BYPASS_CHFIR   (1u << 3)     /* bypass narrowband channel FIR */
#define RXDFE_D6_BYPASS_HB_MASK (0x3fu << 7)  /* bypass pre-NCO HB stages [11:7] + bit 12 (post-NCO bits 13,6 stay active -> 30.875 MS/s) */
#define RXDFE_D6_BYPASS_STAGES  (0x0fu << 15) /* bypass extra wideband filter stages */
#define RXDFE_D6_BYPASS_IQMC    (3u << 20)    /* bypass HW IQMC & fractional-delay FIR */
#define RXDFE_D6_BYPASS_DCOC    (1u << 22)    /* 0 = HW DCOC active, 1 = bypassed */
#define RXDFE_D6_BYPASS_POST    ((1u << 23) | (1u << 25) | (1u << 27) | (1u << 29))
#define RXDFE_D6_CTRL_DEFAULT   (RXDFE_D6_BYPASS_WINRAM | RXDFE_D6_BYPASS_CHFIR | \
                                 RXDFE_D6_BYPASS_HB_MASK | RXDFE_D6_BYPASS_STAGES | \
                                 RXDFE_D6_BYPASS_IQMC | RXDFE_D6_BYPASS_POST)

#define RXDFE_D7_DCOC_EN(v)     (((uint32_t)(v) & 0xfu) << 28)
#define RXDFE_D7_SHIFT3(v)      (((uint32_t)(v) & 0xfu) << 24)
#define RXDFE_D7_SHIFT2(v)      (((uint32_t)(v) & 0xfu) << 20)
#define RXDFE_D7_SHIFT1(v)      (((uint32_t)(v) & 0xfu) << 16)
#define RXDFE_D7_DCOC_TC(v)     (((uint32_t)(v) & 0xfu) << 12) /* log2 DCOC avg window (2^9 = 512) */
#define RXDFE_D7_STAGE_EN       (3u << 2)
#define RXDFE_D7_SHIFTS_DEFAULT (RXDFE_D7_DCOC_EN(0xeu) | RXDFE_D7_SHIFT3(1u) | \
                                 RXDFE_D7_SHIFT2(4u) | RXDFE_D7_SHIFT1(6u) | \
                                 RXDFE_D7_DCOC_TC(9u) | RXDFE_D7_STAGE_EN)

#define RXDFE_D8_WIN(len, rep)  ((3u << 30) | (((uint32_t)(rep) & 0x3ffu) << 20) | ((uint32_t)(len) & 0xfffffu))
#define RXDFE_D9_DCOC_LOG2(n)   (((uint32_t)(n) & 0xfu) << 28)

/* Unity defaults for HW fractional-delay FIR / IQMC / resampler scale registers (read by silicon
 * even with d[6] IQMC bypass set; zeroing them drives the internal pipeline into DC rail).
 * d[34][19:16] is a silicon-verified saturating digital left-shifter (+6 dB/step) upstream of the
 * 0x30 8-bit >>6 packer: s=2 (+12 dB) turns sat8((x_14<<2)>>6) into sat8(x_14>>4), aligning 4-ant
 * 8-bit 1:1 with S2_AGC_8B_RMS_MUL=16 and 2-ant's 280 LSB RFIC operating point (+12 dB headroom). */
#define RXDFE_D10_FIR_UNITY     (0x1ffu << 16)                    /* center tap2 = 1.0 (Q9) */
#define RXDFE_D12_IQMC_UNITY    ((0x5a8u << 5) | 4u)              /* 1/sqrt(2) scale + shift 4 */
#define RXDFE_D13_QGAIN_UNITY   ((1u << 31) | 0x0800u)            /* Q-channel unity 1.0 (Q11) */
#define RXDFE_D33_RESAMP_CFG    ((1u << 31) | (13u << 24) | (1u << 20))
#define RXDFE_D34_WIN256        (1u << 31)                        /* 256-sample stat/power window */
#define RXDFE_D34_GAIN_SH(s)    (((uint32_t)(s) & 0xfu) << 16)    /* saturating left-shift (+6*s dB) */
#define RXDFE_D34_RESAMP_UNITY  0x0400u                           /* resampler unity 1.0 (Q10) */
#define RXDFE_D34_SHIFT_4ANT    2u                                /* +12 dB for 3/4-ant 8-bit mode */
#define RXDFE_D35_PACK_CFG      0x0000000fu
#define RXDFE_D37_DMA_BURST0    0x13001d0bu
#define RXDFE_D38_DMA_BURST1    0x00010136u

static uint32_t lane_base(unsigned lane)
{
    return RXDFE_LANE0_BASE + lane * RXDFE_LANE_STRIDE;
}

static uint32_t active_lane_count(uint32_t ant_mask)
{
    uint32_t n = 0u;
    for (unsigned i = 0u; i < RXDFE_NUM_LANES; i++) {
        if (ant_mask & (1u << i)) n++;
    }
    return n;
}

static uint32_t lane_dump_tag(unsigned lane, uint32_t ant_mask)
{
    uint32_t n_active = 0u;
    uint32_t slot = 0u;
    for (unsigned i = 0u; i < RXDFE_NUM_LANES; i++) {
        if (ant_mask & (1u << i)) {
            if (i == lane) slot = n_active;
            n_active++;
        }
    }
    if (n_active <= 2u) {
        /* 1- or 2-antenna 16-bit mode: post-ChFIR tap (0x30), bit0=1 (16-bit), bit3=word slot */
        return 0x78000031u + (slot * 8u);
    }
    /* 3- or 4-antenna 8-bit packed mode: post-ChFIR tap (0x30), bit0=0 (8-bit), bits[3:2]=lane */
    return 0x78000030u + (lane * 4u);
}

static void fill_slot(unsigned lane, uint32_t slot, uint32_t nco_step, uint32_t resamp_step)
{
    uint32_t *d = g_desc_ring[lane][slot];
    for (unsigned i = 0u; i < DESC_WORDS; i++) {
        d[i] = 0u;
    }
    d[6]  = RXDFE_D6_CTRL_DEFAULT;
    d[7]  = RXDFE_D7_SHIFTS_DEFAULT;
    d[8]  = RXDFE_D8_WIN(246800u, 1u);
    d[9]  = RXDFE_D9_DCOC_LOG2(15u);
    d[10] = RXDFE_D10_FIR_UNITY;
    d[12] = RXDFE_D12_IQMC_UNITY;
    d[13] = RXDFE_D13_QGAIN_UNITY;
    d[29] = nco_step;
    d[32] = resamp_step;
    d[33] = RXDFE_D33_RESAMP_CFG;
    d[35] = RXDFE_D35_PACK_CFG;
    d[37] = RXDFE_D37_DMA_BURST0;
    d[38] = RXDFE_D38_DMA_BURST1;
    if (g_door2_en) {
        /* Door 2 production 4-ant planar 16-bit Raw Time-Domain DMA:
         *   d[34] s=0 outputs x_14 >> 2 in [-2048..+2047] (exact 12-bit scale matching 2-ant 16-bit,
         *   +24 dB SQNR over 8-bit DUMP_DMA); d[39] bit 5 = 0 disables redundant DUMP_DMA tap. */
        d[0]  = RXDFE_DOOR2_D0;
        d[1]  = RXDFE_DOOR2_D1;
        d[5]  = RXDFE_DOOR2_D5;
        d[28] = RXDFE_DOOR2_D28_NCO_CONT;
        d[34] = RXDFE_D34_WIN256 | RXDFE_D34_GAIN_SH(0u) | RXDFE_D34_RESAMP_UNITY;
        d[39] = 0x78000000u | ((g_seq[lane] & 0xffu) << 8);
    } else {
        uint32_t gain_sh = (active_lane_count(g_active_mask) > 2u) ? RXDFE_D34_SHIFT_4ANT : 0u;
        d[34] = RXDFE_D34_WIN256 | RXDFE_D34_GAIN_SH(gain_sh) | RXDFE_D34_RESAMP_UNITY;
        uint32_t tag = lane_dump_tag(lane, g_active_mask);
        d[39] = tag | ((g_seq[lane] & 0xffu) << 8);
    }
    g_seq[lane]++;
    if (g_seq[lane] >= 255u) g_seq[lane] = 0u;
}

static void init_lane(unsigned lane, uint32_t nco_step, uint32_t resamp_step)
{
    uint32_t rst_bit = 1u << (lane + 1u);
    S2_REG32(MDM_RST_BASE + 0xf0u) = rst_bit;
    S2_REG32(MDM_RST_BASE + 0xf4u) = rst_bit;
    S2_REG32(MDM_RST_BASE + 0xe4u) = 0x1bffu;

    for (unsigned i = 0u; i < STAT_RING_SLOTS * STAT_WORDS; i++) {
        ((uint32_t *)g_stat_ring[lane])[i] = 0u;
    }
    g_seq[lane] = 0u;
    for (uint32_t s = 0u; s < DESC_RING_SLOTS; s++) {
        fill_slot(lane, s, nco_step, resamp_step);
    }

    uint32_t base = lane_base(lane);
    for (uint32_t off = 0x800u; off < 0xa00u; off += 4u) {
        S2_REG32(base + off) = 0u;
    }
    uint32_t desc_global = (uint32_t)(uintptr_t)g_desc_ring[lane] + DTCM_TO_GLOBAL;
    uint32_t stat_global = (uint32_t)(uintptr_t)g_stat_ring[lane] + DTCM_TO_GLOBAL;

    S2_REG32(base + 0xa4u) = desc_global;
    S2_REG32(base + 0xa8u) = DESC_RING_SLOTS;
    S2_REG32(base + 0xacu) = stat_global;
    S2_REG32(base + 0xb0u) = STAT_RING_SLOTS;
    S2_REG32(base + 0xa0u) = 1u;
    S2_REG32(base + 0xb8u) = 0u;
    S2_REG32(base + 0xbcu) = 0u;
    S2_REG32(base + 0xc0u) = 0u;
    S2_REG32(base + 0xc4u) = 0u;
    g_submitted[lane] = 0u;
    cm7_dsb();
    cm7_isb();
}

static void start_modem_timer(void)
{
    /* Select fractional clock source 1 for modem timer 0 and enable divider ch1 */
    uint32_t mux = S2_REG32(MDM_CLK_BASE + 0x00u);
    S2_REG32(MDM_CLK_BASE + 0x00u) = (mux & ~3u) | 1u;
    S2_REG32(MDM_CLK_BASE + 0x0cu) = 1u;
    S2_REG32(MDM_CLK_BASE + 0x10u) = 0u;
    S2_REG32(MDM_CLK_BASE + 0x14u) = 0x1014aaaau;

    /* Route timer 0 compare channel 0 */
    S2_REG32(MDM_TMR_BASE + 0x0048u) &= ~1u;
    S2_REG32(MDM_TMR_BASE + 0x004cu) &= ~1u;
    S2_REG32(MDM_TMR_BASE + 0x0120u) = 0u;
    S2_REG32(MDM_TMR_BASE + 0x0124u) = 0u;
    S2_REG32(MDM_TMR_BASE + 0x0054u) = 0xffffffffu;
    S2_REG32(MDM_TMR_BASE + 0x0050u) = 3u;

    /* Master 1 ms / 122,880-tick modem frame timer */
    S2_REG32(MDM_TMR_BASE + 0x0010u) = 0u;
    S2_REG32(MDM_TMR_BASE + 0x0018u) = ((0x400u - 1u) << 20) | (0x1e000u - 1u); /* 0x3ff1dfff */
    S2_REG32(MDM_TMR_BASE + 0x001cu) = 0xffffu - 1u;
    S2_REG32(MDM_TMR_BASE + 0x0010u) = (1u << 10) | 1u; /* 0x00000401 */
    S2_REG32(MDM_TMR_BASE + 0x0130u) |= 1u;
    cm7_dsb();
}

static void door2_stop(void)
{
    S2_REG32(DOOR2_BASE + 0xd0u) = 0u;
    S2_REG32(DOOR2_BASE + 0x24u) = 0u;
    S2_REG32(DOOR2_BASE + 0xd8u) = 1u;
    S2_REG32(DOOR2_BASE + 0xdcu) = 1u;
    cm7_dsb();
}

static void arm_door2_dma(uint32_t ant_mask)
{
    /* Internal SHARERAM planar DMA only — keep DUMP_DMA halted and GPIO0_0..26 untouched. */
    S2_REG32(DUMP_DMA_BASE + 0x38u) = 1u;
    S2_REG32(DOOR2_BASE + 0xd0u) = 0u;
    S2_REG32(DOOR2_BASE + 0x24u) = 0u;
    S2_REG32(DOOR2_BASE + 0xd8u) = 0u;
    S2_REG32(DOOR2_BASE + 0xdcu) = 0u;
    S2_REG32(DOOR2_BASE + 0x48u) = 0u;
    for (uint32_t off = 0x4cu; off <= 0x88u; off += 4u) S2_REG32(DOOR2_BASE + off) = 0u;
    S2_REG32(DOOR2_BASE + 0x8cu) = 0u;
    for (uint32_t off = 0x90u; off <= 0xccu; off += 4u) S2_REG32(DOOR2_BASE + off) = 0x0090u;
    S2_REG32(DOOR2_BASE + 0x18u) = 0x0fu;
    S2_REG32(DOOR2_BASE + 0x10u) = 0x0au;
    S2_REG32(DOOR2_BASE + 0x14u) = 0u;
    for (unsigned l = 0u; l < RXDFE_NUM_LANES; l++) {
        S2_REG32(DOOR2_BASE + 0x28u + 8u * l) = (DOOR2_RING_BASE + l * DOOR2_LANE_STRIDE) >> 2;
        S2_REG32(DOOR2_BASE + 0x2cu + 8u * l) = DOOR2_RING_WORDS;
    }
    S2_REG32(DOOR2_BASE + 0x24u) = (RXDFE_DOOR2_BURST_20M << 16) | ((ant_mask & 0x0fu) << 4);
    S2_REG32(DOOR2_BASE + 0xd0u) = 1u;
    cm7_dsb();
    cm7_isb();
    /* 0x521100e4 is monotonic across stop/re-arm while Door 2's SHARERAM cursor resets to 0. */
    g_door2_wr0 = S2_REG32(DOOR2_WR_CNT);
}

static void arm_dump_dma(void)
{
    /* Internal SHARERAM dump DMA only — do not mux GPIO0_0..26 (0x4000504c..0x400050b4) to
     * external parallel-dump ALT4 (stock 0x7301e368 only runs that when RAM dump is disabled). */
    /* Reset and enable dump DMA block (stock L1C 0x6308..0x633c) */
    S2_REG32(MDM_RST_BASE + 0x120u) = 3u;
    S2_REG32(MDM_RST_BASE + 0x124u) = 3u;
    cm7_dsb();
    cm7_isb();
    S2_REG32(DUMP_DMA_BASE + 0x08u) = 1u;
    S2_REG32(DUMP_DMA_BASE + 0x14u) = 0x00001000u;
    S2_REG32(DUMP_DMA_BASE + 0x18u) = 0x733c8278u;
    S2_REG32(DUMP_DMA_BASE + 0x38u) = 1u;
    cm7_dsb();
    cm7_isb();
    S2_REG32(DUMP_DMA_BASE + 0x38u) = 0u;
    S2_REG32(DUMP_DMA_BASE + 0x20u) = 0x55aau;
    S2_REG32(DUMP_DMA_BASE + 0x24u) = 0x00103100u; /* post-channel-filter W0/W1 tap */
    S2_REG32(DUMP_DMA_BASE + 0x28u) = IQ_RING_LEN;
    S2_REG32(DUMP_DMA_BASE + 0x2cu) = IQ_RING_ADDR;
    S2_REG32(DUMP_DMA_BASE + 0x48u) = 0x4001e000u;
    S2_REG32(DUMP_DMA_BASE + 0x4cu) = 0x0000ffffu;
    (void)S2_REG32(DUMP_DMA_BASE + 0x5cu);
    S2_REG32(DUMP_DMA_BASE + 0x5cu) = 0u;
    S2_REG32(DUMP_DMA_BASE + 0x30u) = 1u;
    cm7_isb();
    cm7_dsb();
    S2_REG32(DUMP_DMA_BASE + 0x30u) = 0u;
}

static void fire_rxdfe_sequencer(uint32_t ant_mask)
{
    uint32_t m = (ant_mask & 0x0fu) << 18;
    /* Clear sequencer status/masks on ch0 and attach ch0 to modem timer 0 */
    S2_REG32(0x52000c14u) = 0u;
    S2_REG32(0x52000c10u) = 0xffff0000u;
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x1cu) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0u;
    S2_REG32(MDM_CLK_BASE + 0x04u) &= ~1u;

    /* Program continuous RX-ON / RXDFE-START timed-event microcode (omits 1 ms shutoff).
     * Verified from stock G3 l1c_l1c2.bin @ 0x73036ffa..0x73037066 + l1c_bllk.bin @ 0x710142c4:
     *   - Single-pin 0x21xx0001: 0x21000001 = pin 16 LOW (left fold-out), 0x21030001 = pin 17 HIGH (right fold-out).
     *   - Bank-wide  0x29xx0001: Bank 1 FEM LNA state from s2_amt_lite_rf_fem_b1() (4-ant ON = 0x294b, 2-ant ON = 0x2948;
     *     cleared by 0x2900 in s2_amt_lite_rxdfe_stop). */
    uint32_t fem_b1 = s2_amt_lite_rf_fem_b1();
    uint32_t seq_on[14] = {
        0x00000001u,
        0x21000001u,
        0x21030001u,
        0x29000001u | (fem_b1 << 16),
        0x23890001u, 0x238b0001u, 0x238d0001u, 0x238f0001u,
        0x38800001u | m, 0x30010a8cu | m, 0x3800000au | m, 0x10000000u,
        0x00000001u, 0x00000001u,
    };
    if (s2_amt_lite_rf_sides() != S2_ANT_SIDES_AS_WAS) { /* 0x21nn: nn = 2 * (pin - 16) + level */
        const uint32_t pins = s2_ant_sides_pins(s2_amt_lite_rf_sides());
        seq_on[1] = 0x21000001u | ((pins & 1u) << 16);
        seq_on[2] = 0x21020001u | ((pins >> 1) << 16);
    }
    for (uint32_t i = 0u; i < 14u; i++) {
        S2_REG32(MDM_SEQ0_RAM + i * 4u) = seq_on[i];
    }
    cm7_dsb();
    cm7_isb();

    /* Arm & trigger sequencer ch0 (stock L1C 0x14998(0, 1, 0xfff00000, 0)) */
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0xffffffffu;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0x00000010u;
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0x00000001u;
    cm7_dsb();
}

enum s2_amt_lite_status s2_amt_lite_rxdfe_start(uint32_t ant_mask, uint32_t nco_step,
                                                uint32_t resampler_step, uint32_t allow_door2)
{
    g_active_mask = ant_mask & 0x0fu;
    if (g_active_mask == 0u) return S2_AMT_LITE_BAD_ARGUMENT;
    g_resamp_step = resampler_step;
    /* Default to Door 2 planar 16-bit DMA in 4-antenna mode unless explicitly opted out. */
    g_door2_en    = (allow_door2 && g_active_mask == 0x0fu) ? 1u : 0u;

    start_modem_timer();

    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        if (g_active_mask & (1u << lane)) {
            init_lane(lane, nco_step, resampler_step);
        } else {
            uint32_t rst_bit = 1u << (lane + 1u);
            S2_REG32(MDM_RST_BASE + 0xf0u) = rst_bit;
            cm7_dsb();
            S2_REG32(MDM_RST_BASE + 0xf4u) = rst_bit;
            cm7_dsb();
            S2_REG32(lane_base(lane) + 0xa0u) = 0u;
            g_submitted[lane] = 0u;
            g_seq[lane] = 0u;
        }
    }

    S2_REG32(RXDFE_GLOB_BASE + 0x20u) = 0xd1d1d0d0u;
    S2_REG32(RXDFE_GLOB_BASE + 0x24u) = 0xfbfbfbfbu;
    S2_REG32(RXDFE_GLOB_BASE + 0x34u) = 0xd1d1d0d0u;
    S2_REG32(RXDFE_GLOB_BASE + 0x48u) = 0xd1d1d0d0u;
    S2_REG32(RXDFE_GLOB_BASE + 0x10u) = 0xffffffffu;
    S2_REG32(RXDFE_GLOB_BASE + 0x38u) = 0xffffffffu;
    S2_REG32(RXDFE_GLOB_BASE + 0x58u) = 0x00000060u;
    S2_REG32(RXDFE_GLOB_BASE + 0x5cu) = 0x733c9278u;
    S2_REG32(RXDFE_GLOB_BASE + 0x60u) = 0x00000010u;
    cm7_dsb();

    if (g_door2_en) {
        arm_door2_dma(g_active_mask);
    } else {
        door2_stop();
        arm_dump_dma();
    }

    /* Submit initial batch of descriptors, then fire hardware start sequencer */
    cm7_isb();
    cm7_dsb();
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        if (g_active_mask & (1u << lane)) {
            S2_REG32(lane_base(lane) + 0xb4u) = QUEUE_TARGET;
            g_submitted[lane] = QUEUE_TARGET;
        }
    }
    cm7_dsb();

    fire_rxdfe_sequencer(g_active_mask);
    return S2_AMT_LITE_OK;
}

uint32_t s2_amt_lite_rxdfe_door2_info(uint32_t *ring_base, uint32_t *lane_stride,
                                      uint32_t *ring_words, uint32_t *wr0)
{
    if (ring_base)   *ring_base   = g_door2_en ? DOOR2_RING_BASE : 0u;
    if (lane_stride) *lane_stride = g_door2_en ? DOOR2_LANE_STRIDE : 0u;
    if (ring_words)  *ring_words  = g_door2_en ? DOOR2_RING_WORDS : 0u;
    if (wr0)         *wr0         = g_door2_en ? g_door2_wr0 : 0u;
    return g_door2_en;
}

void s2_amt_lite_rxdfe_poll(uint32_t *done_ant2, uint32_t *done_ant3, uint32_t *dma_cursor)
{
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        if ((g_active_mask & (1u << lane)) == 0u) continue;
        uint32_t base = lane_base(lane);
        uint32_t done = S2_REG32(base + 0xbcu);
        uint32_t inflight = g_submitted[lane] - done;
        if (inflight < QUEUE_TARGET) {
            uint32_t add = QUEUE_TARGET - inflight;
            cm7_isb();
            cm7_dsb();
            S2_REG32(base + 0xb4u) = add;
            g_submitted[lane] += add;
        }
        if (lane == 2u && done_ant2) *done_ant2 = done;
        if (lane == 3u && done_ant3) *done_ant3 = done;
    }
    if (dma_cursor) {
        *dma_cursor = g_door2_en ? S2_REG32(DOOR2_WR_CNT) : S2_REG32(DUMP_DMA_BASE + 0x5cu);
    }
}

void s2_amt_lite_rxdfe_set_nco(uint32_t nco_step)
{
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        for (uint32_t s = 0u; s < DESC_RING_SLOTS; s++) {
            g_desc_ring[lane][s][29] = nco_step;
        }
    }
    cm7_dsb();
    if (g_active_mask == 0u) return;

    /* Glitchless descriptor-boundary advance (ZERO lane reset, ZERO DCOC reset!):
     * With QUEUE_TARGET=1, only the active descriptor is in flight.
     * After updating g_desc_ring[*][*][29], submit 1 fresh descriptor (slot N+1)
     * so hardware fetches the NEW nco_step, then fire the RXDFE boundary event
     * and wait for done++ so the new NCO is guaranteed latched before returning! */
    uint32_t done_before[RXDFE_NUM_LANES] = { 0u, 0u, 0u, 0u };
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        if ((g_active_mask & (1u << lane)) == 0u) continue;
        uint32_t base = lane_base(lane);
        done_before[lane] = S2_REG32(base + 0xbcu);
        if (g_submitted[lane] - done_before[lane] <= QUEUE_TARGET) {
            S2_REG32(base + 0xb4u) = 1u;
            g_submitted[lane] += 1u;
        }
    }
    cm7_dsb();
    uint32_t m = (g_active_mask & 0x0fu) << 18;
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x1cu) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0u;
    S2_REG32(MDM_SEQ0_RAM + 0x00u) = 0x00000001u;
    S2_REG32(MDM_SEQ0_RAM + 0x04u) = 0x38800001u | m;
    S2_REG32(MDM_SEQ0_RAM + 0x08u) = 0x30010010u | m;
    S2_REG32(MDM_SEQ0_RAM + 0x0cu) = 0x3800000au | m;
    S2_REG32(MDM_SEQ0_RAM + 0x10u) = 0x10000000u;
    cm7_dsb();
    cm7_isb();
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0xffffffffu;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0x00000010u;
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0x00000001u;
    cm7_dsb();

    for (uint32_t wait = 0u; wait < 4000u; wait++) {
        uint32_t ready = 1u;
        for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
            if ((g_active_mask & (1u << lane)) == 0u) continue;
            if (S2_REG32(lane_base(lane) + 0xbcu) == done_before[lane]) {
                ready = 0u;
            }
        }
        if (ready) break;
        cm7_nop();
    }
}

void s2_amt_lite_rxdfe_stop(void)
{
    g_active_mask = 0u;
    /* Fire stock RX-OFF sequencer GPIO clear (0x2900) before disabling sequencer */
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x1cu) = 0u;
    S2_REG32(MDM_SEQ0_RAM + 0x00u) = 0x00000001u;
    S2_REG32(MDM_SEQ0_RAM + 0x04u) = 0x29000001u;
    S2_REG32(MDM_SEQ0_RAM + 0x08u) = 0x10000000u;
    S2_REG32(MDM_SEQ0_RAM + 0x0cu) = 0x00000001u;
    cm7_dsb();
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0xffffffffu;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0x00000010u;
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0x00000001u;
    cm7_dsb();
    for (volatile uint32_t i = 0u; i < 4000u; i++) cm7_nop();
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x1cu) = 0u;
    /* Halt & hardware-reset all 4 RXDFE lanes + DUMP_DMA FIRST so zero upstream 432 MB/s
     * samples arrive while Door 2 is shutting down (calling door2_stop() while RXDFE is still
     * streaming can latch Door 2 error status +0x1c=0x08 across subsequent re-arms). */
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        S2_REG32(lane_base(lane) + 0xa0u) = 0u;
        g_submitted[lane] = 0u;
        g_seq[lane] = 0u;
    }
    S2_REG32(DUMP_DMA_BASE + 0x38u) = 1u;
    cm7_dsb();
    S2_REG32(MDM_RST_BASE + 0xf0u) = 0x1eu;
    S2_REG32(MDM_RST_BASE + 0x120u) = 3u;
    cm7_dsb();
    cm7_isb();
    for (volatile uint32_t i = 0u; i < 256u; i++) cm7_nop();
    S2_REG32(MDM_RST_BASE + 0xf4u) = 0x1eu;
    S2_REG32(MDM_RST_BASE + 0x124u) = 3u;
    cm7_dsb();
    cm7_isb();
    door2_stop();
    S2_REG32(DOOR2_BASE + 0x18u) = 0x0fu;
    cm7_dsb();
    g_door2_en = 0u;
}
