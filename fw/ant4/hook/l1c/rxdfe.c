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
#define BUS_QOS_BASE      0x40005000u
#define DTCM_TO_GLOBAL    0x51200000u /* 0x200xxxxx -> 0x712xxxxx */

#define DESC_RING_SLOTS   32u
#define STAT_RING_SLOTS   16u
#define DESC_WORDS        40u
#define STAT_WORDS        36u
#define QUEUE_TARGET      4u

#define IQ_RING_ADDR      S2_IQ_RING_SAFE_BASE /* 0x73280000 */
#define IQ_RING_LEN       0x00080000u          /* 512 KiB circular I/Q ring */

__attribute__((aligned(64)))
static uint32_t g_desc_ring[RXDFE_NUM_LANES][DESC_RING_SLOTS][DESC_WORDS];

__attribute__((aligned(64)))
static uint32_t g_stat_ring[RXDFE_NUM_LANES][STAT_RING_SLOTS][STAT_WORDS];

static uint32_t g_active_mask = 0u;
static uint32_t g_resamp_step;
static uint32_t g_submitted[RXDFE_NUM_LANES] = { 0u, 0u, 0u, 0u };
static uint32_t g_seq[RXDFE_NUM_LANES] = { 0u, 0u, 0u, 0u };

static const uint32_t k_desc_template[DESC_WORDS] = {
    0x0140e090u, 0x100e0000u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000000u, 0x2ab79f89u, 0xe146900cu,
    0xc013c410u, 0xf0000000u, 0x01ff0000u, 0x00000000u,
    0x0000b504u, 0x80000800u, 0xa0000000u, 0x56000000u,
    0x00000000u, 0x00117001u, 0x00800000u, 0x04000000u,
    0x04000400u, 0x04000000u, 0x04000400u, 0x10000000u,
    0x88080800u, 0x3a000000u, 0x00004780u, 0x03c656c5u,
    0x06b36424u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x2497b425u, 0x8d100000u, 0x80000400u, 0x0000000fu,
    0x00000000u, 0x13001d0bu, 0x00010136u, 0x78000000u,
};

static uint32_t lane_base(unsigned lane)
{
    return RXDFE_LANE0_BASE + lane * RXDFE_LANE_STRIDE;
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
        d[i] = k_desc_template[i];
    }
    d[29] = nco_step;
    d[32] = resamp_step;
    uint32_t tag = lane_dump_tag(lane, g_active_mask);
    d[39] = tag | ((g_seq[lane] & 0xffu) << 8);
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

static void arm_dump_dma(void)
{
    for (uint32_t off = 0x4cu; off <= 0xb4u; off += 4u) {
        S2_REG32(BUS_QOS_BASE + off) = 0x00040060u;
    }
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
     * Includes live-verified stock Band 4 RX-only FEM GPIO commands (0x5200e044..0x5200e050):
     *   - 2-ant (ANT2+3): 0x2101, 0x2948
     *   - 4-ant (ANT0..3): 0x2103, 0x29d8 (cleared by 0x2900 in s2_amt_lite_rxdfe_stop). */
    uint32_t fem_b1 = 0u;
    uint32_t fem_b2 = 0u;
    if (ant_mask & 0x01u) fem_b1 |= 0x10u;
    if (ant_mask & 0x02u) fem_b1 |= 0x80u;
    if (ant_mask & 0x04u) fem_b1 |= 0x08u;
    if (ant_mask & 0x08u) fem_b1 |= 0x40u;
    if (ant_mask & 0x03u) fem_b2 |= 0x02u;
    if (ant_mask & 0x0cu) fem_b2 |= 0x01u;
    uint32_t seq_on[14] = {
        0x00000001u,
        0x21000001u | (fem_b2 << 16),
        0x21000001u | (fem_b2 << 16),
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
                                                uint32_t resampler_step)
{
    g_active_mask = ant_mask & 0x0fu;
    if (g_active_mask == 0u) return S2_AMT_LITE_BAD_ARGUMENT;
    g_resamp_step = resampler_step;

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

    arm_dump_dma();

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
        *dma_cursor = S2_REG32(DUMP_DMA_BASE + 0x5cu);
    }
}

static void rxdfe_strobe_boundary(void)
{
    if (g_active_mask == 0u) return;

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

void s2_amt_lite_rxdfe_set_nco(uint32_t nco_step)
{
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        for (uint32_t s = 0u; s < DESC_RING_SLOTS; s++) {
            g_desc_ring[lane][s][29] = nco_step;
        }
    }
    cm7_dsb();
    rxdfe_strobe_boundary();
}

void s2_amt_lite_rxdfe_set_dcoc_bypass(int bypass)
{
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        for (uint32_t s = 0u; s < DESC_RING_SLOTS; s++) {
            if (bypass) g_desc_ring[lane][s][6] |= 0x00400000u;
            else        g_desc_ring[lane][s][6] &= ~0x00400000u;
        }
    }
    cm7_dsb();
    rxdfe_strobe_boundary();
}

int s2_amt_lite_rxdfe_measure_dc(uint32_t ant_mask, int32_t mean_i[4], int32_t mean_q[4])
{
    for (unsigned a = 0u; a < 4u; a++) {
        mean_i[a] = 0;
        mean_q[a] = 0;
    }
    uint32_t mask = (ant_mask ? ant_mask : g_active_mask) & 0x0fu;
    if (mask == 0u || g_active_mask == 0u) return 0;

    /* Keep RXDFE descriptors fed while waiting ~250 us for fresh settled DMA samples */
    uint32_t cur0 = S2_REG32(DUMP_DMA_BASE + 0x5cu);
    uint32_t cur1 = cur0;
    uint32_t advanced = 0u;
    for (uint32_t iter = 0u; iter < 500u; iter++) {
        s2_amt_lite_rxdfe_poll((uint32_t *)0, (uint32_t *)0, &cur1);
        for (volatile uint32_t d = 0u; d < 64u; d++) cm7_nop();
        if (cur1 >= IQ_RING_ADDR && cur1 < IQ_RING_ADDR + IQ_RING_LEN && cur0 >= IQ_RING_ADDR) {
            uint32_t diff = (cur1 - cur0) & (IQ_RING_LEN - 1u);
            if (diff >= 4096u && iter >= 40u) { advanced = 1u; break; }
        }
    }
    if (!advanced || cur1 < IQ_RING_ADDR || cur1 >= IQ_RING_ADDR + IQ_RING_LEN) return 0;

    uint32_t n_active = 0u;
    uint32_t slot_to_ant[2] = { 2u, 3u };
    for (unsigned a = 0u; a < 4u; a++) {
        if (g_active_mask & (1u << a)) {
            if (n_active < 2u) slot_to_ant[n_active] = a;
            n_active++;
        }
    }

    const uint32_t n_samps = 256u;
    const uint32_t ring_mask = IQ_RING_LEN - 1u;
    uint32_t off = ((cur1 - IQ_RING_ADDR) - n_samps * 8u) & ring_mask;
    off &= ~7u;

    int32_t si[4] = { 0, 0, 0, 0 };
    int32_t sq[4] = { 0, 0, 0, 0 };
    if (n_active > 2u) {
        for (uint32_t k = 0u; k < n_samps; k++) {
            const volatile int8_t *p = (const volatile int8_t *)(uintptr_t)(IQ_RING_ADDR + off);
            si[0] += p[0]; sq[0] += p[1];
            si[1] += p[2]; sq[1] += p[3];
            si[2] += p[4]; sq[2] += p[5];
            si[3] += p[6]; sq[3] += p[7];
            off = (off + 8u) & ring_mask;
        }
        for (unsigned a = 0u; a < 4u; a++) {
            mean_i[a] = si[a] / 16;
            mean_q[a] = sq[a] / 16;
        }
    } else {
        uint32_t a0 = slot_to_ant[0];
        uint32_t a1 = (n_active >= 2u) ? slot_to_ant[1] : a0;
        for (uint32_t k = 0u; k < n_samps; k++) {
            const volatile int16_t *p = (const volatile int16_t *)(uintptr_t)(IQ_RING_ADDR + off);
            si[a0] += p[0]; sq[a0] += p[1];
            if (n_active >= 2u) { si[a1] += p[2]; sq[a1] += p[3]; }
            off = (off + 8u) & ring_mask;
        }
        for (unsigned a = 0u; a < 4u; a++) {
            mean_i[a] = si[a] / 256;
            mean_q[a] = sq[a] / 256;
        }
    }
    return 1;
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
    S2_REG32(DUMP_DMA_BASE + 0x38u) = 1u;
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        S2_REG32(lane_base(lane) + 0xa0u) = 0u;
        g_submitted[lane] = 0u;
        g_seq[lane] = 0u;
    }
    cm7_dsb();
    /* Pulse hardware reset on all 4 RXDFE lanes + dump DMA so 4-ant -> 2-ant transitions leave zero stale lanes */
    S2_REG32(MDM_RST_BASE + 0xf0u) = 0x1eu;
    S2_REG32(MDM_RST_BASE + 0x120u) = 3u;
    cm7_dsb();
    cm7_isb();
    S2_REG32(MDM_RST_BASE + 0xf4u) = 0x1eu;
    S2_REG32(MDM_RST_BASE + 0x124u) = 3u;
    cm7_dsb();
    cm7_isb();
}
