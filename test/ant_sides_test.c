/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The switches of the side antennas (dev.conf side_ant) in the L1C of DSP (fw/ant4) and, with -DWIDE, of DSP 16-bit
 * (fw/ant4w): the pins, their pads and the sequencer's two commands say the same, and without the command all is as it was.
 * cc -std=gnu11 -Wall -o t test/ant_sides_test.c && ./t     cc -std=gnu11 -Wall -DWIDE -o t test/ant_sides_test.c && ./t */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#ifdef WIDE
#include "../fw/ant4w/hook/s2/s2_hw.h"
#else
#include "../fw/ant4/hook/s2/s2_hw.h"
#endif
#define S2_CM7_H
static inline void cm7_nop(void) {}
static inline void cm7_dsb(void) {}
static inline void cm7_dmb(void) {}
static inline void cm7_isb(void) {}
static inline void cm7_wfi(void) {}
static uint32_t ticks;
static inline uint32_t cm7_cycles(void) { return ticks += 100000u; }
static inline void cm7_delay_cycles(uint32_t n) { ticks += n; }
static inline void cm7_dcache_clean(uint32_t a, uint32_t n) { (void)a; (void)n; }
static inline void cm7_dcache_inval(uint32_t a, uint32_t n) { (void)a; (void)n; }
static struct { uint32_t at, v; } mem[8192];
static unsigned n_mem;
static uint32_t sink;
static uint32_t *mock(uint32_t a) {
    if (a == 0x52008824u || a == 0x52009024u) { sink = 0xffffffffu; return &sink; }
    for (unsigned i = 0; i < n_mem; i++) if (mem[i].at == a) return &mem[i].v;
    if (n_mem >= 8192u) return &sink;
    mem[n_mem].at = a; mem[n_mem].v = 0u;
    return &mem[n_mem++].v;
}
#undef S2_REG32
#undef S2_REG8
#define S2_REG32(a) (*mock((uint32_t)(a)))
#define S2_REG8(a)  ((uint8_t)0x31u)
#ifdef WIDE
#include "../fw/ant4w/hook/s2/s2_l1c_amt.h"
#include "../fw/ant4w/hook/l1c/rxdfe.h"
#include "../fw/ant4w/hook/l1c/rfic.c"
#include "../fw/ant4w/hook/l1c/rxdfe.c"
#else
#include "../fw/ant4/hook/s2/s2_l1c_amt.h"
#include "../fw/ant4/hook/l1c/rxdfe.h"
#include "../fw/ant4/hook/l1c/rfic.c"
#include "../fw/ant4/hook/l1c/rxdfe.c"
#endif
static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)
static uint32_t pins(void) { return *mock(0x5200c818u) & 3u; }
static uint32_t seq(unsigned i) { return *mock(MDM_SEQ0_RAM + 4u * i); }

int main(void) {
    /* before the command, as main() leaves it: untouched, whatever this image does by itself */
    s2_amt_lite_rf_set_sides(S2_ANT_SIDES_AS_WAS, 0);
    fire_rxdfe_sequencer(0x0fu);
#ifdef WIDE
    CHECK(seq(1) == 0x21000001u && seq(2) == 0x21030001u);
#else
    CHECK(seq(1) == 0x21030001u && seq(2) == 0x21030001u);
#endif
    CHECK(*mock(0x40005110u) == 0u && *mock(0x40005114u) == 0u);
    static const struct { uint32_t sides, pins, left, right; } want[] = {
        { S2_ANT_SIDES_FOLD_OUT, 2u, 0x21000001u, 0x21030001u },
        { S2_ANT_SIDES_LEFT_HB, 3u, 0x21010001u, 0x21030001u },
        { S2_ANT_SIDES_RIGHT_HB, 0u, 0x21000001u, 0x21020001u },
        { S2_ANT_SIDES_LEFT_HB | S2_ANT_SIDES_RIGHT_HB, 1u, 0x21010001u, 0x21020001u },
    };
    for (unsigned i = 0; i < 4u; i++) {
        *mock(0x5200c818u) = 0xa8u | 1u;                    /* other pins of the word stay */
        s2_amt_lite_rf_set_sides(want[i].sides, 0);
        CHECK(*mock(0x5200c818u) == 0xa9u);                 /* not running: only kept */
        s2_amt_lite_rf_set_sides(want[i].sides, 1);
        CHECK(pins() == want[i].pins && (*mock(0x5200c818u) & ~3u) == 0xa8u);
        CHECK(*mock(0x40005110u) == 0x00010060u && *mock(0x40005114u) == 0x00010060u);
        fire_rxdfe_sequencer(0x0fu);
        CHECK(seq(1) == want[i].left && seq(2) == want[i].right && (seq(3) >> 24) == 0x29u);
        *mock(AFE_LOCK_REGISTER) = 1u;                      /* START writes the word anew: the choice holds */
        struct s2_amt_lite_tune t;
        memset(&t, 0, sizeof t);
        t.nf = 2284u + 188u; t.ant_mask = 0x0fu; t.gain_db = 20;
        (void)s2_amt_lite_rf_start(&t, NULL);
        CHECK(pins() == want[i].pins);
        CHECK((*mock(0x5200c818u) & 0x14u) == 0u);          /* 18 and 20: receive only */
    }
    s2_amt_lite_rf_set_sides(S2_ANT_SIDES_AS_WAS, 1);
    fire_rxdfe_sequencer(0x0fu);
    CHECK(seq(2) == 0x21030001u);
    printf(fails ? "%d FAILED\n" : "ant_sides: ok\n", fails);
    return fails != 0;
}
