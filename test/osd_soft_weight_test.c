/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Continuous inverse-EVM soft-decision weighting + impulse clamping for Viterbi MSP DisplayPort OSD
 * (view/ofdm_rx_dsp.c: dsp_push_dl_weighted): clean signals match unweighted decoding; burst fades and
 * single-carrier impulse spikes recover dramatically more CRC-valid OSD packets.
 * cc -Wall -Wextra -Iview -Igen -o /tmp/osd_soft_weight_test test/osd_soft_weight_test.c view/ofdm_datalink.c view/ofdm_tables.c view/ofdm_blocks.c -lm && /tmp/osd_soft_weight_test */
#include "../view/ofdm_rx_dsp.c"
#include <math.h>
#include <stdio.h>

static int fails;
#define CHECK(x) do { if (!(x)) { printf("%d: %s\n", __LINE__, #x); fails++; } } while (0)

static uint32_t g_rng = 0x12345678u;
static uint32_t rng_u32(void) { g_rng ^= g_rng << 13; g_rng ^= g_rng >> 17; g_rng ^= g_rng << 5; return g_rng; }
static float rng_uni(void) { return (float)(rng_u32() & 0xffffu) / 65536.0f; }
static float rng_gau(void) { return sqrtf(-2.0f * logf(rng_uni() + 1e-6f)) * cosf(6.2831853f * rng_uni()); }

static uint8_t g_crc8_t[256];
static uint8_t g_bytes[1 << 15];
static int g_nbytes;

static void init_tables_t(void) {
    for (int i = 0; i < 256; i++) {
        int c = i;
        for (int k = 0; k < 8; k++) c = (c & 0x80) ? (((c << 1) ^ 0xD5) & 0xFF) : ((c << 1) & 0xFF);
        g_crc8_t[i] = (uint8_t)c;
    }
}

static void add_pkt(uint8_t type, const uint8_t *d, int n) {
    uint8_t *p = g_bytes + g_nbytes, c0 = 0, c1 = 0;
    p[0] = 0x56; p[1] = 0x80; p[2] = type; p[3] = (uint8_t)n;
    memcpy(p + 4, d, (size_t)n);
    for (int i = 0; i < n + 4; i++) { c0 ^= p[i]; c1 = g_crc8_t[c1 ^ p[i]]; }
    p[n + 4] = c0; p[n + 5] = c1;
    g_nbytes += n + 6;
}

static void make_block(int b, uint8_t blk[128]) {
    static const uint8_t SYNC[6] = { 1, 0, 0, 1, 1, 1 };
    const int place = b % 8;
    uint8_t pay[120];
    for (int d = 0; d < 15; d++) {
        const uint8_t v = g_bytes[(15 * b + d) % g_nbytes];
        for (int i = 0; i < 8; i++) pay[OFDM_DL_PERM[8 * d + i]] = (v >> (7 - i)) & 1;
    }
    blk[0] = blk[1] = 1;
    for (int i = 0; i < 6; i++) blk[2 + i] = SYNC[i] ^ (uint8_t)(place == 0);
    for (int i = 0; i < 120; i++) blk[8 + i] = pay[i] ^ ((OFDM_DL_IDLE[place][1 + i / 8] >> (7 - i % 8)) & 1);
}

/* Rate-1/2 K=7 convolutional encoder matching view/ofdm_datalink.c (g0=0x6d -> im/u, g1=0x4f -> re/v) */
typedef struct {
    int mode;        /* 0: clean, 1: burst fades + spikes, 2: single-carrier spikes on clean syms */
    int use_weighted;
} scenario_t;

static uint64_t run_scenario(scenario_t sc) {
    ofdm_datalink_t dl;
    ofdm_datalink_init(&dl);
    g_rng = 0x51a7c0deu;

    int reg = 0;
    int16_t dl_iq[6];
    int sym = 0, cell = 0;
    uint8_t blk[128];

    for (int b = 0; b < 320; b++) {
        make_block(b, blk);
        for (int i = 0; i < 128; i++) {
            reg = ((reg << 1) | (blk[i] & 1)) & 0x7f;
            float u = __builtin_parity((unsigned)(reg & 0x6d)) ? 1.0f : -1.0f; /* im */
            float v = __builtin_parity((unsigned)(reg & 0x4f)) ? 1.0f : -1.0f; /* re */

            const int in_burst = (sc.mode == 1) && ((sym % 70) < 3);
            const int in_spike = (sc.mode == 2) && ((sym % 23) == 5) && (cell == 1);
            float sigma = in_burst ? 2.5f : 0.35f;
            float re = v + sigma * rng_gau();
            float im = u + sigma * rng_gau();
            if (in_burst) {
                /* Impulse interference spikes during burst fade */
                re += (rng_u32() & 1u) ? 5.0f : -5.0f;
                im += (rng_u32() & 1u) ? 5.0f : -5.0f;
            }
            if (in_spike) {
                /* Narrowband spur hitting 1 of 3 datalink carriers on an otherwise good symbol */
                re = -7.5f * v;
                im = -7.5f * u;
            }
            int32_t qre = (int32_t)lrintf(re * 4096.0f);
            int32_t qim = (int32_t)lrintf(im * 4096.0f);
            if (qre > 32767) qre = 32767; else if (qre < -32768) qre = -32768;
            if (qim > 32767) qim = 32767; else if (qim < -32768) qim = -32768;
            dl_iq[2 * cell]     = (int16_t)qre;
            dl_iq[2 * cell + 1] = (int16_t)qim;

            if (++cell == 3) {
                const int good = !in_burst;
                const uint16_t evm_q15 = in_burst ? 16384u : 655u; /* 0.50 (-3 dB) vs 0.02 (-17 dB) */
                if (sc.use_weighted) {
                    dsp_push_dl_weighted(&dl, dl_iq, good, evm_q15);
                } else {
                    ofdm_cf_t dlc[3];
                    for (int k = 0; k < 3; k++) {
                        dlc[k].re = (float)dl_iq[2 * k]     * (1.0f / 4096.0f);
                        dlc[k].im = (float)dl_iq[2 * k + 1] * (1.0f / 4096.0f);
                    }
                    ofdm_datalink_push(&dl, dlc);
                }
                cell = 0;
                sym++;
            }
        }
    }
    return dl.osd.packets;
}

int main(void) {
    init_tables_t();
    uint8_t d[32];
    for (int k = 0; k < 40; k++) {
        for (int i = 0; i < 32; i++) d[i] = (uint8_t)(k * 13 + i);
        add_pkt((uint8_t)(k % 2 ? 0x20 : 0x21), d, 12 + (k % 18));
    }

    const uint64_t clean_w = run_scenario((scenario_t){ .mode = 0, .use_weighted = 1 });
    const uint64_t clean_u = run_scenario((scenario_t){ .mode = 0, .use_weighted = 0 });
    printf("clean: weighted=%llu unweighted=%llu\n", (unsigned long long)clean_w, (unsigned long long)clean_u);
    CHECK(clean_w == clean_u && clean_w > 100);

    const uint64_t burst_w = run_scenario((scenario_t){ .mode = 1, .use_weighted = 1 });
    const uint64_t burst_u = run_scenario((scenario_t){ .mode = 1, .use_weighted = 0 });
    printf("burst fades+spikes: weighted=%llu unweighted=%llu\n", (unsigned long long)burst_w, (unsigned long long)burst_u);
    CHECK(burst_w > burst_u * 2 + 10);

    const uint64_t spike_w = run_scenario((scenario_t){ .mode = 2, .use_weighted = 1 });
    const uint64_t spike_u = run_scenario((scenario_t){ .mode = 2, .use_weighted = 0 });
    printf("single-carrier spikes: weighted=%llu unweighted=%llu\n", (unsigned long long)spike_w, (unsigned long long)spike_u);
    CHECK(spike_w > spike_u * 2 + 10);

    printf(fails ? "%d FAILED\n" : "osd_soft_weight: ok\n", fails);
    return fails != 0;
}
