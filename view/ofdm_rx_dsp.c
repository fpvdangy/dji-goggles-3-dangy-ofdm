/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The host's half of the DSP engine: pictures and OSD out of the symbol packets that the radio chip has demodulated
 * (frame timing, mode tracking, Viterbi OSD, 16-QAM cell descrambling; ported from fpvDROID/kepyur mode.h,
 * symbol_kind.h, and cell descrambling).
 * This is view/ofdm_frontend.c of earlynerd/tinkerglass-mod-open-ofdm, commit 3edb1b3, under names of its own (the E3T
 * engine's receivers in this viewer are other builds of that name, ofdm_rx.h); changed since: the names, and OFDM_RX_DSP
 * at the end, and the count of the picture's symbols (SEQ_*, DSP_SEQ; fe_gap, fe_phase). */
#include "ofdm_rx_dsp.h"
#if defined(__aarch64__) || defined(__ARM_NEON)
#include <arm_neon.h>
#endif
#include "bad_carriers.h"
#include "ofdm_blocks.h"
#include "ofdm_tables.h"
#include "../gen/tg_open_ofdm_contract.h"    /* TG_TUNE_LAYOUT */
#include <math.h>
#include <stdlib.h>
#include <string.h>
#if defined(__aarch64__)
#include <arm_neon.h>
#endif

/* How many symbols past the frame a picture is waited for. The N3 has a trial of one more: its short pictures
 * missed one symbol's cells, all with two of the symbols before not taken (docs/N3-TODO.md item 21). */
#if TG_TUNE_LAYOUT == 2
#define DSP_TAIL_END (OFDM_TAIL_END + 1)
#else
#define DSP_TAIL_END OFDM_TAIL_END
#endif

/* N3_SNOW: the N3's weak-signal handling with fly_keep (apoorv, partly from earlynerd's ab09849): snowy pictures stay up.
 * The Goggles 3 keeps the behaviour it had before, with fly_keep or without. */
#if TG_TUNE_LAYOUT == 2
#define N3_SNOW 1
#else
#define N3_SNOW 0
#endif

#define FLY_MAX        30
#define FLY_MAX_KEEP   180     /* N3 with fly_keep: ~3 s of pictures begun on schedule, across deep fades */
#define BAD_SYM        0.05f   /* was 0.016: -18 dB, where the picture is still a good one; noise has its own test (SK_NOISE) */
#if N3_SNOW
#define BAD_KEEP       0.380f  /* -4.2 dB: with fly_keep, while the sequences are known, a symbol only this bad counts against its picture */
#else
#define BAD_KEEP       0.316f  /* -5 dB: with fly_keep, while the sequences are known, a symbol only this bad counts against its picture */
#endif
#define BAD_SNOW       0.200f  /* -7 dB: N3 with fly_keep, the same without the sequences, once a picture has been shown */
#define SK_NOISE_SNOW  0.50f   /* N3 with fly_keep, once a picture has been shown: SK_NOISE's place */
#define BAD_SEQ        0.085f  /* -10.7 dB: BAD_SYM while the sequences are known (seq_left), "DSP 4 antennas (upstream)" only */
/* The AP of e607670 (DSP 4 antennas, fw/ant4/) measures its error against the level of the combined pilots, no longer against
 * the data's power, which noise made larger; it marks its packets with S2_FLAG_AXES. For those, as his ofdm_frontend.c: */
#define BAD_SYM_PIL    0.065f  /* -11.9 dB */
#define BAD_SEQ_PIL    0.115f  /* -9.4 dB while the sequences are known; and noise alone does not drop such a picture */
#define S2_FLAG_AXES   0x20u   /* upstream's S2_OFDM_SYM_FLAG_AXES (67d9f44): inner_q15 is the signed Q15 share on the axes */
#define S2_FLAG_DOUBT  0x40u   /* S2_OFDM_SYM_FLAG_DOUBT: the chunk's doubt block holds this symbol's bits */
#define S2_GAP_MOST    4096u
#define S2_TWICE_MOST  96u     /* 3 chunks, all there are buffers for; more than that in a row is a new count */
#define S2_LOCK_WINDOW 256u

#define BIN(k)         ((k) + 513)
#define CARRIER(j)     ((j) - 513)
#define B0             BIN(-444)

/* ---- Carrier descramble layout ---- */
typedef struct {
    uint8_t  band[OFDM_N];
    uint8_t  all_data[OFDM_N];
    int      n_all_data;
    uint8_t  gx[4][OFDM_N], gx_cell[4][OFDM_N];
    uint16_t cell[4][OFDM_N];
    int      n_cell[4];
#if defined(__aarch64__)
    uint16_t cell_base[4][64];
    uint8_t  cell_wide[4][64];
    uint8_t  cell_idx[4][64][16];
    int      cell_blks[4];
#endif
} layout_t;

static layout_t g_lay;
static int      g_lay_ready = 0;

/* ---- The symbols without cells, by what is in them ----
 * The cells of a picture follow each other without any mark, so one symbol too few or too many shifts everything after
 * it: a mosaic to the bottom, and grey rows for what is missing there. A symbol was left out when too few of its points
 * lay on the inner ring. That is also what a burst of interference or a wrong level looks like (flown 2026-12-20: 45 of
 * 1649 pictures, in clean surroundings, most of them 6 rows or 23 to 27 symbols short). The symbols that carry no cells
 * are told by their content instead, as ofdm_frontend.c does since v3 (more about it there): two fixed sequences of
 * signs. Here they are compared with the hard decisions, over the 743 carriers that carry data in every pilot phase,
 * each half of the band by itself as its sign is found by itself.
 * With a transmitter that sends other sequences nothing changes: they count only once a header has been seen that
 * matches, and for SEQ_KEEP symbols after the last such one. */
#define SEQ_MATCH  0.212f      /* mean of the halves' |correlation|: 0.97 clean; by chance 0.04, +- 0.02 */
#define SEQ_AXES   0.7f        /* points on the real axis: 0.97 clean; a picture symbol 0.25 to 0.32 */
#if N3_SNOW
#define SEQ_KEEP   120000      /* symbols (4.5 s) */
#else
#define SEQ_KEEP   80000       /* symbols (3 s) */
#endif
#define DOUBT_EVM  0.1f        /* -10 dB: from here on all cells of a symbol are doubted (ofdm_dsp_set_doubt) */
#define PH_TURN    8           /* good symbols in a row that have to agree on another pilot phase */
enum { SEQ_FILL = 0, SEQ_SYNC = 1 };
static const uint32_t SEQ_NEG[2][(OFDM_EQ_NB + 31) / 32] = {   /* carrier -444 + i: bit i set: -1 */
    { 0x7faf0a14u, 0x9363d294u, 0x2b073e69u, 0x1162841du, 0x1b3372a0u, 0x11260c0du, 0xd3b373a3u,
      0xeddae0c0u, 0x69d7cbd7u, 0x1b77dab4u, 0x076ac187u, 0x64c8d0a0u, 0x84090303u, 0xdd1beec9u,
      0x956b870eu, 0x54ec9c69u, 0x844d8b03u, 0x975fefdau, 0x79976bc3u, 0xee98241du, 0x72e0b177u,
      0xf9f2e59au, 0x163861d7u, 0x7debe689u, 0x59e78f1eu, 0xe8906087u, 0x0d0a1377u, 0x0055ea84u },
    { 0x18102264u, 0xf9fbdd99u, 0x8d20e978u, 0x040a9d12u, 0x872effc7u, 0xa54ab7c7u, 0x78d3bfd7u,
      0x91bb562cu, 0x0cb9db1cu, 0xf37edf16u, 0x44a95838u, 0xeb7efd72u, 0xbd5285a1u, 0x1a7c140au,
      0xb95818b3u, 0xe160ebddu, 0x1c12af74u, 0x99b3441au, 0x9db9f958u, 0x951a9f16u, 0x7ec7264eu,
      0xd1a3c72eu, 0x95b9db3cu, 0x6ce1428fu, 0xf3e7cf36u, 0xd5a95a3cu, 0x128624ebu, 0x00abf548u }
};
static uint8_t g_seq[2][OFDM_EQ_NB];        /* the bit of a sign as sent: 1 for + */

static void layout_init(void) {
    if (g_lay_ready) return;
    memset(&g_lay, 0, sizeof g_lay);
    for (int j = 0; j < OFDM_N; j++) {
        const int k = CARRIER(j);
        g_lay.band[j] = (abs(k) <= 444) ? 1 : 0;
        g_lay.all_data[j] = OFDM_DATA_CELL[0][j] & OFDM_DATA_CELL[1][j] & OFDM_DATA_CELL[2][j] & OFDM_DATA_CELL[3][j];
        g_lay.n_all_data += g_lay.all_data[j];
    }
    for (int ph = 0; ph < 4; ph++) {
        for (int j = OFDM_N - 1; j >= 0; j--) {
            const int fi = OFDM_XOR_PATTERN[ph][j] >> 2;
            const int fq = OFDM_XOR_PATTERN[ph][j] & 3;
            g_lay.gx[ph][j] = (uint8_t)((fi >= 2) | ((fq >= 2) << 1)
                                        | ((fi == 0 || fi == 3) << 2)
                                        | ((fq == 0 || fq == 3) << 3));
            if (OFDM_DATA_CELL[ph][j] && g_lay.band[j])
                g_lay.cell[ph][g_lay.n_cell[ph]++] = (uint16_t)j;
        }
        for (int i = 0; i < g_lay.n_cell[ph]; i++)
            g_lay.gx_cell[ph][i] = g_lay.gx[ph][g_lay.cell[ph][i]];
#if defined(__aarch64__)
        int blks = g_lay.n_cell[ph] / 16;
        if (blks > 64) blks = 64;
        g_lay.cell_blks[ph] = blks;
        for (int b = 0; b < blks; b++) {
            uint16_t min_j = OFDM_N, max_j = 0;
            for (int k = 0; k < 16; k++) {
                const uint16_t j = g_lay.cell[ph][16 * b + k];
                if (j < min_j) min_j = j;
                if (j > max_j) max_j = j;
            }
            const int span = (int)max_j - (int)min_j;
            g_lay.cell_base[ph][b] = min_j;
            if (span < 32 && (int)min_j + 32 <= OFDM_N) g_lay.cell_wide[ph][b] = 0;
            else if (span < 64 && (int)min_j + 64 <= OFDM_N) g_lay.cell_wide[ph][b] = 1;
            else g_lay.cell_wide[ph][b] = 2;
            for (int k = 0; k < 16; k++)
                g_lay.cell_idx[ph][b][k] = (uint8_t)(g_lay.cell[ph][16 * b + k] - min_j);
        }
#endif
    }
    for (int q = 0; q < 2; q++)
        for (int i = 0; i < OFDM_EQ_NB; i++) g_seq[q][i] = !(SEQ_NEG[q][i >> 5] >> (i & 31) & 1u);
    g_lay_ready = 1;
}

/* ---- SymbolKinds ---- */
#define SK_WIN       128
#define SK_EVERY     16
#define SK_CLEAN     0.258f
#define SK_MIN       0.1f
#define SK_MAX       0.3f
#define SK_NOISE     0.42f
#define SK_LOUD      1.08f
#define SK_QUIET     0.14f
#define SK_AXES_QAM  (-0.15f)
#define SK_AXES_KIND 0.2f
#define SK_AXES_ON   0.45f
#define SK_AXES_EDGE 0.25f
#define SK_NEAR      0.06f
#define SK_LOUD_AXES 1.07f
#define SK_LOUDER    1.12f
#define SK_FAR       0.12f
#define SK_NONE      (~0ULL)

typedef struct { float inner, axes; } shares_t;
typedef struct { uint64_t sym; float power; } came_t;
typedef enum { PLACE_BEFORE = 0, PLACE_INSIDE = 1, PLACE_END = 2 } place_t;

typedef struct {
    float   share[SK_WIN];
    float   mid;
    int     since;
    came_t *came;
    size_t  came_n;
} sym_kinds_t;

static void sk_reset(sym_kinds_t *sk) {
    for (int i = 0; i < SK_WIN; i++) sk->share[i] = SK_CLEAN;
    sk->mid = SK_CLEAN;
    sk->since = 0;
    for (size_t i = 0; i < sk->came_n; i++) { sk->came[i].sym = SK_NONE; sk->came[i].power = 0.0f; }
}

static void sk_came(sym_kinds_t *sk, uint64_t sym, float power) {
    sk->came[sym % sk->came_n].sym = sym;
    sk->came[sym % sk->came_n].power = power;
}

static float sk_power(const sym_kinds_t *sk, uint64_t sym) {
    const came_t *c = &sk->came[sym % sk->came_n];
    return c->sym == sym ? c->power : -1.0f;
}

static float sk_line(const sym_kinds_t *sk) {
    float v = 1.5f * sk->mid - SK_CLEAN;
    if (v < SK_MIN) return SK_MIN;
    if (v > SK_MAX) return SK_MAX;
    return v;
}

static float select_kth(float *a, int n, int k) {
    int lo = 0, hi = n - 1;
    while (lo < hi) {
        const float piv = a[(lo + hi) >> 1];
        int i = lo, j = hi;
        while (i <= j) {
            while (a[i] < piv) i++;
            while (a[j] > piv) j--;
            if (i <= j) {
                const float t = a[i]; a[i] = a[j]; a[j] = t;
                i++; j--;
            }
        }
        if (j < k) lo = i;
        if (k < i) hi = j;
    }
    return a[k];
}

static int sk_picture(sym_kinds_t *sk, uint64_t s, shares_t c) {
    sk->share[s % SK_WIN] = c.inner;
    if (sk->since < SK_WIN) sk->since++;
    if (s % SK_EVERY == 0) {
        float w[SK_WIN];
        memcpy(w, sk->share, sizeof w);
        sk->mid = select_kth(w, SK_WIN, SK_WIN / 2);
    }
    return c.axes < SK_AXES_QAM || (c.axes <= SK_AXES_KIND && c.inner >= sk_line(sk));
}

static float sk_loudness(const sym_kinds_t *sk, uint64_t s) {
    if (s < 2) return -1.0f;
    float a[4] = { sk_power(sk, s - 2), sk_power(sk, s - 1), sk_power(sk, s + 1), sk_power(sk, s + 2) };
#define SWP_F(x, y) do { if ((x) > (y)) { float t_ = (x); (x) = (y); (y) = t_; } } while (0)
    SWP_F(a[0], a[1]); SWP_F(a[2], a[3]);
    SWP_F(a[0], a[2]); SWP_F(a[1], a[3]);
#undef SWP_F
    float me = sk_power(sk, s), mid = 0.5f * (a[1] + a[2]);
    return (me < 0.0f || a[0] < 0.0f || !(mid > 0.0f)) ? -1.0f : (me / mid);
}

static int sk_picture_cells(const sym_kinds_t *sk, uint64_t s, shares_t c, place_t at,
                            float (*own)(const void *), const void *arg) {
    if (c.axes < SK_AXES_QAM) return 1;
    if (at == PLACE_BEFORE && c.axes > SK_AXES_EDGE) return 0;
    const float loud = sk_loudness(sk, s);
    const int on_axes = c.axes > SK_AXES_ON;
    if (on_axes && loud >= SK_LOUD_AXES) return 0;
    if (on_axes || loud >= SK_LOUDER) {
        const float o = own(arg), mn = c.inner < o ? c.inner : o;
        if (mn - sk_line(sk) < (on_axes ? SK_NEAR : SK_FAR)) return 0;
    }
    if (c.inner >= sk_line(sk)) return 1;
    if (at == PLACE_INSIDE && c.inner >= SK_MIN && loud >= 0.0f && loud < SK_LOUD) return 1;
    return 0;
}

static inline int sk_quiet(const sym_kinds_t *sk) { return sk->since == SK_WIN && sk_line(sk) < SK_QUIET; }

/* ---- Mode tracking (ModeReader, ModeVote, VtxMode, PictureStart) ---- */
#define MR_SHORT_FROM 19
#define MR_SHORT_TO   26
#define MR_MID_FROM   34
#define MR_MID_TO     37
#define MR_LONG_FROM  43
#define MR_LONG_TO    50
#define MODE_FIRST    3
#define MODE_CHANGE   60

typedef struct { int header_like, mid_pic, picture; } mode_reader_t;

static const ofdm_mode_t *mr_symbol(mode_reader_t *mr, int s, int picture) {
    if (s >= MR_SHORT_FROM && s <= MR_SHORT_TO && !picture) mr->header_like++;
    if (s == MR_SHORT_TO && mr->header_like < 5) return &OFDM_MODE_720P60;
    if (s >= MR_MID_FROM && s <= MR_MID_TO && picture) mr->mid_pic++;
    if (s >= MR_LONG_FROM && s <= MR_LONG_TO && picture) mr->picture++;
    if (s == MR_LONG_TO && mr->header_like >= 5)
        return mr->picture < 4 ? &OFDM_MODE_540P90CROP : mr->mid_pic >= 2 ? &OFDM_MODE_1080P30 : &OFDM_MODE_540P90;
    return NULL;
}

static int mr_tells(const ofdm_mode_t *m) {
    return m == &OFDM_MODE_720P60 || m == &OFDM_MODE_1080P30 || m == &OFDM_MODE_540P90 || m == &OFDM_MODE_540P90CROP;
}

typedef struct {
    const ofdm_mode_t *mode;
    int                settled;
    int                agree;
    int                other[OFDM_NUM_MODES];
} mode_vote_t;

static int mv_told(mode_vote_t *mv, const ofdm_mode_t *m) {
    if (m == mv->mode) {
        for (int i = 0; i < OFDM_NUM_MODES; i++) if (mv->other[i] > 0) mv->other[i]--;
        if (!mv->settled && ++mv->agree >= MODE_FIRST) mv->settled = 1;
        return 0;
    }
    mv->agree = 0;
    int idx = 0;
    for (int i = 0; i < OFDM_NUM_MODES; i++) if (OFDM_MODES[i] == m) { idx = i; break; }
    if (++mv->other[idx] < (mv->settled ? MODE_CHANGE : MODE_FIRST)) return 0;
    mv->mode = m;
    mv->settled = 1;
    memset(mv->other, 0, sizeof mv->other);
    return 1;
}

typedef struct {
    mode_vote_t        vote;
    const ofdm_mode_t *told;
    mode_reader_t      reader;
    const ofdm_mode_t *said;
    int                agreed;
} vtx_mode_t;

static const ofdm_mode_t *vm_mode(const vtx_mode_t *vm) { return vm->told ? vm->told : vm->vote.mode; }

static int vm_told(vtx_mode_t *vm, const ofdm_mode_t *m) {
    const int other = (m != vm_mode(vm));
    vm->told = m;
    if (other) vm->said = NULL;
    return other;
}

static int vm_frame_begins(vtx_mode_t *vm, int header_seen, uint64_t gap) {
    const ofdm_mode_t *said = vm->said;
    vm->said = NULL;
    memset(&vm->reader, 0, sizeof vm->reader);
    if (!header_seen || !said || vm->told) return 0;
    const uint64_t frame = (uint64_t)said->frame;
    return (gap == frame || gap == frame + 1) && mv_told(&vm->vote, said);
}

static int vm_symbol(vtx_mode_t *vm, int s, int picture, int sure) {
    const ofdm_mode_t *said = mr_symbol(&vm->reader, s, picture);
    if (!said) return 1;
    vm->said = said;
    vm->agreed = (said == vm_mode(vm)) || (vm->told && (sure || !mr_tells(vm->told)));
    return vm->agreed;
}

typedef struct {
    uint16_t began[64];
    int      learn, header;
    int      first, from, run;
    unsigned n;
} pic_start_t;

static void ps_mode(pic_start_t *ps, const ofdm_mode_t *m) {
    memset(ps->began, 0, sizeof ps->began);
    ps->first = ps->from = m->picture_from;
    ps->learn = !m->measured;
    ps->n = 0;
}

static void ps_symbol(pic_start_t *ps, int s, int picture, int quiet) {
    if (ps->run >= 3) return;
    ps->run = picture ? ps->run + 1 : 0;
    if (ps->run == 3 && ps->header && quiet && ps->learn) {
        int at = s - 2 - ps->first;
        if (at < 0) at = 0;
        if (at > 63) at = 63;
        ps->began[at]++;
        if (++ps->n == 4096u) {
            ps->n = 0;
            for (int i = 0; i < 64; i++) { ps->began[i] /= 2; ps->n += ps->began[i]; }
        }
        if (ps->n < 256u) return;
        unsigned least = ps->n / 256u;
        if (least < 2u) least = 2u;
        int i = 0;
        while (i < 63 && ps->began[i] < least) i++;
        if (ps->n == 256u || ps->first + i < ps->from || ps->began[ps->from - ps->first] < least / 2u)
            ps->from = ps->first + i;
    }
}

static const ofdm_status_mode_t *find_status_mode(uint8_t code) {
    for (size_t i = 0; i < sizeof(OFDM_STATUS_MODES) / sizeof(OFDM_STATUS_MODES[0]); i++)
        if (OFDM_STATUS_MODES[i].code == code) return &OFDM_STATUS_MODES[i];
    return NULL;
}

static int is_undecoded_mode(const ofdm_osd_t *o) {
    if (!o->have_status) return 0;
    const ofdm_status_mode_t *sm = find_status_mode(o->status[0]);
    if (!sm) return 0;
    for (int i = 0; i < OFDM_NUM_MODES; i++)
        if (strcmp(OFDM_MODES[i]->name, sm->name) == 0) return 0;
    return 1;
}

static const ofdm_mode_t *told_mode_from_osd(const ofdm_osd_t *o, ofdm_band_t band) {
    if (!o->have_status || o->status_repeats < 2) return NULL;
    const ofdm_status_mode_t *sm = find_status_mode(o->status[0]);
    if (!sm) return NULL;
    for (int i = 0; i < OFDM_NUM_MODES; i++)
        if (strcmp(OFDM_MODES[i]->name, sm->name) == 0 && OFDM_MODES[i]->band == band)
            return OFDM_MODES[i];
    return NULL;
}

/* ---- Frame timing math ---- */
typedef struct { int64_t n, longs; } frames_in_t;

static frames_in_t frames_in(const ofdm_mode_t *m, uint64_t gap) {
    const uint64_t cyc = (uint64_t)ofdm_mode_cycle(m);
    const int64_t n = (int64_t)((gap * (uint64_t)m->long_every + cyc / 2u) / cyc);
    const frames_in_t r = { n, (int64_t)gap - n * m->frame };
    return r;
}

static int whole_frames_mode(const ofdm_mode_t *m, uint64_t gap) {
    const frames_in_t f = frames_in(m, gap);
    return f.n >= 1 && f.longs >= 0 && f.longs <= f.n / m->long_every + 1;
}

static int whole_frames_band(uint64_t gap, ofdm_band_t band) {
    for (int i = 0; i < OFDM_NUM_MODES; i++)
        if (OFDM_MODES[i]->band == band && whole_frames_mode(OFDM_MODES[i], gap)) return 1;
    return 0;
}

static int late_header(const ofdm_mode_t *m, uint64_t gap) {
    const frames_in_t f = frames_in(m, gap);
    const int64_t late = f.longs - (f.n / m->long_every + 1);
    return f.n >= 1 && late > 0 && late <= m->picture_from - 16;
}

struct ofdm_frontend {
    ofdm_band_t        band;
    int                locked;
    int                bad;
    float              acq_cp, acq_hole, acq_pil;

    uint64_t           eq_sym_in;
    uint32_t           s2_idx;
    int                s2_have_idx;
    uint8_t            s2_good[S2_LOCK_WINDOW];
    unsigned           s2_good_at, s2_good_n;
    uint32_t           twice;

    uint8_t            eq_qcode[OFDM_N];
    uint8_t           *cells;
    size_t             n_cells;
    int                rows_emitted;
    int                in_frame;
    int                special_run;
    int                have_start;
    uint64_t           frame_start;
    unsigned           cycle;
    int                rhythm;
    int                fly;
    int                have_odd;
    uint64_t           odd_start;
    int                frame_sched;
    int                frame_syms;
    int                frame_bad;
    int                frame_noise;
    uint64_t           frames;
    uint64_t           dropped;
    uint64_t           held;
    double             evm_acc;
    link_evm_t         evm_seen;
    double             evm_sum;                        /* the mean of 4: each is of 40 carriers only */
    int                evm_n;
    int                doubt;                           /* ofdm_dsp_set_doubt */
    int                verdict;                         /* ofdm_dsp_last */
    double             verdict_err;

    int                seq_on;                          /* 0: as it was (OFDM_SEQ=0 in the environment) */
    int                upstream;                        /* ofdm_dsp_set_upstream */
    int                fly_keep;                        /* ofdm_dsp_set_fly_keep */
    int                carrier_marks;                   /* ofdm_dsp_set_carrier_marks */
    int                lost, lost_ok;                   /* ofdm_dsp_set_lost; pictures in a row that passed the usual rules */
    ofdm_dsp_lost_t    lc;                              /* since that call */
    bad_carriers_t     bc;                              /* the places in a symbol that come wrong every time (bad_carriers.h) */
    unsigned           bc_turn;                         /* pictures: which rows bc looks at */
    int                by_pil;                          /* the last packet was of an AP that slices by its pilots (BAD_SYM_PIL) */
    const ofdm_mode_t *want;                            /* ofdm_dsp_set_mode */
    int                seq_left, seq_run, seq_not;      /* SEQ_KEEP; SEQ_FILLs in a row up to this symbol */
    uint64_t           sync_at;                         /* 1 + the last symbol that was SEQ_SYNC; 0: none since the reset */
    int                ph_next, ph_odd, ph_odd_n;       /* the pilot phase due, -1: not known; another one and how often */
    int                kept, filled;                    /* this picture: symbols the old rule would have left out; that never came */
    int                skipped;                         /* this picture: symbols in its range that fe_takes() refused */
    uint16_t           skipped_at[24];                  /* the first of them, counted from the picture's start */
    uint32_t           full_pics;                       /* complete pictures, to log one now and then for comparison */
    ofdm_dsp_count_t   count;

    sym_kinds_t        kinds;
    vtx_mode_t         vtx_mode;
    pic_start_t        picture;
    ofdm_datalink_t    dl;
    uint64_t           told_packets;
    const ofdm_mode_t *shown_mode;

    ofdm_row_cb_t      on_row;
    uint64_t           came_us;
    void              *row_ctx;
};

static void fe_mode_changed(ofdm_frontend_t *fe) {
    const ofdm_mode_t *m = vm_mode(&fe->vtx_mode);
    bc_reset(&fe->bc);                                  /* (another mode has other places) */
    fe->cycle = (1u << m->long_every) - 1u;
    fe->shown_mode = m;
    ps_mode(&fe->picture, m);
}

/* What a symbol's signs say: the mean of the two halves' |correlation| with SEQ_FILL, SEQ_SYNC */
static void fe_seq(const uint8_t *restrict q, float out[2]) {
    for (int k = 0; k < 2; k++) {
        int sum = 0;
        for (int h = 0; h < 2; h++) {
            int same = 0, n = 0;
            for (int i = h ? OFDM_EQ_NB / 2 : 0; i < (h ? OFDM_EQ_NB : OFDM_EQ_NB / 2); i++) {
                const int d = g_lay.all_data[B0 + i];
                same += d & (q[B0 + i] ^ g_seq[k][i] ^ 1);
                n += d;
            }
            sum += abs(2 * same - n);
        }
        out[k] = (float)sum / (float)g_lay.n_all_data;
    }
}

/* Symbols the radio has skipped, in the middle of a picture: their cells stay empty, the rest keeps its place */
static void fe_gap(ofdm_frontend_t *fe, uint32_t n, int ph) {
    const ofdm_mode_t *m = vm_mode(&fe->vtx_mode);
    const uint64_t s0 = fe->eq_sym_in, from = fe->frame_start + (uint64_t)fe->picture.from;
    if (!fe->in_frame || fe->seq_left <= 0 || s0 < from || s0 + n >= fe->frame_start + (uint64_t)m->frame) return;
    const size_t max = ofdm_mode_stream(m);
    const int symbols = __atomic_load_n(&fe->doubt, __ATOMIC_RELAXED) >= 4;
    for (uint32_t i = 0; i < n; i++) {
        size_t c = (size_t)g_lay.n_cell[(ph + (int)(n - i)) & 3];
        if (c > max - fe->n_cells) c = max - fe->n_cells;
        bc_symbol(&fe->bc, fe->n_cells);
        memset(fe->cells + fe->n_cells, symbols ? 7 << OFDM_SYMBOL_SHIFT : 0, c);      /* (empty is as bad as can be) */
        fe->n_cells += c;
        fe->filled++;
    }
}

/* The pilot phase goes down by one with each symbol. Read wrongly in a bad one it would unscramble that one wrongly, and
 * another one may hold a cell more: so it is counted, and only PH_TURN good symbols that agree change the count. */
static int fe_phase(ofdm_frontend_t *fe, int ph, int good, uint32_t gap) {
    if (fe->ph_next < 0) { if (good) fe->ph_next = (ph + 3) & 3; return ph; }
    const int due = (fe->ph_next - (int)(gap & 3u)) & 3, off = (ph - due) & 3;
    fe->ph_next = (due + 3) & 3;
    if (!off) { fe->ph_odd_n = 0; return ph; }
    fe->count.ph_odd++;
    if (!good) return due;
    fe->ph_odd_n = off == fe->ph_odd ? fe->ph_odd_n + 1 : 1;
    fe->ph_odd = off;
    if (fe->ph_odd_n < PH_TURN) return due;
    fe->ph_odd_n = 0;
    fe->count.ph_turns++;
    fe->ph_next = (ph + 3) & 3;
    return ph;
}

/* what the cells of a symbol are marked with (ofdm_dsp_set_doubt) */
static uint8_t fe_marks(int mode, double err) {
    static const float DB[7] = OFDM_SYMBOL_DB;
    static float from[7];                                  /* only ever by the one thread that pushes symbols */
    if (!mode) return 0;
    int at = 0;
    if (mode >= 4) {
        if (from[6] == 0.0f) for (int i = 0; i < 7; i++) from[i] = powf(10.0f, 0.1f * DB[i]);
        while (at < 7 && err > (double)from[at]) at++;
    }
    if (mode == 5) return (uint8_t)(at << OFDM_SYMBOL_SHIFT);      /* OFDM_DOUBT_CELL is the slicer's, cell by cell */
    return (uint8_t)(at << OFDM_SYMBOL_SHIFT | (err > (double)DOUBT_EVM ? OFDM_DOUBT_SIGN : 0));
}

static void fe_take_cells(ofdm_frontend_t *fe, int ph, uint8_t doubt) {
    const uint16_t *at = g_lay.cell[ph];
    const uint8_t *gxc = g_lay.gx_cell[ph];
    const uint8_t *qc = fe->eq_qcode;
    const size_t max_stream = ofdm_mode_stream(vm_mode(&fe->vtx_mode));
    const size_t avail = max_stream > fe->n_cells ? max_stream - fe->n_cells : 0u;
    const size_t n = (size_t)g_lay.n_cell[ph] < avail ? (size_t)g_lay.n_cell[ph] : avail;
    uint8_t *restrict dst = fe->cells + fe->n_cells;
    size_t i = 0;
#if defined(__aarch64__)
    const int n_blks = g_lay.cell_blks[ph];
    for (int b = 0; (size_t)(b * 16 + 16) <= n && b < n_blks; b++, i += 16u) {
        const uint8_t w = g_lay.cell_wide[ph][b];
        const size_t base = g_lay.cell_base[ph][b];
        if (w == 0) {
            const uint8x16x2_t tbl2 = { { vld1q_u8(qc + base), vld1q_u8(qc + base + 16) } };
            const uint8x16_t v = vqtbl2q_u8(tbl2, vld1q_u8(g_lay.cell_idx[ph][b]));
            vst1q_u8(dst + i, veorq_u8(v, vld1q_u8(gxc + i)));
        } else if (w == 1) {
            const uint8x16x4_t tbl4 = { { vld1q_u8(qc + base), vld1q_u8(qc + base + 16),
                                          vld1q_u8(qc + base + 32), vld1q_u8(qc + base + 48) } };
            const uint8x16_t v = vqtbl4q_u8(tbl4, vld1q_u8(g_lay.cell_idx[ph][b]));
            vst1q_u8(dst + i, veorq_u8(v, vld1q_u8(gxc + i)));
        } else {
            for (size_t k = 0; k < 16u; k++) dst[i + k] = qc[at[i + k]] ^ gxc[i + k];
        }
    }
#endif
    for (; i + 4 <= n; i += 4) {
        dst[i]     = qc[at[i]]     ^ gxc[i];
        dst[i + 1] = qc[at[i + 1]] ^ gxc[i + 1];
        dst[i + 2] = qc[at[i + 2]] ^ gxc[i + 2];
        dst[i + 3] = qc[at[i + 3]] ^ gxc[i + 3];
    }
    for (; i < n; i++) dst[i] = qc[at[i]] ^ gxc[i];
    if (doubt) for (i = 0; i < n; i++) dst[i] |= doubt;
    bc_symbol(&fe->bc, fe->n_cells);
    /* the places that come wrong in every symbol: their blocks are looked at by "Hide broken blocks" (marks 4 and 5) */
    if (fe->carrier_marks) bc_mark(&fe->bc, dst, n, __atomic_load_n(&fe->doubt, __ATOMIC_RELAXED));
    fe->n_cells += n;
}

/* One row in four (another four each picture) for bad_carriers.h: its luma blocks, after the row went on its way */
static void fe_bc_row(ofdm_frontend_t *fe, const ofdm_mode_t *m, int row) {
    if (m->unit.luma != 22 || ((unsigned)row & 3u) != (fe->bc_turn & 3u)) return;  /* (ofdm_luma_odd knows those only) */
    const size_t rc = ofdm_mode_row_cells(m), uc = (size_t)ofdm_unit_cells(m->unit);
    const uint8_t *cells = fe->cells + (size_t)row * rc;
    for (int u = 0; u < m->units; u++)
        for (int j = 0; j < 2; j++) {
            const size_t at = (size_t)u * uc + 22u * (size_t)j;
            bc_block(&fe->bc, (size_t)row * rc + at, 22, ofdm_luma_odd(m, cells + at));
        }
}

static void fe_start_frame(ofdm_frontend_t *fe, uint64_t s, int picture) {
    fe->special_run = picture ? 0 : fe->special_run + 1;
    const ofdm_mode_t *m = vm_mode(&fe->vtx_mode);
    const int le = m->long_every, cyc = ofdm_mode_cycle(m);
    const uint64_t start = s >= 15 ? s - 15 : 0;
    const uint64_t gap = fe->have_start ? start - fe->frame_start : 0;
    int seen = (fe->special_run == 13 && s >= 15), sync = 0;
    if (fe->seq_left > 0) seen = sync = s >= 15 && fe->sync_at == s - 11u;     /* 12 symbols after the sync, however many of those were read */
    const int long_hdr = (fe->vtx_mode.said == m && m->picture_from > MR_SHORT_TO);
    const uint64_t own_span = long_hdr ? (uint64_t)(m->frame - (m->picture_from - 16)) : (uint64_t)OFDM_HEADER_SPAN;
    if (seen && fe->have_start && gap < own_span) {
        if (gap == 1 && fe->in_frame && fe->frame_sched) { fe->frame_sched = 0; fe->fly = 0; }
        return;
    }
    const int fits = whole_frames_band(gap, fe->band);
    int moved = 0;
    if (seen && !sync && fe->rhythm && !fits && gap < 64ULL * (uint64_t)cyc) {
        if (late_header(m, gap)) {
            seen = 0;
        } else {
            seen = moved = (fe->have_odd && whole_frames_band(start - fe->odd_start, fe->band));
            fe->have_odd = 1; fe->odd_start = start;
        }
    }
    const int known = (fe->cycle & (fe->cycle - 1u)) == 0u;
    const int due = !seen && known && fe->vtx_mode.agreed && fe->fly < (N3_SNOW && fe->fly_keep ? FLY_MAX_KEEP : FLY_MAX)
                    && s == fe->frame_start + (uint64_t)m->frame + (uint64_t)(fe->cycle == (1u << (le - 1))) + 15u;
    if (!seen && !due) return;

    if (vm_frame_begins(&fe->vtx_mode, seen, gap)) {
        fe_mode_changed(fe);
    } else {
        const frames_in_t fi = frames_in(m, gap);
        unsigned next = 0;
        for (int c = 0; c < le; c++)
            if (((fe->cycle >> c) & 1u) && (c + fi.n) / le == fi.longs)
                next |= 1u << ((c + fi.n) % le);
        fe->cycle = (fe->have_start && gap < 64ULL * (uint64_t)cyc && next) ? next : ((1u << le) - 1u);
    }
    fe->have_odd = 0;
    if (!due) fe->rhythm = fits || moved;
    fe->fly = due ? fe->fly + 1 : 0;
    fe->frame_sched = due;
    fe->frame_syms = fe->frame_bad = fe->frame_noise = 0;
    fe->kept = fe->filled = 0;
    fe->skipped = 0;
    fe->picture.run = 0;
    fe->picture.header = seen;
    if (fe->in_frame) { fe->dropped++; fe->lc.cut++; }
    fe->lc.begun++;
    fe->in_frame = 1;
    fe->have_start = 1;
    fe->frame_start = start;
    if (fe->bc.n_at) { bc_end(&fe->bc); fe->bc_turn++; }
    bc_begin(&fe->bc);
    fe->n_cells = 0;
    fe->rows_emitted = 0;
    if (fe->on_row) fe->on_row(fe->row_ctx, -1, NULL, 0, vm_mode(&fe->vtx_mode)); /* begins; the one before is over */
}

ofdm_frontend_t *ofdm_dsp_create(ofdm_band_t band) {
    layout_init();
    ofdm_frontend_t *fe = (ofdm_frontend_t *)calloc(1, sizeof *fe);
    if (!fe) return NULL;
    fe->band = band;
    fe->evm_acc = -1.0;
    fe->ph_next = -1;
    const char *e = getenv("OFDM_SEQ");
    fe->seq_on = !(e && e[0] == '0');
    fe->carrier_marks = 1;

    fe->cells = (uint8_t *)malloc(OFDM_MAX_STREAM);
    fe->kinds.came_n = 64u;
    fe->kinds.came = (came_t *)calloc(fe->kinds.came_n, sizeof(came_t));
    if (!fe->cells || !fe->kinds.came) {
        free(fe->cells);
        free(fe->kinds.came);
        free(fe);
        return NULL;
    }

    sk_reset(&fe->kinds);
    ofdm_datalink_init(&fe->dl);

    const ofdm_mode_t *def = (band == OFDM_BAND_NARROW) ? &OFDM_MODE_540P60 : &OFDM_MODE_720P60;
    fe->vtx_mode.vote.mode = def;
    fe->vtx_mode.told = (band == OFDM_BAND_NARROW) ? &OFDM_MODE_540P60 : NULL;
    fe_mode_changed(fe);
    return fe;
}

void ofdm_dsp_destroy(ofdm_frontend_t *fe) {
    if (!fe) return;
    free(fe->cells);
    free(fe->kinds.came);
    free(fe);
}

void ofdm_dsp_came(ofdm_frontend_t *fe, uint64_t t_us) { fe->came_us = t_us; }
uint64_t ofdm_dsp_row_came(const ofdm_frontend_t *fe) { return fe->came_us; }

void ofdm_dsp_set_row_cb(ofdm_frontend_t *fe, ofdm_row_cb_t on_row, void *ctx) {
    if (!fe) return;
    fe->on_row = on_row;
    fe->row_ctx = ctx;
}

void ofdm_dsp_status(const ofdm_frontend_t *fe, ofdm_status_t *out) {
    memset(out, 0, sizeof *out);
    if (!fe) return;
    out->locked   = fe->locked;
    out->acq_cp   = fe->acq_cp;
    out->acq_hole = fe->acq_hole;
    out->acq_pil  = fe->acq_pil;
    out->frames   = __atomic_load_n(&fe->frames, __ATOMIC_RELAXED);
    out->dropped  = fe->dropped;
    out->held     = fe->held;
    out->mode     = fe->shown_mode;
    ls_read(&fe->evm_seen, &out->evm);
    out->evm_db   = (fe->evm_acc > 0.0) ? (10.0 * log10(fe->evm_acc)) : 0.0;
}

/* The packets hold decisions only, nothing about how sure each of them is, but the error of the symbol as a whole */
void ofdm_dsp_set_doubt(ofdm_frontend_t *fe, int on) {
    if (fe) __atomic_store_n(&fe->doubt, on, __ATOMIC_RELAXED);
}

void ofdm_dsp_set_upstream(ofdm_frontend_t *fe, int on) { if (fe) fe->upstream = on != 0; }
void ofdm_dsp_set_fly_keep(ofdm_frontend_t *fe, int on) { if (fe) fe->fly_keep = on != 0; }
/* The picture is lost (view.c: none for WARN_US). From here on fe->lost lets damaged pictures through that the usual rules
 * drop: a damaged live one says more than a frozen one. It ends by itself after three in a row that pass those rules, so
 * normal reception is never touched. Not before the first picture: noise on an empty channel is not to be shown. */
void ofdm_dsp_set_lost(ofdm_frontend_t *fe) {
    if (!N3_SNOW || !fe || !fe->fly_keep || !fe->frames || fe->lost) return;
    fe->lost = 1;
    fe->lost_ok = 0;
    memset(&fe->lc, 0, sizeof fe->lc);
}
int ofdm_dsp_lost(const ofdm_frontend_t *fe, ofdm_dsp_lost_t *out) {
    if (out) *out = fe->lc;
    return fe->lost;
}
void ofdm_dsp_set_carrier_marks(ofdm_frontend_t *fe, int on) { if (fe) fe->carrier_marks = on != 0; }
int  ofdm_dsp_bad_carriers(const ofdm_frontend_t *fe, uint32_t *looks, uint32_t *found) {
    if (!fe) return 0;
    if (looks) *looks = fe->bc.looks;
    if (found) *found = fe->bc.found;
    int n = 0;
    for (int p = 0; p < BC_POS; p++) n += fe->bc.bad[p];
    return n;
}

void ofdm_dsp_set_mode(ofdm_frontend_t *fe, int which) {
    static const ofdm_mode_t *const CHOSEN[] = {
        NULL, &OFDM_MODE_720P60, &OFDM_MODE_1080P30, &OFDM_MODE_540P90, &OFDM_MODE_540P90CROP, &OFDM_MODE_540P60
    };
    if (fe) __atomic_store_n(&fe->want, which > 0 && which < 6 ? CHOSEN[which] : NULL, __ATOMIC_RELAXED);
}

void ofdm_dsp_count(const ofdm_frontend_t *fe, ofdm_dsp_count_t *out) { *out = fe->count; }

int ofdm_dsp_last(const ofdm_frontend_t *fe, double *err) { *err = fe->verdict_err; return fe->verdict; }

const ofdm_osd_t *ofdm_dsp_osd(const ofdm_frontend_t *fe) {
    return &fe->dl.osd;
}

static float s2_own_const(const void *arg) {
    return *(const float *)arg;
}

/* Does this symbol, inside the picture, carry its cells? */
static int fe_takes(ofdm_frontend_t *fe, uint64_t s, shares_t c, place_t at, int fill) {
    const int was = sk_picture_cells(&fe->kinds, s, c, at, s2_own_const, &c.inner);
    if (fe->seq_left <= 0) return was;
    if (fill) return 0;
    /* (a mode with a long header: what comes before the picture may be of neither kind) */
    if (at == PLACE_BEFORE && fe->picture.run <= 1 && vm_mode(&fe->vtx_mode)->picture_from > MR_SHORT_TO) return was;
    fe->kept += !was;
    return 1;
}

void ofdm_dsp_doubt_of(const uint8_t *block, unsigned s, uint8_t out[S2_DOUBT_BYTES]) {
    const uint8_t *bank = block + (size_t)(s >> 2) * 4u * S2_DOUBT_BYTES;
    memcpy(out, bank + 64u * (s & 3u), 64u);
    memcpy(out + 64, bank + 256u + 48u * (s & 3u), 48u);
}

/* 8 bits to 8 bytes of OFDM_DOUBT_CELL (0x10), byte i of bit i */
static inline uint64_t dbt_spread(unsigned v) {
    const uint64_t t = ((uint64_t)v * 0x0101010101010101ull) & 0x8040201008040201ull;
    return ((t + 0x7f7f7f7f7f7f7f7full) & 0x8080808080808080ull) >> 3;
}

void ofdm_dsp_doubt_cells(uint8_t *q, const uint8_t doubt[S2_DOUBT_BYTES], unsigned ph) {
    const unsigned b = (ph >> 4) & 15u, r = b & 7u;
    uint8_t lin[S2_DOUBT_BYTES + 2];                   /* bin k at bit k: from base_f & 8 on, the halves' bytes swap */
    for (unsigned w = 0; w < S2_DOUBT_BYTES; w += 2u) {
        lin[w]      = doubt[w + (b >> 3 & 1u)];
        lin[w + 1u] = doubt[w + 1u - (b >> 3 & 1u)];
    }
    lin[S2_DOUBT_BYTES] = lin[S2_DOUBT_BYTES + 1] = 0;
    for (unsigned g = 0; 8u * g < (unsigned)OFDM_EQ_NB; g++) {     /* carriers 8g .. 8g + 7 are bins 8g + r .. */
        unsigned v = ((unsigned)lin[g] | (unsigned)lin[g + 1u] << 8) >> r & 0xffu;
        const unsigned left = (unsigned)OFDM_EQ_NB - 8u * g;
        if (left < 8u) {
            v &= (1u << left) - 1u;
            for (unsigned i = 0; i < left; i++) q[8u * g + i] |= (uint8_t)(dbt_spread(v) >> (8u * i));
            break;
        }
        uint64_t x;
        memcpy(&x, q + 8u * g, 8);
        x |= dbt_spread(v);
        memcpy(q + 8u * g, &x, 8);
    }
}

int ofdm_dsp_doubt_bit(const uint8_t doubt[S2_DOUBT_BYTES], unsigned ph, unsigned j) {
    const unsigned b = (ph >> 4) & 15u, k = j + (b & 7u), t = k & 31u;
    const unsigned bit = (((b & 8u) + t) & 15u) | (t & 16u);
    return (doubt[4u * (k >> 5) + (bit >> 3)] >> (bit & 7u)) & 1;
}

void ofdm_dsp_push(ofdm_frontend_t *fe, uint32_t sym_idx, uint8_t ph, uint8_t flags,
                   uint16_t inner_q15, uint16_t evm_q15, float band_pwr,
                   const int16_t dl_iq[6], const uint8_t nib[448],
                   ofdm_frame_cb_t on_frame, void *ctx) {
    ofdm_dsp_push_doubts(fe, sym_idx, ph, flags, inner_q15, evm_q15, band_pwr, dl_iq, nib, NULL, on_frame, ctx);
}

/* Continuous inverse-EVM soft-decision weighting + impulse clamping for Viterbi OSD:
 * evm_q15 / 32768 is linear error variance (noise/signal power), so floor / (err + floor)
 * preserves matched-filter LLR scaling across fades while staying uniform on clean symbols. */
static inline void dsp_push_dl_weighted(ofdm_datalink_t *dl, const int16_t dl_iq[6], int good, uint16_t evm_q15) {
    const float e_var = (!good && evm_q15 == 0u) ? 2.0f : ((float)evm_q15 * (1.0f / 32768.0f));
    const float w_evm = (0.04f / (e_var + 0.04f)) * (good ? 1.0f : 0.25f);
    const float lim   = 3.0f;
    ofdm_cf_t dlc[3];
    for (int i = 0; i < 3; i++) {
        float re = (float)dl_iq[2 * i]     * (1.0f / 4096.0f);
        float im = (float)dl_iq[2 * i + 1] * (1.0f / 4096.0f);
        if (re >  lim) re =  lim; else if (re < -lim) re = -lim;
        if (im >  lim) im =  lim; else if (im < -lim) im = -lim;
        dlc[i].re = re * w_evm;
        dlc[i].im = im * w_evm;
    }
    ofdm_datalink_push(dl, dlc);
}

void ofdm_dsp_push_doubts(ofdm_frontend_t *fe, uint32_t sym_idx, uint8_t ph, uint8_t flags,
                          uint16_t inner_q15, uint16_t evm_q15, float band_pwr,
                          const int16_t dl_iq[6], const uint8_t nib[448], const uint8_t doubt[S2_DOUBT_BYTES],
                          ofdm_frame_cb_t on_frame, void *ctx) {
    if (!fe || !nib) return;
    uint32_t gap = 0;
    fe->verdict = -1;

    if (flags & 4u) { /* S2_OFDM_SYM_FLAG_LOCK_RESET */
        fe->in_frame     = 0;
        fe->special_run  = 0;
        fe->have_start   = 0;
        fe->rhythm       = 0;
        fe->fly          = 0;
        fe->have_odd     = 0;
        fe->n_cells      = 0;
        fe->rows_emitted = 0;
        fe->frame_sched  = 0;
        fe->seq_run      = 0;
        /* the sequences stay known for a while: the first one after the new lock counts */
        if (N3_SNOW && fe->seq_left > SEQ_KEEP / 2) fe->seq_left = SEQ_KEEP / 2;
        fe->sync_at      = 0;
        fe->ph_next      = -1;
        fe->ph_odd_n     = 0;
        fe->frame_syms   = fe->frame_bad = fe->frame_noise = 0;
        sk_reset(&fe->kinds);
        ofdm_datalink_reset(&fe->dl);
    } else if (fe->s2_have_idx && fe->s2_idx - sym_idx < S2_TWICE_MOST && fe->twice < S2_TWICE_MOST) {
        fe->twice++;                    /* had that one: its cells would push the rest of the picture out of its place */
        fe->count.twice++;
        return;
    } else if (fe->s2_have_idx && (sym_idx - fe->s2_idx - 1u) < S2_GAP_MOST) {
        /* Advance symbol counter across dropped USB chunks or catch-up/skip-ahead jumps */
        gap = sym_idx - fe->s2_idx - 1u;
        if (gap) fe_gap(fe, gap, ph & 3);
        fe->eq_sym_in += gap;
    }
    fe->twice       = 0;
    fe->s2_idx      = sym_idx;
    fe->s2_have_idx = 1;

    const uint64_t s = fe->eq_sym_in++;
    const int good = (flags & 1u) != 0u; /* S2_OFDM_SYM_FLAG_GOOD */
    const int cell_ph = fe_phase(fe, ph & 3, good, gap);
    fe->bad = good ? 0 : (fe->bad + 1);
    /* Lock hysteresis over last 256 packets: lock >= 50%, unlock < 25% (rejects ~4% noise GOOD spikes) */
    const unsigned at = fe->s2_good_at++ % S2_LOCK_WINDOW;
    fe->s2_good_n += (unsigned)good - fe->s2_good[at];
    fe->s2_good[at] = (uint8_t)good;
    if (!fe->locked && fe->s2_good_n >= S2_LOCK_WINDOW / 2u) fe->locked = 1;
    else if (fe->locked && fe->s2_good_n < S2_LOCK_WINDOW / 4u) fe->locked = 0;
    fe->acq_cp   = fe->locked ? 0.95f : 0.0f;
    fe->acq_pil  = fe->locked ? 0.95f : 0.0f;
    fe->acq_hole = fe->locked ? 0.02f : 0.0f;

    /* Unpack 889 4-bit 16-QAM nibbles into fe->eq_qcode[B0..END_BIN-1] and compute exact
     * full-carrier inner-ring share over all ~744 data carriers (ARM64 NEON 32-carrier/iter fast path). */
    uint32_t in_cnt = 0u, ax_cnt = 0u;
    int j = 0;
#if defined(__aarch64__) || defined(__ARM_NEON)
    {
        const uint8x16_t m0f = vdupq_n_u8(0x0fu), m0c = vdupq_n_u8(0x0cu);
        const uint8x16_t m00 = vdupq_n_u8(0x00u), m04 = vdupq_n_u8(0x04u);
        uint8x16_t in_v = m00, ax_v = m00;
        for (; j + 32 <= OFDM_EQ_NB; j += 32) {
            const uint8x16_t raw = vld1q_u8(nib + (j >> 1));
            const uint8x16x2_t z = vzipq_u8(vandq_u8(raw, m0f), vshrq_n_u8(raw, 4));
            vst1q_u8(fe->eq_qcode + B0 + j, z.val[0]);
            vst1q_u8(fe->eq_qcode + B0 + j + 16, z.val[1]);
            const uint8x16_t d0 = vld1q_u8(g_lay.all_data + B0 + j);
            const uint8x16_t d1 = vld1q_u8(g_lay.all_data + B0 + j + 16);
            const uint8x16_t r0 = vandq_u8(z.val[0], m0c), r1 = vandq_u8(z.val[1], m0c);
            in_v = vaddq_u8(in_v, vaddq_u8(vandq_u8(d0, vceqq_u8(r0, m00)), vandq_u8(d1, vceqq_u8(r1, m00))));
            ax_v = vaddq_u8(ax_v, vaddq_u8(vandq_u8(d0, vceqq_u8(r0, m04)), vandq_u8(d1, vceqq_u8(r1, m04))));
        }
#if defined(__aarch64__)
        in_cnt = vaddlvq_u8(in_v);
        ax_cnt = vaddlvq_u8(ax_v);
#else
        uint8_t ib[16], ab[16];
        vst1q_u8(ib, in_v); vst1q_u8(ab, ax_v);
        for (int k = 0; k < 16; k++) { in_cnt += ib[k]; ax_cnt += ab[k]; }
#endif
    }
#endif
    for (; j < OFDM_EQ_NB; j++) {
        const uint8_t b = (j & 1) ? (uint8_t)(nib[j >> 1] >> 4) : (uint8_t)(nib[j >> 1] & 0x0fu);
        const int idx = B0 + j;
        fe->eq_qcode[idx] = b;
        if (g_lay.all_data[idx] && (b & 0x0cu) == 0u) in_cnt++;
        ax_cnt += g_lay.all_data[idx] & ((b & 0x0cu) == 4u);
    }
    /* the slicer's own doubts (ap_ofdm.c S2_AP_DOUBT, dsp_ofdm_kernels.py _ref_rot_slice_doubt) */
    if (doubt && (flags & S2_FLAG_DOUBT) && __atomic_load_n(&fe->doubt, __ATOMIC_RELAXED) == 5) {
        ofdm_dsp_doubt_cells(fe->eq_qcode + B0, doubt, ph);
        fe->count.doubt_syms++;
    }
    const float inner = (g_lay.n_all_data > 0)
                      ? ((float)in_cnt / (float)g_lay.n_all_data)
                      : ((float)inner_q15 / 32768.0f);

    if (dl_iq) dsp_push_dl_weighted(&fe->dl, dl_iq, good, evm_q15);

    sk_came(&fe->kinds, s, band_pwr);
    /* upstream's AP of 67d9f44 and ours of e607670 (fw/ant4/) say how many points lie on the axes (as the E3T frontend uses it);
     * the 2-antenna AP says nothing there */
    const int fw_axes = (flags & S2_FLAG_AXES) != 0u;
    fe->by_pil = fw_axes && !fe->upstream;
    const double bad_sym = fe->by_pil ? (double)BAD_SYM_PIL : (double)BAD_SYM;
    const shares_t sh = { inner, fw_axes ? (float)(int16_t)inner_q15 / 32767.0f : 0.0f };
    int picture = sk_picture(&fe->kinds, s, sh), fill = 0, sync = 0;
    const float axes = (float)ax_cnt / (float)g_lay.n_all_data;
    if (fe->seq_on) {
        float q[2];
        fe_seq(fe->eq_qcode, q);
        fill = q[SEQ_FILL] > SEQ_MATCH;
        sync = q[SEQ_SYNC] > SEQ_MATCH;
        fe->seq_run = fill ? fe->seq_run + 1 : 0;
        if (sync) fe->sync_at = s + 1u;
        if (fe->seq_run == 12 && fe->sync_at == s - 11u) fe->seq_left = SEQ_KEEP;
        else if (fe->seq_left > 0) fe->seq_left--;
        /* symbols of the header's kind beyond doubt that are neither: another transmitter */
        fe->seq_not = (axes > SEQ_AXES && good && !fill && !sync) ? fe->seq_not + 1 : 0;
        if (fe->seq_not >= 4) fe->seq_left = 0;
        if (fe->seq_left > 0) picture = !(fill || sync);
    }
    const double err = (double)evm_q15 / 32768.0;
    fe->verdict = !good || (picture && err > bad_sym) ? 1 : picture ? 0 : -1;
    fe->verdict_err = picture ? err : 0.0;
    if (picture) {                                          /* (bad ones too, they are what the picture shows) */
        fe->evm_sum += err;
        if (++fe->evm_n == 4) { ls_evm(&fe->evm_seen, fe->evm_sum / 4.0); fe->evm_sum = 0.0; fe->evm_n = 0; }
    }
    if (picture && good) {
        const double div = fe->frame_sched ? 256.0 : 64.0;
        fe->evm_acc = fe->evm_acc >= 0.0 ? fe->evm_acc + (err - fe->evm_acc) / div : err;
    }

    fe_start_frame(fe, s, picture);
    if (fe->in_frame && !fe->frame_sched && !vm_symbol(&fe->vtx_mode, (int)(s - fe->frame_start), picture, fe->seq_left > 0)) {
        if (N3_SNOW && fe->fly_keep && (fe->vtx_mode.told || fe->frames > 0u)) {
            fe->vtx_mode.agreed = 1;    /* the mode is known: a noisy header does not end a snowy picture */
        } else {
            fe->in_frame = 0;
            fe->dropped++;
        }
    }

    const ofdm_mode_t *m = vm_mode(&fe->vtx_mode);
    int deliver = 0;
    if (fe->in_frame && s >= fe->frame_start + (uint64_t)m->picture_from) {
        const int snow = N3_SNOW && fe->fly_keep && fe->frames > 0u;       /* a picture has been shown: keep showing it */
        const int noise = inner > (snow ? SK_NOISE_SNOW : SK_NOISE);
        fe->frame_syms++;
        const double bad_at = (fe->fly_keep && fe->seq_left > 0) ? (double)BAD_KEEP
                            : (fe->by_pil && fe->seq_left > 0) ? (double)BAD_SEQ_PIL
                            : (fe->upstream && fe->seq_left > 0) ? (double)BAD_SEQ
                            : snow ? (double)BAD_SNOW : bad_sym;
        if (fe->frame_sched && err > bad_at) fe->frame_bad++;
        if (noise) fe->frame_noise++;
        ps_symbol(&fe->picture, (int)(s - fe->frame_start), picture, sk_quiet(&fe->kinds));
        const place_t at_p = (fe->picture.run < 3) ? PLACE_BEFORE
                           : (s + 2 < fe->frame_start + (uint64_t)m->frame) ? PLACE_INSIDE : PLACE_END;
        if (s >= fe->frame_start + (uint64_t)fe->picture.from &&
            (fe_takes(fe, s, sh, at_p, fill) ||
             /* without the sequences: inside a snowy picture begun on schedule, keep the cells in their places */
             (snow && fe->seq_left <= 0 && fe->frame_sched && at_p == PLACE_INSIDE && sh.axes <= SK_AXES_ON))) {
            fe_take_cells(fe, cell_ph, fe_marks(__atomic_load_n(&fe->doubt, __ATOMIC_RELAXED), err));
        } else {
            if (fe->skipped < 24) fe->skipped_at[fe->skipped] = (uint16_t)(s - fe->frame_start);
            fe->skipped++;
        }

        if (fe->on_row && !is_undecoded_mode(&fe->dl.osd)) {
            const size_t rc = ofdm_mode_row_cells(m);
            while (fe->rows_emitted < m->rows && fe->n_cells >= (size_t)(fe->rows_emitted + 1) * rc) {
                fe->on_row(fe->row_ctx, fe->rows_emitted, fe->cells + (size_t)fe->rows_emitted * rc, rc, m);
                if (fe->carrier_marks) fe_bc_row(fe, m, fe->rows_emitted);
                fe->rows_emitted++;
            }
        }

        if (fe->n_cells >= ofdm_mode_stream(m) || s >= fe->frame_start + (uint64_t)m->frame + DSP_TAIL_END + 1u) {
            fe->in_frame = 0;
            const size_t full = ofdm_mode_stream(m);
            /* where the symbols without cells are: one short picture in 64 into the log, one complete one in 512 */
            const int cut = fe->n_cells < full;
            if (cut ? fe->count.short_pics++ % 64u == 0u : fe->full_pics++ % 512u == 0u) {
                char at[160];
                int o = 0;
                at[0] = 0;
                for (int i = 0; i < fe->skipped && i < 24; i++) o += snprintf(at + o, sizeof at - (size_t)o, " %u", fe->skipped_at[i]);
                fprintf(stderr, "open_ofdm (s2): %s picture: %zu of %zu cells missing, ended at symbol %d (frame %d), "
                        "%d symbols not taken (picture from %d, found %d) at%s\n", cut ? "short" : "full",
                        full - (fe->n_cells < full ? fe->n_cells : full), full, (int)(s - fe->frame_start),
                        m->frame, fe->skipped, m->picture_from, fe->picture.from, at);
            }
            if (fe->n_cells + ofdm_mode_row_cells(m) < full) fe->count.lost_pics++;
            if (fe->kept) { fe->count.saved_pics++; fe->count.kept += (uint64_t)fe->kept; }
            if (fe->filled) { fe->count.gap_pics++; fe->count.filled += (uint64_t)fe->filled; }
            /* e607670: a picture begun on the sequences (not on schedule) is not dropped for noise alone */
            const int drop_noise = (snow ? fe->seq_left == 0 : (!fe->by_pil || fe->seq_left == 0 || fe->frame_sched))
                                   && 2 * fe->frame_noise > fe->frame_syms;
            int drop = (fe->frame_sched && 2 * fe->frame_bad > fe->frame_syms) || drop_noise;
            /* N3, the picture lost (ofdm_dsp_set_lost): anything with something in it is shown, only a picture that is all
             * but noise is not; three in a row that pass the usual rules end that */
            if (fe->lost) {
                fe->lost_ok = drop ? 0 : fe->lost_ok + 1;
                if (fe->lost_ok >= 3) fe->lost = 0;
                const int empty = 8 * fe->frame_noise > 7 * fe->frame_syms;
                if (empty) fe->lc.noise++;
                else if (drop) fe->lc.damaged++;
                drop = empty;
            }
            if (drop) {
                fe->dropped++;
            } else {
                __atomic_store_n(&fe->frames, fe->frames + 1u, __ATOMIC_RELAXED);
                deliver = 1;
            }
        }
    }

    /* the mode chosen in the menu, as long as the VTX has not named one: then its word counts */
    const ofdm_mode_t *want = __atomic_load_n(&fe->want, __ATOMIC_RELAXED);
    if (want && want->band == fe->band && !told_mode_from_osd(&fe->dl.osd, fe->band) &&
        vm_told(&fe->vtx_mode, want)) {
        if (fe->in_frame) { fe->in_frame = 0; fe->dropped++; }
        fe_mode_changed(fe);
        return;
    }

    if (fe->dl.osd.packets != fe->told_packets) {
        fe->told_packets = fe->dl.osd.packets;
        const ofdm_mode_t *tm = told_mode_from_osd(&fe->dl.osd, fe->band);
        if (tm && vm_told(&fe->vtx_mode, tm)) {
            if (fe->in_frame) { fe->in_frame = 0; fe->dropped++; }
            fe_mode_changed(fe);
            return;
        }
    }

    if (deliver) {
        if (!is_undecoded_mode(&fe->dl.osd)) {
            if (on_frame) on_frame(ctx, fe->cells, fe->n_cells, m);
        } else {
            fe->held++;
        }
    }
}

/* What the display asks of the receiver that runs (view.c's g_rx); there are no samples to push here */
const ofdm_rx_t OFDM_RX_DSP = {
    .name = "dsp", .destroy = ofdm_dsp_destroy, .set_row_cb = ofdm_dsp_set_row_cb, .set_doubt = ofdm_dsp_set_doubt,
    .came = ofdm_dsp_came, .row_came = ofdm_dsp_row_came,
    .status = ofdm_dsp_status, .osd = ofdm_dsp_osd,
};
