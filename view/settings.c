// SPDX-License-Identifier: AGPL-3.0-or-later
#include "settings.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(__has_include)
#if __has_include("tg_contract.h")
#include "tg_contract.h"
#endif
#if __has_include("tg_open_ofdm_contract.h")
#include "tg_open_ofdm_contract.h"          /* TG_TUNE_LAYOUT */
#endif
#endif
#include "dev_conf.h"
#include "hold.h"
#include "rec_mode.h"

const char *ofdm_settings_dev_path = OFDM_DEV_PATH;
#if defined(TG_PATH_DATA)
const char *ofdm_settings_look_path = TG_PATH_DATA "/open_ofdm/" LOOK_FILE;
#else
const char *ofdm_settings_look_path = "open_ofdm/" LOOK_FILE;
#endif

static int on_flag(const char *v, int dflt) {
    return v[0] == '1' ? 1 : v[0] == '0' ? 0 : dflt;
}

static int choice(const char *v, const char *const *labels, int dflt) {
    for (int i = 0; labels[i]; i++) {
        if (!strcmp(v, labels[i])) return i;
    }
    return dflt;
}

static const char *const HUD_SIDE[] = { "Off", "Left", "Right", "Center", NULL };
static const char *const HUD_VPOS[] = { "Bottom", "Middle", "Top", NULL };
static const char *const HUD_SIZE[] = { "Small", "Medium", "Large", "Extra large", NULL };
/* dev.conf's engines, by OFDM_ENGINE_*; the menu has "DSP (recommended)", "DSP 16-bit (test)" and "E3T" */
static const char *const ENGINE[] = { "E3T", "DSP", "DSP 4 antennas", "DSP 4 antennas (upstream)", NULL };
#define ENGINE_MENU_DSP "DSP (recommended)"
#define ENGINE_MENU_16  "DSP 16-bit (test)"
#define ENGINE_MENU_RACE  "DSP race"     /* DSP 4 antennas, race: 8-symbol chunks, panel_90, panel_rows (G3, test) */
#define ENGINE_MENU_ULTRA "DSP ultra"    /* race and 4-symbol chunks, direct, pll_lock, inline_row */
static const char *const RX[] = { "Flown", "v3", "v4", NULL };
static const char *const OSD_FONT[] = { "Letters only", "With symbols", "Betaflight font", "Font from SD card", NULL };
static const char *const WARNINGS[] = { "Off", "Signal and battery", "Recording too", NULL };
static const char *const C2D[] = { "Off", "4 strips", "9 strips", "15 strips", NULL };
static const int C2D_STRIPS[] = { 0, 4, 9, 15 };
static const char *const ASPECT[] = { "16:9 Fullscreen", "Native (1:1)", "Camera aspect ratio", NULL };
static const char *const WEIGHTS[] = { "Off", "On", "Faster", "On + corrected", "Faster + corrected", "Steadier", "Steadier + corrected",
                                        "Steadier (short)", "Steadier (short) + corrected", NULL };
/* "On signal loss" (hold.h): seconds the last picture stays, -1 always */
static const char *const HOLD[] = { "Search page at once", "Last picture 5 s", "Last picture 8 s", "Last picture 15 s",
                                    "Last picture 30 s", "Last picture always", NULL };
static const int HOLD_S[] = { 0, 5, 8, 15, 30, -1 };
static const char *const SIDE_ANT[] = { "Fold-out", "Left headband", "Right headband", "Headband", "As before", NULL };
static const char *const VIDEO_MODE[] = { "Auto", "720p60", "1080p30", "540p90", "540p90 crop", "540p60", NULL };
static const char *const BROKEN[] = { "Show", "Soften", "Hide", "Soften + hide", "Hide rows", "Hide (cells)", NULL };
static const char *const IQ_FORMAT[] = {
    "Wide 27 MS/s (IQ66 4-Ant MRC)",
    "Wide 27 MS/s (IQ66 Single Ant)",
    "Narrow 20.48 MS/s (IQ44)",
    "Wide 30.72 MS/s (IQ44)",
    "4-Ant 15.36 MS/s (IQ8x4 Snap)",
    NULL
};

#define CONF_MAX 8192
static int read_text(const char *path, char *buf, size_t n) {
    buf[0] = 0;
    if (!path || !*path) return 0;
    FILE *f = fopen(path, "r");
    if (!f) return 0;
    const size_t got = fread(buf, 1, n - 1, f);
    buf[got] = 0;
    fclose(f);
    return 1;
}

/* dev.conf first, then the menu's file for a key it may have */
typedef struct { const char *cfg, *dev; } conf_t;
static int get(const conf_t *c, const char *key, char *out, size_t n) {
    if (c->dev && ofdm_conf_value(c->dev, key, out, n)) return 1;
    return !ofdm_dev_key(key) && c->cfg && ofdm_conf_value(c->cfg, key, out, n);
}

void ofdm_settings_read(const char *path, ofdm_settings_t *s) {
    s->engine = OFDM_ENGINE_DSP4;
    s->bits16 = 0;
    s->osd = 1;
    s->osd_font = 0;
    s->warnings = 1;    /* Signal and battery */
    s->hud_side = 3;    /* Center */
    s->hud_vpos = 2;    /* Top */
    s->hud_size = 1;    /* Medium */
    s->diversity = 1;   /* Quad (4 antennas) */
    s->aspect = 0;      /* 16:9 Fullscreen */
    s->look = LOOK_NATURAL;
    s->early = 1;
    s->match = 1;
    s->manual_sync = s->sync_offset = 0;
    s->race = 0;        /* the engine "DSP race" (1) or "DSP ultra" (2) sets the five below on, before dev.conf is read */
    s->direct = 0;
    s->pll_ahead = 250;
    s->pll_pct = 90;
    s->pll_lock = 0;    /* race ultra: closed-loop media0_pll tracking */
    s->inline_row = 0;  /* race ultra: DSP rows straight into the front buffer */
    s->panel_rows = 0;
    s->match_first = 0;
    s->panel_90 = 0;
    s->panel_follow = 0; /* the menu's slow follow; pll_lock owns media0_pll while it is on */
    s->video_mode = 0;
    s->lost = 1;        /* with Warnings */
    s->hold = HOLD_DEFAULT_S;
    s->hide = 0;
    s->conceal = 1;     /* Glitch cleanup: Hide */
    s->doubt_cells = 0; /* not "Hide (cells)" */
    s->c2d = 0;
    s->rec_switch = 1;
    s->recording = OFDM_REC_LOSSLESS;
    s->rec_start = OFDM_REC_START_SWITCH;
    s->cells = 0;
    s->rx = 0;          /* Flown (as mod.json: a setting never changed is not in the file) */
    s->dc_frame = 1;
    s->pair = 0;
    s->ant_fast = 0;
    s->look_short = 0;
    s->follow = 0;
    s->follow_fast = 0;
    s->rx_log = 0;
    s->watch_storm = 0;
#if defined(TG_TUNE_LAYOUT) && TG_TUNE_LAYOUT == 2
    s->fly_keep = 1;    /* N3: a weak picture is shown rather than the last one held (dev.conf fly_keep=0: as before) */
#else
    s->fly_keep = 0;
#endif
    s->soft_reacq = 0;
    s->carrier_marks = 1;
    s->side_ant = 0;
    s->hide_odd = 0;
    s->agc_max = 0;
    s->lo_offset = OFDM_LO_OFFSET_4ANT;
    s->steady = 0;
    s->follow_fix = 0;
    s->iq_format = 0;
    s->iq_fast_gain = 1;
    s->iq_port = 47820;
    s->iq_live = 0;
    s->iq_net = 0;
    s->testmode = 0;
    s->iq_rec = 0;
    s->iq_ant = -1;
    s->iq_gain = OFDM_IQ_GAIN_AUTO;
    s->iq_ram_mb = 0;
    s->iq_bits = 8;
    char cfg_text[CONF_MAX], dev_text[CONF_MAX];      /* not static: the HUD thread reads them too (hud.c) */
    s->read = read_text(path, cfg_text, sizeof cfg_text);
    s->dev = read_text(ofdm_settings_dev_path, dev_text, sizeof dev_text);
    const conf_t c = { s->read ? cfg_text : NULL, s->dev ? dev_text : NULL };
    char v[96];
#define FLAG(key, field) do { if (get(&c, key, v, sizeof v)) s->field = on_flag(v, s->field); } while (0)
#define PICK(key, field, labels) do { if (get(&c, key, v, sizeof v)) s->field = choice(v, labels, s->field); } while (0)
    FLAG("osd", osd);
    PICK("osd_font", osd_font, OSD_FONT);
    PICK("warnings", warnings, WARNINGS);
    s->lost = s->warnings != 0;
    PICK("hud_side", hud_side, HUD_SIDE);
    PICK("hud_vpos", hud_vpos, HUD_VPOS);
    PICK("hud_size", hud_size, HUD_SIZE);
    if (get(&c, "diversity", v, sizeof v)) s->diversity = !strncmp(v, "Single", 6) ? 0 : 1;
    FLAG("early", early);
    FLAG("match", match);
    FLAG("manual_sync", manual_sync);
    FLAG("sync_offset", sync_offset);
    /* Race (G3, test): the engine's choice turns the race switches on; a dev.conf key of each still wins below */
    if (get(&c, "engine", v, sizeof v)) s->race = !strcmp(v, ENGINE_MENU_ULTRA) ? 2 : !strcmp(v, ENGINE_MENU_RACE) ? 1 : 0;
    if (s->race >= 1) s->panel_rows = s->panel_90 = 1;
    if (s->race >= 2) s->direct = s->pll_lock = s->inline_row = 1;
    FLAG("direct", direct);
    FLAG("pll_lock", pll_lock);
    FLAG("inline_row", inline_row);
    FLAG("panel_rows", panel_rows);
    FLAG("match_first", match_first);
    FLAG("panel_90", panel_90);
    /* The menu's alone: a panel_follow left in dev.conf from before it was there must not hold against the switch */
    if (c.cfg && ofdm_conf_value(c.cfg, "panel_follow", v, sizeof v)) s->panel_follow = on_flag(v, s->panel_follow);
    PICK("video_mode", video_mode, VIDEO_MODE);
    if ((s->video_mode == 3 || (s->race && s->video_mode == 4)) && !(c.dev && ofdm_conf_value(c.dev, "panel_90", v, sizeof v)))
        s->panel_90 = 1;    /* 540p90 chosen (with race 540p90 crop too): the panel at 90 Hz, unless dev.conf panel_90=0 */
    FLAG("lost", lost);
    if (get(&c, "hold", v, sizeof v)) s->hold = HOLD_S[choice(v, HOLD, 2)];       /* (unknown: 8 s) */
    if (get(&c, "c2d", v, sizeof v)) s->c2d = C2D_STRIPS[choice(v, C2D, 0)];
    FLAG("rec_switch", rec_switch);
    PICK("rx", rx, RX);
    FLAG("dc_frame", dc_frame);
    FLAG("pair", pair);
    FLAG("ant_fast", ant_fast);
    FLAG("look_short", look_short);
    FLAG("rx_log", rx_log);
    FLAG("watch_storm", watch_storm);
    FLAG("fly_keep", fly_keep);
    FLAG("soft_reacq", soft_reacq);
    FLAG("carrier_marks", carrier_marks);
    FLAG("hide_odd", hide_odd);
    PICK("side_ant", side_ant, SIDE_ANT);
    if (get(&c, "agc_max", v, sizeof v)) s->agc_max = atoi(v);
    if (get(&c, "pll_ahead", v, sizeof v)) { const int k = atoi(v); if (k >= 0 && k <= 3000) s->pll_ahead = k; }
    if (get(&c, "pll_pct", v, sizeof v)) { const int k = atoi(v); if (k >= 50 && k <= 99) s->pll_pct = k; }
    if (get(&c, "lo_offset", v, sizeof v)) {    /* kHz, -500..500, instead of the default (never added to it); unknown: the default */
        const int k = atoi(v);
        if (k >= -500 && k <= 500) s->lo_offset = k;
    }
    FLAG("testmode", testmode);
    PICK("iq_format", iq_format, IQ_FORMAT);
    FLAG("iq_fast_gain", iq_fast_gain);
    FLAG("iq_live", iq_live);
    FLAG("iq_net", iq_net);
    if (get(&c, "iq_port", v, sizeof v)) {
        const int p = atoi(v);
        if (p > 1024 && p < 65535) s->iq_port = p;
    }
    if (get(&c, "aspect", v, sizeof v))
        s->aspect = !strcmp(v, "Camera shape") ? 2 : choice(v, ASPECT, s->aspect);  /* accept the previous label */

    PICK("look", look, LOOK_NAME);
    if (s->look != LOOK_CUSTOM) s->look_set = LOOK_PRESET[s->look];
    else {
        char own[512];
        read_text(ofdm_settings_look_path, own, sizeof own);
        look_parse(own, &s->look_set);
    }

    /* the engine: the menu's three, or one of dev.conf's */
    if (c.dev && ofdm_conf_value(c.dev, "engine", v, sizeof v)) {
        s->iq_rec = !strcmp(v, OFDM_ENGINE_MENU_IQ);
        s->bits16 = !strcmp(v, ENGINE_MENU_16);
        s->engine = s->bits16 || s->race || !strcmp(v, ENGINE_MENU_DSP) ? OFDM_ENGINE_DSP4 : s->iq_rec ? OFDM_ENGINE_E3T : choice(v, ENGINE, s->engine);
    } else if (c.cfg && ofdm_conf_value(c.cfg, "engine", v, sizeof v)) {
        /* the menu has no IQ recorder since v0.2.3: one a 0.2.3-dev menu saved is DSP now (dev.conf can still pick it) */
        s->bits16 = !strcmp(v, ENGINE_MENU_16);
        s->engine = !strcmp(v, "E3T") ? OFDM_ENGINE_E3T : OFDM_ENGINE_DSP4;
    }
    /* the IQ recorder: the menu's engine, or dev.conf's switches (which only dev.conf has) */
    FLAG("iq_rec", iq_rec);
    if (s->iq_rec) s->engine = OFDM_ENGINE_E3T;
    if (get(&c, "iq_ant", v, sizeof v)) { const int a = atoi(v); s->iq_ant = v[0] >= '0' && v[0] <= '3' && a >= 0 && a <= 3 ? a : -1; }
    if (get(&c, "iq_gain", v, sizeof v) && strcmp(v, "auto")) {
        const int g = atoi(v);
        if ((v[0] == '-' || (v[0] >= '0' && v[0] <= '9')) && g >= -40 && g <= 40) s->iq_gain = g;
    }
    if (get(&c, "iq_ram_mb", v, sizeof v)) { const int m = atoi(v); s->iq_ram_mb = m >= 32 && m <= 256 ? m : 0; }
    if (get(&c, "iq_bits", v, sizeof v)) s->iq_bits = atoi(v) == 6 ? 6 : 8;

    /* DSP 4 antennas: weights that follow, faster, unless dev.conf says otherwise */
    int weights = -1;
    if (c.dev && ofdm_conf_value(c.dev, "weights", v, sizeof v)) weights = choice(v, WEIGHTS, 0);
    const int raw = c.dev && (ofdm_conf_value(c.dev, "follow", v, sizeof v) || ofdm_conf_value(c.dev, "steady", v, sizeof v));
#if defined(TG_TUNE_LAYOUT) && TG_TUNE_LAYOUT == 2
    if (weights < 0 && !raw && s->engine == OFDM_ENGINE_DSP4) weights = 7;      /* N3: Steadier (short); test.txt steadier */
#else
    if (weights < 0 && !raw && s->engine == OFDM_ENGINE_DSP4) weights = 2;      /* Faster */
#endif
    FLAG("follow", follow);
    FLAG("follow_fast", follow_fast);
    if (get(&c, "steady", v, sizeof v)) s->steady = v[0] == '2' ? 2 : on_flag(v, s->steady);     /* 2: short */
    FLAG("follow_fix", follow_fix);
    if (weights >= 0) {
        s->follow = weights >= 1 && weights <= 4;
        s->follow_fast = weights == 2 || weights == 4;
        s->follow_fix = weights == 3 || weights == 4 || weights == 6 || weights == 8;
        s->steady = weights == 5 || weights == 6 ? 1 : weights >= 7 ? 2 : 0;
    }

    /* Glitch cleanup; dev.conf's hide= and conceal= over it */
    if (get(&c, "broken", v, sizeof v)) {
        const int broken = choice(v, BROKEN, 2);
        s->hide = broken == 1 || broken == 3;
        s->conceal = broken == 4 ? 2 : broken >= 2;
        s->doubt_cells = broken == 5;
    }
    FLAG("hide", hide);
    FLAG("doubt_cells", doubt_cells);
    if (get(&c, "conceal", v, sizeof v)) s->conceal = v[0] == '2' ? 2 : on_flag(v, s->conceal);
    if (s->engine == OFDM_ENGINE_E3T && s->conceal) { s->hide = 1; s->conceal = 0; }     /* E3T: Soften */
    if (s->conceal != 1) s->doubt_cells = 0;

    s->recording = ofdm_rec_mode(c.cfg);
    s->rec_start = ofdm_rec_start(c.cfg);
    s->cells = ofdm_rec_cells(s->recording);
#undef FLAG
#undef PICK
}

int ofdm_engine_pick(int cli, int raw_bw, const ofdm_settings_t *s) {
    /* video + IQ needs the raw IQ on the main processor: only the E3T engine has it (the DSP engines hand over symbols) */
    return cli >= 0 ? cli : (raw_bw || s->iq_live) ? OFDM_ENGINE_E3T : s->engine;
}

/* (built without "corrected after combining" and the extra log: ap_ofdm.c S2_AP_DOUBT) */
int ofdm_dsp4_doubts(const ofdm_settings_t *s) {
    return s->doubt_cells && (s->follow || s->steady) && s->steady != 2 && !s->follow_fix && !s->rx_log;
}

int ofdm_dsp4_bits16(const ofdm_settings_t *s) {
    return s->bits16 && s->follow && s->follow_fast && !s->steady && !s->follow_fix && !s->rx_log;
}

int ofdm_dsp4_images(const ofdm_settings_t *s, const char **ap, const char **cp) {
    /* by steady (0, 1, 2: short), follow_fix, rx_log */
    static const char *const k_ap[12] = { "ap_ofdm4f2.bin", "ap_ofdm4fl2.bin", "ap_ofdm4h2.bin", "ap_ofdm4hl2.bin",
                                          "ap_ofdm4s2.bin", "ap_ofdm4sl2.bin", "ap_ofdm4sh2.bin", "ap_ofdm4shl2.bin",
                                          "ap_ofdm4s8.bin", "ap_ofdm4s8l.bin", "ap_ofdm4s8h.bin", "ap_ofdm4s8hl.bin" };
    *ap = *cp = 0;
    if (!s->follow && !s->steady) return 0;
    const int steady = s->steady == 2 ? 2 : s->steady ? 1 : 0;
    /* slicer doubts exist only for the 4-symbol wait (Follow, Steadier) */
    *ap = ofdm_dsp4_doubts(s) ? (steady ? "ap_ofdm4sd2.bin" : "ap_ofdm4fd2.bin")
        : k_ap[4 * steady | (s->follow_fix ? 2 : 0) | (s->rx_log ? 1 : 0)];
    *cp = steady == 2 ? "cp_ofdm4s8.bin" : steady ? "cp_ofdm4s2.bin" : s->follow_fast ? "cp_ofdm4g2.bin" : "cp_ofdm4f2.bin";
    return 1;
}
