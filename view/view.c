/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * open_ofdm_view — OpenOFDM 5.8 GHz digital FPV receiver & band scanner for DJI Goggles 3 (tinkerglass).
 *
 * Modes:
 *   open_ofdm_view -f <mhz> [--band narrow|wide] [--gain <db>] [--osd 0|1]
 *       Opens a full-screen VIDEO0 display immediately, loads the Sparrow2 receive hook,
 *       tunes to <mhz>, streams 20.48 MS/s IQ44, decodes OpenOFDM OFDM to NV12, and listens
 *       to BACK (exit) and UP/DOWN (step OpenOFDM channels live).
 *   open_ofdm_view scan [--gain <db>] [--out <scan-results.txt>]
 *       Sweeps every OpenOFDM channel the Sparrow2 can tune (ofdm_channels.h), measures RF power & OpenOFDM
 *       OFDM cyclic-prefix correlation, and writes scan-results.txt.
 *   open_ofdm_view --replay <file.cs16 | OFDM_DUMP file> [--rate <hz>] [--band narrow|wide] [--offset <hz>] [--ppm <out.ppm>]
 *       A file of the radio's frames (OFDM_DUMP=<file> on a live run, or test_ofdm_e2e's) goes the live path.
 *   open_ofdm_view load <hook.bin> | stock
 *
 * Two engines, chosen in the settings (Reception engine) or with --engine: E3T (hook) demodulates raw samples here, DSP
 * (s2: 2 antennas, s2-4ant: 4) loads firmware into the radio chip that demodulates there. They share everything from the
 * picture's cells on.
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <sched.h>
#include <sys/file.h>
#include <sys/resource.h>
#include <sys/stat.h>
#if defined(__aarch64__)
#include <sys/auxv.h>
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "tg_contract.h"
#include "tg_open_ofdm_contract.h"
#include "s2_gate.h"
#include "../src/analog.h"
#include "../src/paths.h"
#include "tg_status.h"
#include "tg_request.h"

#include "agc.h"
#include "agc_flown.h"
#include "n3_gain_agc.h"
#include "n3_rf_survey.h"
#include "band_memo.h"
#include "ch_memo.h"
#include "block_late.h"
#include "doubt_guard.h"
#include "cells_rec.h"
#include "convert_run.h"
#include "page.h"
#include "play.h"
#include "avi_rec.h"
#include "rec_mode.h"
#include "iq_rec.h"
#include "ofdm_blocks.h"
#include "ofdm_channels.h"
#include "rec_switch.h"
#include "rxlog.h"
#include "ofdm_pair.h"
#include "osd_log.h"
#include "one_view.h"
#include "ofdm_frontend.h"
#include "ofdm_rx.h"
#include "ofdm_rx_dsp.h"
#include "ofdm_hud.h"
#include "ofdm_iq.h"
#include "ofdm_nv12_qa.h"
#include "panel_first.h"
#include "hud.h"
#include "later.h"
#include "osd_skin.h"
#include "cpu_account.h"
#include "load.h"
#include "session_log.h"
#include "radio.h"
#include "revive.h"
#include "reacq.h"
#include "n3_snr.h"
#include "s2_radio.h"
#include "screen.h"
#include "upscale.h"
#include "c2d.h"
#include "camera_view.h"
#include "picstream.h"
#include "genlock.h"
#include "panel_clock.h"
#include "display_sync.h"
#include "ofdm_tables.h"
#include "settings.h"
#include "scan_pick.h"
#include "dsp_watch.h"
#include "hold.h"
#include "iq_capture.h"
#include "../fw/hook/dsp_offload.h"

static volatile int g_stop = 0;
static volatile int g_to_analog = 0;                     /* Analog wants the radio (analog_round): it is left to it, not put back to stock */
static int g_iq_live = 0, g_iq_port = TGIQ_DEFAULT_PORT;   /* video + IQ (settings iq_live, iq_port) */
static volatile int g_ch_delta = 0;
static int g_iq_mode;                                    /* --iq: the IQ recorder's page (iq_rec_live), whatever engine is set */
static volatile int g_iq_press;                          /* OK there: start or stop */

static void on_sig(int sig) {
    (void)sig;
    g_stop = 1;
}

static int screen_wait_cb(void) {
    return g_stop ? 0 : 1;
}

/* ---- Input thread: BACK exits, UP/DOWN steps OpenOFDM channels ---- */
static pthread_t g_key_th;
static int g_key_started = 0;
static volatile int g_keys_quit = 0;   /* ends the key thread without stopping the receiver (fallback path) */
static volatile int g_cam_view = 0;    /* DJI's camera view has the screen (cam_fn): BACK closes it, the rest is DJI's */
static void cam_close_ask(void);

/* Ignore key presses while DJI menus, system panels, or a tinkerglass popup hold focus. */
static int buttons_taken(void) {
    const char *root = getenv("TG_RUN_ROOT");
    char p[256];
    if (!root || !*root) root = TG_PATH_RUN;
    snprintf(p, sizeof p, "%s/%s", root, TG_FILE_UI_BUSY);
    if (access(p, F_OK) == 0) return 1;
    snprintf(p, sizeof p, "%s/%s", root, TG_FILE_POPUP_LOCK);
    int fd = open(p, O_RDWR | O_CLOEXEC);
    if (fd < 0) return 0;
    int held = flock(fd, LOCK_SH | LOCK_NB) != 0;
    close(fd);
    return held;
}

static int g_rec_key = -1;                                /* N3: the OK key's record toggle (key thread; -1 not pressed yet), in the status file's record= */
static int g_rec_dirty;                                   /* the key changed it: the status file now */

/* A bar over the running picture (channels --picture, ../picture.c): a popup of core.display, started through the menu's
 * launch request as the Analog mod starts its quick bar. The joystick pushed right opens it. While the bar is up it holds
 * the popup's lock and has all keys (buttons_taken). */
#define BAR_AGAIN_US 800000u        /* one press, one bar: the menu takes some 100 ms to start it */
static void bar_open(const char *which) {
    static uint64_t last;           /* only the key thread */
    const uint64_t now = now_us();
    if (last && now - last < BAR_AGAIN_US) return;
    last = now;
    char prefix[256], line[64], path[TG_REQUEST_PATH];
    snprintf(prefix, sizeof prefix, "%s/%s", ofdm_run_root(), TG_FILE_LAUNCH);
    const int n = snprintf(line, sizeof line, "open_ofdm %s\n", which);
    if (n <= 0 || (size_t)n >= sizeof line) return;
    if (tg_request_put(prefix, "open_ofdm_view", line, (size_t)n, path, sizeof path) == 0) fprintf(stderr, "open_ofdm: bar %s\n", which);
    else fprintf(stderr, "open_ofdm: bar %s: no launch request (%s)\n", which, strerror(errno));
}
static int pic_in_front(void);
static int g_manual_sync, g_sync_offset;
static uint64_t g_sync_request;       /* time of release, consumed once by the panel thread */

static void sync_right(sync_key_t *k, int value) {
    const uint64_t now = now_us();
    switch (sync_key(k, value, now)) {
    case SYNC_PICTURE: bar_open("--picture"); break;
    case SYNC_WARN: hud_toast("GROUND ONLY - SCREEN WILL BLINK"); break;
    case SYNC_RELEASE: hud_toast("RELEASE RIGHT TO RESYNC"); break;
    case SYNC_CANCEL: hud_toast("RESYNC CANCELLED"); break;
    case SYNC_REQUEST:
        __atomic_store_n(&g_sync_request, now, __ATOMIC_RELEASE);
        break;
    }
}
/* Opened from a page of the channel list to adjust over the picture (paths.h): its bar once the picture is there */
static char g_over[32];
static void *key_thread(void *arg) {
    (void)arg;
    pthread_setname_np(pthread_self(), "oo_key");
    char dev_b[64], dev_u[64];
    snprintf(dev_b, sizeof dev_b, "/dev/input/%s", TG_KEY_BACK_DEV);
    snprintf(dev_u, sizeof dev_u, "/dev/input/%s", TG_KEY_UP_DEV);
    int fd_b = open(dev_b, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    int fd_u = (strcmp(dev_b, dev_u) == 0) ? fd_b : open(dev_u, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    struct pollfd pfds[2];
    sync_key_t right = { 0 };
    int nfds = 0;
    if (fd_b >= 0) { pfds[nfds].fd = fd_b; pfds[nfds].events = POLLIN; nfds++; }
    if (fd_u >= 0 && fd_u != fd_b) { pfds[nfds].fd = fd_u; pfds[nfds].events = POLLIN; nfds++; }

    while (!g_stop && !g_keys_quit && nfds > 0) {
        if (right.down) {
            if (!__atomic_load_n(&g_manual_sync, __ATOMIC_RELAXED) || !pic_in_front() || buttons_taken() ||
                __atomic_load_n(&g_cam_view, __ATOMIC_RELAXED)) right.down = 0;
            else sync_right(&right, -1);
        }
        if (g_over[0] && pic_in_front() && !buttons_taken()) { bar_open(g_over); g_over[0] = 0; }
        if (poll(pfds, (nfds_t)nfds, 150) <= 0) continue;
        for (int k = 0; k < nfds; k++) {
            if (!(pfds[k].revents & POLLIN)) continue;
            struct input_event ev[16];
            ssize_t n = read(pfds[k].fd, ev, sizeof ev);
            for (ssize_t i = 0; i < n / (ssize_t)sizeof ev[0]; i++) {
                if (ev[i].type != EV_KEY || ev[i].value == 2) continue;
                if (ev[i].code != TG_KEY_RIGHT_CODE && ev[i].value == 1) right.down = 0;
                if (ev[i].value != 1 && !(right.down && ev[i].code == TG_KEY_RIGHT_CODE)) continue;
                if (buttons_taken()) { right.down = 0; continue; }
                if (__atomic_load_n(&g_cam_view, __ATOMIC_RELAXED)) {
                    right.down = 0;
                    if (ev[i].code == TG_KEY_BACK_CODE) cam_close_ask();
                    continue;
                }
                if (!g_iq_mode && ev[i].code == TG_KEY_RIGHT_CODE) {
                    if (__atomic_load_n(&g_manual_sync, __ATOMIC_RELAXED) && pic_in_front()) sync_right(&right, ev[i].value);
                    else if (ev[i].value == 1) bar_open("--picture");
                    if (ev[i].value == 0) right.down = 0;
                    continue;
                }
                if (ev[i].code == TG_KEY_BACK_CODE) { g_stop = 1; break; }
#if TG_CAPS_REC_KEY /* the N3 has no Record button: OK starts and stops the goggles' recorder (the lease claims the key) */
                if (ev[i].code == TG_KEY_OK_CODE) {
                    const int now_on = __atomic_load_n(&g_rec_key, __ATOMIC_RELAXED) != 1;
                    __atomic_store_n(&g_rec_key, now_on, __ATOMIC_RELAXED);
                    __atomic_store_n(&g_rec_dirty, 1, __ATOMIC_RELAXED);
                    fprintf(stderr, "open_ofdm: OK key: record %s\n", now_on ? "start" : "stop");
                }
#endif
                if (g_iq_mode && ev[i].code == TG_KEY_OK_CODE) __atomic_store_n(&g_iq_press, 1, __ATOMIC_RELAXED);
                if (ev[i].code == TG_KEY_UP_CODE)   __atomic_fetch_add(&g_ch_delta, -1, __ATOMIC_RELAXED);
                if (ev[i].code == TG_KEY_DOWN_CODE) __atomic_fetch_add(&g_ch_delta, +1, __ATOMIC_RELAXED);
            }
        }
    }
    if (fd_u >= 0 && fd_u != fd_b) close(fd_u);
    if (fd_b >= 0) close(fd_b);
    return NULL;
}

static void keys_start(void) {
    const char *over = getenv(OFDM_OVER_ENV);       /* here: no other thread of ours reads the environment yet */
    if (over) { snprintf(g_over, sizeof g_over, "%s", over); unsetenv(OFDM_OVER_ENV); }
    if (!g_key_started) g_key_started = (pthread_create(&g_key_th, NULL, key_thread, NULL) == 0);
}

static void keys_stop(void) {
    if (g_key_started) { g_keys_quit = 1; pthread_join(g_key_th, NULL); g_key_started = 0; g_keys_quit = 0; }
}

/* ---- DJI's camera view (camera_view.h): the screen given up while it is open ---- */
static pthread_t g_cam_th;
static int g_cam_started = 0;
static volatile int g_cam_quit = 0;
static char g_cam_want[300], g_cam_ack[300], g_cam_rec[300], g_cam_close[300];
static int g_cam_acked;                 /* what CAMVIEW_ACK says */

static const char *cam_path(char *out, size_t n, const char *name) {
    const char *d = getenv("TG_RUN_DIR");
    snprintf(out, n, "%s/%s", d && *d ? d : "/tmp", name);
    return out;
}

/* BACK while DJI's camera view has the screen: the UI's side closes it (see_through.c), and we come back */
static void cam_close_ask(void) {
    if (!g_cam_close[0]) return;
    const int r = cv_write(g_cam_close, 1);
    fprintf(stderr, "open_ofdm: BACK: DJI's camera view is asked to close%s\n", r == 0 ? "" : " (the request cannot be written)");
}

static void cam_ack(int v) {
    if (v != g_cam_acked && cv_write(g_cam_ack, v) == 0) g_cam_acked = v;
}

/* One look at what the UI asks; 1: still on the way back */
static int cam_round(int *waited) {
    const int want = cv_read(g_cam_want);
    if (want > 0) {
        if (g_cam_acked == want || g_cam_acked == -want) return 0;
        /* DJI's recorder keeps the panel as it is: at the camera's rate DJI's view would get a timing of ours */
        const int busy = !screen_is_away() && screen_is_ours() && word_read(g_cam_rec) == REC_RUNS;
        const int r = busy ? -1 : screen_away();
        __atomic_store_n(&g_cam_view, screen_is_away(), __ATOMIC_RELAXED);
        fprintf(stderr, "open_ofdm: DJI's camera view: %s (%d)\n", r == 0 ? "the screen is DJI's, receiving goes on" : busy ?
                "not now, DJI's recording runs with the panel at the camera's rate" : "the screen stays ours", want);
        cam_ack(r == 0 ? want : -want);
        *waited = 0;
        return 0;
    }
    if (screen_is_away()) {
        if (screen_back() < 0) {
            if (!(*waited)++) fprintf(stderr, "open_ofdm: DJI's camera view closed, waiting for the video plane\n");
            return 1;
        }
        fprintf(stderr, "open_ofdm: DJI's camera view closed, the screen is ours again%s\n", *waited ? " (waited for the plane)" : "");
        *waited = 0;
    }
    __atomic_store_n(&g_cam_view, 0, __ATOMIC_RELAXED);
    cam_ack(0);
    return 0;
}

/* The Analog mod does not ask before it takes the radio: its service holds its lock from the moment it wants it, and loads
 * its own firmware at once. A viewer that went on would load OpenOFDM's again, and the two took the radio from each other
 * until Analog gave up (seen on the Goggles 3, 2026-12-24). So the viewer ends, and does not load DJI's firmware on the way out:
 * the radio is Analog's by then, which puts it back when it is done. */
static void analog_round(void) {
    if (g_stop || ofdm_analog_state(TG_PATH_ANALOG_DIR) != 1) return;
    fprintf(stderr, "open_ofdm: Analog takes the radio: closing for it\n");
    g_to_analog = 1;
    g_stop = 1;
}
/* The way out of a receiver: DJI's firmware into the radio, unless the radio is Analog's now. 0: it is as it should be */
static int radio_give_back(void) {
    if (g_to_analog) { fprintf(stderr, "open_ofdm: the radio is left to Analog\n"); return 0; }
    fprintf(stderr, "open_ofdm: restoring stock O4 radio firmware\n");
    return radio_stock(1);
}
void viewer_analog_round(void) { analog_round(); }          /* the IQ stream's page (iq_capture.c) */
int viewer_radio_back(void) { return radio_give_back(); }
static const char *off_text(void) { return g_to_analog ? "Analog has the radio" : "Stock O4 restored"; }

static void *cam_fn(void *arg) {
    (void)arg;
    int waited = 0;
    while (!g_stop && !__atomic_load_n(&g_cam_quit, __ATOMIC_RELAXED)) {
        analog_round();
        usleep(cam_round(&waited) ? 200000 : 50000);
    }
    return NULL;
}

/* Before the screen is opened: a view that is open already keeps it from taking the plane */
static void cam_start(void) {
    if (g_cam_started) return;
    cam_path(g_cam_want, sizeof g_cam_want, CAMVIEW_FILE);
    cam_path(g_cam_ack, sizeof g_cam_ack, CAMVIEW_ACK);
    cam_path(g_cam_rec, sizeof g_cam_rec, RECORDER_FILE);
    cam_path(g_cam_close, sizeof g_cam_close, CAMVIEW_CLOSE);
    g_cam_acked = 1 << 30;              /* written anew in the first round */
    int waited = 0;
    cam_round(&waited);
    g_cam_quit = 0;
    g_cam_started = pthread_create(&g_cam_th, NULL, cam_fn, NULL) == 0;
}

/* Before the screen is closed */
static void cam_stop(void) {
    if (g_cam_started) { g_cam_quit = 1; pthread_join(g_cam_th, NULL); g_cam_started = 0; }
    __atomic_store_n(&g_cam_view, 0, __ATOMIC_RELAXED);
    if (g_cam_ack[0]) cam_ack(0);
}

/* ---- Status file for tinkerglass console Home ---- */
static int g_rec_by_osd;                                  /* the setting: anybody's picture could carry the sign */
static rec_switch_t g_rec_switch = { -1, -1, 0 };          /* main thread: the pilot's record switch (entry.c reads it) */

/* Where the flight controller writes, for the log, and not what (osd_log.h): 5 s into the picture, then every 10 s, a few times each session */
static void osd_to_log(const ofdm_osd_t *o, uint64_t now) {
    static uint64_t next;
    static int left = 8;
    if (!next) { next = now + 5000000u; return; }
    if (now < next || !left) return;
    next = now + 10000000u; left--;
    static char t[1600];
    osd_layout(o, t, sizeof t);
    fprintf(stderr, "open_ofdm: %s\n", t);
}

static void write_home_status(const char *tone, const char *value, const char *detail,
                              const char *short_word, int level) {
    const char *run_dir = getenv("TG_RUN_DIR");
    if (!run_dir || !run_dir[0]) return;
    char path[256], body[512], self[64];
    snprintf(path, sizeof path, "%s/status", run_dir);
    tg_status_self(self, sizeof self);
    snprintf(body, sizeof body,
             "%stone=%s\nvalue=%s\ndetail=%s\nshort=%s\nlevel=%d\npill=signal %s - %d\nhud_battery=%d\nrecord=%d\nrefresh=%d\n",
             self, tone, value, detail, short_word, level, tone, level, hud_battery_known(), (__atomic_load_n(&g_rec_key, __ATOMIC_RELAXED) >= 0 ? __atomic_load_n(&g_rec_key, __ATOMIC_RELAXED) : g_rec_switch.is), screen_refresh());
    if (g_later.running) later(LATER_STATUS, path, body);
    else tg_status_store(path, body);
}

/* ---- Live screen helper ---- */
typedef struct {
    int      screen_w, screen_h;
    int      screen_ok;
    pthread_mutex_t screen_mu;
    int      freq_mhz;
    ofdm_band_t band;
    ofdm_frontend_t *fe;             /* of the current tune; on_live_frame runs on its worker */
    uint64_t shown_frames;
    uint64_t last_frame_us;
    uint64_t tuned_us;
    uint64_t pic_us;                 /* the last complete picture of this channel, kept over restarts of the stream (hold.h);
                                      * not last_frame_us, which rows of pictures that never become whole keep fresh too */
} live_ctx_t;

/* What the status screen shows besides its headline; NULL before the stream runs */
typedef struct {
    int      gain_db;
    uint32_t peak;
    int      sync, locked, video; /* acquisition steps reached */
    double   evm_db, cp;
} live_info_t;

typedef struct {
    uint64_t t_us, ring_lost, paused, dropped, frame_age_us;
    uint64_t frames, shown_frames, picture_age_us;
    uint32_t peak, sample_epoch, frame_lost, peak_clipped_frames, ant_pwr[4], clip_mask, qdrop, feq;
    uint32_t gain_again, silent_ms, radio_overruns, radio_restarts, radio_gains;
    int gain_db, prev_gain_db, sample_gain_db, locked, conj, acq_d, picture_seen;
    double evm_db, carrier_hz;
    float cp, hole, pil;
} rx_trace_sample_t;

static rx_trace_sample_t rx_trace_capture(uint64_t now, const ofdm_status_t *st, const radio_stats_t *rst,
                                          int gain_db, int prev_gain_db, uint32_t peak,
                                          int sample_gain_db, uint32_t sample_epoch, uint32_t frame_lost,
                                          uint64_t sample_t_us, uint32_t peak_clipped_frames,
                                          uint32_t qdrop, unsigned feq, const live_ctx_t *lctx) {
    const uint64_t last_picture_us = __atomic_load_n(&lctx->last_frame_us, __ATOMIC_ACQUIRE);
    rx_trace_sample_t s = {
        .t_us = now,
        .ring_lost = rst->ring_lost,
        .paused = rst->paused,
        .dropped = st->dropped,
        .frames = st->frames,
        .shown_frames = __atomic_load_n(&lctx->shown_frames, __ATOMIC_RELAXED),
        .picture_age_us = last_picture_us && now >= last_picture_us ? now - last_picture_us : 0u,
        .picture_seen = last_picture_us != 0u,
        .frame_age_us = now >= sample_t_us ? now - sample_t_us : 0u,
        .peak = peak,
        .sample_epoch = sample_epoch,
        .frame_lost = frame_lost,
        .peak_clipped_frames = peak_clipped_frames,
        .clip_mask = rst->mrc_w & 0x0fu,
        .qdrop = qdrop,
        .feq = feq,
        .gain_again = rst->gain_again,
        .silent_ms = rst->silent_ms,
        .radio_overruns = rst->overruns,
        .radio_restarts = rst->restarts,
        .radio_gains = rst->gains,
        .gain_db = gain_db,
        .prev_gain_db = prev_gain_db,
        .sample_gain_db = sample_gain_db,
        .locked = st->locked,
        .conj = st->conj,
        .acq_d = st->acq_d,
        .evm_db = st->evm_db,
        .carrier_hz = st->carrier_hz,
        .cp = st->acq_cp,
        .hole = st->acq_hole,
        .pil = st->acq_pil,
    };
    for (int a = 0; a < 4; a++) s.ant_pwr[a] = rst->ant_pwr[a];
    return s;
}

static void rx_trace_write(const char *event, const char *reason, const rx_trace_sample_t *s) {
    char picture_age[32];
    if (s->picture_seen)
        snprintf(picture_age, sizeof picture_age, "%llums", (unsigned long long)(s->picture_age_us / 1000u));
    else
        snprintf(picture_age, sizeof picture_age, "none");
    fprintf(stderr, "open_ofdm: rx trace event=%s reason=%s t_us=%llu locked=%d evm=%.1fdB cf=%.0fkHz "
                    "cp=%.2f hr=%.2f pil=%.2f d=%d conj=%d gain=%d>%d sample_gain=%d epoch=%u pk=%u age=%llums "
                    "lost=%u apwr=%u,%u,%u,%u peakclip=%u clipmask=%x gain_again=%u radio_gain=%u silent=%ums "
                    "rlost=%llu paused=%llu rovr=%u rrestart=%u rx_frames=%llu rx_dropped=%llu "
                    "pictures=%llu pic_age=%s qdrop=%u feq=%u\n",
            event, reason, (unsigned long long)s->t_us, s->locked, s->evm_db, s->carrier_hz / 1000.0,
            s->cp, s->hole, s->pil, s->acq_d, s->conj, s->prev_gain_db, s->gain_db, s->sample_gain_db,
            s->sample_epoch, s->peak, (unsigned long long)(s->frame_age_us / 1000u), s->frame_lost,
            s->ant_pwr[0], s->ant_pwr[1], s->ant_pwr[2], s->ant_pwr[3], s->peak_clipped_frames, s->clip_mask,
            s->gain_again, s->radio_gains, s->silent_ms, (unsigned long long)s->ring_lost, (unsigned long long)s->paused,
            s->radio_overruns, s->radio_restarts,
            (unsigned long long)s->frames, (unsigned long long)s->dropped,
            (unsigned long long)s->shown_frames, picture_age, s->qdrop, s->feq);
}

static void rx_trace_history(const rx_trace_sample_t *history, unsigned capacity, unsigned next,
                            unsigned count, const char *reason) {
    for (unsigned i = 0; i < count; i++) {
        const unsigned at = (next + capacity - count + i) % capacity;
        rx_trace_write("pre", reason, &history[at]);
    }
}

static int link_bars(double evm_db) {
    return evm_db < -16.5 ? 4 : evm_db < -13.5 ? 3 : evm_db < -10.5 ? 2 : 1;
}

/* Rough input level: same scale as the scan's estimate */
static int est_dbm(uint32_t peak, int gain_db) {
    return (int)(-95.0 + 20.0 * log10(peak > 1u ? (double)peak : 1.0) - (double)gain_db);
}

/* Lock-free snapshot read every 200 ms by the HUD overlay thread (single writer: run_live loop). */
static uint64_t g_hud_word;   /* peak (0..15) | (gain+128)<<16 | ant<<24 | locked<<26 | mode_id<<28 (3 bits, hud_mode_id) */
static int      g_hud_evm10;
static int      g_hud_ch_idx = -1;
#if TG_TUNE_LAYOUT == 2
static int g_n3_s2_level = 1;    /* the AP images that send each antenna's level, for the HUD; test.txt s2_level = 0: without */
/* One way back after the picture was lost, for the log line "picture back". All steps: docs/BUILD-N3.md, Weak signal and picture
 * loss */
typedef struct {                 /* times in us, 0: not yet */
    uint64_t since, reset, first_good, first_pic, shown;
    uint32_t syms, good;
} n3_back_t;
static int g_n3_show_lost = 1;   /* picture lost: show damaged ones (ofdm_dsp_set_lost); test.txt show_lost = 0 */
#endif
static uint32_t g_hud_ant_pwr[4];
static int g_hud_ant_dbm[4];       /* each antenna's signal, for its own bars; 0: not sent */
#if TG_TUNE_LAYOUT == 2
static int g_hud_snr_best = -1;    /* the best antenna's signal over its own noise, dB, as the radio measures it now; -1: not measured */
static int g_hud_ant_snr;          /* 1: those are N3_NOISE_DBM plus each antenna's signal-to-noise ratio */
#endif
static unsigned g_hud_ants;       /* several antennas at once, a bit each (DSP engine); 0: the one in g_hud_word */
static int g_hud_combined;      /* four antennas combined: all of them in use */
static int      g_show_osd = 1;
static int      g_armed = -1;      /* for the warnings (hud_warn.h): armed_step(), and the record switch */
static int      g_hud_rec_sw = -1;

/* ---- The channel to come back to (ch_memo.h): read at the start, written by the HUD thread, never on the receive path ---- */
static char         g_ch_conf[256];         /* TG_DATA_DIR/open_ofdm.conf; empty: nothing is written */
static int          g_saved_ch = -1, g_saved_band;    /* what the file has: OFDM_CH index, 1 narrow / 2 wide / 0 */
static live_ctx_t  *g_live;                 /* the running tune's band and pictures; NULL: none */
static int          g_notice_ch = -1;       /* the last UP/DOWN retune, shown until g_notice_until */
static uint64_t     g_notice_until;

static void ch_conf_load(void) {
    const char *d = getenv("TG_DATA_DIR");
    if (!d || !*d) return;
    snprintf(g_ch_conf, sizeof g_ch_conf, "%s/%s", d, TG_OPEN_OFDM_CONF_FILE);
    char t[1024] = "";
    const int fd = open(g_ch_conf, O_RDONLY | O_CLOEXEC);
    if (fd >= 0) {
        const ssize_t n = read(fd, t, sizeof t - 1);
        t[n > 0 ? n : 0] = 0;
        close(fd);
    }
    int freq, band;
    ch_conf_get(t, &freq, &band);
    g_saved_ch = ofdm_ch_index(freq);
    g_saved_band = band;
}

/* HUD thread, every 200 ms: after CH_SAVE_US of lock with pictures on a channel other than the stored one */
static void ch_remember(int ch, int locked) {
    live_ctx_t *l = __atomic_load_n(&g_live, __ATOMIC_ACQUIRE);
    static ch_save_t s = CH_SAVE_INIT;
    if (!g_ch_conf[0] || !l) return;
    const int band = __atomic_load_n(&l->band, __ATOMIC_RELAXED) == OFDM_BAND_NARROW ? 1 : 2;
    const uint64_t pics = __atomic_load_n(&l->shown_frames, __ATOMIC_RELAXED);
    if (!ch_save_step(&s, now_us(), ch, band, locked, pics, g_saved_ch, g_saved_band)) return;
    char old[1024] = "", text[1200], tmp[300];
    int fd = open(g_ch_conf, O_RDONLY | O_CLOEXEC);
    if (fd >= 0) {
        const ssize_t n = read(fd, old, sizeof old - 1);
        old[n > 0 ? n : 0] = 0;
        close(fd);
    }
    const int len = ch_conf_merge(text, sizeof text, old, OFDM_CH[ch].label, OFDM_CH[ch].freq_mhz, band);
    snprintf(tmp, sizeof tmp, "%s.tmp", g_ch_conf);
    fd = len < 0 ? -1 : open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    const int ok = fd >= 0 && write(fd, text, (size_t)len) == len && fsync(fd) == 0;
    if (fd >= 0) close(fd);
    if (ok && rename(tmp, g_ch_conf) == 0) {
        g_saved_ch = ch;
        g_saved_band = band;
        fprintf(stderr, "open_ofdm: %s %d MHz (%s) is the channel to come back to\n", OFDM_CH[ch].label, OFDM_CH[ch].freq_mhz, ch_band_word(band));
    } else {
        if (fd >= 0) unlink(tmp);
        fprintf(stderr, "open_ofdm: the channel to come back to was not stored (%s)\n", strerror(errno));
    }
}

/* receive loop, at an UP/DOWN retune */
static void ch_notice_set(int ch) {
    __atomic_store_n(&g_notice_ch, ch, __ATOMIC_RELAXED);
    __atomic_store_n(&g_notice_until, now_us() + CH_NOTICE_US, __ATOMIC_RELEASE);
    if (ch >= 0 && ch < OFDM_NUM_CH) {         /* shown 2 s by the HUD (no lower-case z in its font) */
        char t[32];
        ch_notice_text(t, sizeof t, OFDM_CH[ch].label, OFDM_CH[ch].freq_mhz, " · ");
        for (char *c = t; *c; c++) if (*c == 'z') *c = 'Z';
        hud_toast(t);
    }
}

int ofdm_ch_notice(char *out, size_t n, const char *sep) {
    const uint64_t until = __atomic_load_n(&g_notice_until, __ATOMIC_ACQUIRE);
    const int ch = __atomic_load_n(&g_notice_ch, __ATOMIC_RELAXED);
    if (ch < 0 || ch >= OFDM_NUM_CH || now_us() >= until) return 0;
    ch_notice_text(out, n, OFDM_CH[ch].label, OFDM_CH[ch].freq_mhz, sep);
    return 1;
}
static int      g_diversity = 1;
static int      g_aspect = 0;      /* 0 = 16:9 fullscreen (1920x1080), 1 = native 1:1, 2 = as high, in the camera's shape */
static uint64_t g_look = 0;        /* look_pack() of the picture's look, 0: as it comes (look.h) */
static int      g_match = 1;       /* the panel at the camera's rate (genlock.h) */
static int      g_rows = 1;        /* which of the panel's timings at that rate: gl_timing_rows */
static int      g_match_first = 0; /* the panel before the pictures and the recorder (panel_first.h) */
static int      g_video_mode = 0;  /* menu Video mode, ofdm_dsp_set_mode */
static int      g_panel_90 = 1;    /* 540p90 gets a panel of 90 Hz too (gl_can) */
static int      g_direct = 1;      /* rows go into the picture that is on the panel */
static int      g_pll_lock = 1;    /* closed-loop media0_pll fractional pixel-clock tracking */
static int      g_inline_row = 1;  /* zero-hop inline DSP row decode directly into front buffer */
static int      g_early = 1;       /* hand pictures to the display before their last rows are written */
static int      g_lost = 0;        /* after a lost signal only a whole picture is shown (SIGNAL LOST itself: hud_warn.h) */
static int      g_ground = -1;     /* the craft's OSD: 1 disarmed, 0 not (any more), -1 it never said (genlock.h) */
static int      g_cells = 0;       /* the lossless recording may run (cells_rec.h) */
#if TG_TUNE_LAYOUT == 2
static int      g_avi = 0;         /* and it is the AVI one (avi_rec.h) */
static int      g_n3_avi = 0;      /* test.txt avi = 1: Recording "Lossless" writes the AVI one instead (the N3 only) */
#define AVI_WANTED(s) (g_n3_avi && (s)->recording == OFDM_REC_LOSSLESS && screen_jpeg())
#endif
static int      g_c2d = 0;         /* strips for the 2D unit (c2d.h), 0: upscale.c */
static int      g_hide = 0;        /* draw blocks received badly softer (ofdm_blocks.h soft) */
static int      g_conceal = 0;     /* replace single broken blocks (ofdm_conceal.h) */
static int      g_hide_odd = 0;    /* dev.conf hide_odd: the conceal's odd_rows */
static int      g_div_changed = 0;
/* The receiver (ofdm_rx.h): OFDM_RX_* | RX_DC | RX_ANT_FAST | RX_LOOK_SHORT. Wanted by the settings; run_live changes over to it with a new tune */
#define RX_DC 4
#define RX_PAIR 8                  /* with v4: two sums from the radio, one per carrier; needs the other hook */
#define RX_ANT_FAST 16
#define RX_DSP 32                   /* shown, never wanted: the DSP engine runs, which has no choice of receivers */
#define RX_LOOK_SHORT 64             /* with v4: fewer symbols looked ahead */
#define LOOK_SHORT 11
#define RX_SHOW_US 12000000u
static int      g_rx_want = OFDM_RX_FLOWN;
static const ofdm_rx_t *g_rx = &OFDM_RX[OFDM_RX_V4];    /* the one whose frontend runs: changed only while none does */
static int rx_grades(void) { return g_rx == &OFDM_RX[OFDM_RX_V4]; }     /* its doubts are graded: blocks are mended */
/* what the receiver is to tell about each cell (ofdm_frontend_set_doubt) */
static int g_doubt_low = 0;   /* doubt_guard.h: v4's graded doubts are down to the sign while its equalizer cannot keep up */
static int graded_now(void) { return rx_grades() && !__atomic_load_n(&g_doubt_low, __ATOMIC_RELAXED); }
static int g_doubt_cells = 0;  /* setting "Hide (cells)" */
static int g_cells_live = 0;   /* the stream brings the slicer's doubts (s2_radio_doubts) */
static int cells_now(void) {
    return __atomic_load_n(&g_doubt_cells, __ATOMIC_RELAXED) && __atomic_load_n(&g_cells_live, __ATOMIC_RELAXED);
}
static int doubt_mode(void) {
    const int conceal = __atomic_load_n(&g_conceal, __ATOMIC_RELAXED);
    if (!conceal && !__atomic_load_n(&g_hide, __ATOMIC_RELAXED)) return 0;
    return graded_now() ? 3 : conceal && g_rx == &OFDM_RX_DSP ? (cells_now() ? 5 : 4) : 2;
}
/* (a picture begun before a change has the marks of before in its first rows: so one picture is hidden a little off) */
static int conceal_marks(void) {
    return graded_now() ? OFDM_CONCEAL_GRADED : g_rx == &OFDM_RX_DSP ? (cells_now() ? OFDM_CONCEAL_CELLS : OFDM_CONCEAL_SYMBOLS)
                                                                    : OFDM_CONCEAL_SIGNS;
}
static int      g_rx_shown = -1;   /* what run_live runs; -1: nothing to show */
static uint64_t g_rx_until;        /* us: the HUD has it in place of the mode until then */

static int rx_wanted(const ofdm_settings_t *set) {
    return set->rx | (set->rx != OFDM_RX_FLOWN && set->dc_frame ? RX_DC : 0)
                   | (set->rx == OFDM_RX_V4 && set->pair && set->diversity ? RX_PAIR : 0)
                   | (set->rx == OFDM_RX_V4 && set->ant_fast ? RX_ANT_FAST : 0)
                   | (set->rx == OFDM_RX_V4 && set->look_short ? RX_LOOK_SHORT : 0);
}
static const char *rx_label(int rx) {
    if (rx == RX_DSP) return "DSP";
    static const char *const T[8] = { "FLOWN", "V3", "V4", "?", "?", "V3 + DC", "V4 + DC", "?" };
    return rx & RX_PAIR ? "V4 PER CARRIER" : T[rx & 7];
}
/* (short: the strip has room for four letters) The engine, as the menu names it: the receivers are E3T's details */
static const char *rx_hud_tag(int rx) { return rx == RX_DSP ? "DSP" : "E3T"; }
static const char *rx_engine(void) { return __atomic_load_n(&g_rx_shown, __ATOMIC_RELAXED) == RX_DSP ? "DSP" : "E3T"; }

/* 1 + its place in OFDM_MODES, by name (each file has its own copies of the modes); 0: none */
static int hud_mode_id(const ofdm_mode_t *mode) {
    if (!mode || !mode->name) return 0;
    for (int i = 0; i < OFDM_NUM_MODES; i++) if (!strcmp(mode->name, OFDM_MODES[i]->name)) return i + 1;
    return 0;
}
static const char *hud_mode_name(int id) { return id > 0 && id <= OFDM_NUM_MODES ? OFDM_MODES[id - 1]->name : NULL; }

/* The panel at the camera's rate, see genlock.h. The picture's thread measures (always, for the log), this one sets. */
static struct {
    pthread_mutex_t mu;
    genlock_t g;
    uint64_t seen;                                             /* the last picture that could be shown so */
    int plain;                                                 /* pictures come, but as a whole (setting, mode) */
    int quit;
    int keep;                                                  /* this tune ends, but the next one is of the same channel */
    unsigned held;                                             /* so often the panel was not set again (GL_HELD) */
    uint64_t first;                                            /* this tune's first picture */
    int has_rate;                                              /* its mode's rate is known from before */
    panel_first_t pf;
    int rec;                                                   /* REC_* */
    rates_t rates;
} G = { .mu = PTHREAD_MUTEX_INITIALIZER };

static const char *hud_mode_tag(int id) {     /* four letters: 540p60 and 540p90 both "540P" */
    const char *n = hud_mode_name(id);
    return !n ? "OFDM" : !strncmp(n, "1080", 4) ? "1080" : !strncmp(n, "540", 3) ? "540P" : "720P";
}

static void hud_update_state(uint32_t peak, int gain_db, int ant, int locked, const ofdm_mode_t *mode,
                             double evm_db, int ch_idx) {
    const uint32_t pk = peak > 0xffffu ? 0xffffu : peak;
    int g = gain_db + 128;
    if (g < 0) g = 0;
    if (g > 255) g = 255;
    const uint64_t w = (uint64_t)pk
                     | ((uint64_t)(uint32_t)g << 16)
                     | ((uint64_t)((unsigned)ant & 3u) << 24)
                     | ((uint64_t)(locked ? 1u : 0u) << 26)
                     | ((uint64_t)(unsigned)hud_mode_id(mode) << 28);
    __atomic_store_n(&g_hud_evm10, (int)lrint(evm_db * 10.0), __ATOMIC_RELAXED);
    __atomic_store_n(&g_hud_ch_idx, ch_idx, __ATOMIC_RELAXED);
    __atomic_store_n(&g_hud_word, w, __ATOMIC_RELEASE);
}

#define HUD_MODE_US 4000000u
static uint64_t g_hold_us = HOLD_DEFAULT_S * 1000000ull;     /* setting "On signal loss" (hold.h) */
static int g_pic_on_panel;          /* what the panel shows is a received picture, not a status page */
static int pic_in_front(void) { return __atomic_load_n(&g_pic_on_panel, __ATOMIC_RELAXED) && !screen_is_away(); }
static void hud_sample(hud_in_t *in) {
    const uint64_t w = __atomic_load_n(&g_hud_word, __ATOMIC_ACQUIRE);
    const uint32_t peak = (uint32_t)(w & 0xffffu);
    const int gain = (int)((w >> 16) & 0xffu) - 128;
    const unsigned ant = (unsigned)((w >> 24) & 3u);
    const int locked = (int)((w >> 26) & 1u);
    const int mode_id = (int)((w >> 28) & 7u);
    const int ch = __atomic_load_n(&g_hud_ch_idx, __ATOMIC_RELAXED);
    ch_remember(ch, locked);
    memset(in, 0, sizeof *in);
    const unsigned ants = __atomic_load_n(&g_hud_ants, __ATOMIC_RELAXED);
    in->ants = ants ? ants : __atomic_load_n(&g_hud_combined, __ATOMIC_RELAXED) ? 0x0fu : 1u << ant;
    for (int a = 0; a < 4; a++) in->ant_pwr[a] = __atomic_load_n(&g_hud_ant_pwr[a], __ATOMIC_RELAXED);
    for (int a = 0; a < 4; a++) in->ant_dbm[a] = __atomic_load_n(&g_hud_ant_dbm[a], __ATOMIC_RELAXED);
#if TG_TUNE_LAYOUT == 2
    in->ant_snr = __atomic_load_n(&g_hud_ant_snr, __ATOMIC_RELAXED);
    in->snr_best = __atomic_load_n(&g_hud_snr_best, __ATOMIC_RELAXED);
#endif
    in->locked = locked;
    in->video = locked;
    in->signal_db = peak ? est_dbm(peak, gain) : HUD_DB_NONE;
    in->evm_db_x10 = __atomic_load_n(&g_hud_evm10, __ATOMIC_RELAXED);
    snprintf(in->channel, sizeof in->channel, "%s", ch >= 0 && ch < OFDM_NUM_CH ? OFDM_CH[ch].label : "--");
    snprintf(in->mode_tag, sizeof in->mode_tag, "%s", locked ? hud_mode_tag(mode_id) : "OFDM");
    in->armed = __atomic_load_n(&g_armed, __ATOMIC_RELAXED);
    in->rec_switch = __atomic_load_n(&g_hud_rec_sw, __ATOMIC_RELAXED);
    /* the engine, always; the picture's mode for a moment after each lock, when it is new to see (only this thread samples) */
    static uint64_t locked_at;
    const uint64_t now = now_us();
    if (!locked) locked_at = 0;
    else if (!locked_at) locked_at = now;
    const int rx = __atomic_load_n(&g_rx_shown, __ATOMIC_RELAXED);
    if (rx >= 0 && !(locked && mode_id && now - locked_at < HUD_MODE_US)) snprintf(in->mode_tag, sizeof in->mode_tag, "%s", rx_hud_tag(rx));
    /* no new picture for WARN_LOST_US: SIGNAL LOST, or while the last one is held SIGNAL LOST and its seconds (hold.h). Counted from
     * the last picture of this channel, also while the stream starts anew */
    const live_ctx_t *l = __atomic_load_n(&g_live, __ATOMIC_ACQUIRE);
    const uint64_t pic = l ? __atomic_load_n(&l->pic_us, __ATOMIC_ACQUIRE) : 0u;
    in->lost = pic && now > pic + WARN_LOST_US;
    const int on_panel = __atomic_load_n(&g_pic_on_panel, __ATOMIC_RELAXED) && !screen_is_away();
    if (__atomic_load_n(&g_sync_offset, __ATOMIC_RELAXED) && on_panel && locked && !in->lost) {
        beam_t b;
        screen_beam(&b);
        pthread_mutex_lock(&G.mu);
        if (!G.quit && !G.plain && G.seen && now < G.seen + WARN_LOST_US) sync_text(in->sync, sizeof in->sync, &G.g, &b);
        else snprintf(in->sync, sizeof in->sync, "SYNC --");
        pthread_mutex_unlock(&G.mu);
    }
    in->held_s = hold_seconds(pic, now, __atomic_load_n(&g_hold_us, __ATOMIC_RELAXED), on_panel, WARN_LOST_US);
    in->held = in->held_s >= 0;
    if (__atomic_load_n(&G.rec, __ATOMIC_RELAXED) == REC_WAITS) snprintf(in->mode_tag, sizeof in->mode_tag, "WAIT");     /* not recording yet */
}

/* The picture's look for the picture worker, which builds its table anew before the next picture */
static void look_set(const ofdm_settings_t *set) {
    const uint64_t w = look_pack(&set->look_set);
    if (__atomic_exchange_n(&g_look, w, __ATOMIC_RELAXED) == w) return;
    const int *v = set->look_set.v;
    fprintf(stderr, "open_ofdm: picture look %s: brightness %+d, contrast %d %%, saturation %d %%, gamma %d, warmth %+d\n", LOOK_NAME[set->look],
            v[LOOK_BRIGHTNESS], v[LOOK_CONTRAST], v[LOOK_SATURATION], v[LOOK_GAMMA], v[LOOK_WARMTH]);
}

/* The engine the view started with: it is set up once, at the start (radio chunks, PLL, firmware), so a change in the
 * menu stops this view and leaves ENGINE_RESTART_FILE for the mod, which opens the channel again (entry.c engine_restart) */
#define ENGINE_RESTART_FILE "engine-restart"
static struct { int read, engine, race, bits16; } g_engine_was;

static void engine_note(const ofdm_settings_t *set) {
    g_engine_was.engine = set->engine; g_engine_was.race = set->race; g_engine_was.bits16 = set->bits16;
    g_engine_was.read = 1;
}

static const char *run_path(char *out, size_t n, const char *name);

static void engine_check(const ofdm_settings_t *set) {
    if (!g_engine_was.read || !set->read || g_stop) return;
    if (set->engine == g_engine_was.engine && set->race == g_engine_was.race && set->bits16 == g_engine_was.bits16) return;
    char path[300];
    const int fd = open(run_path(path, sizeof path, ENGINE_RESTART_FILE), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd >= 0) close(fd);
    fprintf(stderr, "open_ofdm: the engine changed (engine %d race %d 16-bit %d, was %d %d %d): stopping, %s\n", set->engine, set->race,
            set->bits16, g_engine_was.engine, g_engine_was.race, g_engine_was.bits16, fd >= 0 ? "the mod opens the channel again" : "cannot leave the mark");
    g_stop = 1;
}

static void on_hud_settings(const ofdm_settings_t *set) {
    engine_check(set);
    look_set(set);
    __atomic_store_n(&g_show_osd, set->osd, __ATOMIC_RELAXED);
    osd_skin_chars(set->osd_font);
    const int old = __atomic_exchange_n(&g_diversity, set->diversity, __ATOMIC_RELAXED);
    __atomic_store_n(&g_aspect, set->aspect, __ATOMIC_RELAXED);
    __atomic_store_n(&g_early, set->early, __ATOMIC_RELAXED);
    __atomic_store_n(&g_match, set->match, __ATOMIC_RELAXED);
    const int sync = !TG_PANEL_FIXED && set->match && set->early;
    __atomic_store_n(&g_manual_sync, sync && set->manual_sync, __ATOMIC_RELAXED);
    __atomic_store_n(&g_sync_offset, sync && set->sync_offset, __ATOMIC_RELAXED);
    __atomic_store_n(&g_rows, set->panel_rows, __ATOMIC_RELAXED);
    __atomic_store_n(&g_match_first, set->match_first, __ATOMIC_RELAXED);
    /* the N3's LCD has one timing, 60 Hz (contract.json "panel".fixed): never 90 Hz, whatever Video mode or dev.conf say */
    __atomic_store_n(&g_panel_90, !TG_PANEL_FIXED && set->panel_90, __ATOMIC_RELAXED);
    __atomic_store_n(&g_video_mode, set->video_mode, __ATOMIC_RELAXED);
    __atomic_store_n(&g_direct, set->direct, __ATOMIC_RELAXED);
    __atomic_store_n(&g_pll_lock, !TG_PANEL_FIXED && set->pll_lock, __ATOMIC_RELAXED);
    pthread_mutex_lock(&G.mu); gl_ahead_pll = set->pll_ahead; gl_pll_pct = set->pll_pct; pthread_mutex_unlock(&G.mu);
    __atomic_store_n(&g_inline_row, set->inline_row, __ATOMIC_RELAXED);
    __atomic_store_n(&g_lost, set->lost, __ATOMIC_RELAXED);
    __atomic_store_n(&g_hold_us, hold_us_of(set->hold), __ATOMIC_RELAXED);
    __atomic_store_n(&g_hide, set->hide, __ATOMIC_RELAXED);
    __atomic_store_n(&g_conceal, set->conceal, __ATOMIC_RELAXED);
    __atomic_store_n(&g_hide_odd, set->hide_odd, __ATOMIC_RELAXED);
    __atomic_store_n(&g_doubt_cells, set->doubt_cells, __ATOMIC_RELAXED);
    __atomic_store_n(&g_c2d, set->c2d, __ATOMIC_RELAXED);
    __atomic_store_n(&g_rec_by_osd, set->rec_switch, __ATOMIC_RELAXED);
    __atomic_store_n(&g_cells, set->cells, __ATOMIC_RELAXED);
#if TG_TUNE_LAYOUT == 2
    __atomic_store_n(&g_avi, AVI_WANTED(set), __ATOMIC_RELAXED);
#endif
    if (old != set->diversity) __atomic_store_n(&g_div_changed, 1, __ATOMIC_RELAXED);
    if (set->read) __atomic_store_n(&g_rx_want, rx_wanted(set), __ATOMIC_RELAXED);  /* (a file not read is no wish to change) */
}

/* Caller must hold ctx->screen_mu. */
static void ensure_screen(live_ctx_t *ctx, int w, int h) {
    if (ctx->screen_ok && ctx->screen_w == w && ctx->screen_h == h) return;
    if (ctx->screen_ok) {
        if (screen_resize(w, h) == 0) {
            ctx->screen_w = w;
            ctx->screen_h = h;
        }
        return;
    }
    if (screen_open(w, h, screen_wait_cb) == 0) {
        ctx->screen_ok = 1;
        ctx->screen_w = w;
        ctx->screen_h = h;
    } else {
        ctx->screen_ok = 0;
    }
}

/* What the status page says while it waits for the picture */
#define HINT_PANEL   "Matching the screen to the camera..."
#define HINT_WHOLE   "Waiting for the first whole picture..."
#define HINT_LOOKING "Looking for the VTX..."
static const char *hint_no_picture(char *out, size_t n, int freq_mhz) {
    snprintf(out, n, "No picture yet. Check that the VTX is on and set to %s.", ofdm_ch_label(freq_mhz));
    return out;
}

/* The picture's mode for the status page: the one received, else the one chosen in Video mode, else the band's usual one */
static const char *status_mode(const live_ctx_t *ctx) {
    static const char *const CHOSEN[] = { NULL, "720p60", "1080p30", "540p90", "540p90 crop", "540p60" };
    const uint64_t w = __atomic_load_n(&g_hud_word, __ATOMIC_ACQUIRE);
    const char *m = (w >> 26) & 1u ? hud_mode_name((int)((w >> 28) & 7u)) : NULL;   /* "540p90", not the band's 540p60 */
    const int vm = __atomic_load_n(&g_video_mode, __ATOMIC_RELAXED);
    if (!m && vm > 0 && vm < 6 && (ctx->band == OFDM_BAND_NARROW ? vm == 5 : vm < 5)) m = CHOSEN[vm];
    return m ? m : ctx->band == OFDM_BAND_NARROW ? "540p60" : "720p60";
}

static int tone_of(hud_color_t c) { return c.v > 200 ? PAGE_BAD : c.v > 150 ? PAGE_WAIT : c.v < 60 ? PAGE_GOOD : PAGE_NORMAL; }

/* The page while there is no picture (page.h). Plain words for the pilot; the receiver's numbers only with the setting
 * ui_mode = Advanced (hud_ui_advanced). */
static void draw_status_screen(live_ctx_t *ctx, const char *headline, hud_color_t tone,
                               const char *subline, const live_info_t *in) {
    pthread_mutex_lock(&ctx->screen_mu);
    ensure_screen(ctx, 1920, 1080);                            /* the plane is shown pixel for pixel: a page fills the panel */
    screen_buf_t *b = ctx->screen_ok ? screen_get() : NULL;
    if (!b) { pthread_mutex_unlock(&ctx->screen_mu); return; }
    const int ch = ofdm_ch_index(ctx->freq_mhz), adv = hud_ui_advanced(), rx = __atomic_load_n(&g_rx_shown, __ATOMIC_RELAXED);
    const int dbm = in ? est_dbm(in->peak, in->gain_db) : -200;
    char right[96], mhz[24], level[32], num[96] = "";
    snprintf(right, sizeof right, "%s%s%s  \xc2\xb7  %s  \xc2\xb7  %s", rx_engine(), adv && rx >= 0 && rx != RX_DSP ? " " : "",
             adv && rx >= 0 && rx != RX_DSP ? rx_label(rx) : "", status_mode(ctx), ctx->band == OFDM_BAND_NARROW ? "narrow" : "wide");
    snprintf(mhz, sizeof mhz, "%d MHz", ctx->freq_mhz);
    snprintf(level, sizeof level, "Signal: %s", hud_signal_word(dbm));
    if (in && adv) {
        int n = in->peak ? snprintf(num, sizeof num, "%d dBm   Gain %d dB   ", dbm, in->gain_db) : 0;
        if (in->locked) n += snprintf(num + n, sizeof num - (size_t)n, "EVM %.1f dB   ", in->evm_db);
        if (in->peak || in->locked) snprintf(num + n, sizeof num - (size_t)n, "CP %.2f", in->cp);
    }
    const page_status_t p = {
        .right = right, .channel = ch < 0 ? "CH" : OFDM_CH[ch].label, .mhz = mhz, .band = ch < 0 ? NULL : OFDM_CH[ch].band,
        .head = headline, .text = subline, .tone = tone_of(tone),
        .keys = g_stop ? NULL : "^v|Channel|BACK|Exit", .steps = !in ? -1 : in->video ? 4 : in->locked ? 3 : in->sync ? 2 : 1,
        .bars = in && in->peak ? hud_signal_bars(dbm) : -1, .level = in && in->peak ? level : NULL, .numbers = num[0] ? num : NULL };
    page_status(b->y, b->uv, ctx->screen_w, ctx->screen_h, b->stride, &p);
    screen_push(b);
    __atomic_store_n(&g_pic_on_panel, 0, __ATOMIC_RELAXED);
    pthread_mutex_unlock(&ctx->screen_mu);
}

/* hold.h: the last picture is held on the panel, with SIGNAL LOST and its seconds in the HUD, and status pages that only say that the picture
 * is gone or the stream starts anew are not drawn over it */
static int view_holds(live_ctx_t *ctx) {
    const uint64_t pic = __atomic_load_n(&ctx->pic_us, __ATOMIC_ACQUIRE), hold = __atomic_load_n(&g_hold_us, __ATOMIC_RELAXED);
    if (!hold_keeps(pic, now_us(), hold, 1)) return 0;
    pthread_mutex_lock(&ctx->screen_mu);
    /* (DJI's camera view, or a new size, took the picture away: screen_front() has none) */
    const int on = ctx->screen_ok && __atomic_load_n(&g_pic_on_panel, __ATOMIC_RELAXED) && screen_front() != NULL;
    pthread_mutex_unlock(&ctx->screen_mu);
    return on;
}

/* A status page of the receiver's own, unless the last picture is held (view_holds) */
static void status_unless_held(live_ctx_t *ctx, const char *headline, hud_color_t tone, const char *subline, const live_info_t *in) {
    if (!view_holds(ctx)) draw_status_screen(ctx, headline, tone, subline, in);
}

/* A new tune: the picture of another channel is not held */
static void hold_channel(live_ctx_t *ctx, int freq_mhz) {
    if (ctx->freq_mhz != freq_mhz) __atomic_store_n(&ctx->pic_us, 0u, __ATOMIC_RELEASE);
}

/* The OSD as of the last picture: this one's is complete only at its end */
typedef struct { ofdm_osd_t osd; const osd_skin_t *skin; int w, h, on, cached; } pic_osd_t;

/* Zero-hop inline DSP row decoder state (owned strictly by run_live_dsp when pic_worker_fn is idle). */
typedef struct {
    int            enabled, active, expected_row, lh, shown_w, shown_h, row_us, po_on;
    int            can_hide, can_conceal, use_hide, use_conceal;
    const ofdm_mode_t *mode;
    screen_buf_t  *cur;
    uint64_t       t_begin, t_came;
    double         row_panel, need;
    uint64_t       t_row0;                                    /* row 0 written (stats: sync, tears) */
    uint32_t       n_row, us_row, us_row_max, cpu_us;
    ofdm_hide_t    hide;
    ofdm_conceal_t conceal;
} inline_pic_t;
/* Picture decoding on its own threads, see picstream.h */
typedef struct {
    pic_stream_t  ps;
    live_ctx_t   *lctx;
    pic_osd_t     po;                                          /* owned by whichever path (async or inline) owns the current frame */
    int           wide;                                        /* the camera's shape as last known */
    inline_pic_t  inl;                                         /* DSP-only zero-hop inline front-buffer row decoder */
    pthread_mutex_t mu;                                        /* the counters below, since the last log line */
    uint32_t      n_pic, n_inline, us_tail, us_tail_max, us_push, us_cpu, n_early, n_late, n_sync;
    int64_t       us_sync;                                     /* whole picture received -> the sync that shows it */
    uint32_t      n_row, us_row, us_row_max;                   /* a row of cells here -> drawn */
    uint32_t      n_came, us_came, us_shown, us_shown_max;     /* the USB block that a picture begins with came in -> the picture's
                                                                * beginning was found, -> that sync: with both engines the same */
    uint32_t      hidden, coloured, hid_was, col_was;          /* ofdm_conceal_t's, and as last logged */
    uint32_t      turn, looked, odd;                           /* on_live_row: pictures; luma blocks looked at, coded impossibly */
} pic_worker_t;

static void first_in_line(int prio);

/* A copy of this program's log on the SD card (OPENOFDM/open_ofdm.log), next to DCIM: readable from a computer through the
 * goggles' USB drive or a card reader, without ADB. stderr goes through a pipe; a thread writes each piece to the log file
 * and to the card, flushed to the card every 2 s, the card's copy at most 8 MB. Only with OPENOFDM/test.txt on the card (which may be empty), as the "cpu" lines: without it neither runs. */
#define SD_LOG_DIR "/mnt/media_rw/sdcard0/OPENOFDM"

static int test_txt_on_card(void) { return access(SD_LOG_DIR "/test.txt", F_OK) == 0; }
/* Tests chosen on the card, no new build: OPENOFDM/test.txt, lines "key=value" (2026-12-20). cp=0: no second core
 * (one antenna at 30.72 MS/s); ant=0..3 (R0 R1 A3 A2): that antenna alone; ant_test=1: each antenna alone in turn
 * after 20 s, 12 s each, then the choice again; filter_ab=1: stock filter first, wide after 20 s;
 * hw27_probe=1|2: tune-only probe of rate or NCO separately, restored before streaming */
/* cal=3 (test.txt): each antenna's I/Q correction trimmed from its own measured balance, all four alike (2026-12-21).
 * The cal=2 run fits gain dB = g0 - 20 log10(re/2048) within 0.05 dB and a phase of about -1/2048 rad a step of im */
static struct {
    int have, done, steps;              /* the values below hold; this stream decided; trims this session */
    int32_t re[4], im[4];               /* what the stream uses (the hook's 0x611fff08..) */
    double acc[21];                     /* the iq sums since 3 s into the stream (ap_mrc4.h g_ap_iqs) */
    double phmin[4], phmax[4];
    double ph[4][16];                   /* each 2 s reading's phase (degrees), for the median */
    unsigned lines, nph;
    int32_t st_re[4], st_im[4];         /* the radio's own (start-up) correction: iq_trim.txt is this goggles' only if they match */
} g_trim;
static double trim_median(const double *v, unsigned n) {
    double s[16];
    for (unsigned i = 0; i < n; i++) {
        unsigned j = i;
        for (; j > 0 && s[j - 1] > v[i]; j--) s[j] = s[j - 1];
        s[j] = v[i];
    }
    return (n & 1u) ? s[n / 2] : 0.5 * (s[n / 2 - 1] + s[n / 2]);
}
/* From the stream's sums: each antenna's gain and phase, and its next correction (0.7 of the way, steps of at most 150
 * and 120). The phase from the median of the 2 s readings when there are 3 or more (one noisy reading moves it little),
 * half the step when they spread over 6 degrees; all four alike. 1 when one is worth a restart: an image over -35 dB and a
 * step of 6 or more. The new ones are saved for the next session, with the radio's own values as this goggles' mark */
static int iq_trim_step(void) {
    int restart = 0;
    char t[400];
    size_t at = (size_t)snprintf(t, sizeof t, "open_ofdm: iq trim (%u lines):", g_trim.lines);
    for (int a = 0; a < 4; a++) {
        const double n = g_trim.acc[20], mi = g_trim.acc[a] / n, mq = g_trim.acc[4 + a] / n;
        const double pii = (g_trim.acc[16 + a] + g_trim.acc[8 + a]) / (2.0 * n) - mi * mi;
        const double pqq = (g_trim.acc[16 + a] - g_trim.acc[8 + a]) / (2.0 * n) - mq * mq;
        const double piq = g_trim.acc[12 + a] / n - mi * mq;
        if (n <= 0.0 || pii <= 0.0 || pqq <= 0.0) continue;
        const double r = piq / sqrt(pii * pqq), g = 10.0 * log10(pii / pqq);
        const double ph_all = asin(r < -1.0 ? -1.0 : r > 1.0 ? 1.0 : r);
        const double ph = g_trim.nph >= 3u ? trim_median(g_trim.ph[a], g_trim.nph) / 57.29578 : ph_all;
        const double e2 = sqrt((pii - pqq) * (pii - pqq) + 4.0 * piq * piq) / (2.0 * (pii + pqq));
        const double img = e2 > 1e-6 ? 20.0 * log10(e2) : -120.0;
        const int held = g_trim.phmax[a] - g_trim.phmin[a] > 6.0;      /* noisy: half the step */
        double dre = 0.7 * ((double)g_trim.re[a] * pow(10.0, g / 20.0) - (double)g_trim.re[a]);
        double dim = (held ? 0.35 : 0.7) * (-2048.0 * sin(ph));
        dre = dre > 150.0 ? 150.0 : dre < -150.0 ? -150.0 : dre;
        dim = dim > 120.0 ? 120.0 : dim < -120.0 ? -120.0 : dim;
        int re = g_trim.re[a] + (int)lrint(dre), im = g_trim.im[a] + (int)lrint(dim);
        re = re < 1600 ? 1600 : re > 2600 ? 2600 : re;
        im = im < -400 ? -400 : im > 400 ? 400 : im;
        const int worth = img > -35.0 && (abs(re - g_trim.re[a]) >= 6 || abs(im - g_trim.im[a]) >= 6);
        if (at < sizeof t)
            at += (size_t)snprintf(t + at, sizeof t - at, " %s gain=%+.2fdB ph=%+.1f%s img=%.1fdB re %d>%d im %d>%d%s",
                                   (const char *[]){ "R0", "R1", "A3", "A2" }[a], g, ph * 57.29578, held ? "(spread, half)" : "",
                                   img, g_trim.re[a], worth ? re : g_trim.re[a], g_trim.im[a], worth ? im : g_trim.im[a], worth ? " *" : "");
        if (worth) { g_trim.re[a] = re; g_trim.im[a] = im; restart = 1; }
    }
    fprintf(stderr, "%s%s\n", t, restart ? (g_trim.steps < 3 ? "; again with these" : "; kept (3 steps)") : "; kept");
    FILE *f = fopen(SD_LOG_DIR "/iq_trim.txt", "w");
    if (f) {
        fprintf(f, "SIG %d %d %d %d %d %d %d %d\n", g_trim.st_re[0], g_trim.st_im[0], g_trim.st_re[1], g_trim.st_im[1],
                g_trim.st_re[2], g_trim.st_im[2], g_trim.st_re[3], g_trim.st_im[3]);
        for (int a = 0; a < 4; a++) fprintf(f, "%s %d %d\n", (const char *[]){ "R0", "R1", "A3", "A2" }[a], g_trim.re[a], g_trim.im[a]);
        fclose(f);
    }
    return restart;
}
static struct { int cp_off, ant, ant_test, filter_ab, cpmode, cal, dsp_test, dsp_live, dsp_fe, gain4, hw27_probe, rf_survey, s2_load, s2_dsp, s2_iq; } g_test = {
    0, -1, 0, 0, 0,
#if TG_TUNE_LAYOUT == 2
    3, 0, 1, 1, 0, 0, 0 /* N3: DSP 6+6 front end by default; both DSP checks gate use, test.txt can opt out */
#else
    1, 0, 0, 1, 0, 0, 0
#endif
};
static void test_read(void) {
    FILE *f = fopen(SD_LOG_DIR "/test.txt", "r");
    if (!f) {
        if (g_test.dsp_live) g_test.dsp_test = 1;
        fprintf(stderr, "open_ofdm: tests: defaults (" SD_LOG_DIR "/test.txt absent): cp=%d cal=%d dsp_live=%d dsp_fe=%d gain4=%d hw27_probe=%d\n",
                !g_test.cp_off, g_test.cal, g_test.dsp_live, g_test.dsp_fe, g_test.gain4, g_test.hw27_probe);
        return;
    }
    char ln[96];
    while (fgets(ln, sizeof ln, f)) {
        int v;
        if (sscanf(ln, " cp = %d", &v) == 1) g_test.cp_off = !v;
        else if (sscanf(ln, " ant_test = %d", &v) == 1) g_test.ant_test = !!v;
        else if (sscanf(ln, " ant = %d", &v) == 1) g_test.ant = v >= 0 && v < 4 ? v : -1;
        else if (sscanf(ln, " filter_ab = %d", &v) == 1) g_test.filter_ab = !!v;
        else if (sscanf(ln, " cpmode = %d", &v) == 1) g_test.cpmode = v & 63;
        else if (sscanf(ln, " cal = %d", &v) == 1) g_test.cal = v < 0 ? 0 : v > 3 ? 3 : v;   /* 2: a cycle, 3: the trim (g_trim) */
        else if (sscanf(ln, " dsp_test = %d", &v) == 1) g_test.dsp_test = !!v;   /* once, at the start: the DSP test (dsp-test) into the log */
        else if (sscanf(ln, " dsp_live = %d", &v) == 1) g_test.dsp_live = !!v;
        else if (sscanf(ln, " dsp_fe = %d", &v) == 1) g_test.dsp_fe = !!v;     /* N3, with dsp_live: 0 keeps the DSP out of the stream */
        else if (sscanf(ln, " gain4 = %d", &v) == 1) g_test.gain4 = !!v;       /* N3: per-chain clipping backoff, test-only */
        else if (sscanf(ln, " hw27_probe = %d", &v) == 1) g_test.hw27_probe = v == 1 || v == 2 ? v : 0;
        else if (sscanf(ln, " rf_survey = %d", &v) == 1) g_test.rf_survey = !!v; /* N3: the tuned radio read into the log folder */
        else if (sscanf(ln, " s2_load = %d", &v) == 1) g_test.s2_load = v < 0 ? 0 : v > 10 ? 10 : v; /* N3: s2_load_test() */
        else if (sscanf(ln, " s2_dsp = %d", &v) == 1) g_test.s2_dsp = v < 0 ? 0 : v > 10 ? 10 : v;    /* N3: the same with the DSP */
        else if (sscanf(ln, " s2_iq = %d", &v) == 1) g_test.s2_iq = !!v;       /* N3: one round with the receivers on, s2_iq_check() */
    }
    fclose(f);
    if (g_test.ant >= 0 || g_test.ant_test) g_test.cp_off = 1;     /* one antenna: not through the combining */
#if TG_TUNE_LAYOUT != 2
    g_test.dsp_live = 0;                                           /* the Goggles 3 resets its radio after the test */
    g_test.hw27_probe = 0;
#endif
    if (g_test.dsp_live) g_test.dsp_test = 1;
#if TG_TUNE_LAYOUT != 2
    g_test.s2_load = g_test.s2_dsp = g_test.s2_iq = 0;
#endif
    if (g_test.s2_load || g_test.s2_dsp || g_test.s2_iq) g_test.dsp_test = g_test.dsp_live = 0;    /* the DSP test would load the radio first */
    fprintf(stderr, "open_ofdm: tests: cp=%d ant=%d ant_test=%d filter_ab=%d cpmode=%d cal=%d dsp_test=%d dsp_live=%d dsp_fe=%d gain4=%d hw27_probe=%d s2_load=%d s2_dsp=%d s2_iq=%d\n", !g_test.cp_off,
            g_test.ant, g_test.ant_test, g_test.filter_ab, g_test.cpmode, g_test.cal, g_test.dsp_test, g_test.dsp_live,
            g_test.dsp_fe, g_test.gain4, g_test.hw27_probe, g_test.s2_load, g_test.s2_dsp, g_test.s2_iq);
}
static const char *g_filter_tag = "stock";    /* the receive filter now, for the spectrum line */
#define SD_LOG_MAX (8u << 20)
static struct { int in, out, sd; off_t sd_len; } g_tee = { -1, -1, -1, 0 };
static void *tee_thread(void *arg) {
    (void)arg;
    pthread_setname_np(pthread_self(), "oo_tee");
    char buf[4096];
    uint64_t synced = now_us();
    for (;;) {
        const ssize_t n = read(g_tee.in, buf, sizeof buf);
        if (n <= 0) { if (n < 0 && errno == EINTR) continue; break; }
        if (g_tee.out >= 0 && write(g_tee.out, buf, (size_t)n) < 0) { }
        if (g_tee.sd >= 0 && g_tee.sd_len + n <= (off_t)SD_LOG_MAX) {
            if (write(g_tee.sd, buf, (size_t)n) == n) g_tee.sd_len += n;
            if (now_us() - synced >= 2000000u) { fdatasync(g_tee.sd); synced = now_us(); }
        }
    }
    return NULL;
}
static void sd_log_tee(void) {
    if (g_tee.in >= 0 || !test_txt_on_card() || access("/mnt/media_rw/sdcard0", W_OK) != 0) return;
    mkdir(SD_LOG_DIR, 0775);
    const int sd = open(SD_LOG_DIR "/open_ofdm.log", O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0664);
    if (sd < 0) return;
    int p[2];
    if (pipe(p) < 0) { close(sd); return; }
    fflush(stderr);
    const int out = dup(STDERR_FILENO);         /* the log as it was: the run directory's file */
    if (out < 0 || dup2(p[1], STDERR_FILENO) < 0) { close(sd); close(p[0]); close(p[1]); if (out >= 0) close(out); return; }
    close(p[1]);
    g_tee.in = p[0]; g_tee.out = out; g_tee.sd = sd; g_tee.sd_len = lseek(sd, 0, SEEK_END);
    pthread_t th;
    pthread_attr_t a;
    pthread_attr_init(&a);
    pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
    if (pthread_create(&th, &a, tee_thread, NULL) != 0) {
        dup2(out, STDERR_FILENO);
        close(g_tee.in); close(out); close(sd);
        g_tee.in = g_tee.out = g_tee.sd = -1;
    }
    pthread_attr_destroy(&a);
}

/* Debugging: while shot.req exists, the next picture is written as it goes to the panel (NV12, w x h in the name). */
#define SHOT_DIR "%s/open_ofdm/"     /* in ofdm_run_root() */
static int g_shot = 0;

static void shot_write(const screen_buf_t *b, int w, int h) {
    char path[96];
    snprintf(path, sizeof path, SHOT_DIR "shot_%dx%d.nv12", ofdm_run_root(), w, h);
    FILE *f = fopen(path, "wb");
    if (!f) return;
    for (int y = 0; y < h; y++) fwrite(b->y + (size_t)y * (size_t)b->stride, 1, (size_t)w, f);
    for (int y = 0; y < h / 2; y++) fwrite(b->uv + (size_t)y * (size_t)b->stride, 1, (size_t)w, f);
    fclose(f);
}


static int pic_osd_rows(void *ctx, uint8_t *y, int stride, int top, int n) {
    const pic_osd_t *o = (const pic_osd_t *)ctx;
    return o->on ? osd_draw_rows(y, stride, o->w, o->h, &o->osd, o->skin, top, n, o->cached) : 0;
}

static void pic_osd_take(pic_osd_t *o, const ofdm_osd_t *osd) {
    o->osd = *osd;
    osd_prepare(&o->osd, __atomic_load_n(&g_rec_by_osd, __ATOMIC_RELAXED), &o->skin->look);
}

static void finish_picture_rows(live_ctx_t *ctx, screen_buf_t *b, const ofdm_mode_t *mode,
                                pic_osd_t *osd, int rows_ready) {
    if (osd) {                                                     /* NULL: it is in the picture already */
        osd->cached = 0;
        pic_osd_rows(osd, b->y, b->stride, 0, mode->h);
    }
    if (mode && __atomic_exchange_n(&g_shot, 0, __ATOMIC_RELAXED)) shot_write(b, mode->w, mode->h);
    pthread_mutex_lock(&ctx->screen_mu);
    if (rows_ready > 0) screen_push_rows(b, rows_ready);
    else screen_push(b);
    __atomic_fetch_add(&ctx->shown_frames, 1u, __ATOMIC_RELAXED);
    __atomic_store_n(&ctx->last_frame_us, now_us(), __ATOMIC_RELEASE);
    __atomic_store_n(&g_pic_on_panel, 1, __ATOMIC_RELAXED);
    pthread_mutex_unlock(&ctx->screen_mu);
}

static void finish_picture(live_ctx_t *ctx, screen_buf_t *b, const ofdm_mode_t *mode, pic_osd_t *osd) {
    finish_picture_rows(ctx, b, mode, osd, 0);
}

static void pin_core(int core) {
    const long n = sysconf(_SC_NPROCESSORS_ONLN);
    if (n < 4) return;
    cpu_set_t cs;
    CPU_ZERO(&cs);
    if (core >= 0 && core < n) {
        CPU_SET(core, &cs);
    } else {
        for (long c = 0; c < n && c < CPU_SETSIZE; c++) CPU_SET((int)c, &cs);
    }
    sched_setaffinity(0, sizeof cs, &cs);
}

/* The picture on the panel, if it has this size; NULL: none yet, one has to be handed over first */
static screen_buf_t *pic_front(live_ctx_t *ctx, int w, int h) {
    pthread_mutex_lock(&ctx->screen_mu);
    screen_buf_t *b = ctx->screen_ok && ctx->screen_w == w && ctx->screen_h == h ? screen_front() : NULL;
    pthread_mutex_unlock(&ctx->screen_mu);
    return b;
}

static screen_buf_t *pic_screen(live_ctx_t *ctx, int w, int h) {
    screen_buf_t *b = NULL;
    for (int i = 0; i < 8 && !b; i++) {                        /* all in use: one comes back with the next refresh */
        if (i) usleep(500);
        pthread_mutex_lock(&ctx->screen_mu);
        ensure_screen(ctx, w, h);
        const int ok = ctx->screen_ok && ctx->screen_w == w && ctx->screen_h == h;
        if (ok) b = screen_get();
        pthread_mutex_unlock(&ctx->screen_mu);
        if (!ok) break;
    }
    return b;
}

#define WARN_US 300000u             /* us without anything new on the panel: the signal is lost (warn_lost) */
#define RX_TRACE_PICTURE_GAP_US 200000u

static const char *run_path(char *out, size_t n, const char *name) {
    const char *d = getenv("TG_RUN_DIR");
    snprintf(out, n, "%s/%s", d && *d ? d : "/tmp", name);
    return out;
}

static const char *rates_path(char *out, size_t n) {
    const char *d = getenv("TG_DATA_DIR");
    if (d && *d) snprintf(out, n, "%s/camera-rates.txt", d); else *out = 0;
    return out;
}

_Static_assert((int)GL_CLOCK == TG_CLOCK_MOST_PPM, "genlock.h and the contract differ");

/* There while the panel's clock may be moved (panel_clock.h). Beside dev.conf, which turns that on, not in the run directory: it
 * must outlive a viewer that is killed */
#define PANEL_CLOCK_MARK TG_PATH_DATA "/open_ofdm/panel-clock-moved"

/* Caller holds G.mu. The rate is known from before, so the panel can be set soon after the first pictures */
static int panel_soon(uint64_t now) {
    return __atomic_load_n(&g_match, __ATOMIC_RELAXED) && !screen_is_away() && __atomic_load_n(&g_match_first, __ATOMIC_RELAXED) && (G.g.known || G.has_rate) &&
           !G.g.set && !G.g.off && !G.plain && G.first && now - G.first < PF_SOON && __atomic_load_n(&g_ground, __ATOMIC_RELAXED) != 0;
}

static int panel_hides(void) {
    const uint64_t now = now_us();
    pthread_mutex_lock(&G.mu);
    const int r = pf_hide(&G.pf, panel_soon(now), __atomic_load_n(&g_ground, __ATOMIC_RELAXED), G.first, now);
    pthread_mutex_unlock(&G.mu);
    return r;
}

/* As the Analog mod's pace_now(), with empirical turn-on residual learning so VOP bimodal start settles <= 0.55 ms */
#define PANEL_STARTS 8
#define PANEL_SYNCS  7
static int panel_set(void) {
    double t[PANEL_SYNCS], missed = 0.0, first = 0.0, trim_fast = 0.0, trim_slow = 0.0;
    int ok = 0, tries = 0, fast = 0, took = 1, have_fast = 0, have_slow = 0;
    char all[96] = "";
    if (screen_panel_begin() < 0) return 0;                   /* DJI's camera view has the panel */
    panel_clock_own();                                         /* calibrate VOP start at the clock's own rate */
    pthread_mutex_lock(&G.mu);
    gl_take(&G.g);
    const int h = G.g.h, v = G.g.v;
    const double at = gl_sync(&G.g), ppm = gl_ppm(&G.g), T = h * (double)v / BEAM_PIXELS;
    pthread_mutex_unlock(&G.mu);
    do {
        int h0, v0;
        if (screen_timing(&h0, &v0) < 0) { h0 = SCREEN_H100; v0 = SCREEN_V100; }
        const double was = h0 * (double)v0 / BEAM_PIXELS;
        const double base_after = fast ? SCREEN_START_FAST : h == h0 && v == v0 ? SCREEN_START : screen_is_ours() ? SCREEN_START_NEW : SCREEN_START_100;
        const double after = base_after + (fast ? (have_fast ? trim_fast : 0.0) : (have_slow ? trim_slow : 0.0));
        const double takes = was + after;
        ok = screen_stop(h, v, 0) == 0;
        const double soon = (double)now_us() + 300.0 + takes, start = at + ceil((soon - at) / T) * T - takes;
        for (double d; (d = start - (double)now_us()) > 0.0;) if (d > 200.0) usleep((useconds_t)(d - 100.0));
        ok = screen_start() == 0 && ok;
        int n = 0;
        screen_vsync();                                        /* the first one is not always one */
        for (int i = 0; ok && i < 2 * PANEL_SYNCS && n < PANEL_SYNCS; i++) if (screen_vsync() == 0) t[n++] = (double)now_us();
        ok = ok && n == PANEL_SYNCS;
        if (ok && !tries) took = beam_took(t, n, T, was);
        for (int i = 0; ok && i < n; i++) { const double e = fmod(t[i] - at, T); t[i] = e < -T / 2 ? e + T : e > T / 2 ? e - T : e; }
        if (ok) { gl_sort(t, n); missed = t[n / 2]; }
        if (!tries) first = missed;
        snprintf(all + strlen(all), sizeof all - strlen(all), " %.1f", missed / 1e3);
        const double raw_end = base_after + (fast ? (have_fast ? trim_fast : 0.0) : (have_slow ? trim_slow : 0.0)) + missed;
        const double e = fmod(raw_end - SCREEN_START_FAST, T);
        const int was_fast_branch = fabs(e) < 2800.0 || T - fabs(e) < 2800.0;
        if (ok) {
            if (was_fast_branch) {
                double df = fmod(raw_end - SCREEN_START_FAST, T);
                if (df > T / 2) df -= T;
                if (df < -T / 2) df += T;
                trim_fast = df;
                have_fast = 1;
            } else {
                const double ref_slow = (h == h0 && v == v0) ? SCREEN_START : SCREEN_START_NEW;
                double ds = fmod(raw_end - ref_slow, T);
                if (ds > T / 2) ds -= T;
                if (ds < -T / 2) ds += T;
                trim_slow = ds;
                have_slow = 1;
            }
        }
        fast = was_fast_branch;
    } while (++tries < PANEL_STARTS && ok && took && !__atomic_load_n(&G.quit, __ATOMIC_RELAXED) && (missed < -250.0 || missed > 550.0));
    screen_rhythm(ok ? T : 0.0);
    if (!ok || !took) screen_own_rate();
    screen_panel_end();
    pthread_mutex_lock(&G.mu);
    if (took) gl_done(&G.g, ok);
    else { gl_refused(&G.g); pf_refused(&G.pf, now_us()); }
    pthread_mutex_unlock(&G.mu);
    if (!took) { fprintf(stderr, "open_ofdm: panel keeps its 100 Hz, it did not take %dx%d (recorder %d)\n", h, v, G.rec); return 0; }
    fprintf(stderr, "open_ofdm: panel %dx%d, %.3f Hz, after %d tries, off by %.1f ms (at first %.1f), camera %.1f ppm%s, tries%s\n", h, v, 1e6 / T,
            tries, missed / 1e3, first / 1e3, ppm, ok ? "" : ", failed", all);
    return ok;
}

/* The camera's rate, for the next time */
static void rate_save(int last) {
    static uint64_t at;
    static double was = 1e9;
    char path[300], text[400] = "";
    const uint64_t now = now_us();
    pthread_mutex_lock(&G.mu);
    const double ppm = gl_ppm(&G.g);
    if (G.g.m >= GL_FIRST && (last || !at || now - at > 60000000u) && fabs(ppm - was) > 1.0) {
        at = now; was = ppm;
        rate_put(&G.rates, G.g.T0, ppm);
        rates_text(&G.rates, text, sizeof text);
    }
    pthread_mutex_unlock(&G.mu);
    if (!text[0] || !rates_path(path, sizeof path)[0]) return;
    if (!later(LATER_RATES, path, text)) later_write(path, text, 0);
}

static void *panel_fn(void *arg) {
    (void)arg;                                  /* (the live context: its pictures are hud_sample's now) */
    pin_core(-1);
    first_in_line(7);                                          /* nearly always asleep */
    uint64_t watched = 0;
    char panel_file[300], rec_file[300];
    run_path(panel_file, sizeof panel_file, PANEL_FILE); run_path(rec_file, sizeof rec_file, RECORDER_FILE);
    int told = screen_refresh() > 14000 ? PANEL_SLOW : PANEL_FREE;
    word_write(panel_file, told);
    uint64_t pll_t = now_us();
    int was_direct = __atomic_load_n(&g_direct, __ATOMIC_RELAXED), was_native = __atomic_load_n(&g_aspect, __ATOMIC_RELAXED) == 1, locked = 0;
    for (;;) {
        usleep(50000);
        const uint64_t request = __atomic_exchange_n(&g_sync_request, 0, __ATOMIC_ACQUIRE);
        const uint64_t now = now_us();       /* (SIGNAL LOST: hud_sample, from the last picture) */
        /* while DJI's camera view has the screen the panel is DJI's: as with the setting off, learnt anew after it */
        const int ours = screen_is_ours(), want = __atomic_load_n(&g_match, __ATOMIC_RELAXED) && !screen_is_away();
        const int direct = __atomic_load_n(&g_direct, __ATOMIC_RELAXED), native = __atomic_load_n(&g_aspect, __ATOMIC_RELAXED) == 1;
        beam_t bm;
        if (direct) screen_tick();                             /* nothing is handed over that would tell the rhythm */
        screen_beam(&bm);
        int say;
        const int rec = want || ours ? word_read(rec_file) : REC_OFF;
        const int opened = want && panel_clock_open();         /* once a viewer, with panel_follow or pll_lock only */
        if (opened) fprintf(stderr, "open_ofdm: panel clock: %s\n", __atomic_load_n(&g_pll_lock, __ATOMIC_RELAXED) ? "PLL genlock (pll_lock, race-ultra)" : "follows the camera (panel_follow)");
        const int clock = panel_clock_is_open();
        pthread_mutex_lock(&G.mu);
        const int pll_want = !TG_PANEL_FIXED && __atomic_load_n(&g_pll_lock, __ATOMIC_RELAXED) && clock;
        if (G.g.pll_lock != pll_want) {
            G.g.pll_lock = pll_want;
            if (!pll_want) G.g.pll_trim = G.g.pll_learnt = G.g.pll_clock = 0.0;
        }
        const int pll = G.g.pll_lock;                          /* race-ultra: the PLL genlock has the clock, gl_follow stays out */
        if (opened && !pll) gl_lock(&G.g, 1);
        /* G.seen can be newer than `now` (screen_tick waits a refresh): no unsigned wrap */
        const int quit = G.quit, keep = G.keep, shows = G.seen && (G.seen > now || now - G.seen < 1000000u);
        if (now - watched >= 1000000u && shows) { watched = now; gl_watch(&G.g, &bm); }
        const int other = direct != was_direct || native != was_native;                /* wants another moment of the sync: learn it anew, from 100 Hz */
        was_direct = direct; was_native = native;
        if (other) gl_camera(&G.g, G.g.T0);
        if (other || !want) { G.g.set = G.g.sets = G.g.off = 0; G.g.came = (double)now; G.g.lost = GL_LOST; }      /* from the start */
        if (G.g.set && ours && bm.own <= 0.0 && bm.steady >= BEAM_STEADY) {     /* it went back to its 100 Hz by itself */
            gl_refused(&G.g); pf_refused(&G.pf, now);
            fprintf(stderr, "open_ofdm: panel runs at 100 Hz, not as it was set (recorder %d)\n", rec);
        }
        if (other || !want) memset(&G.pf, 0, sizeof G.pf);
        G.rec = rec;
        const int ground = __atomic_load_n(&g_ground, __ATOMIC_RELAXED), runs_so = ours && bm.own > 0.0;
        const char *blocked = NULL;
        if (request) {
            if (!want || other || G.plain || quit || g_stop || !__atomic_load_n(&g_manual_sync, __ATOMIC_RELAXED))
                blocked = "RESYNC UNAVAILABLE";
            else if (!G.seen || now >= G.seen + WARN_LOST_US || !pic_in_front() ||
                     !(__atomic_load_n(&g_hud_word, __ATOMIC_ACQUIRE) & (1ull << 26))) blocked = "NO LIVE PICTURE";
            else blocked = sync_blocked(&G.g, &bm, ground, __atomic_load_n(&g_armed, __ATOMIC_RELAXED), rec, now, request);
        }
        const int manual = request && !blocked;
        const int act = manual ? GL_SET :
                        want && !other && !G.plain ? gl_panel(&G.g, &bm, runs_so, ground, (double)now) : GL_LEAVE;
        G.held += act == GL_HELD;
        if (G.plain) G.g.set = 0;
        const double ppm = clock && !pll ? gl_follow(&G.g, &bm, shows, (double)now) : 0.0;
        const int no_use = locked && !G.g.lock;                /* gl_vain: the sync did not go where it should have */
        locked = G.g.lock;
        const int due = pf_step(&G.pf, __atomic_load_n(&g_match_first, __ATOMIC_RELAXED), act == GL_SET && shows && !quit, shows && !quit && panel_soon(now), rec, ground, now, &say);
        /* while the recorder runs the panel would not take that either */
        const int back = ours && (rec != REC_RUNS || quit) && ((ground == 1 && !runs_so && bm.steady >= BEAM_STEADY) || (quit && !G.keep) || !want || other || G.plain || act == GL_OWN);
        int do_pll = 0;
        double pll_ppm = 0.0;
        if (G.g.pll_lock && G.g.set && runs_so && shows && !quit && !back && !due && !other && !G.plain && want) {
            double dt_s = (double)(now - pll_t) * 1e-6;
            if (dt_s < 0.01) dt_s = 0.01;
            if (dt_s > 0.25) dt_s = 0.25;
            pll_ppm = gl_pll_step(&G.g, &bm, dt_s);
            do_pll = 1;
        } else if (G.g.pll_clock != 0.0) {
            G.g.pll_trim = G.g.pll_learnt = G.g.pll_clock = 0.0;
            do_pll = -1;
        }
        pll_t = now;
        pthread_mutex_unlock(&G.mu);
        if (no_use) fprintf(stderr, "open_ofdm: panel clock: does not move the panel, left alone from now on\n");
        if (clock && !pll && !panel_clock_set(ppm)) {          /* DJI's camera view has, or had, the panel: from its own rate */
            pthread_mutex_lock(&G.mu);
            gl_unclock(&G.g);
            pthread_mutex_unlock(&G.mu);
        }
        if (say == PANEL_FREE && screen_refresh() > 14000) say = PANEL_SLOW;   /* a recording then gets all 60 (record.c) */
        if (say != told) { told = say; word_write(panel_file, say); }
        rate_save(quit);
        /* said first, then looked: a recording that began in between is not missed */
        if (request) fprintf(stderr, "open_ofdm: manual resync: %s, gnd=%d\n", blocked ? blocked : due ? "requested" : "busy", ground);
        if (blocked) hud_toast(blocked);
        if (due && word_read(rec_file) != REC_RUNS) {
            const int ok = panel_set();
            if (manual) hud_toast(ok ? "DISPLAY RESYNCED" : "RESYNC FAILED");
        } else if (manual) hud_toast("RESYNC BUSY");
        else if (back) {
            /* The recorder would keep the panel as it is: it stops first, and the UI does not start it again without a viewer */
            if (quit && g_stop && rec == REC_RUNS && __atomic_load_n(&g_match_first, __ATOMIC_RELAXED)) {
                word_write(panel_file, PANEL_PAUSE);
                for (int i = 0; i < 30 && word_read(rec_file) == REC_RUNS; i++) usleep(50000);
            }
            if (screen_panel_begin() == 0) {
                if (screen_own_rate() == 0) fprintf(stderr, "open_ofdm: panel back to 100 Hz\n");
                screen_panel_end();
            }
        } else if (do_pll > 0) {
            if (!panel_clock_set(pll_ppm)) {                   /* DJI's camera view has, or had, the panel: learn anew from 0 */
                pthread_mutex_lock(&G.mu);
                G.g.pll_trim = G.g.pll_learnt = G.g.pll_clock = 0.0;
                pthread_mutex_unlock(&G.mu);
            }
        } else if (do_pll < 0) {
            panel_clock_own();
        }
        if (quit) {
            /* The same camera again (keep): the panel keeps its timing, so the clock its rate. Else the next tune begins at 0 */
            if (!keep) {
                panel_clock_own();
                pthread_mutex_lock(&G.mu);
                gl_unclock(&G.g);
                pthread_mutex_unlock(&G.mu);
            } else if (clock && !pll) {
                /* only its rate: what it was working off goes on for seconds here with nobody to stop it. At most 0.5 s */
                screen_beam(&bm);
                double was = 1e9;
                for (int i = 0; i < 30; i++) {
                    pthread_mutex_lock(&G.mu);
                    const double is = gl_follow(&G.g, &bm, 0, (double)now_us());
                    pthread_mutex_unlock(&G.mu);
                    if (is == was) break;
                    was = is;
                    if (!panel_clock_set(is)) {
                        pthread_mutex_lock(&G.mu);
                        gl_unclock(&G.g);
                        pthread_mutex_unlock(&G.mu);
                        break;
                    }
                    usleep(17000);
                }
            }
            return NULL;
        }
    }
}

/* What a refresh of the panel has to last for this mode: at 30 pictures a second (1080p30) each stays for two */
static double mode_cycle_us(const ofdm_mode_t *m) { return ofdm_mode_cycle(m) * (OFDM_T * 1.0) / ofdm_band_msps(m->band) / m->long_every; }
static int panel_every(const ofdm_mode_t *m) { return mode_cycle_us(m) > 30000.0 ? 2 : 1; }
static double panel_cycle_us(const ofdm_mode_t *m) { return mode_cycle_us(m) / panel_every(m); }

/* A whole picture was decoded; need: the earliest sync it could have been shown at */
static void panel_measure(const ofdm_mode_t *m, uint64_t t_begin, double need, double in) {
    const double T0 = panel_cycle_us(m);
    pthread_mutex_lock(&G.mu);
    G.plain = !gl_can(T0, !TG_PANEL_FIXED && __atomic_load_n(&g_panel_90, __ATOMIC_RELAXED));     /* 60 Hz, or 90 with panel_90 (not the N3) */
    if (G.plain) { pthread_mutex_unlock(&G.mu); return; }
    const int other = T0 != G.g.T0;
    double ppm;
    G.g.every = panel_every(m);
    gl_begin(&G.g, T0, (double)t_begin);
    if (other && rate_get(&G.rates, T0, &ppm)) gl_rate(&G.g, ppm);
    gl_need(&G.g, need);
    /* the other choice is for pictures that are handed over (not `direct`), one a refresh */
    const int rows = __atomic_load_n(&g_rows, __ATOMIC_RELAXED) && G.g.every == 1 && !__atomic_load_n(&g_direct, __ATOMIC_RELAXED);
    if (!G.g.set || G.g.due) (rows ? gl_timing_rows : gl_timing)(gl_period(&G.g) * gl_slower(&G.g), in, &G.g.h, &G.g.v);
    G.seen = now_us();
    pthread_mutex_unlock(&G.mu);
}

/* Hands the picture over as soon as the panel cannot catch up with the rows still to be written */
typedef struct {
    live_ctx_t   *ctx;
    screen_buf_t *b;
    int           on, rows, lh, row_us, pushed;
    int           strip_us;                                    /* the rows come in strips: the last one's first row is there so much later than it would be */
    uint64_t      sync;                                        /* with pushed: when the panel starts to read it */
    double        row, need;                                   /* genlock.h: a row of the panel at the camera's rate, us */
    double        panel;                                       /* the same of the panel as it runs, 0: its 100 Hz (gl_runs) */
    int           own;                                         /* it runs at that rate */
    int           slow;                                        /* the rows come slower than the panel reads them */
    double        from;                                        /* with both: no refresh before this one (gl_not_before) */
    int           direct;                                      /* b is the picture on the panel */
    int           whole;                                       /* only once it is complete */
    int           hidden;                                      /* not at all: the panel is set first (panel_first.h) */
    const pic_slot_t *s;
    uint32_t      n_row, us_row, us_row_max;                   /* this picture's, see pic_worker_t */
    int           into;                                        /* hidden, but the next ones will go into the shown one */
    int           small, top;                                  /* one line to one, in the panel's middle: black lines above it */
    int           ready;                                       /* small: the panel's sync is where it has to be (gl_small_ready) */
    double        last;                                        /* from the sync until the panel reads the last rows */
} pic_early_t;

static void pic_row_done(void *vctx, int row) {
    pic_early_t *e = (pic_early_t *)vctx;
    if (!e->on) return;
    if (e->pushed) screen_rows(e->b, row * e->lh, (row + 1) * e->lh);
    const uint64_t now = now_us();
    if (e->s && (size_t)row < sizeof e->s->t_row / sizeof e->s->t_row[0] && (int)(__atomic_load_n(&e->s->word, __ATOMIC_RELAXED) & 0xffffu) > row) {
        const uint32_t us = (uint32_t)now - e->s->t_row[row];
        e->n_row++; e->us_row += us;
        if (us > e->us_row_max) e->us_row_max = us;
    }
    if (e->direct) __atomic_store_n(&e->ctx->last_frame_us, now, __ATOMIC_RELEASE);        /* seen, whatever becomes of the rest */
    const double need = e->small ? gl_row_small(row, e->top, e->lh, e->row, (double)now) : e->direct || e->into ? gl_row_direct(row, e->lh, e->row, (double)now) : gl_row(row, e->lh, e->row, (double)now);
    if (need > e->need) e->need = need;
    if (e->pushed || e->whole || e->hidden) return;
    beam_t bm;
    screen_beam(&bm);
    const uint64_t end = now + (uint64_t)((e->rows - 1 - row) * e->row_us + e->strip_us);
    /* with a small one it does catch up: the sync has to be the right one */
    if (e->small) { if (bm.own > 0.0 && e->ready ? (double)beam_sync(&bm, now, 0) < e->from : !beam_go_by(&bm, now, end, e->last)) return; }
    /* at the camera's rate the panel never catches up with the rows, wherever its sync is */
    else if (bm.own > 0.0 && e->slow && e->own) { if ((double)beam_sync(&bm, now, 0) < e->from) return; }
    else if ((bm.own <= 0.0 || e->slow) && !beam_go(&bm, now, end)) return;
    e->sync = beam_next(&bm, now);
    e->pushed = 1;
    finish_picture_rows(e->ctx, e->b, NULL, NULL, (row + 1) * e->lh);
}

/* The 2D unit for pic_job_strips(). What it writes into is always the display's own buffer */
typedef struct { screen_buf_t *b; } pic_c2d_t;
static int pic_c2d_run(void *vctx, int w, int from, int to, int dw, int d0, int d1) {
    return c2d_strip(screen_frame(((pic_c2d_t *)vctx)->b), w, from, to, dw, d0, d1, C2D_WAIT_US);
}

static void *pic_worker_fn(void *arg) {
    pic_worker_t *w = (pic_worker_t *)arg;
    pthread_setname_np(pthread_self(), "oo_pic");
    pin_core(-1);                                           /* any core, whatever the caller was pinned to */
    /* As the analog mod's scaler: ahead of the goggles' ordinary programs, below the radio and decoder threads (5..10).
     * It takes ~10 ms of one core per 16.7 ms picture and sleeps between rows, so it needs no second thread then. */
    first_in_line(4);
    struct sched_param sp;
    int pol = SCHED_OTHER;
    pthread_getschedparam(pthread_self(), &pol, &sp);
    if (pol != SCHED_FIFO) fprintf(stderr, "open_ofdm: picture thread is not real-time, using two\n");
    const int sc_stride = (OFDM_MAX_W + 255) & ~255;        /* sizes that do not stretch in bands go through here */
    uint8_t *sc_y = NULL, *sc_uv = NULL;
    screen_buf_t hid = { 0 };                               /* for pictures that are not shown (panel_first.h) */
    pic_job_t job;
    pic_job_start(&job, pol != SCHED_FIFO);
    memset(&w->po, 0, sizeof w->po);
    w->wide = 1;
    job.over = pic_osd_rows;
    job.over_ctx = &w->po;
    pic_early_t early = { .ctx = w->lctx };
    job.row_done = pic_row_done;
    job.row_ctx = &early;
    ofdm_hide_t hide;
    const int can_hide = ofdm_hide_init(&hide) == 0;
    hide.soft = 1;
    ofdm_conceal_t conceal;
    const int can_conceal = ofdm_conceal_init(&conceal) == 0;
    look_t look = { 0 };
    uint64_t look_of = 0;                                   /* the g_look it was built from */
    pic_c2d_t hw_ctx = { NULL };
    pic_hw_t hw = { .strips = __atomic_load_n(&g_c2d, __ATOMIC_RELAXED), .run = pic_c2d_run, .ctx = &hw_ctx };
    if (hw.strips) {                                        /* (the screen is open by now, so its memory device is) */
        pthread_mutex_lock(&w->lctx->screen_mu);
        if (!w->lctx->screen_ok || c2d_open(screen_ion(), OFDM_MAX_W, OFDM_MAX_H) < 0) hw.strips = 0;
        else hw.y = c2d_source(&hw.uv, &hw.stride);
        pthread_mutex_unlock(&w->lctx->screen_mu);
    }

    pthread_t panel_th;
    pthread_mutex_lock(&G.mu);
    if (!G.keep) {                                             /* else the camera is expected where it was */
        char path[300];
        memset(&G.g, 0, sizeof G.g); memset(&G.pf, 0, sizeof G.pf);
        gl_lock(&G.g, panel_clock_is_open());               /* (panel_fn gave it its own rate) */
        G.held = 0; G.first = 0; G.has_rate = 0;
        rates_read(&G.rates, rates_path(path, sizeof path));
    }
    G.quit = G.plain = G.keep = 0; G.seen = 0;
    __atomic_store_n(&g_sync_request, 0, __ATOMIC_RELAXED);
    pthread_mutex_unlock(&G.mu);
    const int panel_on = pthread_create(&panel_th, NULL, panel_fn, w->lctx) == 0;

    pic_slot_t *s;
    while ((s = ps_claim(&w->ps)) != NULL) {
        const ofdm_mode_t *mode = s->mode;
        const int aspect = __atomic_load_n(&g_aspect, __ATOMIC_RELAXED);
        const int shape = ofdm_mode_wide(mode, w->po.osd.have_status ? w->po.osd.status[11] : 0);
        if (shape >= 0) w->wide = shape;
        int fill = aspect != 1 ? 1 : 0;
        const int bands = !fill || bands_ok(mode);
        if (!bands && !sc_y) {
            sc_y  = (uint8_t *)malloc((size_t)sc_stride * (size_t)OFDM_MAX_H);
            sc_uv = (uint8_t *)malloc((size_t)sc_stride * (size_t)(OFDM_MAX_H / 2));
            if (!sc_y || !sc_uv) { free(sc_y); free(sc_uv); sc_y = sc_uv = NULL; }
        }
        if (!bands && !sc_y) fill = 0;
        ofdm_mode_t shown_mode = *mode;                     /* what is on the panel: mode, or mode stretched to 16:9 */
        if (fill) {
            shown_mode.w = fill = aspect == 2 && !w->wide ? 1440 : 1920;
            shown_mode.h = bands ? band_lines(mode) * mode->rows : 1080;
        }

        int ok = 0;
        uint32_t cpu = 0;
        screen_buf_t *cur = NULL;
        if (ps_wait(s, 0)) {                                /* no screen for a beginning that turns out to be nothing */
            early.on = (fill || bands) && __atomic_load_n(&g_early, __ATOMIC_RELAXED) && !__atomic_load_n(&g_shot, __ATOMIC_RELAXED);
            /* without a signal the noise begins pictures too, over the warning: the first one after it has to be whole */
            const uint64_t last = __atomic_load_n(&w->lctx->last_frame_us, __ATOMIC_ACQUIRE);
            double ppm;
            pthread_mutex_lock(&G.mu);
            if (!G.first) { G.first = now_us(); G.has_rate = rate_get(&G.rates, panel_cycle_us(mode), &ppm); }
            pthread_mutex_unlock(&G.mu);
            early.hidden = early.on && panel_hides();
            if (early.hidden && !hid.y) {                   /* none of the display's: the status page stays as it is */
                hid.stride = 2048;
                hid.y = (uint8_t *)malloc(2048u * 1080u * 3u / 2u);
                hid.uv = hid.y ? hid.y + 2048u * 1080u : NULL;
                early.hidden = hid.y != NULL;
            }
            const int into = fill && bands && !job.have_helper && mode->frame <= 600 &&        /* not at 30 a second: it tears; nor unstretched: the OSD goes on after the row */
                             __atomic_load_n(&g_direct, __ATOMIC_RELAXED);
            early.into = early.hidden && into;
            /* (also while the last picture is held, hold.h: it is not to be broken by the beginnings that the noise makes) */
            early.whole = !early.hidden && (__atomic_load_n(&g_lost, __ATOMIC_RELAXED) || __atomic_load_n(&g_hold_us, __ATOMIC_RELAXED)) &&
                          (now_us() > last + WARN_US || now_us() > __atomic_load_n(&w->lctx->pic_us, __ATOMIC_ACQUIRE) + WARN_US);
            const int direct = !early.whole && !early.hidden && early.on && into;
            cur = direct ? pic_front(w->lctx, shown_mode.w, shown_mode.h) : NULL;
            early.direct = cur != NULL;
            if (early.hidden) cur = &hid;
            if (!cur) cur = pic_screen(w->lctx, shown_mode.w, shown_mode.h);
            w->po.w = shown_mode.w; w->po.h = shown_mode.h;
            w->po.on = __atomic_load_n(&g_show_osd, __ATOMIC_RELAXED);
            w->po.skin = osd_skin_hold(w->po.w, w->po.h, &w->po.osd);
            w->po.cached = fill;                            /* stretched rows with OSD are put together in pic_job_rows() first */
            early.b = cur;
            early.pushed = early.direct;
            early.sync = 0;
            early.need = -1e18;
            early.s = s; early.n_row = early.us_row = early.us_row_max = 0;
            beam_t runs;
            screen_beam(&runs);
            pthread_mutex_lock(&G.mu);
            early.row = G.g.h ? gl_next(&G.g) : 14.6;
            early.panel = gl_runs(&G.g, &runs);
            early.own = runs.own > 0.0 && G.g.req > 0.0;       /* (a new camera: where its pictures begin is not known yet) */
            early.from = gl_not_before(&G.g, (double)s->t_begin);
            early.ready = gl_small_ready(&G.g, &runs);
            pthread_mutex_unlock(&G.mu);
            early.rows = mode->rows;
            early.lh = fill ? band_lines(mode) : 8;
            early.small = !fill && mode->h < BEAM_LINES;
            early.top = early.small ? beam_top(mode->h) : 0;
            early.last = early.small ? beam_last_of(early.panel, mode->h) : beam_last(early.panel);
            early.slow = mode->frame > 600;
            early.row_us = (mode->frame - mode->picture_from) * (mode->band == OFDM_BAND_WIDE ? 40 : 63) / mode->rows + 1;
            job.hide = can_hide && __atomic_load_n(&g_hide, __ATOMIC_RELAXED) ? &hide : NULL;
            hide.graded = graded_now();
            if (!job.hide) hide.units = 0;                  /* turned on again: nothing remembered from before */
            job.conceal = can_conceal && __atomic_load_n(&g_conceal, __ATOMIC_RELAXED) ? &conceal : NULL;
            job.marks = conceal_marks();
            conceal.whole_rows = __atomic_load_n(&g_conceal, __ATOMIC_RELAXED) == 2;
            conceal.odd_rows = __atomic_load_n(&g_hide_odd, __ATOMIC_RELAXED);
            const uint64_t lw = __atomic_load_n(&g_look, __ATOMIC_RELAXED);
            if (lw && lw != look_of) {                      /* between two pictures: a helper has no row of ours now */
                const look_set_t ls = look_unpack(lw);
                look_build(&look, &ls);
                look_of = lw;
            }
            job.look = look.on ? &look : NULL;
            hw_ctx.b = cur;
            job.hw = hw.strips && c2d_ok() && cur && cur != &hid && !early.direct && bands && fill ? &hw : NULL;
            /* the panel reads the last strip from its top, and the unit needs its time: more than a strip's is not allowed for */
            early.strip_us = job.hw ? (int)((double)(mode->rows / hw.strips + 1) * early.lh * (early.panel > 0.0 ? early.panel : 8.986)) + 1000 : 0;
            if (cur && (bands || !fill)) {
                ok = pic_job_run(&job, s, cur->y, cur->uv, cur->stride, fill);
                cpu = __atomic_load_n(&job.cpu_us, __ATOMIC_RELAXED);
            } else if (cur && (ps_wait(s, 0xffff) & PS_DONE)) {
                ofdm_decode_frame_nv12(mode, s->cells, s->n_cells, sc_y, sc_uv, sc_stride);
                if (look.on) look_rows(&look, sc_y, sc_uv, sc_stride, mode->w, mode->h);
                nv12_upscale(sc_y, sc_uv, sc_stride, mode->w, mode->h, cur->y, cur->uv, cur->stride, shown_mode.w, 1080);
                ok = 1;
            }
        }
        if (ok) {
            const uint64_t t_end = s->t_done, t_drawn = now_us();
            const int was_early = early.pushed && bands;
            if (!early.hidden && !was_early) {
                beam_t bm;
                const int late = !bands && fill;            /* it goes on the finished picture, and is this one's own */
                if (late) pic_osd_take(&w->po, &s->osd);
                finish_picture(w->lctx, cur, &shown_mode, late ? &w->po : NULL);
                screen_beam(&bm);
                early.sync = beam_next(&bm, now_us());
            } else if (early.direct) {
                __atomic_fetch_add(&w->lctx->shown_frames, 1u, __ATOMIC_RELAXED);
                __atomic_store_n(&w->lctx->last_frame_us, now_us(), __ATOMIC_RELEASE);
                __atomic_store_n(&g_pic_on_panel, 1, __ATOMIC_RELAXED);
            }
#if TG_TUNE_LAYOUT == 2
            if (!early.hidden) avi_rec_picture(cur, shown_mode.w, shown_mode.h);     /* complete, the craft's OSD in it */
#endif
            /* a complete picture (hold.h, SIGNAL LOST): only these, never single rows, say the signal is there */
            if (!early.hidden) __atomic_store_n(&w->lctx->pic_us, now_us(), __ATOMIC_RELEASE);
            const uint64_t t = now_us();
            const uint32_t tail = t > t_end ? (uint32_t)(t - t_end) : 0u;
            pthread_mutex_lock(&w->mu);
            w->n_pic++;
            w->n_early += (uint32_t)was_early;
            w->n_late += was_early && early.sync && (double)t_drawn > (double)early.sync + early.last;
            if (early.sync) { w->n_sync++; w->us_sync += (int64_t)early.sync - (int64_t)t_end; }
            if (early.sync > s->t_came && s->t_begin >= s->t_came && s->t_came) {
                const uint32_t shown = (uint32_t)(early.sync - s->t_came);
                w->n_came++;
                w->us_came += (uint32_t)(s->t_begin - s->t_came);
                w->us_shown += shown;
                if (shown > w->us_shown_max) w->us_shown_max = shown;
            }
            w->n_row += early.n_row; w->us_row += early.us_row;
            if (early.us_row_max > w->us_row_max) w->us_row_max = early.us_row_max;
            w->us_tail += tail;
            w->us_push += (uint32_t)(t - t_drawn);
            w->us_cpu += cpu;
            w->hidden = conceal.hidden;
            w->coloured = conceal.coloured;
            if (tail > w->us_tail_max) w->us_tail_max = tail;
            pthread_mutex_unlock(&w->mu);
            pic_osd_take(&w->po, &s->osd);
            if (early.on && early.need > 0.0 && !early.whole) panel_measure(mode, s->t_begin, early.need, (double)early.row_us / early.lh);
            else if (!early.on) { pthread_mutex_lock(&G.mu); G.plain = 1; pthread_mutex_unlock(&G.mu); }
        } else if (cur && cur != &hid && !(early.on && early.pushed)) {       /* handed over already: the display gives it back */
            if (hw.strips) screen_rows(cur, 0, shown_mode.h);      /* nothing of it may come out of the cache over what the unit writes */
            pthread_mutex_lock(&w->lctx->screen_mu);
            screen_put_back(cur);
            pthread_mutex_unlock(&w->lctx->screen_mu);
        }
        ps_release(&w->ps, !ok);
    }
    if (panel_on) {
        pthread_mutex_lock(&G.mu);
        G.quit = 1;
        pthread_mutex_unlock(&G.mu);
        pthread_join(panel_th, NULL);
    }
    pic_job_stop(&job);
    ofdm_hide_free(&hide);
    ofdm_conceal_free(&conceal);
    free(sc_y);
    free(sc_uv);
    free(hid.y);
    return NULL;
}

/* tail: from the whole picture received to handed to the display, push (OSD and hand-over) included;
 * cpu: decoding and stretching; sync: from the whole picture received to the refresh that shows it (negative: it began
 * before the end); usb2pic, usb2sync: from the USB block (E3T: 0.8 ms of samples, DSP: 1.25 ms of symbols) that a picture
 * begins with to its beginning being found, and to that refresh (mean, longest); row: from a row's cells being there to the
 * row being drawn (mean, longest); early: handed over before the last row; late: of those, with a row written after the panel read it */
static void pic_times(pic_worker_t *w, char *out, size_t n) {
    pthread_mutex_lock(&w->mu);
    const double k = w->n_pic ? 1e-3 / w->n_pic : 0.0;
    snprintf(out, n, "pic/2s=%u tail=%.1f max=%.1f push=%.1f cpu=%.1fms ab=%llu inl=%u", w->n_pic, w->us_tail * k,
             w->us_tail_max * 1e-3, w->us_push * k, w->us_cpu * k, (unsigned long long)w->ps.aborted, w->n_inline);
    w->n_pic = w->n_inline = w->us_tail = w->us_tail_max = w->us_push = w->us_cpu = 0;
    screen_stats_t ss;
    screen_stats(&ss);                       /* flip: from a push to the display letting go of the picture before it */
    size_t at = strlen(out);
    beam_t bm;
    screen_beam(&bm);
    snprintf(out + at, n - at, " sync=%.1fms early=%u late=%u beam=%d/%.0f", w->n_sync ? (double)w->us_sync * 1e-3 / w->n_sync : 0.0,
             w->n_early, w->n_late, bm.steady, bm.period);
    w->n_sync = w->n_early = w->n_late = 0;
    w->us_sync = 0;
    at = strlen(out);
    const double c = w->n_came ? 1e-3 / w->n_came : 0.0;
    snprintf(out + at, n - at, " usb2pic=%.2f usb2sync=%.2f/%.2fms", w->us_came * c, w->us_shown * c, w->us_shown_max * 1e-3);
    w->n_came = w->us_came = w->us_shown = w->us_shown_max = 0;
    at = strlen(out);
    snprintf(out + at, n - at, " row=%.2f/%.2fms", w->n_row ? w->us_row * 1e-3 / w->n_row : 0.0, w->us_row_max * 1e-3);
    w->n_row = w->us_row = w->us_row_max = 0;
    at = strlen(out);
    if (__atomic_load_n(&g_c2d, __ATOMIC_RELAXED)) {           /* ms a strip: mean/longest, strips, failed */
        c2d_stats_t cs;
        c2d_stats(&cs);
        snprintf(out + at, n - at, " c2d=%s:%.2f/%.2fms/%u/%u", c2d_ok() ? "on" : "off", cs.strips ? cs.us_sum * 1e-3 / cs.strips : 0.0,
                 cs.us_max * 1e-3, cs.strips, cs.failed);
        at = strlen(out);
    }
    snprintf(out + at, n - at, " flip=%.1f/%.1f/%.1fms", ss.flip_min * 1e-3, ss.flips ? ss.flip_sum * 1e-3 / ss.flips : 0.0,
             ss.flip_max * 1e-3);
    pthread_mutex_lock(&G.mu);
    at = strlen(out);
    snprintf(out + at, n - at, " panel=%d/%d cam=%+.1fppm/%ds slack=%.1fms held=%u gnd=%d", G.g.set, G.g.sets, gl_ppm(&G.g), G.g.m, G.g.set ? G.g.slack * 1e-3 : 0.0, G.held, __atomic_load_n(&g_ground, __ATOMIC_RELAXED));
    at = strlen(out);
    snprintf(out + at, n - at, " rec=%d ref=%d want=%.2fms", G.rec, G.pf.refused, G.g.req * 1e-3);
    if (G.g.pll_lock) {                                         /* race-ultra: the PLL genlock has the panel's clock */
        at = strlen(out);
        snprintf(out + at, n - at, " pll=%+.1fppm", G.g.pll_clock);
    } else if (panel_clock_is_open()) {                        /* ppm: as it runs, of that learnt; 0: found of no use */
        at = strlen(out);
        snprintf(out + at, n - at, " clock=%+.1f/%+.2fppm/%d", G.g.clock, G.g.learnt, G.g.lock);
    }
    pthread_mutex_unlock(&G.mu);
    pthread_mutex_unlock(&w->mu);
}

static void inline_pic_init(inline_pic_t *inl) {
    memset(inl, 0, sizeof *inl);
    inl->enabled = 1;
    inl->can_hide = ofdm_hide_init(&inl->hide) == 0;
    inl->hide.soft = 1;
    inl->can_conceal = ofdm_conceal_init(&inl->conceal) == 0;
}

static void inline_pic_free(inline_pic_t *inl) {
    if (!inl->enabled) return;
    if (inl->can_hide) ofdm_hide_free(&inl->hide);
    if (inl->can_conceal) ofdm_conceal_free(&inl->conceal);
    inl->enabled = inl->active = 0;
}

static int inline_try_begin(pic_worker_t *w, const ofdm_mode_t *mode, uint64_t t_came) {
    inline_pic_t *inl = &w->inl;
    inl->active = 0;
    if (!inl->enabled || !mode || mode->frame > 600) return 0;
    if (!__atomic_load_n(&g_inline_row, __ATOMIC_RELAXED) || !__atomic_load_n(&g_direct, __ATOMIC_RELAXED) ||
        !__atomic_load_n(&g_early, __ATOMIC_RELAXED) || __atomic_load_n(&g_c2d, __ATOMIC_RELAXED) ||
        __atomic_load_n(&g_shot, __ATOMIC_RELAXED)) return 0;
#if TG_TUNE_LAYOUT == 2
    if (__atomic_load_n(&g_avi, __ATOMIC_RELAXED)) return 0;
#endif
    const int aspect = __atomic_load_n(&g_aspect, __ATOMIC_RELAXED);
    if (aspect == 1 || !bands_ok(mode)) return 0;
    {   /* a picture look other than "as it comes" is drawn by pic_job_run() only: the async path then */
        static uint64_t look_was = 0;
        static int look_on = 0;
        const uint64_t lw = __atomic_load_n(&g_look, __ATOMIC_RELAXED);
        if (lw != look_was) {
            static look_t t;
            const look_set_t ls = look_unpack(lw);
            look_build(&t, &ls);
            look_on = lw && t.on;
            look_was = lw;
        }
        if (look_on) return 0;
    }
    if (s2_radio_depth() >= 16u) return 0;
    if (panel_hides()) return 0;
    const uint64_t now = now_us();
    const uint64_t last = __atomic_load_n(&w->lctx->last_frame_us, __ATOMIC_ACQUIRE);
    const int whole = (__atomic_load_n(&g_lost, __ATOMIC_RELAXED) || __atomic_load_n(&g_hold_us, __ATOMIC_RELAXED)) &&
                      (now > last + WARN_US || now > __atomic_load_n(&w->lctx->pic_us, __ATOMIC_ACQUIRE) + WARN_US);
    if (whole || !ps_idle(&w->ps)) return 0;
    const int shape = ofdm_mode_wide(mode, w->po.osd.have_status ? w->po.osd.status[11] : 0);
    if (shape >= 0) w->wide = shape;
    const int sw = aspect == 2 && !w->wide ? 1440 : 1920;
    const int lh = band_lines(mode);
    const int sh = lh * mode->rows;
    screen_buf_t *cur = pic_front(w->lctx, sw, sh);
    if (!cur) return 0;
    double ppm;
    pthread_mutex_lock(&G.mu);
    if (!G.first) { G.first = now; G.has_rate = rate_get(&G.rates, panel_cycle_us(mode), &ppm); }
    inl->row_panel = G.g.h ? gl_next(&G.g) : 14.6;
    pthread_mutex_unlock(&G.mu);
    nv12_upscale_prepare(mode->w, sw);
    inl->use_hide = inl->can_hide && __atomic_load_n(&g_hide, __ATOMIC_RELAXED);
    if (inl->use_hide) { inl->hide.graded = 0; inl->hide.hurry = 0; ofdm_hide_mode(&inl->hide, mode); }
    else inl->hide.units = 0;
    const int conc = __atomic_load_n(&g_conceal, __ATOMIC_RELAXED);
    inl->use_conceal = inl->can_conceal && conc;
    if (inl->use_conceal) {
        inl->conceal.whole_rows = conc == 2;
        inl->conceal.odd_rows = __atomic_load_n(&g_hide_odd, __ATOMIC_RELAXED);
        ofdm_conceal_begin(&inl->conceal, mode, conceal_marks(), now);
    }
    inl->mode = mode;
    inl->cur = cur;
    inl->lh = lh;
    inl->shown_w = sw;
    inl->shown_h = sh;
    inl->po_on = __atomic_load_n(&g_show_osd, __ATOMIC_RELAXED);
    w->po.skin = osd_skin_hold(sw, sh, &w->po.osd);             /* the look of the OSD, as the async path holds it */
    inl->row_us = (mode->frame - mode->picture_from) * (mode->band == OFDM_BAND_WIDE ? 40 : 63) / mode->rows + 1;
    inl->t_begin = now;
    inl->t_came = t_came;
    inl->need = -1e18;
    inl->t_row0 = 0;
    inl->expected_row = 0;
    inl->n_row = inl->us_row = inl->us_row_max = inl->cpu_us = 0u;
    inl->active = 1;
    return 1;
}

static void inline_decode_row(pic_worker_t *w, int row, const uint8_t *cells, size_t n, const ofdm_mode_t *mode) {
    inline_pic_t *inl = &w->inl;
    if (!inl->active || mode != inl->mode || row != inl->expected_row || row < 0 || row >= mode->rows) return;
    uint8_t by[BAND_STRIDE * 8] __attribute__((aligned(64)));
    uint8_t buv[BAND_STRIDE * 4] __attribute__((aligned(64)));
    const uint64_t t_r0 = now_us();
    const uint64_t c0 = ps_clock_us(CLOCK_THREAD_CPUTIME_ID);
    ofdm_decode_row_nv12_hide(mode, cells, n, row, 0, by, buv, BAND_STRIDE, inl->use_hide ? &inl->hide : NULL);
    if (inl->use_conceal) ofdm_conceal_row(&inl->conceal, cells, n, row, by, buv, BAND_STRIDE);
    uint8_t *dy = inl->cur->y + (size_t)(row * inl->lh) * (size_t)inl->cur->stride;
    uint8_t *duv = inl->cur->uv + (size_t)(row * inl->lh / 2) * (size_t)inl->cur->stride;
    if (inl->po_on && inl->lh <= 16 && w->po.skin && osd_draw_rows(NULL, 0, inl->shown_w, inl->shown_h, &w->po.osd, w->po.skin, row * inl->lh, inl->lh, 1)) {
        uint8_t oy[1920 * 16] __attribute__((aligned(64)));
        nv12_upscale_planes(by, BAND_STRIDE, mode->w, 8, oy, 1920, inl->shown_w, inl->lh, NULL, NULL);
        osd_draw_rows(oy, 1920, inl->shown_w, inl->shown_h, &w->po.osd, w->po.skin, row * inl->lh, inl->lh, 1);
        for (int i = 0; i < inl->lh; i++)
            memcpy(dy + (size_t)i * (size_t)inl->cur->stride, oy + (size_t)i * 1920u, (size_t)inl->shown_w);
        nv12_upscale_planes(NULL, BAND_STRIDE, mode->w, 8, NULL, inl->cur->stride, inl->shown_w, inl->lh, buv, duv);
    } else {
        nv12_upscale(by, buv, BAND_STRIDE, mode->w, 8, dy, duv, inl->cur->stride, inl->shown_w, inl->lh);
    }
    if (!screen_is_away()) screen_rows(inl->cur, row * inl->lh, (row + 1) * inl->lh);
    const uint64_t t_now = now_us();
    inl->cpu_us += (uint32_t)(ps_clock_us(CLOCK_THREAD_CPUTIME_ID) - c0);
    const uint32_t rus = t_now > t_r0 ? (uint32_t)(t_now - t_r0) : 0u;
    inl->n_row++; inl->us_row += rus;
    if (rus > inl->us_row_max) inl->us_row_max = rus;
    __atomic_store_n(&w->lctx->last_frame_us, t_now, __ATOMIC_RELEASE);
    const double need = gl_row_direct(row, inl->lh, inl->row_panel, (double)t_now);
    if (need > inl->need) inl->need = need;
    if (row == 0) inl->t_row0 = t_now;
    inl->expected_row = row + 1;
}

/* both on the decoder's thread: the cells are only valid during the call */
static void on_live_row(void *vctx, int row, const uint8_t *cells, size_t n, const ofdm_mode_t *mode) {
    pic_worker_t *w = (pic_worker_t *)vctx;
    if (row < 0) {
        w->turn++;
        const uint64_t came = g_rx->row_came(w->lctx->fe);
        if (!inline_try_begin(w, mode, came)) ps_begin(&w->ps, mode, came);
        return;
    }
    if (w->inl.active) inline_decode_row(w, row, cells, n, mode);
    else ps_row(&w->ps, row, cells, n, mode);
    if (mode->unit.luma == 22 && (unsigned)row % 8u == w->turn % 8u) {     /* after the row is on its way; 0.1 ms a picture */
        __atomic_fetch_add(&w->odd, ofdm_row_odd(mode, cells, n), __ATOMIC_RELAXED);
        __atomic_fetch_add(&w->looked, 2u * (unsigned)mode->units, __ATOMIC_RELAXED);
    }
}

/* The end of both engines' log lines: link_stats.h's, then " odd=" the blocks coded impossibly (ofdm_row_odd) */
static void link_line(pic_worker_t *w, const link_evm_t *now, link_evm_t *was, char *out, size_t size) {
    ls_line(now, was, out, size);
    const uint32_t n = __atomic_exchange_n(&w->looked, 0, __ATOMIC_RELAXED), odd = __atomic_exchange_n(&w->odd, 0, __ATOMIC_RELAXED);
    const size_t at = strlen(out);
    if (n) snprintf(out + at, size - at, " odd=%.2f%%", 100.0 * odd / n);
    else snprintf(out + at, size - at, " odd=-");
    if (!__atomic_load_n(&g_conceal, __ATOMIC_RELAXED)) return;
    pthread_mutex_lock(&w->mu);
    const uint32_t hid = w->hidden - w->hid_was, col = w->coloured - w->col_was;
    w->hid_was = w->hidden; w->col_was = w->coloured;
    pthread_mutex_unlock(&w->mu);
    snprintf(out + strlen(out), size - strlen(out), " hid=%u/%u", hid, col);      /* blocks replaced: luma / colour */
}

static void on_live_frame(void *vctx, const uint8_t *cells, size_t n_cells, const ofdm_mode_t *mode) {
    pic_worker_t *w = (pic_worker_t *)vctx;
    if (!mode) return;
    const ofdm_osd_t *osd = g_rx->osd(w->lctx->fe);
    if (w->inl.active) {
        inline_pic_t *inl = &w->inl;
        const uint64_t t_end = now_us();
        if (mode == inl->mode) {
            const size_t rc = ofdm_mode_row_cells(mode);
            for (int r = inl->expected_row; r < mode->rows; r++) {
                const size_t at = (size_t)r * rc;
                const size_t left = at < n_cells ? n_cells - at : 0u;
                inline_decode_row(w, r, cells + at, left < rc ? left : rc, mode);
            }
            const uint64_t t = now_us();
            const uint32_t tail = t > t_end ? (uint32_t)(t - t_end) : 0u;
            __atomic_fetch_add(&w->lctx->shown_frames, 1u, __ATOMIC_RELAXED);
            __atomic_store_n(&w->lctx->last_frame_us, t, __ATOMIC_RELEASE);
            __atomic_store_n(&g_pic_on_panel, 1, __ATOMIC_RELAXED);
            __atomic_store_n(&w->lctx->pic_us, t, __ATOMIC_RELEASE);
            /* Bug #3: the sync that shows it (first one at or after what its rows need) and tears (a sync while rows were
             * still being written: the beam passed a row before it was there) */
            beam_t bm;
            screen_beam(&bm);
            uint64_t s_show = 0;
            int torn = 0;
            if (bm.steady >= BEAM_STEADY && bm.period > 0.0 && inl->need > 0.0 && inl->t_row0) {
                const double k = ceil((inl->need - bm.at) / bm.period);
                s_show = (uint64_t)(bm.at + k * bm.period);
                torn = (double)s_show - bm.period > (double)inl->t_row0;
            }
            pthread_mutex_lock(&w->mu);
            w->n_pic++;
            w->n_inline++;
            w->n_early++;
            w->n_late += (uint32_t)torn;
            if (s_show) {
                w->n_sync++; w->us_sync += (int64_t)s_show - (int64_t)t_end;
                if (s_show > inl->t_came && inl->t_came && inl->t_begin >= inl->t_came) {
                    const uint32_t shown = (uint32_t)(s_show - inl->t_came);
                    w->n_came++;
                    w->us_came += (uint32_t)(inl->t_begin - inl->t_came);
                    w->us_shown += shown;
                    if (shown > w->us_shown_max) w->us_shown_max = shown;
                }
            }
            w->n_row += inl->n_row; w->us_row += inl->us_row;
            if (inl->us_row_max > w->us_row_max) w->us_row_max = inl->us_row_max;
            w->us_tail += tail;
            if (tail > w->us_tail_max) w->us_tail_max = tail;
            w->us_cpu += inl->cpu_us;
            w->hidden = inl->conceal.hidden;
            w->coloured = inl->conceal.coloured;
            pthread_mutex_unlock(&w->mu);
            if (w->po.skin) pic_osd_take(&w->po, osd); else w->po.osd = *osd;   /* osd_prepare: switch sign, osd.conf hiding */
            if (inl->need > 0.0) panel_measure(mode, inl->t_begin, inl->need, (double)inl->row_us / inl->lh);
        }
        inl->active = 0;
    } else {
        ps_end(&w->ps, cells, n_cells, mode, osd);
    }
    cells_rec_picture(cells, n_cells, mode, osd);
}

/* ---- Replay ---- */
typedef struct {
    const char *ppm_path;
    int ppm_written;
    int save_at;
    int bench_nv12;
    int do_qa;
    int do_video0;
    int screen_ok;
    int screen_w, screen_h;
    ofdm_nv12_qa_t qa;
    uint64_t frames;
    uint64_t idct_us;
    uint8_t *rgbx;
    uint8_t *nv12_y;
    uint8_t *nv12_uv;
    int nv12_stride;
} replay_ctx_t;

static void on_replay_frame(void *vctx, const uint8_t *cells, size_t n_cells, const ofdm_mode_t *mode) {
    replay_ctx_t *ctx = (replay_ctx_t *)vctx;
    const uint64_t fidx = ctx->frames++;
    if ((ctx->bench_nv12 || ctx->do_qa || ctx->do_video0) && mode) {
        if (ctx->do_video0) {
            if (!ctx->screen_ok) {
                if (screen_open(mode->w, mode->h, screen_wait_cb) == 0) {
                    ctx->screen_ok = 1;
                    ctx->screen_w = mode->w;
                    ctx->screen_h = mode->h;
                }
            } else if (ctx->screen_w != mode->w || ctx->screen_h != mode->h) {
                if (screen_resize(mode->w, mode->h) == 0) {
                    ctx->screen_w = mode->w;
                    ctx->screen_h = mode->h;
                }
            }
        }
        screen_buf_t *sb = (ctx->do_video0 && ctx->screen_ok) ? screen_get() : NULL;
        if (sb) {
            const uint64_t t0 = now_us();
            ofdm_decode_frame_nv12(mode, cells, n_cells, sb->y, sb->uv, sb->stride);
            ctx->idct_us += now_us() - t0;
            if (ctx->do_qa) {
                ofdm_nv12_qa_push(&ctx->qa, sb->y, sb->uv, (uint32_t)mode->w, (uint32_t)mode->h, (uint32_t)sb->stride);
            }
            screen_push(sb);
        } else {
            if (!ctx->nv12_y) {
                ctx->nv12_stride = (OFDM_MAX_W + 255) & ~255;
                ctx->nv12_y = (uint8_t *)malloc((size_t)ctx->nv12_stride * (size_t)OFDM_MAX_H);
                ctx->nv12_uv = (uint8_t *)malloc((size_t)ctx->nv12_stride * (size_t)(OFDM_MAX_H / 2));
            }
            if (ctx->nv12_y && ctx->nv12_uv) {
                const uint64_t t0 = now_us();
                ofdm_decode_frame_nv12(mode, cells, n_cells, ctx->nv12_y, ctx->nv12_uv, ctx->nv12_stride);
                ctx->idct_us += now_us() - t0;
                if (ctx->do_qa) {
                    ofdm_nv12_qa_push(&ctx->qa, ctx->nv12_y, ctx->nv12_uv,
                                      (uint32_t)mode->w, (uint32_t)mode->h, (uint32_t)ctx->nv12_stride);
                }
            }
        }
    }
    if (ctx->ppm_path && !ctx->ppm_written && (int)fidx >= ctx->save_at && mode) {
        if (!ctx->rgbx) ctx->rgbx = (uint8_t *)malloc((size_t)OFDM_MAX_W * (size_t)OFDM_MAX_H * 4u);
        if (!ctx->rgbx) return;
        ofdm_decode_frame_rgbx(mode, cells, n_cells, ctx->rgbx);
        FILE *f = fopen(ctx->ppm_path, "wb");
        if (f) {
            uint8_t row[OFDM_MAX_W * 3u];
            fprintf(f, "P6\n%d %d\n255\n", mode->w, mode->h);
            for (int y = 0; y < mode->h; y++) {
                const uint8_t *src = ctx->rgbx + (size_t)y * (size_t)mode->w * 4u;
                for (int x = 0; x < mode->w; x++) {
                    row[3 * x]     = src[4 * x];
                    row[3 * x + 1] = src[4 * x + 1];
                    row[3 * x + 2] = src[4 * x + 2];
                }
                fwrite(row, 1, (size_t)mode->w * 3u, f);
            }
            fclose(f);
            ctx->ppm_written = 1;
        }
    }
}

/* ---- Band Scanner & Auto-Band Detector: cyclic-prefix correlation ---- */
static double cp_corr_score(const int16_t *iq, size_t pairs, double fs_mhz, int msps) {
    /* Delay = round(1024 * fs_mhz / msps): e.g. 1234 for 17 MS/s @ 20.48, 1165 for 27 MS/s @ 30.72 */
    size_t delay = (size_t)((1024.0 * fs_mhz) / (double)msps + 0.5);
    if (pairs <= delay + 2048u) return 0.0;
    double step = 3.0 * 64.0 * (double)msps / (1056.0 * fs_mhz);
    double re[64] = {0}, im[64] = {0}, pw[64] = {0}, sc[64] = {0};
    double ph = 0.0;
    for (size_t i = 0; i + delay < pairs; i += 3) {
        int b = (int)ph;
        double xr = iq[2 * i], xi = iq[2 * i + 1];
        double ur = iq[2 * (i + delay)], ui = iq[2 * (i + delay) + 1];
        re[b] += xr * ur + xi * ui;
        im[b] += xr * ui - xi * ur;
        pw[b] += xr * xr + xi * xi + ur * ur + ui * ui;
        ph += step;
        if (ph >= 64.0) ph -= 64.0;
    }
    for (int b = 0; b < 64; b++) if (pw[b] > 0.0) sc[b] = 2.0 * hypot(re[b], im[b]) / pw[b];
    for (int i = 1; i < 64; i++) {
        double v = sc[i]; int j = i - 1;
        while (j >= 0 && sc[j] > v) { sc[j + 1] = sc[j]; j--; }
        sc[j + 1] = v;
    }
    return sc[63] - sc[32];
}

static void print_qa_summary(ofdm_nv12_qa_t *qa) {
    ofdm_nv12_qa_summary_t qs;
    ofdm_nv12_qa_finish(qa, &qs);
    if (qs.best_idx >= 0) {
        fprintf(stderr, "[video-qa] best=frame#%d score=%+.3f y_std=%.1f spat_r=%.3f uv_jit=%.2f\n",
                qs.best_idx, qs.best_score, qs.best_ys, qs.best_sr, qs.best_uv);
    }
    if (qs.worst_idx >= 0) {
        fprintf(stderr, "[video-qa] worst=frame#%d score=%+.3f y_std=%.1f spat_r=%.3f uv_jit=%.2f\n",
                qs.worst_idx, qs.worst_score, qs.worst_ys, qs.worst_sr, qs.worst_uv);
    }
    fprintf(stderr,
            "[video-qa] frames=%d splash=%d y_std=%.2f spat_r=%.3f uv_jit=%.2f "
            "inter_med=%.2f inter_mean=%.2f bad_vis=%d frozen=%d\n",
            qs.frames, qs.splash, qs.y_std, qs.spat_r, qs.uv_jit,
            qs.inter_med, qs.inter_mean, qs.bad_vis, qs.frozen);
}

static int run_replay(const char *path, uint32_t in_hz, int band_sel, double offset_hz,
                      const char *ppm_path, const char *best_ppm, const char *worst_ppm,
                      int save_at, int bench_nv12, int do_qa, int do_video0) {
    const int is_stdin = (strcmp(path, "-") == 0);
    FILE *f = is_stdin ? stdin : fopen(path, "rb");
    if (!f) { fprintf(stderr, "open_ofdm: cannot open %s: %s\n", path, strerror(errno)); return 1; }
    replay_ctx_t rctx;
    memset(&rctx, 0, sizeof rctx);
    rctx.ppm_path   = ppm_path;
    rctx.save_at    = save_at;
    rctx.bench_nv12 = bench_nv12;
    rctx.do_qa      = do_qa;
    rctx.do_video0  = do_video0;
    ofdm_nv12_qa_init(&rctx.qa, 0);
    ofdm_nv12_qa_set_save_paths(&rctx.qa, best_ppm, worst_ppm);

    uint32_t magic = 0;
    if (is_stdin || (fread(&magic, sizeof magic, 1, f) == 1 && (uint16_t)(magic & 0xffffu) == S2_OFDM_SYM_PKT_MAGIC)) {
        /* Phase C Sparrow2 demodulated symbol stream (.s2sym: 480 B/sym `struct s2_ofdm_sym_pkt`) */
        if (!is_stdin) rewind(f);
        ofdm_band_t band = (band_sel >= 0) ? (ofdm_band_t)band_sel : OFDM_BAND_WIDE;
        const uint32_t rate = (band == OFDM_BAND_NARROW) ? 17000000u : RADIO_RATE_OFDM27;
        ofdm_frontend_t *fe = ofdm_dsp_create(band);
        if (!fe) { ofdm_nv12_qa_free(&rctx.qa); if (!is_stdin) fclose(f); return 1; }
        const char *up = getenv("OFDM_DSP_UPSTREAM");                  /* a recording of "DSP 4 antennas (upstream)" */
        ofdm_dsp_set_upstream(fe, up && up[0] == '1');
        struct s2_ofdm_sym_pkt pkts[32];
        uint64_t syms = 0u;
        const uint64_t t0 = now_us();
        for (;;) {
            size_t got = fread(pkts, sizeof pkts[0], 32u, f);
            if (got == 0u) break;
            for (size_t i = 0; i < got; i++) {
                if (pkts[i].magic != S2_OFDM_SYM_PKT_MAGIC) continue;
                ofdm_dsp_push(fe, pkts[i].sym_idx, pkts[i].ph, pkts[i].flags,
                              pkts[i].inner_q15, pkts[i].evm_q15, pkts[i].band_pwr,
                              pkts[i].dl_iq, pkts[i].nib, on_replay_frame, &rctx);
                syms++;
            }
        }
        const double secs = (double)(now_us() - t0) / 1e6;
        const double sig = (double)syms * 1056.0 / (double)rate;
        ofdm_status_t st;
        ofdm_dsp_status(fe, &st);
        const ofdm_osd_t *osd = ofdm_dsp_osd(fe);
        fprintf(stderr, "open_ofdm replay (s2sym): %llu syms (%.2f s) in %.3f s (%.1f%% RT, idct=%.2fs -> %.1f fps)\n",
                (unsigned long long)syms, sig, secs, 100.0 * secs / (sig + 1e-9),
                (double)rctx.idct_us / 1e6, (double)st.frames / (secs + 1e-9));
        fprintf(stderr, "open_ofdm replay (s2sym): frames=%llu dropped=%llu locked=%d mode=%s evm=%.2fdB osd_pkts=%llu osd_bad=%llu status=0x%02x\n",
                (unsigned long long)st.frames, (unsigned long long)st.dropped, st.locked,
                st.mode ? st.mode->name : "?", st.evm_db,
                (unsigned long long)osd->packets, (unsigned long long)osd->bad,
                osd->have_status ? osd->status[0] : 0u);
        if (do_qa) print_qa_summary(&rctx.qa);
        if (rctx.screen_ok) screen_close();
        ofdm_nv12_qa_free(&rctx.qa);
        free(rctx.rgbx); free(rctx.nv12_y); free(rctx.nv12_uv); ofdm_dsp_destroy(fe);
        if (!is_stdin) fclose(f);
        return st.frames > 0 ? 0 : 2;
    }
    rewind(f);
    if (fread(&magic, sizeof magic, 1, f) == 1 && magic == IQP_MAGIC) {
        /* the radio's frames as OFDM_DUMP wrote them: the live path, frame by frame (resampler with each frame's
         * shift, the equalizer on its own thread), timed against the samples' own time */
        struct iqp_frame_hdr first_h;
        rewind(f);
        uint32_t rate = RADIO_RATE_OFDM20;
        if (fread(&first_h, sizeof first_h, 1, f) == 1) {
            const uint8_t ff = first_h.fmt & IQP_FMT_MASK;
            const int pair = ff == IQP_FMT_PAIR55;
            if (pair && band_sel < 0) band_sel = OFDM_BAND_WIDE;
            if (pair) rate = RADIO_RATE_OFDM27;
            else if (ff == IQP_FMT_IQ44_30M || ff == IQP_FMT_IQ88_30M) rate = RADIO_RATE_OFDM30;
            else if (ff == IQP_FMT_IQ44_27M || ff == IQP_FMT_IQ66_27M || ff == IQP_FMT_IQ88_27M) rate = RADIO_RATE_OFDM27;
        }
        rewind(f);
        ofdm_band_t band = (band_sel >= 0) ? (ofdm_band_t)band_sel : OFDM_BAND_WIDE;
        if (band_sel < 0) {
            const size_t cap = 65536u;
            int16_t *iq = (int16_t *)malloc(cap * 2u * sizeof *iq);
            uint8_t *tmp = (uint8_t *)malloc(RADIO_FRAME_MAX);
            struct iqp_frame_hdr h;
            size_t got = 0, plen;
            while (iq && tmp && got < cap && fread(&h, sizeof h, 1, f) == 1 && h.magic == IQP_MAGIC &&
                   (plen = iqp_payload_bytes(h.fmt, h.n)) <= RADIO_FRAME_MAX - sizeof h &&
                   fread(tmp, 1, plen, f) == plen) {
                const uint8_t fmt = h.fmt & IQP_FMT_MASK;
                size_t take = (got + h.n <= cap) ? h.n : (cap - got);
                if (fmt == IQP_FMT_IQ66_27M && take < h.n) take &= ~1u;
                if (take > 0) {
                    if (IQP_IS_IQ88(fmt))             ofdm_unpack_iq88(tmp, take, h.shift, iq + 2u * got);
                    else if (fmt == IQP_FMT_IQ66_27M) ofdm_unpack_iq66(tmp, take, h.shift, iq + 2u * got);
                    else                              ofdm_unpack_iq44(tmp, take, h.shift, iq + 2u * got);
                    got += take;
                }
            }
            if (iq && got > 4096u) {
                double cp17 = cp_corr_score(iq, got, (double)rate / 1e6, 17);
                double cp27 = cp_corr_score(iq, got, (double)rate / 1e6, 27);
                band = (cp27 >= cp17) ? OFDM_BAND_WIDE : OFDM_BAND_NARROW;
                fprintf(stderr, "open_ofdm replay: auto-band -> %s (cp17=%.2f cp27=%.2f)\n",
                        ofdm_band_name(band), cp17, cp27);
            }
            free(iq); free(tmp);
            rewind(f);
        }
        ofdm_frontend_t *fe = ofdm_frontend_create(in_hz, offset_hz, 8, band);
        ofdm_resampler_t rs;
        if (!fe || ofdm_resampler_init(&rs, rate, offset_hz, band) < 0 || ofdm_frontend_start_thread(fe) < 0) {
            if (fe) ofdm_frontend_destroy(fe);
            fclose(f);
            return 1;
        }
        pin_core(1);
        radio_frame_t *fr = (radio_frame_t *)malloc(sizeof *fr);
        ofdm_cf_t *y = (ofdm_cf_t *)malloc(ofdm_resampler_capacity(&rs, RADIO_FRAME_MAX) * sizeof *y);
#if defined(__aarch64__)
        static ofdm_pair_rs_t prs[1];
        static ofdm_cf16_t prs_a[RADIO_FRAME_MAX / 2u], prs_b[RADIO_FRAME_MAX / 2u];
        ofdm_pair_rs_init(prs);
#endif
        uint64_t pairs = 0, frames = 0, lock_at = 0, rs_us = 0, fe_us = 0;
        const uint64_t t0 = now_us();
        size_t plen;
        while (fr && y && fread(&fr->u.h, sizeof fr->u.h, 1, f) == 1 && fr->u.h.magic == IQP_MAGIC &&
               (plen = iqp_payload_bytes(fr->u.h.fmt, fr->u.h.n)) <= RADIO_FRAME_MAX - sizeof fr->u.h &&
               fread(fr->u.bytes + sizeof fr->u.h, 1, plen, f) == plen) {
            const uint8_t fmt = fr->u.h.fmt & IQP_FMT_MASK;
            uint64_t ta = now_us(), tb;
#if defined(__aarch64__)
            if (fmt == IQP_FMT_PAIR55) {
                struct iqp_pair_prelude w;
                memcpy(&w, fr->u.bytes + sizeof fr->u.h, sizeof w);
                const size_t n = ofdm_pair_resample(prs, fr->u.bytes + sizeof fr->u.h + sizeof w, fr->u.h.n, prs_a, prs_b);
                tb = now_us();
                if (ofdm_frontend_push_pair(fe, &w, prs_a, prs_b, n, on_replay_frame, &rctx) != 0) break;
            } else
#endif
            if (rs.up == 1 && rs.down == 1 && rs.cycles_per_sample == 0.0) {
                if (IQP_IS_IQ88(fmt))
                    ofdm_frontend_push_iq88_direct(fe, &rs, fr->u.bytes + sizeof fr->u.h, fr->u.h.n, fr->u.h.shift, on_replay_frame, &rctx);
                else if (fmt == IQP_FMT_IQ66_27M)
                    ofdm_frontend_push_iq66_direct(fe, &rs, fr->u.bytes + sizeof fr->u.h, fr->u.h.n, fr->u.h.shift, on_replay_frame, &rctx);
                else
                    ofdm_frontend_push_iq44_direct(fe, &rs, fr->u.bytes + sizeof fr->u.h, fr->u.h.n, fr->u.h.shift, on_replay_frame, &rctx);
                tb = ta;
            } else {
                size_t n = IQP_IS_IQ88(fmt)
                         ? ofdm_resampler_process_iq88(&rs, fr->u.bytes + sizeof fr->u.h, fr->u.h.n, fr->u.h.shift, y)
                         : (fmt == IQP_FMT_IQ66_27M)
                         ? ofdm_resampler_process_iq66(&rs, fr->u.bytes + sizeof fr->u.h, fr->u.h.n, fr->u.h.shift, y)
                         : ofdm_resampler_process_iq44(&rs, fr->u.bytes + sizeof fr->u.h, fr->u.h.n, fr->u.h.shift, y);
                tb = now_us();
                ofdm_frontend_push_resampled(fe, y, n, on_replay_frame, &rctx);
            }
            uint64_t tc = now_us();
            rs_us += tb - ta;
            fe_us += tc - tb;
            pairs += fmt == IQP_FMT_PAIR55 ? fr->u.h.n * 225u / 256u : fr->u.h.n;
            if (!lock_at && (++frames & 63) == 0) {
                ofdm_status_t s1;
                ofdm_frontend_status(fe, &s1);
                if (s1.locked) lock_at = pairs;
            }
        }
        uint64_t td0 = now_us();
        ofdm_frontend_drain(fe);
        fe_us += now_us() - td0;
        const double secs = (double)(now_us() - t0) / 1e6, sig = (double)pairs / (double)rate;
        free(fr); free(y);
        ofdm_resampler_free(&rs);
        ofdm_status_t st;
        ofdm_frontend_status(fe, &st);
        fprintf(stderr, "open_ofdm replay: %.2f s of radio frames in %.2f s (%.0f %% of real time; rs=%.2fs fe=%.2fs track=%.2fs rot=%.2fs eq=%.2fs wait=%.2fs idct=%.2fs -> %.1f fps), locked after %.0f ms\n",
                sig, secs, 100.0 * secs / (sig + 1e-9), (double)rs_us / 1e6, (double)fe_us / 1e6,
                (double)st.track_us / 1e6, (double)st.rot_us / 1e6, (double)st.eq_us / 1e6, (double)st.wait_us / 1e6,
                (double)rctx.idct_us / 1e6, (double)st.frames / (secs + 1e-9),
                lock_at ? 1e3 * (double)lock_at / (double)rate : -1.0);
        const ofdm_osd_t *osd = ofdm_frontend_osd(fe);
        fprintf(stderr, "open_ofdm replay: frames=%llu dropped=%llu locked=%d mode=%s evm=%.1fdB cp=%.2f hr=%.2f pil=%.2f osd_pkts=%llu status=0x%02x\n",
                (unsigned long long)st.frames, (unsigned long long)st.dropped, st.locked,
                st.mode ? st.mode->name : "?", st.evm_db, st.acq_cp, st.acq_hole, st.acq_pil,
                (unsigned long long)osd->packets, osd->have_status ? osd->status[0] : 0u);
        if (do_qa) print_qa_summary(&rctx.qa);
        if (rctx.screen_ok) screen_close();
        ofdm_nv12_qa_free(&rctx.qa);
        free(rctx.rgbx); free(rctx.nv12_y); free(rctx.nv12_uv); ofdm_frontend_destroy(fe); fclose(f);
        return st.frames > 0 ? 0 : 2;
    }
    rewind(f);
    ofdm_band_t band = (band_sel >= 0) ? (ofdm_band_t)band_sel : OFDM_BAND_WIDE;
    ofdm_frontend_t *fe = ofdm_frontend_create(in_hz, offset_hz, 8, band);
    if (!fe) { ofdm_nv12_qa_free(&rctx.qa); fclose(f); return 1; }
    int16_t *buf = (int16_t *)malloc(65536u * 2u * sizeof(int16_t));
    if (!buf) { ofdm_frontend_destroy(fe); ofdm_nv12_qa_free(&rctx.qa); fclose(f); return 1; }
    for (;;) {
        size_t got = fread(buf, 2u * sizeof(int16_t), 65536u, f);
        if (got == 0) break;
        ofdm_frontend_push(fe, buf, got, on_replay_frame, &rctx);
    }
    ofdm_status_t st;
    ofdm_frontend_status(fe, &st);
    fprintf(stderr, "open_ofdm replay: frames=%llu dropped=%llu locked=%d mode=%s evm=%.1fdB\n",
            (unsigned long long)st.frames, (unsigned long long)st.dropped, st.locked,
            st.mode ? st.mode->name : "?", st.evm_db);
    if (do_qa) print_qa_summary(&rctx.qa);
    if (rctx.screen_ok) screen_close();
    ofdm_nv12_qa_free(&rctx.qa);
    free(buf); free(rctx.rgbx); free(rctx.nv12_y); free(rctx.nv12_uv); ofdm_frontend_destroy(fe); fclose(f);
    return st.frames > 0 ? 0 : 2;
}

static int run_scan(int gain_db, const char *hook_path, const char *out_path) {
    int loaded_here = 0;
    if (!radio_hooked()) {
        if (radio_load(hook_path, &g_stop) < 0) { radio_stock(1); return 1; }
        loaded_here = 1;
        if (radio_park(8000, &g_stop) < 0) { radio_stock(1); return 1; }
    }
    if (radio_open() < 0) { if (loaded_here) radio_stock(1); return 1; }
    radio_gain(gain_db);

    const size_t cap = 65536u;
    int16_t *iq = (int16_t *)malloc(cap * 2u * sizeof(int16_t));
    if (!iq) { radio_close(); if (loaded_here) radio_stock(1); return 1; }

    char tmp[300];
    snprintf(tmp, sizeof tmp, "%s.tmp", out_path);
    FILE *f = fopen(tmp, "w");

    for (int i = 0; i < OFDM_NUM_CH && !g_stop; i++) {
        if (radio_tune(OFDM_CH[i].freq_mhz) < 0) continue;
        if (radio_start(RADIO_ALL, RADIO_FLAGS_OFDM20) < 0) continue;

        size_t got = 0;
        uint32_t peak_sum = 0, peak_n = 0;
        uint64_t t_start = now_us(), t_first = 0;
        while (!g_stop && got < cap) {
            uint64_t now = now_us();
            if (t_first == 0 && now - t_start > 1500000u) break;
            if (t_first != 0 && now - t_first > 250000u) break;
            radio_frame_t *fr = radio_next(200);
            if (!fr) continue;
            if (t_first == 0) t_first = now_us();
            uint16_t n = fr->u.h.n;
            uint8_t sh = fr->u.h.shift;
            peak_sum += fr->u.h.peak;
            peak_n++;
            size_t take = (got + n <= cap) ? n : (cap - got);
            if (take > 0) {
                ofdm_unpack_iq44(fr->u.bytes + sizeof(struct iqp_frame_hdr), take, sh, iq + 2 * got);
                got += take;
            }
            radio_done();
        }
        radio_stop();

        double avg_pk = peak_n ? (double)peak_sum / (double)peak_n : 1.0;
        int est_dbm = (int)(-95.0 + 20.0 * log10(avg_pk > 1.0 ? avg_pk : 1.0) - (double)gain_db);
        double cp17 = cp_corr_score(iq, got, 20.48, 17);
        double cp27 = cp_corr_score(iq, got, 20.48, 27);
        int hit = band_of_cp(cp17, cp27);
        const double side = scan_side(iq, got, 20.48);
        fprintf(stderr, "scan: %s %dMHz pk=%.0f est=%ddBm cp17=%.2f cp27=%.2f side=%.1fdB hit=%d\n",
                OFDM_CH[i].label, OFDM_CH[i].freq_mhz, avg_pk, est_dbm, cp17, cp27, side, hit);
        if (f) { fprintf(f, "%s %d %d %.2f %.2f %d %.1f\n", OFDM_CH[i].label, OFDM_CH[i].freq_mhz, est_dbm, cp17, cp27, hit, side); fflush(f); }  /* the picker shows it as it goes */
    }

    if (f) { fclose(f); rename(tmp, out_path); }
    free(iq);
    radio_close();
    if (loaded_here) radio_stock(1);
    return 0;
}

/* The antenna the radio picks as the strongest, over its first frames on this channel (the header's antenna, IQP_FMT
 * high nibble), or 2 (the hook's default). The stream then stays on it: with every antenna (RADIO_ALL) the hook
 * changes over as often as every millisecond, and each change is a step in the channel and in the receiver's DC that
 * the equalizer and the resampler's running mean are wrong about for milliseconds (fpvDROID dsp/hdz/select.h): the
 * prefix was found but the pilots never agreed and the empty centre carriers were full. */
/* Probe strongest antenna and optionally auto-detect Wide (27M) vs Narrow (17M) from cyclic prefix. */
static void probe_channel(int mhz, int auto_band, ofdm_band_t fallback_band, int *out_ant, ofdm_band_t *out_band) {
    int votes[4] = { 0 }, best = 2;
    const size_t cap = BAND_PARTS * BAND_PAIRS;
    int16_t *iq = auto_band ? (int16_t *)malloc(cap * 2u * sizeof *iq) : NULL;
    size_t got = 0;
    if (radio_start(RADIO_ALL, RADIO_FLAGS_OFDM20) >= 0) {
        for (int i = 0; i < 120 && !g_stop; i++) {
            radio_frame_t *f = radio_next(200);
            if (!f) break;
            if (i >= 20) votes[(f->u.h.fmt >> 4) & 3]++; /* the first frames: its pick is still settling */
            if (iq && i >= 10 && got < cap) {
                size_t take = (got + f->u.h.n <= cap) ? f->u.h.n : (cap - got);
                if (take > 0) {
                    ofdm_unpack_iq44(f->u.bytes + sizeof(struct iqp_frame_hdr), take, f->u.h.shift, iq + 2u * got);
                    got += take;
                }
            }
            radio_done();
        }
        radio_stop();
    }
    for (int a = 0; a < 4; a++) if (votes[a] > votes[best]) best = a;
    *out_ant = best;
    ofdm_band_t det = fallback_band;
    if (auto_band && iq && got > 4096u) {
        double p17[BAND_PARTS], p27[BAND_PARTS];
        int n = 0;
        do {
            const size_t at = n * (size_t)BAND_PAIRS, len = got - at < BAND_PAIRS ? got - at : BAND_PAIRS;
            p17[n] = cp_corr_score(iq + 2u * at, len, 20.48, 17);
            p27[n++] = cp_corr_score(iq + 2u * at, len, 20.48, 27);
        } while (n < BAND_PARTS && got >= (n + 1) * (size_t)BAND_PAIRS);
        const double cp17 = band_median(p17, n), cp27 = band_median(p27, n);
        const int hit = band_of_many(cp17, cp27);
        if (hit) det = hit == 2 ? OFDM_BAND_WIDE : OFDM_BAND_NARROW;
        fprintf(stderr, "open_ofdm: probe %d MHz ant=%d cp17=%.2f cp27=%.2f of %d -> %s\n",
                mhz, best, cp17, cp27, n, ofdm_band_name(det));
    }
    *out_band = det;
    free(iq);
    radio_tune(mhz);
}

/* ---- Multi-threaded resampler -> OFDM frontend queue ---- */
/* 64 frames, 34 ms at 30.72 MS/s: the decoder falls behind by more than 16 (8.5 ms) a few times a second at 60
 * pictures a second on the N3, and each frame dropped for it is 0.53 ms of samples missing from a picture, noise in a
 * band of it (2026-12-21: qdrop 3.9/s, the queue full in 30 of 50 lines). A power of two: rd, wr wrap with it */
#define FE_Q_SLOTS (TG_CAPS_WIDE ? 16 : 64)     /* a power of two; the Goggles 3 as flown (12.5 ms of 0.78 ms frames before a drop) */
typedef struct {
    ofdm_cf_t       *buf[FE_Q_SLOTS];
#if defined(__aarch64__)
    ofdm_cf16_t     *buf_f16[FE_Q_SLOTS];
    int             use_f16;
    struct iqp_pair_prelude pair_w[FE_Q_SLOTS];    /* IQP_FMT_PAIR55: the second sum is in the buffer's other half */
    ofdm_pair_rs_t  pair_rs;
#endif
    uint8_t        *iq_buf[FE_Q_SLOTS];
    uint8_t         iq_shift[FE_Q_SLOTS];
    uint8_t         ant_changed[FE_Q_SLOTS];
    uint64_t        came_us[FE_Q_SLOTS];
    size_t          len[FE_Q_SLOTS];
    size_t          cap;
    int             direct_iq44;
    uint8_t         iq_fmt;
    ofdm_resampler_t *rs;
    _Alignas(64) uint32_t wr;
    _Alignas(64) uint32_t rd;
    _Alignas(64) int      fe_waits;
    int             stop;
    uint32_t        drops;
    pthread_mutex_t mu;
    pthread_cond_t  cv;
    ofdm_frontend_t *fe;
    pic_worker_t   *pic;
} fe_worker_t;

/* Ahead of the goggles' other programs, as in the analog mod, below the radio's reader (10, radio.c): resampler 7,
 * tracker 6, equalizer 5, together about two cores at 540p60 (2026-12-12). The picture thread stays at normal
 * priority: when the cores are short it shows fewer frames instead of the decoder losing samples. */
static void first_in_line(int prio) {
    const struct sched_param sp = { .sched_priority = prio };
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) setpriority(PRIO_PROCESS, 0, -10);
}

static void *fe_worker_fn(void *arg) {
    fe_worker_t *w = (fe_worker_t *)arg;
    pthread_setname_np(pthread_self(), "oo_track");
    first_in_line(5);
    if (g_rx->start_thread(w->fe) < 0) fprintf(stderr, "open_ofdm: no equalizer thread, decoding on one\n");
    pin_core(1);
    first_in_line(6);           /* the equalizer thread keeps the 6 it pinned with */
    for (;;) {
        uint32_t wr = __atomic_load_n(&w->wr, __ATOMIC_ACQUIRE);
        if (w->rd == wr) {
            pthread_mutex_lock(&w->mu);
            __atomic_store_n(&w->fe_waits, 1, __ATOMIC_SEQ_CST);
            while (w->rd == (wr = __atomic_load_n(&w->wr, __ATOMIC_SEQ_CST)) && !w->stop)
                pthread_cond_wait(&w->cv, &w->mu);
            __atomic_store_n(&w->fe_waits, 0, __ATOMIC_RELEASE);
            const int stop = w->stop && w->rd == wr;
            pthread_mutex_unlock(&w->mu);
            if (stop) break;
            continue;
        }
        while (w->rd != wr) {
            unsigned idx = w->rd % FE_Q_SLOTS;
            ofdm_cf_t *data = w->buf[idx];
            uint8_t *iq_data = w->iq_buf[idx];
            unsigned iq_sh = w->iq_shift[idx];
            uint8_t ant_sw = w->ant_changed[idx];
            size_t n = w->len[idx];

            g_rx->came(w->fe, w->came_us[idx]);
            if (ant_sw) g_rx->antenna_changed(w->fe);
            if (w->direct_iq44) {
                if (IQP_IS_IQ88(w->iq_fmt))           g_rx->push_iq88_direct(w->fe, w->rs, iq_data, n, iq_sh, on_live_frame, w->pic);
                else if (w->iq_fmt == IQP_FMT_IQ66_27M) g_rx->push_iq66_direct(w->fe, w->rs, iq_data, n, iq_sh, on_live_frame, w->pic);
                else                                    g_rx->push_iq44_direct(w->fe, w->rs, iq_data, n, iq_sh, on_live_frame, w->pic);
#if defined(__aarch64__)
            } else if (w->iq_fmt == IQP_FMT_PAIR55) {
                if (ofdm_frontend_push_pair(w->fe, &w->pair_w[idx], w->buf_f16[idx], w->buf_f16[idx] + w->cap / 2u, n, on_live_frame, w->pic) != 0)
                    fprintf(stderr, "open_ofdm: no memory for the second sum\n");
            } else if (w->use_f16) {
                g_rx->push_resampled_f16(w->fe, w->buf_f16[idx], n, on_live_frame, w->pic);
#endif
            } else {
                g_rx->push_resampled(w->fe, data, n, on_live_frame, w->pic);
            }

            __atomic_store_n(&w->rd, w->rd + 1u, __ATOMIC_RELEASE);
        }
    }
    return NULL;
}

/* ---- Live receiver ---- */
/* The hook for a receiver: next to radio_hook.bin there is radio_hook_pair.bin for RX_PAIR (load.c takes its cp_hook along) */
static const char *hook_for(const char *hook_path, int rx) {
    static char pair[320];
    const char *const ext = strstr(hook_path, ".bin");
    if (!(rx & RX_PAIR) || !ext) return hook_path;
    snprintf(pair, sizeof pair, "%.*s_pair.bin", (int)(ext - hook_path), hook_path);
    return access(pair, R_OK) == 0 ? pair : hook_path;
}

/* A radio that failed with the two-sum hook comes back with the usual one, and that stays until the setting is changed */
static const char *hook_usual(const char *hook_path, const char *hook_now, int *swapped) {
    if (hook_now != hook_path) {
        fprintf(stderr, "open_ofdm: back to the usual hook, one sum of the antennas\n");
        *swapped = RX_PAIR;
    }
    return hook_path;
}

/* A message's time on the panel, over at once with BACK: whoever asked for the end waits 3 s and kills, and the radio has
 * to be DJI's again by then */
static void message_for(int ms) {
    for (; ms > 0 && !g_stop; ms -= 20) usleep(20000);
}

/* The radio is silent for good: 0 when it runs again (revive.h) */
static int live_revive(live_ctx_t *ctx, revive_t *rv, const char *hook_path, const char *detail, int *loaded_here) {
    fprintf(stderr, "open_ofdm: the radio stopped, starting it again (%u)\n", rv->all + 1u);
    write_home_status("amber", "Radio restart", detail, "Wait", 0);
    status_unless_held(ctx, "RADIO RESTARTS", HUD_RED, "Starting the radio again - the picture comes back by itself in about 8 s", NULL);
    *loaded_here = 1;                       /* whatever comes of it, the stock firmware has to be put back at the end */
    const uint64_t t0 = now_us();
    const int r = radio_revive(rv, hook_path, &g_stop);
    fprintf(stderr, "open_ofdm: the radio %s after %.1f s\n", r == 0 ? "runs again" : "stays silent", (double)(now_us() - t0) * 1e-6);
    if (r < 0 && !g_stop) {
        draw_status_screen(ctx, "Radio lost", HUD_RED, "Press BACK and open the channel again.", NULL);
        message_for(2000);
    }
    return r;
}

static int run_dsp_test(const char *hook_path, const char *boot_path, const char *rpc_path, const char *fe_path, int keep);
#if TG_GAIN_LAYOUT == 2
/* test.txt rf_survey: the tuned radio into rf_survey_<MHz>.txt, once per channel, before its stream starts */
static void survey_radio(int mhz) {
    static int done[8], ndone;
    for (int i = 0; i < ndone; i++)
        if (done[i] == mhz) return;
    if (ndone == 8) return;
    done[ndone++] = mhz;
    char path[160];
    snprintf(path, sizeof path, SD_LOG_DIR "/rf_survey_%d.txt", mhz);
    FILE *f = fopen(path, "w");
    if (!f) { fprintf(stderr, "open_ofdm: rf survey: %s not writable\n", path); return; }
    static const struct rfs_bus bus = {
        TG_GAIN_RF_BUS, TG_GAIN_RF_BUS_STRIDE, TG_GAIN_RF_BUS_MODE, TG_GAIN_RF_BUS_WORD, TG_GAIN_RF_BUS_GO,
        TG_GAIN_RF_BUS_DONE, TG_GAIN_RF_BUS_ACK, TG_GAIN_RF_BUS_VALUE, TG_GAIN_RF_BUS_WRITES, TG_GAIN_RF_BUS_READS,
    };
    uint32_t hold = 0;
    struct stat st;
    (void)radio_peek((uint32_t)TG_TUNE_HOLD_AT, &hold);
    fprintf(f, "%d MHz, search word %08x\n", mhz, hold);
    if (hold != (uint32_t)TG_TUNE_HOLD_OURS) { /* the search uses the same RF bus: only with it held */
        fprintf(f, "search not held: nothing read\n");
        fclose(f);
        fprintf(stderr, "open_ofdm: rf survey: search not held, nothing read\n");
        return;
    }
    if (stat("/cali/sdr/nvram/amt.bin", &st) == 0) fprintf(f, "amt.bin %lld bytes\n", (long long)st.st_size);
    else fprintf(f, "amt.bin not there\n");
    fprintf(stderr, "open_ofdm: rf survey at %d MHz, about half a minute\n", mhz);
    const int rc = n3_rf_survey(f, &bus, radio_peek, radio_poke);
    fclose(f);
    sync();
    fprintf(stderr, "open_ofdm: rf survey %s: %s\n", rc ? "stopped early" : "done", path);
}
#endif

#if TG_TUNE_LAYOUT == 2
/* The pins' routing words while DJI's radio firmware runs (the E3T engine), once, to compare with s2_radio.c's reading
 * under our firmware. Reads only */
static void n3_pin_words(void) {
    static int done;
    if (done) return;
    done = 1;
    for (uint32_t at = 0x400050d0u; at <= 0x400051dcu; at += 16u) {
        uint32_t w[4] = { 0u, 0u, 0u, 0u };
        for (unsigned i = 0; i < 4u && at + 4u * i <= 0x400051dcu; i++)
            if (radio_peek(at + 4u * i, &w[i])) {
                fprintf(stderr, "open_ofdm: pin words: 0x%08x unread\n", at + 4u * i);
                return;
            }
        fprintf(stderr, "open_ofdm: pin words (DJI firmware) %08x: %08x %08x %08x %08x\n", at, w[0], w[1], w[2], w[3]);
    }
}

/* The DSP under our own firmware, no DJI code running: boot our image, one empty call, one FFT of a known tone, halt.
 * The radio is not configured. 0 when the tone comes out in its bin */
static int s2_dsp_check(const char *boot_path, const char *rpc_path) {
    s2_radio_set_stop(&g_stop);
    if (s2_radio_open(boot_path, rpc_path) != 0) return -1;
    static int16_t in_iq[1024 * 2], out_iq[1024 * 2];
    const int k0 = 37;
    for (int n = 0; n < 1024; n++) {
        const double ang = 2.0 * M_PI * (double)(k0 * n) / 1024.0;
        in_iq[2 * n]     = (int16_t)lrint(1536.0 * cos(ang));
        in_iq[2 * n + 1] = (int16_t)lrint(1536.0 * sin(ang));
    }
    uint32_t noop_cyc = 0u, fft_cyc = 0u;
    const int ran = s2_radio_dsp_call(DSP_OP_NOOP, 0u, 0u, 0u, &noop_cyc) == 0 &&
                    s2_radio_dsp_write(0x20000u, in_iq, sizeof in_iq) == 0 &&
                    s2_radio_dsp_call(DSP_OP_FFT1024, 0x20000u, 0x22000u, 0x24000u, &fft_cyc) == 0 &&
                    s2_radio_dsp_read(0x22000u, out_iq, sizeof out_iq) == 0;
    s2_radio_close();
    if (!ran) {
        fprintf(stderr, "s2 dsp check: a call or a transfer failed\n");
        return -1;
    }
    int best_k = 0;
    double best_p = -1.0, spur = 1e-12;
    for (int k = 0; k < 1024; k++) {
        const double p = (double)out_iq[2 * k] * out_iq[2 * k] + (double)out_iq[2 * k + 1] * out_iq[2 * k + 1];
        if (p > best_p) { if (best_p > spur) spur = best_p; best_p = p; best_k = k; }
        else if (p > spur) spur = p;
    }
    const double sfdr_db = 10.0 * log10(best_p / spur);
    const int pass = best_k == k0 && sfdr_db >= 65.0;
    fprintf(stderr, "s2 dsp check: noop %u cycles, fft1024 %u cycles (%.2f us at 416 MHz), peak bin %d of %d, sfdr %.1f dB, %s\n",
            noop_cyc, fft_cyc, (double)fft_cyc / 416.0, best_k, k0, sfdr_db, pass ? "PASS" : "FAIL");
    return pass ? 0 : -1;
}

/* The receivers on under our own firmware: RC calibration, synthesizers, then raw samples of all four antennas at three
 * gains, into s2_iq4_<MHz>_g<dB>_<time>.bin next to the log (8 bytes a sample, s2_radio_iq_capture(), 27 MS/s). No factory
 * trims and no DC calibration. 0 when every capture came and no antenna is silent */
static int s2_iq_check(const char *boot_path, const char *rpc_path, int freq_mhz) {
    s2_radio_set_stop(&g_stop);
    if (s2_radio_open(boot_path, rpc_path) != 0) return -1;
    setenv("OFDM_NO_AMT_TRIM", "1", 1);
    setenv("OFDM_NO_DCOC", "1", 1);
    s2_radio_set_upstream_cal(1);
    enum { N = 16384 };
    static int8_t iq[N * 8];
    static const int gain[3] = { 6, 18, 36 };
    const long when = (long)time(NULL);
    int ok = 1;
    for (int g = 0; g < 3 && ok && !g_stop; g++) {
        if (s2_radio_tune(freq_mhz, 0, 4, gain[g], 1, 0) != 0) { ok = 0; break; }
        uint32_t rc0 = 0, rc1 = 0, mask = 0;
        if (g == 0 && s2_radio_rc_codes(&rc0, &rc1, &mask) == 0)
            fprintf(stderr, "s2 iq check: RC codes chip0=%u chip1=%u (valid mask 0x%x)\n", rc0, rc1, mask);
        usleep(100000);
        const int n = s2_radio_iq_capture(iq, N);
        if (n <= 0) { fprintf(stderr, "s2 iq check: no capture at %d dB\n", gain[g]); ok = 0; break; }
        for (unsigned a = 0; a < 4u; a++) {
            double mi = 0.0, mq = 0.0, pw = 0.0;
            int full = 0;
            for (int k = 0; k < n; k++) { mi += iq[8 * k + 2 * a]; mq += iq[8 * k + 2 * a + 1]; }
            mi /= n; mq /= n;
            for (int k = 0; k < n; k++) {
                const int i = iq[8 * k + 2 * a], q = iq[8 * k + 2 * a + 1];
                pw += (i - mi) * (i - mi) + (q - mq) * (q - mq);
                full += i >= 126 || i <= -127 || q >= 126 || q <= -127;
            }
            pw /= n;
            fprintf(stderr, "s2 iq check: %d MHz %d dB antenna %u: rms %.1f dB (re 1 LSB of 8 bits), dc %.1f,%.1f, full scale %.2f%%\n",
                    freq_mhz, gain[g], a, 10.0 * log10(pw + 1e-9), mi, mq, 100.0 * full / n);
            if (pw <= 0.0) ok = 0;
        }
        char path[160];
        snprintf(path, sizeof path, SD_LOG_DIR "/s2_iq4_%d_g%d_%ld.bin", freq_mhz, gain[g], when);
        FILE *f = fopen(path, "wb");
        if (f) { fwrite(iq, 8, (size_t)n, f); fclose(f); }
        else fprintf(stderr, "s2 iq check: cannot write %s\n", path);
    }
    s2_radio_close();
    s2_radio_set_upstream_cal(0);
    unsetenv("OFDM_NO_AMT_TRIM");
    unsetenv("OFDM_NO_DCOC");
    return ok && !g_stop ? 0 : -1;
}

/* test.txt s2_load = N: N times, load the 4-antenna firmware, ask whether it answers, and put the stock firmware back.
 * s2_dsp = N: the same with s2_dsp_check() in each round, and the first failed round is the last.
 * The receiver is never configured or started by these two.
 * s2_iq = 1: one round with s2_iq_check(). The channel opens as usual afterwards */
static void s2_load_test(live_ctx_t *ctx, const char *hook_path, int freq_mhz) {
    /* next to the hook image, as the DSP test's files: on the N3 the mod is under /data, not TG_PATH_CURRENT */
    static const char *const name[5] = { "ap_ofdm4.bin", "l1c_ofdm4n.bin", "cp_ofdm4.bin", "dsp_boot.bin", "dsp_rpc4.bin" };
    const int iq = g_test.s2_iq, dsp = !iq && g_test.s2_dsp > 0;
    const int rounds = iq ? 1 : dsp ? g_test.s2_dsp : g_test.s2_load;
    const char *const what = iq ? "s2 iq test" : dsp ? "s2 dsp test" : "s2 load test";
    const char *slash = strrchr(hook_path, '/');
    char file[5][320];
    for (int f = 0; f < (dsp || iq ? 5 : 3); f++) {
        snprintf(file[f], sizeof file[f], "%.*s%s", slash ? (int)(slash + 1 - hook_path) : 0, hook_path, name[f]);
        if (access(file[f], R_OK) != 0) {
            fprintf(stderr, "open_ofdm: %s not run: cannot read %s\n", what, file[f]);
            return;
        }
    }
    int passed = 0, done = 0;
    for (int i = 1; i <= rounds && !g_stop; i++) {
        char t[64];
        snprintf(t, sizeof t, "Radio firmware test %d of %d, please wait", i, rounds);
        draw_status_screen(ctx, "Testing", HUD_WHITE, t, NULL);
        /* the stock radio is on USB before its processors are through with their start (SETTINGS.md, at_start) */
        if (i > 1) for (int ms = 0; ms < 10000 && !g_stop; ms += 50) usleep(50000);
        if (g_stop) break;
        fprintf(stderr, "open_ofdm: %s %d/%d\n", what, i, rounds);
        const int ok = radio_load_s2_n3(file[0], file[1], file[2], &g_stop) == 0 &&
                       s2_radio_probe() == 0 && (!dsp || s2_dsp_check(file[3], file[4]) == 0) &&
                       (!iq || s2_iq_check(file[3], file[4], freq_mhz) == 0);
        const int back = radio_stock(1) == 0;
        if (g_stop) break;                                 /* BACK: this one is not counted */
        done = i;
        passed += ok && back;
        fprintf(stderr, "open_ofdm: %s %d/%d: %s, stock radio %s\n", what, i, rounds, ok ? "PASS" : "FAIL",
                back ? "back" : "NOT back");
        sync();
        if (!back || (dsp && !ok)) break;                  /* a failed boot is looked at, not tried again */
    }
    fprintf(stderr, "open_ofdm: %s: %d of %d passed (%d asked for)\n", what, passed, done, rounds);
    sync();
}
#endif

/* ---- The IQ recorder (iq_rec.h): the radio's samples to the SD card, no picture, nothing decoded ----
 * A page of its own (channels --iq, the viewer's --iq). READY: the radio streams and its level shows, nothing is written.
 * OK or Record begins a recording, the same again ends it, as often as wanted; BACK saves and leaves. One antenna
 * (dev.conf iq_ant, or the strongest at the start), the ring's 30.72 MS/s, 8+8 bits (iq_bits=6: 27, 6+6). The gain: fixed
 * (iq_gain) or the E3T AGC, whose every change the sidecar lists with its sample. Drawn every 0.5 s; the writer logs the
 * card's speed every 2 s */
typedef struct {
    const char *head;
    hud_color_t tone;
    char big[48], row[5][100];                          /* row: what follows ANTENNA, GAIN, LEVEL, SD CARD, LAST */
    int bars, bad_card;
    const char *keys;
} iq_page_t;

static void draw_iq_page(live_ctx_t *ctx, const iq_page_t *p) {
    pthread_mutex_lock(&ctx->screen_mu);
    ensure_screen(ctx, 1920, 1080);
    screen_buf_t *b = ctx->screen_ok ? screen_get() : NULL;
    if (!b) { pthread_mutex_unlock(&ctx->screen_mu); return; }
    const int ch = ofdm_ch_index(ctx->freq_mhz);
    char mhz[24];
    snprintf(mhz, sizeof mhz, "%d MHz", ctx->freq_mhz);
    const page_iq_t q = { .channel = ch < 0 ? "CH" : OFDM_CH[ch].label, .mhz = mhz, .band = ch < 0 ? NULL : OFDM_CH[ch].band, .head = p->head,
                          .clock = p->big[0] ? p->big : NULL, .tone = tone_of(p->tone), .bars = p->bars, .bad_card = p->bad_card,
                          .row = { p->row[0], p->row[1], p->row[2], p->row[3], p->row[4] }, .keys = p->keys };
    page_iq(b->y, b->uv, ctx->screen_w, ctx->screen_h, b->stride, &q);
    screen_push(b);
    __atomic_store_n(&g_pic_on_panel, 0, __ATOMIC_RELAXED);
    pthread_mutex_unlock(&ctx->screen_mu);
}

/* A press since the last call: OK (key_thread), or Record, which the UI's side writes into IQ_KEY_FILE */
static int iq_pressed(const char *key_file) {
    int p = __atomic_exchange_n(&g_iq_press, 0, __ATOMIC_RELAXED);
    if (word_read(key_file) == 1) { word_write(key_file, 0); p = 1; }
    return p;
}

static void iq_rec_live(live_ctx_t *lctx, int freq_mhz, int gain_db, int use_nco, const ofdm_settings_t *set, int at_once) {
    char key_file[300], line[160];
    run_path(key_file, sizeof key_file, IQ_KEY_FILE);
    const int fixed = set->iq_gain != OFDM_IQ_GAIN_AUTO, six = set->iq_bits == 6;
    int gain = fixed ? set->iq_gain : gain_db;
    lctx->band = OFDM_BAND_WIDE;
    lctx->freq_mhz = freq_mhz;
    fprintf(stderr, "open_ofdm: iq recorder: %d MHz, %d+%d bits, gain %s %d dB, antenna %s\n", freq_mhz, set->iq_bits,
            set->iq_bits, fixed ? "fixed" : "auto from", gain, set->iq_ant >= 0 ? "set" : "the strongest");
    write_home_status("amber", "IQ recorder", "Starting", "IQ", 0);
    iq_page_t page = { .head = "Tuning", .tone = HUD_WHITE, .keys = "BACK|Exit" };
    draw_iq_page(lctx, &page);
    radio_gain(gain);
    if (radio_tune(freq_mhz) < 0) {
        fprintf(stderr, "open_ofdm: iq recorder: radio_tune(%d) failed\n", freq_mhz);
        draw_status_screen(lctx, "Tune failed", HUD_RED, "Press BACK and open the channel again.", NULL);
        message_for(2000);
        return;
    }
    int ant = set->iq_ant;
    if (ant < 0) {
        ofdm_band_t b = OFDM_BAND_WIDE;
        probe_channel(freq_mhz, 0, OFDM_BAND_WIDE, &ant, &b);
    }
    ant &= 3;
    char ant_name[16];
    snprintf(ant_name, sizeof ant_name, "ring %d", ant);
    /* 8+8 bits: the ring's 30.72 MS/s as they are. 6+6: resampled to 27 MS/s on the radio's second core. (Not the radio's
     * own 27 MS/s, RADIO_FLAGS_OFDM27_HW: its ring never starts, iq_pack.h IQP_F_IQ88) */
    uint32_t flags = six ? RADIO_FLAGS_OFDM27_CP : RADIO_FLAGS_IQ88;
    if (!use_nco) flags &= ~IQP_F_NCO_500K;
    iq_rec_cfg_t cfg = { .ram_mb = (uint32_t)set->iq_ram_mb, .rate_hz = six ? RADIO_RATE_OFDM27 : RADIO_RATE_OFDM30,
                         .freq_mhz = freq_mhz, .ant = ant, .gain_auto = !fixed, .nco_500k = use_nco, .ant_name = ant_name,
                         .engine = six ? "E3T hook, 30.72 MS/s resampled to 27 on the radio's second core"
                                       : "E3T hook, the radio's 30.72 MS/s ring as it is" };
    if (radio_start(1 << ant, flags) < 0) {
        fprintf(stderr, "open_ofdm: iq recorder: radio_start failed\n");
        draw_status_screen(lctx, "Stream failed", HUD_RED, "The radio sends nothing. Press BACK and open the channel again.", NULL);
        message_for(2000);
        return;
    }
    word_write(key_file, 0);                    /* from here on Record is this page's */
    __atomic_store_n(&g_iq_press, 0, __ATOMIC_RELAXED);
    agc_t agc;
    memset(&agc, 0, sizeof agc);
    agc_reset(&agc, now_us());
    uint64_t last_draw = 0, peak_sum = 0, peak_n = 0, last_line = now_us(), pk_line = 0, pk_line_n = 0;
    uint64_t sp_at = 0, sp_bytes = 0;           /* the card's speed, over 2 s: it comes in pieces of 8 MiB */
    double mbs = 0.0;
    radio_stats_t was;
    radio_stats(&was);
    int fmt_seen = -1, gains = 0, busy = 0, want = 0, press = at_once;
    char last[100] = "";
    const char *why = NULL;
    fprintf(stderr, "open_ofdm: iq recorder: ready\n");
    while (!g_stop) {
        radio_frame_t *f = radio_next(200);
        const uint64_t now = now_us();
        if (f) {
            const unsigned fmt = f->u.h.fmt & IQP_FMT_MASK;
            if ((int)fmt != fmt_seen) {
                fprintf(stderr, "open_ofdm: iq recorder: the radio sends fmt %u (%s), %u samples a frame%s\n", fmt,
                        fmt == IQP_FMT_IQ88_30M ? "8+8 bits, 30.72 MS/s" : fmt == IQP_FMT_IQ66_27M ? "6+6 bits, 27 MS/s" : "not what was asked for",
                        f->u.h.n, set->iq_bits == 8 && fmt != IQP_FMT_IQ88_30M ? ": not the 8+8 bits asked for (a hook of before?)" : "");
                fmt_seen = (int)fmt;
            }
            (void)iq_rec_put(f->u.bytes, sizeof f->u.h + iqp_payload_bytes(f->u.h.fmt, f->u.h.n), f->gain);
            peak_sum += f->u.h.peak;
            peak_n++;
            pk_line += f->u.h.peak;
            pk_line_n++;
            if (!fixed) {
                const int ng = agc_step(&agc, f->u.h.peak, f->gain_epoch, now, gain, RADIO_GAIN_MIN, 35);
                if (ng != gain) {
                    fprintf(stderr, "open_ofdm: iq recorder: gain %d -> %d dB (peak %u)\n", gain, ng, f->u.h.peak);
                    gain = ng;
                    radio_gain(gain);
                    gains++;
                }
            }
            radio_done();
        } else {
            radio_stats_t rst;
            radio_stats(&rst);
            if (rst.failed) { why = "the radio stopped sending"; break; }
        }
        if (now - last_line >= 2000000u) {
            /* the radio's side, as the receiver's 2 s line: frames, the goggles' queue, the ring's and the pauses' losses,
             * and the hook's core cycles a sample (packing, USB) of the 20 it has at 30.72 MS/s */
            radio_stats_t rst;
            radio_stats(&rst);
            const uint64_t packed = rst.packed - was.packed;
            fprintf(stderr, "open_ofdm: iq recorder: usb/2s=%u ovr=%u rlost=%llu paused=%llu pauses=%u restarts=%u cyc=%.1f ucyc=%.1f "
                    "hw27=%u g=%ddB pk=%u%s\n", rst.frames - was.frames, rst.overruns - was.overruns,
                    (unsigned long long)(rst.ring_lost - was.ring_lost), (unsigned long long)(rst.paused - was.paused),
                    rst.pauses - was.pauses, rst.restarts, packed ? (double)(rst.pack_cycles - was.pack_cycles) / (double)packed : 0.0,
                    packed ? (double)(rst.usb_cycles - was.usb_cycles) / (double)packed : 0.0, rst.hw27, gain,
                    pk_line_n ? (unsigned)(pk_line / pk_line_n) : 0u, busy ? " rec" : "");
            was = rst;
            last_line = now;
            pk_line = pk_line_n = 0;
        }
        press |= iq_pressed(key_file);
        if (!press && now - last_draw < 500000u) continue;
        last_draw = now;
        iq_rec_stats_t s;
        iq_rec_stats(&s);
        const unsigned secs = (unsigned)(s.samples / cfg.rate_hz);
        if (busy && (s.state == IQ_REC_FAILED || s.state == IQ_REC_OFF)) {     /* the writer is through: asked to, or it could not go on */
            busy = want = 0;
            if (s.number) snprintf(last, sizeof last, "IQ_%04d  %u:%02u  %.2f GB  lost %llu%s%s", s.number, secs / 60u, secs % 60u,
                                   s.written * 1e-9, (unsigned long long)(s.dropped_samples + s.radio_lost), s.why[0] ? "  " : "", s.why);
            else snprintf(last, sizeof last, "%s", s.why[0] ? s.why : "nothing recorded");
            fprintf(stderr, "open_ofdm: iq recorder: ready again (%s)\n", last);
        }
        if (press) {
            press = 0;
            if (!busy) {
                cfg.gain_db = gain;
                if (iq_rec_begin(&cfg) == 0) { busy = want = 1; sp_at = 0; mbs = 0.0; iq_rec_stats(&s); }
                else snprintf(last, sizeof last, "The last recording still writes");
                fprintf(stderr, "open_ofdm: iq recorder: record %s\n", busy ? "start" : "refused, the last one still writes");
            } else if (want) {
                want = 0;
                iq_rec_end();
                fprintf(stderr, "open_ofdm: iq recorder: record stop\n");
            }
        }
        const uint32_t pk = peak_n ? (uint32_t)(peak_sum / peak_n) : 0u;
        peak_sum = peak_n = 0;
        const int64_t free_b = iq_rec_card_free();
        const unsigned mins = free_b > 0 ? (unsigned)((double)free_b / (cfg.rate_hz * (six ? 1.5 : 2.0)) / 60.0) : 0u;
        page = (iq_page_t){ .bars = hud_signal_bars(est_dbm(pk, gain)), .bad_card = free_b <= 0 };
        snprintf(page.row[0], sizeof page.row[0], "%d of 4%s", ant + 1, set->iq_ant >= 0 ? "" : ", the strongest at the start");
        snprintf(page.row[1], sizeof page.row[1], "%d dB  %s", gain, fixed ? "fixed" : "automatic");
        snprintf(page.row[2], sizeof page.row[2], "%d dBm   peak %u of 2047", est_dbm(pk, gain), pk);
        if (free_b > 0) snprintf(page.row[3], sizeof page.row[3], "%.1f GB free, %u min", free_b * 1e-9, mins);
        else snprintf(page.row[3], sizeof page.row[3], "%s", free_b == 0 ? "Full" : free_b == -2 ? "Lent to the computer: unplug USB" : "None");
        snprintf(page.row[4], sizeof page.row[4], "%s", last);
        page.keys = want ? "OK|Stop and save|BACK|Save and exit" : busy || free_b <= 0 ? "BACK|Exit" : "OK|Record|BACK|Exit";
        if (busy && s.state == IQ_REC_ON) {
            if (!sp_at) { sp_at = now; sp_bytes = s.written; }
            else if (now - sp_at >= 2000000u) { mbs = (double)(s.written - sp_bytes) / (double)(now - sp_at); sp_at = now; sp_bytes = s.written; }
            const uint64_t lost = s.dropped_samples + s.radio_lost;
            page.head = "Recording";
            page.tone = lost ? HUD_AMBER : HUD_RED;
            snprintf(page.big, sizeof page.big, "%u:%02u", secs / 60u, secs % 60u);
            snprintf(page.row[4], sizeof page.row[4], "IQ_%04d  %.2f GB  %.0f MB/s  lost %llu samples", s.number, s.written * 1e-9, mbs, (unsigned long long)lost);
            snprintf(line, sizeof line, "IQ_%04d %u:%02u", s.number, secs / 60u, secs % 60u);
            write_home_status("red", "IQ recording", line, "IQ", 0);
        } else {
            page.head = !busy ? free_b > 0 ? "Ready" : free_b == 0 ? "SD card full" : free_b == -2 ? "SD card in use" : "No SD card" : s.state == IQ_REC_WAITING ? "Waiting for SD card" : "Saving";
            page.tone = busy || free_b <= 0 ? HUD_AMBER : HUD_GREEN;
            write_home_status("amber", "IQ recorder", busy ? "Card" : "Ready", "IQ", 0);
        }
        draw_iq_page(lctx, &page);
    }
    if (!why) why = "BACK";
    fprintf(stderr, "open_ofdm: iq recorder: stops (%s), %d gain changes\n", why, gains);
    unlink(key_file);
    radio_stop();
    if (busy) {
        iq_rec_end();
        page.head = "Saving"; page.tone = HUD_AMBER; page.keys = "";
        draw_iq_page(lctx, &page);
        /* after BACK whoever asked for the end kills in 3 s, and the radio must be DJI's again by then: the writer goes on
         * while it is given back, and the end of run_live waits for it as long as it may */
        if (iq_rec_wait(g_stop ? 500 : 15000) < 0)
            fprintf(stderr, "open_ofdm: iq recorder: the card still writes%s\n", g_stop ? ", while the radio is given back" : " after 15 s");
    }
    if (!g_stop) {
        draw_status_screen(lctx, "Radio stopped", HUD_RED, "Press BACK and open the IQ recorder again.", NULL);
        message_for(3000);
    }
}

static int run_live(int freq_mhz, int band_sel, int rf_bw, int use_nco, int gain_db, int show_osd, const char *hook_path) {
    const int auto_band = (band_sel < 0);
    ofdm_band_t band = auto_band ? OFDM_BAND_WIDE : (ofdm_band_t)band_sel;
    const char *run_dir = getenv("TG_RUN_DIR");
    if (run_dir && run_dir[0] && !isatty(STDERR_FILENO)) {
        char logp[256];
        snprintf(logp, sizeof logp, "%s/%s", run_dir, TG_OPEN_OFDM_LOG_FILE);
        if (freopen(logp, "a", stderr)) setvbuf(stderr, NULL, _IOLBF, 0);
    }
    if (g_iq_live) {           /* video + IQ: the log and the raw frames to a client, from here on */
        iq_log_tee_start();
        if (iq_tap_start(freq_mhz, gain_db, g_iq_port, &g_stop) == 0)
            fprintf(stderr, "open_ofdm: video + IQ on: the decoded raw IQ also goes to a connected phone or PC\n");
    }
    sd_log_tee();
    ofdm_log_session(stderr, time(NULL));
    test_read();
    {
        static int dsp_done;
        if (g_test.dsp_test && !dsp_done) {
            dsp_done = 1;
            /* the mod's assets sit next to its hook image (/data or /vendor, wherever it is installed) */
            char dir[256], boot[280], rpc[280];
            snprintf(dir, sizeof dir, "%s", hook_path);
            char *slash = strrchr(dir, '/');
            if (slash) *slash = 0;
            snprintf(boot, sizeof boot, "%s/dsp_boot.bin", dir);
            snprintf(rpc, sizeof rpc, "%s/dsp_rpc_fe.bin", dir);
            /* dsp_rpc_fe.bin = dsp_rpc.bin + OP_FE27; with its test file, the test also checks the front end */
            char fe[280];
            snprintf(fe, sizeof fe, "%s/fe27_test.bin", dir);
            const int have_fe = access(rpc, R_OK) == 0 && access(fe, R_OK) == 0;
            if (!have_fe) snprintf(rpc, sizeof rpc, "%s/dsp_rpc.bin", dir);
            fprintf(stderr, "dsp-test: start (%s)%s%s\n", dir, have_fe ? ", front-end check" : "",
                    g_test.dsp_live ? ", our DSP stays on for the stream" : "");
            run_dsp_test(hook_path, boot, rpc, have_fe ? fe : NULL, g_test.dsp_live);
        }
    }

    char lockp[256], cells_wish[256];
    snprintf(cells_wish, sizeof cells_wish, "%s/%s", (run_dir && run_dir[0]) ? run_dir : "/tmp", CELLS_WISH);
    snprintf(lockp, sizeof lockp, "%s/view.lock", (run_dir && run_dir[0]) ? run_dir : "/tmp");
    int lock_fd = open(lockp, O_CREAT | O_RDWR | O_CLOEXEC, 0666);
    if (lock_fd >= 0 && one_view(lock_fd) < 0) {
        fprintf(stderr, "open_ofdm: another instance is already running\n");
        close(lock_fd);
        return 1;
    }
    unlink(cells_wish);                                        /* left by a viewer that was killed */
    unlink(run_path(lockp, sizeof lockp, PANEL_FILE));         /* the last one's "stop for a moment" (panel_fn) is not for this one's recording */

    ofdm_settings_t set;
    const char *cfg_path = TG_PATH_CONFIG "/" OFDM_SETTINGS_FILE;
    ofdm_settings_read(cfg_path, &set);
    const int iq_dev = set.iq_rec && !g_iq_mode;               /* dev.conf's switch: the same page, but it records at once */
    if (g_iq_mode) set.iq_rec = 1;
    if (set.iq_rec && TG_CAPS_WIDE) g_iq_mode = screen_claims_ok = 1;
    char iq_key[300];
    unlink(run_path(iq_key, sizeof iq_key, IQ_KEY_FILE));      /* left by a recorder that was killed */
    panel_clock_start(PANEL_CLOCK_MARK, set.panel_follow || set.pll_lock);     /* (ours alone by now: one_view) */
    hud_ui_read(cfg_path);                                     /* (the status page before the HUD runs) */
    look_set(&set);
    __atomic_store_n(&g_show_osd, access(cfg_path, F_OK) == 0 ? set.osd : show_osd, __ATOMIC_RELAXED);
    __atomic_store_n(&g_diversity, access(cfg_path, F_OK) == 0 ? set.diversity : 1, __ATOMIC_RELAXED);
    __atomic_store_n(&g_aspect, access(cfg_path, F_OK) == 0 ? set.aspect : 0, __ATOMIC_RELAXED);
    __atomic_store_n(&g_early, access(cfg_path, F_OK) == 0 ? set.early : 1, __ATOMIC_RELAXED);
    __atomic_store_n(&g_match, set.match, __ATOMIC_RELAXED);
    __atomic_store_n(&g_rows, set.panel_rows, __ATOMIC_RELAXED);
    __atomic_store_n(&g_panel_90, !TG_PANEL_FIXED && set.panel_90, __ATOMIC_RELAXED);
    __atomic_store_n(&g_direct, set.direct, __ATOMIC_RELAXED);
    __atomic_store_n(&g_pll_lock, !TG_PANEL_FIXED && set.pll_lock, __ATOMIC_RELAXED);
    gl_ahead_pll = set.pll_ahead; gl_pll_pct = set.pll_pct;
    fprintf(stderr, "open_ofdm: pll genlock margin %d us, percentile %d\n", set.pll_ahead, set.pll_pct);
    __atomic_store_n(&g_inline_row, set.inline_row, __ATOMIC_RELAXED);
    __atomic_store_n(&g_hide, set.hide, __ATOMIC_RELAXED);
    __atomic_store_n(&g_conceal, set.conceal, __ATOMIC_RELAXED);
    __atomic_store_n(&g_hide_odd, set.hide_odd, __ATOMIC_RELAXED);
    __atomic_store_n(&g_doubt_cells, set.doubt_cells, __ATOMIC_RELAXED);
    __atomic_store_n(&g_c2d, set.c2d, __ATOMIC_RELAXED);
    __atomic_store_n(&g_rec_by_osd, set.rec_switch, __ATOMIC_RELAXED);
    __atomic_store_n(&g_cells, set.cells, __ATOMIC_RELAXED);
#if TG_TUNE_LAYOUT == 2
    __atomic_store_n(&g_avi, AVI_WANTED(&set), __ATOMIC_RELAXED);
    if (g_n3_avi) fprintf(stderr, "open_ofdm: test.txt avi = 1: Recording \"Lossless\" writes AVI%s\n", screen_jpeg() ? "" : " (not on these goggles)");
#endif
    __atomic_store_n(&g_rx_want, rx_wanted(&set), __ATOMIC_RELAXED);
    __atomic_store_n(&g_rx_shown, rx_wanted(&set), __ATOMIC_RELAXED);

    live_ctx_t lctx = { .freq_mhz = freq_mhz, .band = band };
    pthread_mutex_init(&lctx.screen_mu, NULL);
    keys_start();
    cam_start();
    later_start();
    if (test_txt_on_card()) cpu_account_start();
    first_in_line(7);
    draw_status_screen(&lctx, "Starting", HUD_WHITE, "Starting the radio...", NULL);
    if (!lctx.screen_ok) {
        fprintf(stderr, "open_ofdm: failed to open display\n");
        goto out_screen;
    }
    ch_conf_load();
    __atomic_store_n(&g_live, &lctx, __ATOMIC_RELEASE);
    if (!g_iq_mode) hud_start(hud_sample, cfg_path, on_hud_settings);
    osd_skin_start(getenv("TG_DATA_DIR"));
    pin_core(3);

    char detail[96];
    snprintf(detail, sizeof detail, "%s %d MHz (%s)", ofdm_ch_label(freq_mhz), freq_mhz, ofdm_band_name(band));
    write_home_status("amber", "Starting", detail, "Start", 0);

    int loaded_here = 0, swapped = -1;
    const char *hook_now = hook_for(hook_path, band_sel == OFDM_BAND_NARROW ? 0 : rx_wanted(&set));
    if (s2_radio_present()) radio_stock(1);     /* the DSP engine's firmware, left from a run that was killed */
#if TG_TUNE_LAYOUT == 2
    if (g_test.s2_load > 0 || g_test.s2_dsp > 0 || g_test.s2_iq) s2_load_test(&lctx, hook_path, freq_mhz);
#endif
    if (!radio_hooked()) {
        fprintf(stderr, "open_ofdm: loading Sparrow2 receive hook from %s\n", hook_now);
        /* one start in 58 ended here at power-on (2026-12-20: "its boot loader did not come up"), and the radio was left
         * with neither firmware: every try begins with a reset, and the last one gives it back */
        int hooked = -1;
        for (int t = 1; t <= 3 && !g_stop && (hooked = radio_load(hook_now, &g_stop)) < 0; t++) {
            fprintf(stderr, "open_ofdm: failed to load radio hook, try %d of 3\n", t);
            if (t == 2) hook_now = hook_usual(hook_path, hook_now, &swapped);
            if (t < 3 && !g_stop) draw_status_screen(&lctx, "Starting", HUD_WHITE, "Starting the radio again...", NULL);
        }
        if (hooked < 0) {
            if (!g_stop) {
                draw_status_screen(&lctx, "Radio did not start", HUD_RED, "Press BACK and open the channel again.", NULL);
                message_for(2000);
            }
            radio_give_back();
            goto out_screen;
        }
        loaded_here = 1;
        draw_status_screen(&lctx, "Starting", HUD_WHITE, "Getting the radio ready...", NULL);
        if (radio_park(8000, &g_stop) < 0) {
            fprintf(stderr, "open_ofdm: radio park timed out\n");
            draw_status_screen(&lctx, "Radio did not start", HUD_RED, "Press BACK and open the channel again.", NULL);
            message_for(2000);
            radio_give_back();
            goto out_screen;
        }
    } else if (run_dir && run_dir[0]) {
        /* left by a viewer that crashed or was killed: started by hand it stays, for the next try; started from the menu
         * nobody else would ever give it back */
        fprintf(stderr, "open_ofdm: the radio still has the hook of an earlier run, it is given back at the end\n");
        loaded_here = 1;
    }

    if (radio_open() < 0) {
        fprintf(stderr, "open_ofdm: radio_open failed\n");
        draw_status_screen(&lctx, "No radio", HUD_RED, "Press BACK. If this repeats, restart the goggles.", NULL);
        message_for(2000);
        if (loaded_here) radio_give_back();
        goto out_screen;
    }
    /* Goggles N3, the wide filter (about +/-16.5 MHz, channel FIR off; stock +/-10 MHz cuts the 23.4 MHz signal's
     * edges): found and checked now, the stock one first; FILTER_AB_US into the first stream it is switched to the
     * wide one and the stream starts again, so one run logs both (spectrum, evm). Narrowband keeps the stock one */
    int filter_ab = 0;      /* 0 off, 1 waiting, 2 switch now, 3 switched */
    /* Goggles N3: L1C's 27 MS/s resampler and NCO (radio_n3_hw27): 6-bit I/Q at 27 MS/s instead of 4-bit at 30.72, only
     * with the band set to wide (narrowband and the band search use 30.72). n3_mode: bit 0 the rate, bit 1 the NCO.
     * A mode that does not stream gives way to the next of N3_MODES (both, the rate alone, the NCO alone, neither), set at the
     * next tune (n3_next); n3_kept: the USB kept up. 2026-12-20 16:0x: rate and NCO, no answer to the stream at all
     * (the hook did not take it, or the USB did not keep up), 2 = done */
    static const int N3_MODES[] = { 3, 1, 2, 0 };
    int n3_mode = 0, n3_try = 0, n3_next = -1, n3_kept = 0;
    /* Goggles N3, a test of its inner receivers (R0, R1), which the hook keeps out of the choice (no I/Q calibration from
     * the stock radio: cal 0 and 1 read taps 0, iq 2048/0). After N3_ANT_TEST_US with diversity: R0 alone, then R1 alone,
     * N3_ANT_TEST_STEP_US each, then back to diversity; the evm-by-antenna line and apwr (now all four meters) say how
     * each does. ant_force: the antenna forced, -1 none */
#define N3_ANT_TEST       (g_test.ant_test)     /* OPENOFDM/test.txt */
#define N3_ANT_TEST_US    20000000u
#define N3_ANT_TEST_STEP_US 12000000u
    int ant_test = 0, ant_force = g_test.ant;
    /* Goggles N3 with its second core (caps.cp): all four antennas combined (MRC4, none left out: hook.c AP_MRC4_SKIP),
     * 4-bit I/Q at 30.72 MS/s, the frame split between the two cores. n3_cp_off: back to the hook's choice of one
     * antenna at 30.72 MS/s (test.txt cp=0, the stream did not start, or the USB did not keep up) */
    int n3_cp_off = TG_CAPS_CP && g_test.cp_off;
    /* Goggles N3, the radio's DSP as the front end: 6+6-bit samples (IQP_F_FE66; 4+4 bits held the link at about
     * -17 dB even at 2 m). The hook takes 6+6 bits there always (hook.c); the flag only says so */
    /* Goggles N3, one antenna (no combining): an antenna that decodes 3 dB worse than another, measured, counts 12 dB less
     * in the hook's choice (IQP_F_DOUBT), whichever it is: its meter may read it strong while it hears mostly noise */
    int n3_doubt = -1;
#define FILTER_AB_US 20000000u
#if TG_TUNE_LAYOUT == 2 && !TG_CAPS_WIDE
    {
        /* Wide from the start (15:38 and 15:44 runs: the edge pieces -22 dB -> -4, a third of the drops). The first tune
         * comes from the park channel, a new one, which commits it. FILTER_AB_ON 1: stock first, wide after 20 s */
#define FILTER_AB_ON (g_test.filter_ab)
        const int wide = band_sel != OFDM_BAND_NARROW;
        const int fr = radio_n3_filter(wide && !FILTER_AB_ON);
        if (fr >= 0 && wide) { if (FILTER_AB_ON) filter_ab = 1; else g_filter_tag = "wide"; }
        /* off: the combined rate+NCO trial failed off-channel and later tunes reported adjacent nf 2695 for requested
         * 2694 (status e0000003). Rate-only and NCO-only were not isolated; keep disabled until tested separately. */
#define N3_HW27_ON 0
        if (N3_HW27_ON && fr >= 0 && wide && !FILTER_AB_ON && band_sel == OFDM_BAND_WIDE) n3_mode = radio_n3_hw27(N3_MODES[0]) == 0 ? N3_MODES[0] : 0;
        if (!n3_mode) n3_try = 3;
        fprintf(stderr, "open_ofdm: radio's 27 MS/s resampler and NCO %s\n", n3_mode ? "on" : !N3_HW27_ON ? "off (combined trial unverified)" : band_sel == OFDM_BAND_WIDE ? "not found" : "off (band not wide)");
        fprintf(stderr, "open_ofdm: receive filter %s (%d)%s\n", fr < 0 ? "stock, the wide one not found (see radio: filter)" : g_filter_tag,
                fr, filter_ab ? ", the wide one in 20 s" : "");
    }
#endif

    if (set.iq_rec && TG_CAPS_WIDE) {
        iq_rec_live(&lctx, freq_mhz, gain_db, use_nco, &set, iq_dev);
        goto live_done;
    }
    if (set.iq_rec) fprintf(stderr, "open_ofdm: the IQ recorder needs the Goggles 3: the picture instead\n");
    int ch_idx = ofdm_ch_index(freq_mhz);
    if (ch_idx < 0) ch_idx = 0;
    int again = 0, retried_ring = 0;
    revive_t rv = { 0, 0, 0 };
    band_memo_t memo = { 0 };
    if (auto_band && g_saved_band && g_saved_ch >= 0 && g_saved_ch == ofdm_ch_index(freq_mhz)) {
        band_memo_seen(&memo, freq_mhz, g_saved_band == 1 ? OFDM_BAND_NARROW : OFDM_BAND_WIDE);    /* this channel's band last time */
        fprintf(stderr, "open_ofdm: RF band auto, %s as last time on %s\n", ch_band_word(g_saved_band), OFDM_CH[g_saved_ch].label);
    }
    armed_t armed = { 0 };
    int cur_gain = gain_db; /* kept over a new antenna: the AGC took seconds to come back up */
#if TG_TUNE_LAYOUT == 2
    n3_gain4_agc_t gain4_agc;
    n3_gain4_agc_reset(&gain4_agc);
#endif

    while (!g_stop) {
        hold_channel(&lctx, freq_mhz);
        lctx.freq_mhz = freq_mhz;
        lctx.tuned_us = now_us();
        /* no frontend runs here: the receiver may change */
        const int rx = __atomic_load_n(&g_rx_want, __ATOMIC_RELAXED), rx_id = rx & 3;
        g_rx = &OFDM_RX[rx_id];
        if (rx != __atomic_exchange_n(&g_rx_shown, rx, __ATOMIC_RELAXED) || !again) __atomic_store_n(&g_rx_until, lctx.tuned_us + RX_SHOW_US, __ATOMIC_RELAXED);
        hud_update_state(0u, cur_gain, 2, 0, NULL, 0.0, ch_idx);
        if (armed.freq != freq_mhz) __atomic_store_n(&g_armed, -1, __ATOMIC_RELAXED);      /* another quad */
        snprintf(detail, sizeof detail, "%s %d MHz (%s)", ofdm_ch_label(freq_mhz), freq_mhz, ofdm_band_name(band));
        if (!again) {
            status_unless_held(&lctx, "Tuning", HUD_WHITE, "Tuning to the channel...", NULL);
            cur_gain = gain_db;
            n3_doubt = -1;
            radio_doubt(-1);
#if TG_TUNE_LAYOUT == 2
            n3_gain4_agc_reset(&gain4_agc);
#endif
        }
        again = 0;
#if TG_TUNE_LAYOUT == 2 && !TG_CAPS_WIDE
        if (n3_next >= 0) {
            int hr = radio_n3_hw27(n3_next);
            n3_mode = hr == 0 ? n3_next : 0;
            if (hr < 0 && n3_next) { hr = radio_n3_hw27(0); n3_try = 3; }
            n3_next = -1;
            n3_kept = 0;
            const int beside = freq_mhz + (freq_mhz <= 5900 ? 20 : -20);
            const int br = radio_tune(beside);
            fprintf(stderr, "open_ofdm: now rate %s, nco %s (%d), tuned beside at %d MHz: %d\n", (n3_mode & 1) ? "27 MS/s" : "30.72 MS/s",
                    (n3_mode & 2) ? "+500 kHz" : "stock", hr, beside, br);
            usleep(100000);
        }
        if (filter_ab == 2) {
            filter_ab = 3;
            const int fr = radio_n3_filter(1);
            g_filter_tag = fr >= 0 ? "wide" : "stock";
            /* a tune elsewhere first: the next one is a new channel, which commits the filter and the descriptors */
            const int beside = freq_mhz + (freq_mhz <= 5900 ? 20 : -20);
            const int br = fr >= 0 ? radio_tune(beside) : 0;
            fprintf(stderr, "open_ofdm: receive filter %s (%d), tuned beside at %d MHz: %d\n", g_filter_tag, fr, beside, br);
            usleep(100000);
        }
#endif
#if TG_TUNE_LAYOUT == 2
        if (g_test.gain4) {
            int ant_db[4];
            n3_gain4_agc_targets(&gain4_agc, cur_gain, RADIO_GAIN_MIN, ant_db);
            radio_gain4(cur_gain, ant_db);
        } else
#endif
            radio_gain(cur_gain);
        if (radio_tune(freq_mhz) < 0) {
            fprintf(stderr, "open_ofdm: radio_tune(%d) failed\n", freq_mhz);
            hook_now = hook_usual(hook_path, hook_now, &swapped);
            if (live_revive(&lctx, &rv, hook_now, detail, &loaded_here) < 0) break;
            again = 1;
            continue;
        }
        const int div_set = __atomic_load_n(&g_diversity, __ATOMIC_RELAXED);
        /* N3: the four are always combined (the Antennas setting is E3T-only in the menu, hidden otherwise); only test.txt ant= picks one */
        const int cur_div = ant_force < 0 && (div_set || (!TG_CAPS_WIDE && TG_CAPS_CP && !n3_cp_off));
        fprintf(stderr, "open_ofdm: antennas setting %s, using %s\n", div_set ? "quad" : "single", cur_div ? "all four" : "one");
        __atomic_store_n(&g_div_changed, 0, __ATOMIC_RELAXED);
        int ant = 2;
        const int test_band = auto_band && !band_memo_take(&memo, freq_mhz, &band);
        if (test_band || (!cur_div && ant_force < 0))
            probe_channel(freq_mhz, test_band, auto_band ? band_memo_fallback(&memo, freq_mhz) : band, &ant, &band);
        if (ant_force >= 0) { ant = ant_force; fprintf(stderr, "open_ofdm: antenna test: %s alone\n", (const char *[]){ "R0", "R1", "A3", "A2" }[ant & 3]); }
        lctx.band = band;
        snprintf(detail, sizeof detail, "%s %d MHz (%s)", ofdm_ch_label(freq_mhz), freq_mhz, ofdm_band_name(band));
        const int eff_bw = (rf_bw == 20 || rf_bw == 27 || rf_bw == 270 || rf_bw == 30) ? rf_bw
                         : (band == OFDM_BAND_WIDE ? (TG_CAPS_WIDE || (n3_mode & 1) ? 27 : (TG_CAPS_CP && !n3_cp_off) ? 270 : 30) : 20);
        uint32_t r_flags = (eff_bw == 20) ? RADIO_FLAGS_OFDM20 :
                           (eff_bw == 30) ? RADIO_FLAGS_OFDM30 :
                           (eff_bw == 270) ? RADIO_FLAGS_OFDM27_CP : RADIO_FLAGS_OFDM27_HW;
        if (!use_nco) r_flags &= ~IQP_F_NCO_500K;
#if TG_TUNE_LAYOUT == 2 && !TG_CAPS_WIDE
        if (eff_bw == 270) r_flags |= IQP_F_FE66;   /* the hook takes it on its DSP path only */
#endif
        /* Wideband quad diversity uses MRC4 (IQP_F_FOUR) when CP is active, with IQP_F_ANT_SLOW as
         * graceful fallback if CP is absent and HW 27M runs on a single-antenna ring. */
        const uint32_t div_flag = (eff_bw == 20 || eff_bw == 30 || (!TG_CAPS_WIDE && !TG_CAPS_CP)) ? IQP_F_ANT_SLOW
                                : (IQP_F_FOUR | IQP_F_ANT_SLOW | (TG_CAPS_WIDE && (rx & RX_ANT_FAST) ? IQP_F_MRC_FAST : 0u));     /* (the bit is IQP_F_FAST_GAIN's on the N3) */
#if TG_TUNE_LAYOUT == 2
        /* Goggles N3: each antenna's start-up calibration, group 2 (5.8 GHz), as the stream finds it: the word with the
         * path mode (low half 0 = calibrated), the delay taps, and the I/Q correction (+0x10: real part high, imaginary
         * low, Q11, 2048 = none). The hook's pk_cal_align resets one out of range; a radio start brings them back */
        /* cal=0 (test.txt): the hook's tune leaves out every antenna's I/Q correction, all four alike (hook.c
         * pk_cal_align), as the ones with one (A3, A2) decoded 3..7 dB worse (18:17, 18:19 runs) */
        /* cal=2: each stream the next of the start-up correction, none, and the start-up one turned round (all four
         * alike), 20 s each: which way the I/Q balance of each antenna goes, in one run (2026-12-21) */
        uint32_t cal_w = g_test.cal ? 0u : 0x7e57ca10u;
        if (g_test.cal == 2) {
            static unsigned cal_n;
            const unsigned ph = cal_n++ % 3u;
            cal_w = ph == 0u ? 0u : ph == 1u ? 0x7e57ca10u : 0x7e57ca11u;
            fprintf(stderr, "open_ofdm: cal cycle: %s\n", (const char *[]){ "start-up", "none", "turned round" }[ph]);
        }
        if (g_test.cal == 3) {
            if (!g_trim.have) {     /* the saved trim, else what the radio uses now (the start-up correction) */
                /* what the radio uses now: its start-up correction, or our trim if an earlier open this boot set it */
                int32_t now_re[4], now_im[4];
                for (unsigned a = 0; a < 4u; a++) {
                    uint32_t im = 0, re = 2048;
                    (void)radio_peek((uint32_t)TG_CAL_RESULT_G2 + a * 0x24u + 0xa4u, &im);
                    (void)radio_peek((uint32_t)TG_CAL_RESULT_G2 + a * 0x24u + 0xa8u, &re);
                    now_im[a] = (int16_t)im; now_re[a] = (int32_t)re;
                }
                FILE *tf = fopen(SD_LOG_DIR "/iq_trim.txt", "r");
                int got = 0, sig = 0;
                int32_t s[8] = { 0 };
                if (tf) {
                    char ln[128];
                    while (got < 4 && fgets(ln, sizeof ln, tf)) {
                        if (sscanf(ln, " SIG %d %d %d %d %d %d %d %d", &s[0], &s[1], &s[2], &s[3], &s[4], &s[5], &s[6], &s[7]) == 8) sig = 1;
                        else if (sscanf(ln, "%*s %d %d", &g_trim.re[got], &g_trim.im[got]) == 2) got++;
                    }
                    fclose(tf);
                }
                /* the file is this goggles' if its mark is the radio's own correction, or the radio already uses its trim
                 * (opened before in this boot). A file without a mark (before 2026-12-21) is taken once and marked now */
                const char *why = "from the radio";
                if (got == 4) {
                    int mine = 1, in_use = 1;
                    for (int a = 0; a < 4; a++) {
                        if (s[2 * a] != now_re[a] || s[2 * a + 1] != now_im[a]) mine = 0;
                        if (g_trim.re[a] != now_re[a] || g_trim.im[a] != now_im[a]) in_use = 0;
                    }
                    if (!sig) { mine = 1; why = "saved (no mark yet: marked with this radio's)"; }
                    else if (mine || in_use) why = "saved";
                    if (sig && !mine && !in_use) { got = 0; why = "from the radio (iq_trim.txt is another goggles', not used)"; }
                }
                for (int a = 0; a < 4; a++) {
                    g_trim.st_re[a] = sig && got == 4 ? s[2 * a] : now_re[a];
                    g_trim.st_im[a] = sig && got == 4 ? s[2 * a + 1] : now_im[a];
                    if (got < 4) { g_trim.re[a] = now_re[a]; g_trim.im[a] = now_im[a]; }
                }
                g_trim.have = 1;
                fprintf(stderr, "open_ofdm: iq trim: %s R0 %d,%d R1 %d,%d A3 %d,%d A2 %d,%d (re,im)\n", why,
                        g_trim.re[0], g_trim.im[0], g_trim.re[1], g_trim.im[1], g_trim.re[2], g_trim.im[2], g_trim.re[3], g_trim.im[3]);
            }
            uint32_t sum = 0x7e57ca12u;
            for (unsigned a = 0; a < 4u; a++) {
                (void)radio_poke(0x611fff08u + 8u * a, (uint32_t)g_trim.im[a]);
                (void)radio_poke(0x611fff0cu + 8u * a, (uint32_t)g_trim.re[a]);
                sum += (uint32_t)g_trim.im[a] + (uint32_t)g_trim.re[a];
            }
            (void)radio_poke(0x611fff28u, sum);
            cal_w = 0x7e57ca12u;
            memset(g_trim.acc, 0, sizeof g_trim.acc);
            for (int a = 0; a < 4; a++) { g_trim.phmin[a] = 1e9; g_trim.phmax[a] = -1e9; }
            g_trim.lines = 0; g_trim.nph = 0; g_trim.done = 0;
        }
        if (radio_poke(0x611fff04u, cal_w)) fprintf(stderr, "open_ofdm: cal test not written\n");
        /* cpmode (test.txt) to the second core, read by it between jobs: 1 its interrupts held off in each job, 2 the ring
         * read without its cache window */
        if (TG_CAPS_CP && radio_poke(0x611fff00u, 0x7e570000u | (uint32_t)g_test.cpmode))
            fprintf(stderr, "open_ofdm: cpmode not written\n");
        for (unsigned a = 0; a < 4; a++) {
            const uint32_t at = (uint32_t)TG_CAL_MODE_G2 + a * 0x1cu;
            uint32_t w[5] = { 0 };
            int ok = 1;
            for (unsigned k = 0; k < 5 && ok; k++) ok = radio_peek(at + 4u * k, &w[k]) == 0;
            if (!ok) { fprintf(stderr, "open_ofdm: cal %u: unread\n", a); continue; }
            uint32_t rq[3] = { 0 };     /* the correction in use (L1C_CAL_RESULT + 0xa4 im, + 0xa8 re, + 0xb0 valid) */
            for (unsigned k = 0; k < 3; k++) (void)radio_peek((uint32_t)TG_CAL_RESULT_G2 + a * 0x24u + (k < 2 ? 0xa4u + 4u * k : 0xb0u), &rq[k]);
            fprintf(stderr, "open_ofdm: cal %u: mode=%08x taps=%08x %08x %08x iq re=%d im=%d, in use re=%d im=%d valid=%u\n", a,
                    w[0], w[1], w[2], w[3], (int16_t)(w[4] >> 16), (int16_t)(w[4] & 0xffffu), (int)rq[1], (int)rq[0],
                    (unsigned)rq[2]);
        }
#endif
#if TG_GAIN_LAYOUT == 2
        if (g_test.rf_survey) survey_radio(freq_mhz);
#endif
#if TG_TUNE_LAYOUT == 2
        n3_pin_words();
#endif
        const uint32_t doubt_flag = (!TG_CAPS_WIDE && n3_doubt >= 0) ? IQP_F_DOUBT(n3_doubt) : 0u;
        radio_doubt(n3_doubt);
        if (radio_start(cur_div ? RADIO_ALL : (1 << ant), cur_div ? (r_flags | div_flag | doubt_flag) : r_flags) < 0) {
            fprintf(stderr, "open_ofdm: radio_start failed\n");
            draw_status_screen(&lctx, "Stream failed", HUD_RED, "The radio sends nothing. Press BACK and open the channel again.", NULL);
            message_for(2000);
            break;
        }

        radio_frame_t *first_f = NULL;
        for (int w = 0; w < 8 && !g_stop && !first_f; w++) {
            first_f = radio_next(250);
            if (!first_f) {
                radio_stats_t rst;
                radio_stats(&rst);
                if (rst.failed) break;
            }
        }
        if (!first_f) {
            radio_stop();
            if (g_stop) break;
            fprintf(stderr, "open_ofdm: radio stream failed before first frame\n");
#if TG_TUNE_LAYOUT == 2 && !TG_CAPS_WIDE
            if (TG_CAPS_CP && !n3_cp_off && eff_bw == 270 && !(n3_mode & 1)) {
                n3_cp_off = 1;
                fprintf(stderr, "open_ofdm: without the second core's combining: one antenna at 30.72 MS/s\n");
                again = 1;
                continue;
            }
            if (n3_try < 3) {
                n3_next = N3_MODES[++n3_try];
                fprintf(stderr, "open_ofdm: with rate %s and nco %s: trying mode %d\n", (n3_mode & 1) ? "27M" : "30.72M",
                        (n3_mode & 2) ? "+500k" : "stock", n3_next);
                again = 1;
                continue;
            }
#endif
            hook_now = hook_usual(hook_path, hook_now, &swapped);
            if (live_revive(&lctx, &rv, hook_now, detail, &loaded_here) < 0) break;
            again = 1;
            continue;
        }
        const uint8_t first_fmt = first_f->u.h.fmt & IQP_FMT_MASK;
        fprintf(stderr, "open_ofdm: asked flags 0x%08x (6-bit %s), the radio sent fmt %u (%s)\n", (unsigned)r_flags,
                (r_flags & IQP_F_FE66) ? "asked" : "not asked", (unsigned)first_fmt,
                first_fmt == IQP_FMT_IQ66_27M ? "6+6 bits" : first_fmt == IQP_FMT_IQ44_27M ? "4+4 bits" : "other");
        /* One sum or two is the hook's choice (what it sends tells which one runs, also one left by a viewer that was
         * killed): the other one takes the radio to be loaded anew. Once a setting, so that a file that is missing does
         * not go round and round. */
        const int want_pair = band == OFDM_BAND_WIDE ? rx & RX_PAIR : 0;        /* two sums are for the wide band only */
        if (cur_div && eff_bw == 27 && (first_fmt == IQP_FMT_PAIR55) != (want_pair != 0) && swapped != want_pair) {
            swapped = want_pair;
            hook_now = hook_for(hook_path, want_pair);
            if ((first_fmt == IQP_FMT_PAIR55) != (hook_now != hook_path)) {
                radio_done();
                radio_stop();
                fprintf(stderr, "open_ofdm: loading the other hook, %s\n", hook_now);
                rv.n = 0;       /* asked for, no failure: revive.h's tries are for those */
                if (live_revive(&lctx, &rv, hook_now, detail, &loaded_here) < 0) {
                    if (g_stop || hook_now == hook_path) break;
                    hook_now = hook_usual(hook_path, hook_now, &swapped);
                    rv.n = 0;
                    if (live_revive(&lctx, &rv, hook_now, detail, &loaded_here) < 0) break;
                }
                again = 1;
                continue;
            }
        }
        if (first_fmt == IQP_FMT_PAIR55) g_rx = &OFDM_RX[OFDM_RX_V4];      /* only v4 takes it */
        /* the display says what runs, not what was asked for */
        __atomic_store_n(&g_rx_shown, first_fmt == IQP_FMT_PAIR55 ? rx | RX_PAIR : rx & ~RX_PAIR, __ATOMIC_RELAXED);
        radio_stats_t first_st;
        radio_stats(&first_st);
        const uint32_t r_rate = (first_fmt == IQP_FMT_PAIR55 || first_fmt == IQP_FMT_IQ88_27M || first_fmt == IQP_FMT_IQ66_27M || first_fmt == IQP_FMT_IQ44_27M) ? RADIO_RATE_OFDM27 :
                                (first_fmt == IQP_FMT_IQ44_30M) ? RADIO_RATE_OFDM30 : RADIO_RATE_OFDM20;
        const int is_hw27 = (first_st.hw27 != 0u);
        /* Goggles N3: the four combined by the radio's two cores, 4 bits at 30.72 MS/s as one antenna's stream */
        const int is_mrc = !TG_CAPS_WIDE && first_st.mrc != 0u && (first_fmt == IQP_FMT_IQ44_30M || first_fmt == IQP_FMT_IQ44_27M || first_fmt == IQP_FMT_IQ66_27M);   /* 27: on the DSP */
        if ((n3_mode & 1) && !(first_fmt == IQP_FMT_IQ66_27M && is_hw27)) {
            fprintf(stderr, "open_ofdm: the hook did not take 27 MS/s (fmt %u, hw27 %d): without it\n", first_fmt, is_hw27);
            radio_done();
            radio_stop();
            n3_next = n3_mode & 2; n3_try = n3_next ? 2 : 3; again = 1;
            continue;
        }
#if TG_TUNE_LAYOUT == 2 && !TG_CAPS_WIDE
        if (n3_try < 3 || n3_mode) n3_try = 3;  /* this one streams: no more trying, but for the USB below */
#endif
        const char *bw_tag = (first_fmt == IQP_FMT_PAIR55) ? "bw5-30M-pair" : (first_fmt == IQP_FMT_IQ88_27M) ? "bw5-27M-cp88" :
                             (first_fmt == IQP_FMT_IQ66_27M && is_hw27) ? "bw5-27M-hw66" :
                             (first_fmt == IQP_FMT_IQ66_27M && is_mrc) ? "bw5-27M-dsp6" :
                             (first_fmt == IQP_FMT_IQ66_27M && cur_div) ? "bw5-27M-mrc4" :
                             (first_fmt == IQP_FMT_IQ66_27M) ? "bw5-27M-cp66" :
                             (first_fmt == IQP_FMT_IQ44_27M) ? (is_mrc ? "bw5-27M-dsp4" : is_hw27 ? "bw5-27M-hw" : "bw5-27M-cp") :
                             (first_fmt == IQP_FMT_IQ44_30M) ? (is_mrc ? "bw5-30M-mrc4" : "bw5-30M") : "bw5-20M";
        const char *fmt_tag = (first_fmt == IQP_FMT_PAIR55) ? "PAIR55" : (first_fmt == IQP_FMT_IQ88_27M) ? "IQ88" :
                              (first_fmt == IQP_FMT_IQ66_27M) ? "IQ66" : "IQ44";

        /* The radio tunes on a grid of X.5 MHz (nf 2284 = 5470.5 MHz), half a MHz over an OpenOFDM channel: the signal
         * comes at -500 kHz. The Goggles 3's radio moves it back with its NCO (IQP_F_NCO_500K); the N3's has none yet,
         * so the resampler does it (2026-12-20: without, the N3's picture had blocks in fixed places) */
        /* (N3: not when the radio's DSP sent 27 MS/s, it mixed already: fw/hook/fe27_run.h) */
        const double sw_off = (!TG_CAPS_WIDE && !(n3_mode & 2) && !(r_flags & IQP_F_NCO_500K) &&
                               !(first_st.mrc && (first_fmt == IQP_FMT_IQ44_27M || first_fmt == IQP_FMT_IQ66_27M))) ? -500000.0 : 0.0;
        ofdm_frontend_t *fe = g_rx->create(r_rate, sw_off, 8, band);
        ofdm_resampler_t rs;
        if (!fe || ofdm_resampler_init(&rs, r_rate, sw_off, band) < 0) {
            if (fe) g_rx->destroy(fe);
            radio_done();
            radio_stop();
            break;
        }
        rs.frame_mean = (rx & RX_DC) != 0;
        if (g_rx == &OFDM_RX[OFDM_RX_V4] && (rx & RX_LOOK_SHORT)) ofdm_frontend_set_look(fe, LOOK_SHORT);
        lctx.fe = fe;
        __atomic_store_n(&lctx.last_frame_us, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&lctx.shown_frames, 0u, __ATOMIC_RELAXED);

        fe_worker_t wk;
        memset(&wk, 0, sizeof wk);
        pthread_mutex_init(&wk.mu, NULL);
        pthread_cond_init(&wk.cv, NULL);
        wk.cap = ofdm_resampler_capacity(&rs, RADIO_FRAME_MAX);
        pic_worker_t pic;
        memset(&pic, 0, sizeof pic);
        pthread_mutex_init(&pic.mu, NULL);
        pic.lctx = &lctx;
        ps_init(&pic.ps);
        pthread_t pic_th;
        pthread_create(&pic_th, NULL, pic_worker_fn, &pic);
        g_rx->set_row_cb(fe, on_live_row, &pic);
        g_rx->set_doubt(fe, doubt_mode());

        /* Run unpack/DC on run_live main thread (prio 7) so fe_worker_fn (prio 6) only runs fe_track. */
        const int direct_iq44 = 0;
        wk.direct_iq44 = direct_iq44;
        wk.iq_fmt = first_fmt;
        wk.rs = &rs;
        wk.fe = fe;
        wk.pic = &pic;
#if defined(__aarch64__)
        ofdm_pair_rs_init(&wk.pair_rs);
        wk.use_f16 = (!direct_iq44 && rs.up == 1 && rs.down == 1 && rs.cycles_per_sample == 0.0);
#endif
        /* Goggles N3, wideband: 30.72 MS/s resampled to 27 here, where the Goggles 3's radio delivers 27. The decoder
         * still on its half-precision path (the resampler converts its output), the Goggles 3's at 720p60, when the CPU
         * has it; and this thread, which does the resampling, off core 3: there the radio's reader and the decoder's
         * rotation stage are, which it held up (2026-12-20, N3: 19 % of the frames dropped with the queue full) */
        const int resampling = !(rs.up == 1 && rs.down == 1 && rs.cycles_per_sample == 0.0);
        if (!TG_CAPS_WIDE && resampling) {
#if defined(__aarch64__)
            const unsigned long hw = getauxval(AT_HWCAP);
            wk.use_f16 = !direct_iq44 && (first_fmt == IQP_FMT_IQ44_30M || first_fmt == IQP_FMT_IQ66_27M) &&  /* 27 MS/s out */
                         (hw & (1ul << 9)) && (hw & (1ul << 10));                          /* HWCAP_FPHP, HWCAP_ASIMDHP */
#endif
            /* on any core: each pinning tried was worse (2026-12-21, N3). Cores 0 and 1: it held up the tracker,
             * drops 1.9/s. Core 0 alone: something above it there (interrupts, or DJI's own real-time threads) held it
             * up, lag 23-36 ms all through, samples lost at the radio and a picture in two seconds cut short. Where
             * the time goes is in the "cpu" lines (cpu_account.h) */
            pin_core(-1);
        } else {
            pin_core(3);
        }
        fprintf(stderr, "open_ofdm: decoder %s, resampling %s\n", wk.use_f16 ? "f16" : "f32", resampling ? "here" : "none");
        for (int s = 0; s < FE_Q_SLOTS; s++) {
            if (direct_iq44) wk.iq_buf[s] = (uint8_t *)malloc(RADIO_FRAME_MAX);
#if defined(__aarch64__)
            else if (wk.use_f16) wk.buf_f16[s] = (ofdm_cf16_t *)malloc(wk.cap * sizeof(ofdm_cf16_t));
#endif
            else wk.buf[s] = (ofdm_cf_t *)malloc(wk.cap * sizeof(ofdm_cf_t));
        }
        pthread_t fe_th;
        pthread_create(&fe_th, NULL, fe_worker_fn, &wk);

        uint64_t last_ui = 0, last_log = now_us(), last_hud = last_log, last_agc = last_log;     /* last_agc: agc_flown.h's */
        static agc_t agc;
        uint32_t gains = 0, low = 0, clipped = 0;   /* changes; frames since the last log line under 160 and clipping */
        agc_reset(&agc, last_log);
        uint32_t last_peak = 0, usb_frames = 0, prev_usb = 0;
        int last_sample_gain = cur_gain;
        uint32_t last_sample_epoch = 0, last_frame_lost = 0;
        uint64_t last_sample_t_us = 0, no_frame_since = 0, last_no_frame_log = 0;
        enum { RX_TRACE_HISTORY = 8 };
        rx_trace_sample_t trace_history[RX_TRACE_HISTORY] = { { 0 } };
        unsigned trace_next = 0, trace_count = 0;
        int trace_last_lock = -1, trace_ever_locked = 0, trace_active = 0, trace_clip_seen = 0, trace_counters_seen = 0;
        uint32_t trace_last_clip_mask = 0;
        uint32_t trace_gain_again = 0, trace_radio_overruns = 0, trace_qdrop = 0;
        uint64_t trace_ring_lost = 0, trace_paused = 0, trace_dropped = 0;
        uint64_t trace_until = 0;
        link_evm_t evm_was = { { 0 } };
#if TG_CP_LAYOUT == 2
        double iq_prev[21] = { 0 };
#endif
#if TG_TUNE_LAYOUT == 2
        uint32_t last_clip_mask = 0u;
        int last_mrc = 0;
#endif
        uint32_t lag_max = 0;       /* us, since the last log line */
        unsigned feq_max = 0;
        block_late_t late; memset(&late, 0, sizeof late);
        uint64_t us_unpack = 0, n_unpack = 0;
        double n_syms = 0.0, syms_all = 0.0;
        doubt_guard_t dguard;
        dg_init(&dguard);
        __atomic_store_n(&g_doubt_low, 0, __ATOMIC_RELAXED);
        ofdm_status_t cost_was; memset(&cost_was, 0, sizeof cost_was);
        int checked_start = 0;
        write_home_status("amber", "Searching", detail, "Search", 0);
        uint64_t locked_us = now_us();
        static FILE *dump;
        static int dumped;
        static uint64_t dump_bytes, dump_limit;
        if (!dumped && getenv("OFDM_DUMP")) {
            dump = fopen(getenv("OFDM_DUMP"), "wb");
            dumped = 1;
            long mb = getenv("OFDM_DUMP_MB") ? atol(getenv("OFDM_DUMP_MB")) : 16L;
            if (mb < 1L) mb = 1L;
            if (mb > 512L) mb = 512L;
            dump_limit = (uint64_t)mb << 20;
        }
        int cur_ant = cur_div ? (int)((first_f->u.h.fmt >> 4) & 3u) : ant;
        /* the decoder's EVM by antenna, since the tune: from 0.5 s after a switch on (its average still has the other's) */
        double aevm_sum[4] = { 0 };
        unsigned aevm_n[4] = { 0 };
        float aevm_rs[4] = { 0 }, aevm_rn[4] = { 0 };      /* decaying sums: how each antenna decodes lately */
        uint64_t doubt_t0 = 0, doubt_chk = 0;
        uint64_t ant_since = now_us();
        ant = cur_ant;
        int pending_ant_sw = 0, div_restart = 0, radio_dead = 0;
        unsigned strange = 0;       /* frames in a row in a format that this tune is not for */
        const uint64_t stream_t0 = now_us();
        uint32_t drops_3s = 0; int drops_seen = 0;     /* the decode queue's drops at 3 s, for the 6 s check */
        /* the 4-bit samples as they come (IQP_FMT_IQ44_*), every 31st: rms in steps (from the cell centres), how many at
         * -8 or +7 (clipped), and the radio's shift. For the 2 s line */
        double q44_ss = 0.0; uint64_t q44_n = 0, q44_clip = 0; unsigned q44_sh = 0, q44_pk = 0;
        __atomic_store_n(&g_hud_combined, (first_fmt == IQP_FMT_IQ66_27M && cur_div && !is_hw27) || is_mrc, __ATOMIC_RELAXED);
        /* Combined, the receivers' DC offsets come out weighted, and the weights change every 1.6 ms (and the level with the
         * shift, any frame): a DC average over 64 blocks (9.7 ms) lagged each step, and the decoder saw it as a carrier at
         * 0 Hz (2026-12-20 17:22, N3: up to 5 dB over the signal's carriers in the spectrum, at 24 dB gain). 4 blocks: 0.6 ms */
        rs.dc_k = !TG_CAPS_WIDE && __atomic_load_n(&g_hud_combined, __ATOMIC_RELAXED) ? 4 : 0;     /* the Goggles 3: 64 blocks as flown */
        fprintf(stderr, "open_ofdm: receiver %s%s%s%s\n", g_rx->name, rx & RX_DC ? ", DC per frame" : "", rx & RX_LOOK_SHORT ? ", looks ahead less" : "",
                rx & RX_ANT_FAST && cur_div && first_fmt == IQP_FMT_IQ66_27M && !is_hw27 ? ", antenna weights every frame" : "");
        fprintf(stderr, "open_ofdm: tuned %d MHz (%s, %.2f MS/s %s, %s, nco=%d, sw shift %+.0f kHz, gain %d dB, %s antenna %d)\n",
                freq_mhz, ofdm_band_name(band), (double)r_rate / 1e6, fmt_tag, bw_tag,
                (r_flags & IQP_F_NCO_500K) ? 1 : 0, -sw_off / 1000.0, cur_gain,
                cur_div ? (is_hw27 || eff_bw == 20 || eff_bw == 30 ? "div" : "quad") : "single", ant);

        uint64_t loop_t = now_us(), loop_gap = 0, osdlog_us = 0;    /* for the log: the longest pass, the OSD line's time */
        while (!g_stop) {
            {
                const uint64_t t = now_us();
                if (t - loop_t > loop_gap) loop_gap = t - loop_t;
                loop_t = t;
            }
            int delta = __atomic_exchange_n(&g_ch_delta, 0, __ATOMIC_RELAXED);
            if (delta != 0) {
                ch_idx = ofdm_ch_step(ch_idx, delta);
                freq_mhz = OFDM_CH[ch_idx].freq_mhz;
                ch_notice_set(ch_idx);
                break; /* retune */
            }
            if (__atomic_exchange_n(&g_div_changed, 0, __ATOMIC_RELAXED)) { div_restart = 1; break; }
            if (__atomic_load_n(&g_rx_want, __ATOMIC_RELAXED) != rx) { div_restart = 1; break; }
            if (g_test.cal == 2 && now_us() - stream_t0 >= 20000000u) { div_restart = 1; break; }   /* the cal cycle's next */
            if (g_test.cal == 3 && !g_trim.done && g_trim.lines >= 4u && now_us() - stream_t0 >= 12000000u) {
                g_trim.done = 1;
                if (iq_trim_step() && g_trim.steps < 3) { g_trim.steps++; div_restart = 1; break; }
            }
            if (!drops_seen && now_us() - stream_t0 >= 3000000u) { drops_3s = wk.drops; drops_seen = 1; }
            if (((n3_mode & 1) || is_mrc || (!TG_CAPS_WIDE && first_fmt == IQP_FMT_IQ66_27M)) && !n3_kept && now_us() - stream_t0 >= 6000000u) {
                /* 6 s in: did the USB keep up with 40.5 MB/s? More than 1 % of the samples lost to the ring: back to 30.72 */
                radio_stats_t ust;
                radio_stats(&ust);
                const double lost = (double)(ust.ring_lost - first_st.ring_lost), want = (is_mrc ? 30.72e6 : 27e6) * (double)(now_us() - stream_t0) * 1e-6;
                fprintf(stderr, "open_ofdm: %s after 6 s: %.2f %% of the samples lost to the ring, %u overruns\n",
                        is_mrc ? "four combined" : "27 MS/s", 100.0 * lost / want, ust.overruns - first_st.overruns);
                const uint32_t qd = drops_seen ? wk.drops - drops_3s : 0u;
                if (is_mrc && first_fmt == IQP_FMT_IQ66_27M) {
                    /* 6+6 bits: the ring (radio, USB) and the decode queue (this CPU) both had to keep up, 3..6 s */
                    /* (6+6 bits always, no way back to 4+4: only told) */
                    fprintf(stderr, "open_ofdm: 6-bit samples %s (%.2f %% lost, %u queue drops in 3 s)\n",
                            (lost > 0.01 * want || qd > 6u) ? "did NOT keep up" : "kept up", 100.0 * lost / want, qd);
                } else if (lost > 0.01 * want) {
                    if (n3_mode & 1) n3_next = n3_mode & 2;
                    else { n3_cp_off = 1; fprintf(stderr, "open_ofdm: the radio did not keep up: one antenna at 30.72 MS/s\n"); }
                    div_restart = 1; break;
                }
                n3_kept = 1;
            }
            if (!TG_CAPS_WIDE && cur_div && !is_mrc && first_fmt != IQP_FMT_IQ66_27M && now_us() - doubt_chk >= 1000000u) {
                /* The choice of one antenna by how it decodes, all the time: the hook picks by level, and the antenna that
                 * decodes 3 dB worse than the best of the last ~30 reads counts 12 dB less, from the next request on (no
                 * restart). It is let off after 30 s, or when it has caught up to 1.5 dB, and tried again. */
                const uint64_t now = now_us();
                doubt_chk = now;
                int best = -1, worst = -1;
                for (int a = 0; a < 4; a++) {
                    if (aevm_rn[a] < 8.0f) continue;
                    const float e = aevm_rs[a] / aevm_rn[a];
                    if (best < 0 || e < aevm_rs[best] / aevm_rn[best]) best = a;
                    if (worst < 0 || e > aevm_rs[worst] / aevm_rn[worst]) worst = a;
                }
                const float gap = best >= 0 && worst != best ? aevm_rs[worst] / aevm_rn[worst] - aevm_rs[best] / aevm_rn[best] : 0.0f;
                if (n3_doubt >= 0 && (now - doubt_t0 > 30000000u || (best >= 0 && aevm_rn[n3_doubt] >= 8.0f &&
                        aevm_rs[n3_doubt] / aevm_rn[n3_doubt] - aevm_rs[best] / aevm_rn[best] < 1.5f))) {
                    fprintf(stderr, "open_ofdm: antenna %d counts fully in the choice again\n", n3_doubt);
                    aevm_rs[n3_doubt] = aevm_rn[n3_doubt] = 0.0f;
                    n3_doubt = -1;
                    radio_doubt(-1);
                } else if (gap > 3.0f && worst != n3_doubt) {
                    n3_doubt = worst;
                    doubt_t0 = now;
                    radio_doubt(worst);
                    fprintf(stderr, "open_ofdm: antenna %d decodes %.1f dB worse than %d lately: it counts 12 dB less in the choice\n",
                            worst, gap, best);
                }
            }
            if (N3_ANT_TEST && ant_test < 5 && now_us() - stream_t0 >= (ant_test ? N3_ANT_TEST_STEP_US : N3_ANT_TEST_US)) {
                ant_test++;
                ant_force = ant_test <= 4 ? ant_test - 1 : -1;
                if (ant_force < 0) fprintf(stderr, "open_ofdm: antenna test over: diversity again\n");
                again = 1; div_restart = 1; break;
            }
            if (filter_ab == 1 && now_us() - stream_t0 >= FILTER_AB_US) {
                fprintf(stderr, "open_ofdm: switching to the wide receive filter\n");
                filter_ab = 2; div_restart = 1; break;
            }
            radio_frame_t *f = first_f ? first_f : radio_next(250);
            first_f = NULL;
            if (f && (f->u.h.fmt & IQP_FMT_MASK) >= IQP_FMT_IQ44_20M && (f->u.h.fmt & IQP_FMT_MASK) <= IQP_FMT_IQ44_27M && f->body) {
                for (uint32_t k = 0; k < f->u.h.n; k += 31u) {
                    const int iv = (int8_t)(f->body[k] & 0xf0u) >> 4, qv = (int8_t)((f->body[k] & 0x0fu) << 4) >> 4;
                    q44_ss += (iv + 0.5) * (iv + 0.5) + (qv + 0.5) * (qv + 0.5);
                    q44_clip += (iv == -8 || iv == 7) + (qv == -8 || qv == 7);
                    q44_n += 2u;
                }
                q44_sh = f->u.h.shift; q44_pk = (unsigned)(f->u.h.peak >> f->u.h.shift);
            } else if (f && (f->u.h.fmt & IQP_FMT_MASK) == IQP_FMT_IQ66_27M && f->body) {
                /* the same for 6+6 bits (2 samples in 3 bytes): rms and clipped in 6-bit steps ("q66") */
                for (uint32_t k = 0; k + 1u < f->u.h.n; k += 62u) {
                    const uint8_t *p = f->body + (k >> 1) * 3u;
                    const int iv = (int8_t)(p[0] << 2) >> 2, qv = (int8_t)(((p[0] >> 6) | (p[1] << 2)) << 2) >> 2;
                    q44_ss += (iv + 0.5) * (iv + 0.5) + (qv + 0.5) * (qv + 0.5);
                    q44_clip += (iv == -32 || iv == 31) + (qv == -32 || qv == 31);
                    q44_n += 2u;
                }
                q44_sh = f->u.h.shift; q44_pk = (unsigned)(f->u.h.peak >> f->u.h.shift);
            }
            if (f) {
                no_frame_since = 0;
                last_no_frame_log = 0;
                const uint64_t lag = now_us() - f->t_us;     /* how far behind the USB reader this thread is */
                if (lag > lag_max) lag_max = (uint32_t)lag;
                const unsigned q = wk.wr - __atomic_load_n(&wk.rd, __ATOMIC_ACQUIRE);
                if (q > feq_max) feq_max = q;
                bl_block(&late, f->t_us, f->u.h.n, f->u.h.lost, (double)r_rate * 1e-6);
                n_syms += f->u.h.n * (ofdm_band_msps(band) * 1e6 / r_rate) / OFDM_T;
                syms_all += f->u.h.n * (ofdm_band_msps(band) * 1e6 / r_rate) / OFDM_T;
            }
            if (!f) {
                radio_stats_t rst;
                radio_stats(&rst);
                if (rst.failed) {
                    fprintf(stderr, "open_ofdm: radio stream failed (frames=%u restarts=%u)\n", rst.frames, rst.restarts);
                    radio_dead = 1;
                    break;
                }
                /* not one sample: the last picture stands still and must not pass for a live one */
                const uint64_t t = now_us(), shown_at = __atomic_load_n(&lctx.last_frame_us, __ATOMIC_ACQUIRE);
                if (!no_frame_since) no_frame_since = t;
                if (t - no_frame_since >= 250000u && (!last_no_frame_log || t - last_no_frame_log >= 1000000u)) {
                    ofdm_status_t silent_st;
                    g_rx->status(fe, &silent_st);
                    rx_trace_sample_t silent = rx_trace_capture(t, &silent_st, &rst, cur_gain, cur_gain,
                                                                 last_peak, last_sample_gain, last_sample_epoch,
                                                                 last_frame_lost, last_sample_t_us, clipped, wk.drops,
                                                                 wk.wr - __atomic_load_n(&wk.rd, __ATOMIC_ACQUIRE), &lctx);
                    rx_trace_write(silent.picture_seen && silent.picture_age_us >= RX_TRACE_PICTURE_GAP_US
                                       ? "picture-gap" : "radio-silence",
                                   "no-radio-frame", &silent);
                    last_no_frame_log = t;
                }
                if (t > shown_at && t - shown_at >= 700000u && t - last_ui >= 250000u) {
                    last_ui = t;
                    status_unless_held(&lctx, "Picture lost", HUD_RED, "The radio went silent - waiting for it...", NULL);
                }
                continue;
            }
            uint16_t n = f->u.h.n;
            last_peak = f->u.h.peak;
            const uint32_t epoch = f->gain_epoch;
            last_sample_gain = f->gain;
            last_sample_epoch = epoch;
            last_frame_lost = f->u.h.lost;
            last_sample_t_us = f->t_us;
            low += last_peak < 160u; clipped += last_peak >= AGC_CLIP;
            usb_frames++;
            if (!checked_start && usb_frames == 256u) {
                checked_start = 1;
                radio_stats_t rst;
                radio_stats(&rst);
                if (!retried_ring && rst.packed && rst.ring_lost * 4u > rst.packed) {
                    fprintf(stderr, "open_ofdm: high initial ring loss (%.0f%%), restarting stream\n",
                            rst.ring_lost * 100.0 / (double)(rst.packed + rst.ring_lost));
                    again = 1;
                    retried_ring = 1;
                    radio_done();
                    break;
                }
            }
            const size_t plen = iqp_payload_bytes(f->u.h.fmt, n);
#if defined(__aarch64__)
            const int takes = first_fmt == IQP_FMT_PAIR55 ? wk.use_f16 && ofdm_pair_takes(f->u.h.fmt, n, wk.cap / 2u)
                                                          : (f->u.h.fmt & IQP_FMT_MASK) != IQP_FMT_PAIR55;
#else
            const int takes = (f->u.h.fmt & IQP_FMT_MASK) != IQP_FMT_PAIR55;
#endif
            if (!takes) {                       /* left out; if it stays so the channel is tuned anew, for what comes now */
                const unsigned is = f->u.h.fmt & IQP_FMT_MASK;
                radio_done();
                wk.drops++;
                if (++strange < 256u) continue;
                fprintf(stderr, "open_ofdm: the radio sends format %u, tuned for %u: tuning anew\n", is, first_fmt);
                again = 1;
                break;
            }
            strange = 0;
            if (cur_div) {
                const int new_ant = (int)((f->u.h.fmt >> 4) & 3u);
                if (new_ant != cur_ant) {
                    const int old_ant = cur_ant;
                    cur_ant = ant = new_ant;
                    ant_since = now_us();
                    if (((first_fmt != IQP_FMT_IQ66_27M && first_fmt != IQP_FMT_PAIR55) || is_hw27) && !is_mrc) {
                        fprintf(stderr, "open_ofdm: antenna switch %d -> %d\n", old_ant, new_ant);
                        ofdm_resampler_reset_dc(&rs);
                        pending_ant_sw = 1;
                    }
                    ofdm_status_t ast_sw;
                    g_rx->status(fe, &ast_sw);
                    hud_update_state(last_peak, cur_gain, ant, ast_sw.locked, ast_sw.mode, ast_sw.evm_db, ch_idx);
                }
            }
            uint64_t now = now_us();
            if (g_iq_live) iq_tap_frame(f->u.bytes, (uint32_t)(sizeof(struct iqp_frame_hdr) + plen), lctx.freq_mhz, cur_gain);
            if (dump && (dump_bytes > 0u ||
                         (now - lctx.tuned_us >= 800000u && f->u.h.peak >= 200u && f->u.h.peak <= 1350u) ||
                         (now - lctx.tuned_us >= 1500000u && f->u.h.peak >= 150u))) {
                const size_t wlen = sizeof(struct iqp_frame_hdr) + plen;
                if (fwrite(f->u.bytes, 1, wlen, dump) == wlen) dump_bytes += wlen;
                if (dump_bytes >= dump_limit) {
                    fclose(dump);
                    dump = NULL;
                    fprintf(stderr, "open_ofdm: dump done (%llu MiB)\n", (unsigned long long)(dump_bytes >> 20));
                }
            }

            int full = (wk.wr - __atomic_load_n(&wk.rd, __ATOMIC_ACQUIRE)) >= FE_Q_SLOTS;
            unsigned slot = wk.wr % FE_Q_SLOTS;
            if (!full) {
                const uint64_t unpack0 = now_us();
                wk.ant_changed[slot] = (uint8_t)pending_ant_sw;
                wk.came_us[slot] = f->t_us;
                pending_ant_sw = 0;
                if (direct_iq44) {
                    memcpy(wk.iq_buf[slot], f->u.bytes + sizeof(struct iqp_frame_hdr), plen);
                    wk.len[slot] = n;
                    wk.iq_shift[slot] = f->u.h.shift;
#if defined(__aarch64__)
                } else if (first_fmt == IQP_FMT_PAIR55) {
                    memcpy(&wk.pair_w[slot], f->u.bytes + sizeof(struct iqp_frame_hdr), sizeof wk.pair_w[slot]);
                    wk.len[slot] = ofdm_pair_resample(&wk.pair_rs, f->u.bytes + sizeof(struct iqp_frame_hdr) + sizeof wk.pair_w[slot], n,
                                                      wk.buf_f16[slot], wk.buf_f16[slot] + wk.cap / 2u);
                } else if (wk.use_f16) {
                    const uint8_t sfmt = f->u.h.fmt & IQP_FMT_MASK;
                    wk.len[slot] = IQP_IS_IQ88(sfmt)
                                 ? ofdm_resampler_process_iq88_f16(&rs, f->u.bytes + sizeof(struct iqp_frame_hdr), n, f->u.h.shift, wk.buf_f16[slot])
                                 : (sfmt == IQP_FMT_IQ66_27M)
                                 ? ofdm_resampler_process_iq66_f16(&rs, f->u.bytes + sizeof(struct iqp_frame_hdr), n, f->u.h.shift, wk.buf_f16[slot])
                                 : ofdm_resampler_process_iq44_f16(&rs, f->u.bytes + sizeof(struct iqp_frame_hdr), n, f->u.h.shift, wk.buf_f16[slot]);
#endif
                } else {
                    const uint8_t sfmt = f->u.h.fmt & IQP_FMT_MASK;
                    wk.len[slot] = IQP_IS_IQ88(sfmt)
                                 ? ofdm_resampler_process_iq88(&rs, f->u.bytes + sizeof(struct iqp_frame_hdr), n, f->u.h.shift, wk.buf[slot])
                                 : (sfmt == IQP_FMT_IQ66_27M)
                                 ? ofdm_resampler_process_iq66(&rs, f->u.bytes + sizeof(struct iqp_frame_hdr), n, f->u.h.shift, wk.buf[slot])
                                 : ofdm_resampler_process_iq44(&rs, f->u.bytes + sizeof(struct iqp_frame_hdr), n, f->u.h.shift, wk.buf[slot]);
                }
                radio_done();
                us_unpack += now_us() - unpack0; n_unpack++;
                __atomic_store_n(&wk.wr, wk.wr + 1u, __ATOMIC_SEQ_CST);
                /* (both in one order for all: an acquiring load may pass the store before it, and the worker slept on) */
                if (__atomic_load_n(&wk.fe_waits, __ATOMIC_SEQ_CST)) {
                    pthread_mutex_lock(&wk.mu);
                    pthread_cond_signal(&wk.cv);
                    pthread_mutex_unlock(&wk.mu);
                }
            } else {
                radio_done();
                wk.drops++;
            }

            /* Periodic HUD snapshot (150 ms); the gain follows every frame (agc.h). */
            ofdm_status_t ast;
            int have_ast = 0;
            if (now - last_hud >= 150000u) {
                last_hud = now;
                cells_rec_meta(doubt_mode() ? conceal_marks() : -1, -2, NULL);
#if TG_TUNE_LAYOUT == 2
                const int cells_on = __atomic_load_n(&g_cells, __ATOMIC_RELAXED), avi_on = __atomic_load_n(&g_avi, __ATOMIC_RELAXED);
                cells_rec_poll(cells_wish, cells_on && !avi_on);
                avi_rec_poll(cells_wish, cells_on && avi_on);
#else
                cells_rec_poll(cells_wish, __atomic_load_n(&g_cells, __ATOMIC_RELAXED));
#endif
                g_rx->set_doubt(fe, doubt_mode());
                g_rx->status(fe, &ast);
                have_ast = 1;
                if (rx_grades() && (__atomic_load_n(&g_conceal, __ATOMIC_RELAXED) || __atomic_load_n(&g_hide, __ATOMIC_RELAXED))) {
                    const int turn = dg_step(&dguard, now, wk.drops, ast.eq_us, (uint64_t)syms_all);
                    if (turn) {
                        __atomic_store_n(&g_doubt_low, dguard.low, __ATOMIC_RELAXED);
                        g_rx->set_doubt(fe, doubt_mode());
                        fprintf(stderr, "open_ofdm: doubts %s (equalizer %s, fall %u, next calm %.1f s)\n", turn > 0 ? "graded -> sign" : "sign -> graded",
                                turn > 0 ? "behind" : "has time", dguard.falls, dguard.need * DG_WINDOW_US * 1e-6);
                    }
                } else if (dguard.started) {
                    dg_init(&dguard);
                    __atomic_store_n(&g_doubt_low, 0, __ATOMIC_RELAXED);
                }
                radio_stats_t hrst;
                radio_stats(&hrst);
#if TG_TUNE_LAYOUT == 2
                last_mrc = (int)hrst.mrc;
                last_clip_mask = hrst.mrc_w & 0x0fu;
                if (g_test.gain4 && hrst.mrc &&
                    n3_gain4_agc_step(&gain4_agc, last_clip_mask, now)) {
                    int ant_db[4];
                    n3_gain4_agc_targets(&gain4_agc, cur_gain, RADIO_GAIN_MIN, ant_db);
                    radio_gain4(cur_gain, ant_db);
                    gains++;
                    fprintf(stderr, "open_ofdm: N3 per-antenna gain: clipped=%x dB=%d,%d,%d,%d\n",
                            last_clip_mask, ant_db[0], ant_db[1], ant_db[2], ant_db[3]);
                }
#endif
                rx_trace_sample_t trace_sample = rx_trace_capture(now, &ast, &hrst, cur_gain, cur_gain,
                                                                   last_peak, last_sample_gain, last_sample_epoch,
                                                                   last_frame_lost, last_sample_t_us, clipped, wk.drops,
                                                                   wk.wr - __atomic_load_n(&wk.rd, __ATOMIC_ACQUIRE), &lctx);
                const int was_ever_locked = trace_ever_locked;
                const int lock_changed = trace_last_lock >= 0 && trace_last_lock != ast.locked;
                const int first_lock = trace_last_lock < 0 && ast.locked;
                const int clip_changed = trace_clip_seen && trace_sample.clip_mask != trace_last_clip_mask;
                const int picture_gap = trace_sample.picture_seen &&
                                        trace_sample.picture_age_us >= RX_TRACE_PICTURE_GAP_US;
                trace_clip_seen = 1;
                trace_last_clip_mask = trace_sample.clip_mask;
                const int gain_setting_lost = trace_counters_seen && trace_sample.gain_again > trace_gain_again;
                const int counters_changed = trace_counters_seen &&
                    (gain_setting_lost || trace_sample.radio_overruns != trace_radio_overruns ||
                     trace_sample.ring_lost != trace_ring_lost || trace_sample.paused != trace_paused ||
                     trace_sample.qdrop != trace_qdrop || trace_sample.dropped != trace_dropped);
                trace_counters_seen = 1;
                trace_gain_again = trace_sample.gain_again;
                trace_radio_overruns = trace_sample.radio_overruns;
                trace_ring_lost = trace_sample.ring_lost;
                trace_paused = trace_sample.paused;
                trace_qdrop = trace_sample.qdrop;
                trace_dropped = trace_sample.dropped;
                if (ast.locked) trace_ever_locked = 1;
                const int degraded = trace_ever_locked &&
                                     (!ast.locked || last_peak < 200u || last_peak >= AGC_CLIP ||
                                      clip_changed || counters_changed || picture_gap ||
                                      (ast.frames && ast.evm_db > -12.0));
                const int trigger = lock_changed || first_lock || degraded;
                const char *trace_reason = lock_changed ? (ast.locked ? "reacquired" : "lost")
                                         : first_lock ? "first-lock"
                                         : !ast.locked ? "unlocked"
                                         : picture_gap ? "picture-gap"
                                         : last_peak < 200u ? "low-peak"
                                         : clip_changed ? "clip-mask-change"
                                         : gain_setting_lost ? "gain-setting-lost"
                                         : counters_changed ? "radio-or-queue-counter"
                                         : last_peak >= AGC_CLIP ? "high-peak"
                                         : trigger ? "evm-degraded" : "followup";
                if (lock_changed && ast.locked && !was_ever_locked) trace_reason = "first-lock";
                if (trigger && !trace_active) {
                    rx_trace_history(trace_history, RX_TRACE_HISTORY, trace_next, trace_count, trace_reason);
                    trace_active = 1;
                }
                if (trigger) trace_until = now + 1200000u;
                if (trace_active && (now <= trace_until || !ast.locked || degraded))
                    rx_trace_write(lock_changed || first_lock ? "transition" : trigger ? "suspect" : "watch",
                                   trace_reason, &trace_sample);
                if (trace_active && !trigger && ast.locked && now > trace_until) trace_active = 0;
                trace_last_lock = ast.locked;
                trace_history[trace_next] = trace_sample;
                trace_next = (trace_next + 1u) % RX_TRACE_HISTORY;
                if (trace_count < RX_TRACE_HISTORY) trace_count++;
                for (int a = 0; a < 4; a++) __atomic_store_n(&g_hud_ant_pwr[a], hrst.ant_pwr[a], __ATOMIC_RELAXED);
                hud_update_state(last_peak, cur_gain, ant, ast.locked, ast.mode, ast.evm_db, ch_idx);
                if (ast.locked && ant >= 0 && ant < 4 && now - ant_since >= 500000u && ast.evm_db < 0.0f) {
                    aevm_sum[ant] += ast.evm_db;
                    aevm_n[ant]++;
                    aevm_rs[ant] = aevm_rs[ant] * 0.97f + ast.evm_db;       /* the recent, for the choice: about 30 reads */
                    aevm_rn[ant] = aevm_rn[ant] * 0.97f + 1.0f;
                }
                if (__atomic_exchange_n(&g_rec_dirty, 0, __ATOMIC_RELAXED)) last_log = 0;
                if (ast.locked && ast.frames >= BAND_FRAMES) band_memo_seen(&memo, freq_mhz, band);
                if (ast.locked && ast.frames) {
                    const uint64_t ol0 = now_us();
                    osd_to_log(g_rx->osd(fe), now);
                    if (now_us() - ol0 > osdlog_us) osdlog_us = now_us() - ol0;
                    const int down = osd_disarmed(g_rx->osd(fe));
                    if (down || __atomic_load_n(&g_ground, __ATOMIC_RELAXED) >= 0) __atomic_store_n(&g_ground, down, __ATOMIC_RELAXED);
                    __atomic_store_n(&g_armed, armed_step(&armed, g_rx->osd(fe), freq_mhz, now), __ATOMIC_RELAXED);
                }
                if (!__atomic_load_n(&g_rec_by_osd, __ATOMIC_RELAXED)) g_rec_switch = (rec_switch_t){ -1, -1, 0 };
                else if (ast.locked && rec_switch_step(&g_rec_switch, rec_switch_read(g_rx->osd(fe)), 3)) {
                    fprintf(stderr, "open_ofdm: record switch %s\n", g_rec_switch.is ? "on" : "off");
                    last_log = 0;       /* the status file now, not in 2 s */
                }
                __atomic_store_n(&g_hud_rec_sw, g_rec_switch.is, __ATOMIC_RELAXED);
            }
            if (agc_flown_path(rx_id == OFDM_RX_FLOWN, TG_CAPS_WIDE)) {   /* N3 uses the shared AGC path; the Flown policy applies on wide-capability builds. */
                if (!have_ast && agc_flown_asks(last_peak, now - last_agc)) {
                    g_rx->status(fe, &ast);
                    have_ast = 1;
                }
                if (have_ast && agc_flown_due(last_peak, now - last_agc, ast.locked)) {
                    last_agc = now;
                    const int old_gain = cur_gain;
                    const int ng = agc_flown_gain(last_peak, ast.locked, cur_gain, RADIO_GAIN_MIN, 35);
                    if (ast.locked) locked_us = now;
                    else if (now - locked_us > 3000000u) {
                        radio_stats_t rrst;
                        radio_stats(&rrst);
                        rx_trace_sample_t rs = rx_trace_capture(now, &ast, &rrst, cur_gain, cur_gain,
                                                                 last_peak, last_sample_gain, last_sample_epoch,
                                                                 last_frame_lost, last_sample_t_us, clipped, wk.drops,
                                                                 wk.wr - __atomic_load_n(&wk.rd, __ATOMIC_ACQUIRE), &lctx);
                        rx_trace_write("stream-restart", "no-lock-3s", &rs);
                        again = 1;
                        break;
                    }
                    if (ng != cur_gain) {
                        cur_gain = ng;
#if TG_TUNE_LAYOUT == 2
                        if (g_test.gain4) {
                            int ant_db[4];
                            n3_gain4_agc_targets(&gain4_agc, cur_gain, RADIO_GAIN_MIN, ant_db);
                            radio_gain4(cur_gain, ant_db);
                        } else
#endif
                            radio_gain(cur_gain);
                        gains++;
                        radio_stats_t grst;
                        radio_stats(&grst);
                        rx_trace_sample_t gs = rx_trace_capture(now, &ast, &grst, cur_gain, old_gain,
                                                                 last_peak, last_sample_gain, last_sample_epoch,
                                                                 last_frame_lost, last_sample_t_us, clipped, wk.drops,
                                                                 wk.wr - __atomic_load_n(&wk.rd, __ATOMIC_ACQUIRE), &lctx);
                        const uint32_t high = ast.locked ? 1550u : 1200u;
                        const uint32_t low_peak = ast.locked ? 250u : 200u;
                        const char *why = last_peak >= 1850u ? "peak-clip"
                                        : last_peak > high ? "peak-high"
                                        : last_peak < low_peak ? "peak-low" : "threshold";
                        if (!trace_active) {
                            rx_trace_history(trace_history, RX_TRACE_HISTORY, trace_next, trace_count, why);
                            trace_active = 1;
                        }
                        trace_until = now + 1200000u;
                        rx_trace_write(ng > old_gain ? "agc-up" : "agc-down", why, &gs);
                    }
                }
            } else {
                const int proposed_ng = agc_step(&agc, last_peak, epoch, now, cur_gain, RADIO_GAIN_MIN, 35);
                int ng = proposed_ng;
                int limited_gain_up = 0;
                ofdm_status_t agc_st;
                int have_agc_st = 0;
                if (!TG_CAPS_WIDE && ng > cur_gain) {      /* N3: at most 3 dB up a step; the Goggles 3 as flown */
                    g_rx->status(fe, &agc_st);
                    have_agc_st = 1;
                    ng = agc_limit_gain_step(cur_gain, ng);
                    limited_gain_up = ng < proposed_ng;
                }
                /* When only a subset of antennas clips under N3 gain4, let per-antenna backoff handle them
                 * instead of dropping the shared gain of clean antennas; otherwise rebase atten_db. */
                int apply_shared = (ng != cur_gain);
#if TG_TUNE_LAYOUT == 2
                if (apply_shared && g_test.gain4 && last_mrc && ng < cur_gain &&
                    last_clip_mask != 0u && last_clip_mask != 0x0fu) {
                    apply_shared = 0;
                }
#endif
                if (apply_shared) {
                    const int old_gain = cur_gain;
                    const int delta_db = ng - cur_gain;
                    cur_gain = ng;
#if TG_TUNE_LAYOUT == 2
                    if (g_test.gain4) {
                        n3_gain4_agc_rebase(&gain4_agc, delta_db);
                        int ant_db[4];
                        n3_gain4_agc_targets(&gain4_agc, cur_gain, RADIO_GAIN_MIN, ant_db);
                        radio_gain4(cur_gain, ant_db);
                    } else
#endif
                        radio_gain(cur_gain);
                    gains++;
                    if (!have_agc_st) {
                        if (have_ast) agc_st = ast;
                        else g_rx->status(fe, &agc_st);
                    }
                    radio_stats_t grst;
                    radio_stats(&grst);
                    rx_trace_sample_t gs = rx_trace_capture(now, &agc_st, &grst, cur_gain, old_gain,
                                                             last_peak, last_sample_gain, last_sample_epoch,
                                                             last_frame_lost, last_sample_t_us, clipped, wk.drops,
                                                             wk.wr - __atomic_load_n(&wk.rd, __ATOMIC_ACQUIRE), &lctx);
                    if (!trace_active) {
                        rx_trace_history(trace_history, RX_TRACE_HISTORY, trace_next, trace_count, "shared-agc");
                        trace_active = 1;
                    }
                    trace_until = now + 1200000u;
                    rx_trace_write(ng > old_gain ? "agc-up" : "agc-down",
                                   limited_gain_up ? "shared-agc-step-limit" : "shared-agc", &gs);
                }
                if (have_ast) {
                    if (ast.locked) locked_us = now;
                    else if (now - locked_us > 3000000u) {
                        radio_stats_t rrst;
                        radio_stats(&rrst);
                        rx_trace_sample_t rs = rx_trace_capture(now, &ast, &rrst, cur_gain, cur_gain,
                                                                 last_peak, last_sample_gain, last_sample_epoch,
                                                                 last_frame_lost, last_sample_t_us, clipped, wk.drops,
                                                                 wk.wr - __atomic_load_n(&wk.rd, __ATOMIC_ACQUIRE), &lctx);
                        rx_trace_write("stream-restart", "no-lock-3s", &rs);
                        again = 1;
                        break;
                    }
                }
            }
            const uint64_t now_ui = now_us();
            const uint64_t last_f = __atomic_load_n(&lctx.last_frame_us, __ATOMIC_ACQUIRE);
            const uint64_t shown_f = __atomic_load_n(&lctx.shown_frames, __ATOMIC_RELAXED);
            const uint64_t grace_us = shown_f ? 1500000u : 500000u;
            const int due = now_ui - last_ui >= 250000u && (last_f == 0u || (now_ui > last_f && now_ui - last_f >= grace_us));
            if (due) last_ui = now_ui;
            if (due && !view_holds(&lctx)) {
                ofdm_status_t st;
                g_rx->status(fe, &st);
                live_info_t in = { .gain_db = cur_gain, .peak = last_peak, .sync = st.acq_cp >= 0.5f,
                                   .locked = st.locked, .video = 0, .evm_db = st.evm_db, .cp = st.acq_cp };
                const int waited = now_ui - lctx.tuned_us > 4000000u;
                char nopic[96];
                const char *hint = panel_hides() ? HINT_PANEL : st.locked ? HINT_WHOLE
                                 : !waited ? HINT_LOOKING
                                 : in.sync ? "Signal seen, no lock yet - come closer, or check the VTX is set to OpenOFDM"
                                 : est_dbm(last_peak, cur_gain) > -85 ? (band == OFDM_BAND_WIDE ? "Signal too weak, or a mode this engine does not receive - check the VTX mode" : "Set the VTX to 540p60, narrow band")
                                 : hint_no_picture(nopic, sizeof nopic, freq_mhz);
                draw_status_screen(&lctx, shown_f ? "Picture lost" : st.locked ? "Locked" : "Searching",
                                   shown_f ? HUD_RED : st.locked ? HUD_GREEN : HUD_AMBER, hint, &in);
            }
            if (now - last_log >= 2000000u) {
                last_log = now;
                ofdm_status_t st;
                g_rx->status(fe, &st);
                radio_stats_t rst;
                radio_stats(&rst);
                uint32_t df = usb_frames - prev_usb; prev_usb = usb_frames;
                const uint64_t log_shown = __atomic_load_n(&lctx.shown_frames, __ATOMIC_RELAXED);
                /* cyc: the hook's packer, core cycles a sample; its budget at 620 MHz and 20.48 MS/s is about 30 */
                char logline[2600], pt[520], lk[128], cost[112];
                /* blk: how late the radio's blocks come (block_late.h), mean and longest; cost: the unpacking of a block and the
                 * tracking, turning and equalizing of a symbol, us, with what interrupted them. A symbol lasts 39 us */
                double late_mean, late_most;
                bl_take(&late, &late_mean, &late_most);
                const double per = n_syms > 0.0 ? 1.0 / n_syms : 0.0;
                snprintf(cost, sizeof cost, " blk=%.2f/%.2fms cost=%.0f/%.1f/%.1f/%.1fus", late_mean * 1e-3, late_most * 1e-3,
                         n_unpack ? (double)us_unpack / (double)n_unpack : 0.0, (double)(st.track_us - cost_was.track_us) * per,
                         (double)(st.rot_us - cost_was.rot_us) * per, (double)(st.eq_us - cost_was.eq_us) * per);
                cost_was = st;
                n_syms = 0.0; us_unpack = n_unpack = 0;
                pic_times(&pic, pt, sizeof pt);
                link_line(&pic, &st.evm, &evm_was, lk, sizeof lk);
                snprintf(logline, sizeof logline,
                         "open_ofdm: %dMHz ant=%d usb/2s=%u ovr=%u rlost=%llu qdrop=%u cyc=%.1f ucyc=%.1f cpcyc=%.1f g=%ddB pk=%u locked=%d conj=%d cp=%.2f hr=%.2f pil=%.2f d=%d mode=%s frames=%llu shown=%llu rep=%llu evm=%.1fdB cf=%.0fkHz pauses=%u paused=%llu drop=%llu apwr=%u,%u,%u,%u %s lag=%.1fms feq=%u osd=%d/%llu/%llu st=%02x/%u gains=%u low=%u clip=%u stall=%u/%u rx=%s dc=%d%s%s\n",
                         freq_mhz, ant, df, rst.overruns, (unsigned long long)rst.ring_lost, wk.drops,
                         rst.packed ? (double)rst.pack_cycles / (double)rst.packed : 0.0,
                         rst.packed ? (double)rst.usb_cycles / (double)rst.packed : 0.0,
                         rst.packed ? (double)rst.cp_cycles / (double)rst.packed : 0.0,
                         cur_gain, last_peak, st.locked, st.conj, st.acq_cp, st.acq_hole, st.acq_pil, st.acq_d,
                         st.mode ? st.mode->name : "?",
                         (unsigned long long)st.frames, (unsigned long long)log_shown,
                         (unsigned long long)__atomic_load_n(&pic.ps.replaced, __ATOMIC_RELAXED), st.evm_db, st.carrier_hz / 1000.0,
                         rst.pauses, (unsigned long long)rst.paused, (unsigned long long)st.dropped,
                         rst.ant_pwr[0], rst.ant_pwr[1], rst.ant_pwr[2], rst.ant_pwr[3],
                         pt, lag_max * 1e-3, feq_max,
                         __atomic_load_n(&g_show_osd, __ATOMIC_RELAXED), (unsigned long long)g_rx->osd(fe)->packets,
                         (unsigned long long)g_rx->osd(fe)->bad, g_rx->osd(fe)->have_status ? g_rx->osd(fe)->status[0] : 0,
                         g_rx->osd(fe)->status_repeats, gains, low, clipped, rst.restarts, rv.all, g_rx->name, rs.frame_mean, cost, lk);
                low = clipped = 0;
                char shot_req[200];
                snprintf(shot_req, sizeof shot_req, SHOT_DIR "shot.req", ofdm_run_root());
                if (remove(shot_req) == 0) __atomic_store_n(&g_shot, 1, __ATOMIC_RELAXED);
                {   /* each decoder thread's share of the 2 s (wait: the tracker held up by the threads after it): which
                     * one is short of time when the queue fills (feq) */
                    static uint64_t p_tr, p_rot, p_eq, p_wait, p_fit, p_t;
                    const double dt = p_t ? (double)(now - p_t) * 1e-2 : 0.0;      /* us to percent */
                    if (dt > 0.0 && st.track_us >= p_tr && st.rot_us >= p_rot && st.eq_us >= p_eq && st.wait_us >= p_wait && st.fit_us >= p_fit)
                        fprintf(stderr, "open_ofdm: decoder load: track=%.0f%% rot=%.0f%% eq=%.0f%% (fit %.0f%%) track waits=%.0f%%\n",
                                (double)(st.track_us - p_tr) / dt, (double)(st.rot_us - p_rot) / dt,
                                (double)(st.eq_us - p_eq) / dt, (double)(st.fit_us - p_fit) / dt, (double)(st.wait_us - p_wait) / dt);
                    p_tr = st.track_us; p_rot = st.rot_us; p_eq = st.eq_us; p_wait = st.wait_us; p_fit = st.fit_us; p_t = now;
                }
                lag_max = 0; feq_max = 0;
                {   /* the last acquisition's spectrum, 16 pieces of 1.69 MHz from -13.5 MHz up, dB from the strongest:
                     * pieces 1 and 14 hold the signal's edge carriers, 0 and 15 lie outside it */
                    float sp[16];
                    const size_t used = strlen(logline);
                    size_t at = used;
                    if (ofdm_frontend_spectrum(fe, sp)) {
                        at += (size_t)snprintf(logline + at, sizeof logline - at, "open_ofdm: spectrum filter=%s:", g_filter_tag);
                        for (int k = 0; k < 16 && at < sizeof logline; k++)
                            at += (size_t)snprintf(logline + at, sizeof logline - at, " %.0f", (double)sp[k]);
#if TG_CP_LAYOUT == 2
                        if ((first_fmt == IQP_FMT_IQ66_27M || is_mrc) && at < sizeof logline)   /* combined: each antenna's weight */
                            at += (size_t)snprintf(logline + at, sizeof logline - at, "  mrc ap=%u%% clock=%uMHz budget=%.1f dc=%.2f,%.2f", (rst.align >> 24) * 100u / 256u,
                                                   rst.cycles_per_tick / 1000u, rst.cycles_per_tick / (is_mrc ? 30720.0 : 27000.0), rs.mean_i, rs.mean_q);
#endif
                        if (q44_n && at < sizeof logline)
                            at += (size_t)snprintf(logline + at, sizeof logline - at, "  %s rms=%.2f clip=%.2f%% sh=%u peak=%u", first_fmt == IQP_FMT_IQ66_27M ? "q66" : "q44",
                                                   sqrt(q44_ss / (double)q44_n), 100.0 * (double)q44_clip / (double)q44_n, q44_sh, q44_pk);
                        q44_ss = 0.0; q44_n = q44_clip = 0;
                        if (at + 1 < sizeof logline) { logline[at] = '\n'; logline[at + 1] = 0; }
                        else logline[used] = 0;
                    }
                }
                if (cur_div) {      /* in the same message: the writer takes one at a time */
                    const size_t used = strlen(logline);
                    size_t at = used;
                    at += (size_t)snprintf(logline + at, sizeof logline - at, "open_ofdm: evm by antenna since tune:");
                    for (int a = 0; a < 4 && at < sizeof logline; a++)
                        at += aevm_n[a] ? (size_t)snprintf(logline + at, sizeof logline - at, " %.1f(%u)", aevm_sum[a] / aevm_n[a], aevm_n[a])
                                        : (size_t)snprintf(logline + at, sizeof logline - at, " -");
                    /* the goggles' temperatures (°C, the kernel's thermal zones), against the radio stopping after
                     * 8..90 s (2026-12-20) */
                    if (OFDM_N3 && at < sizeof logline) at += (size_t)snprintf(logline + at, sizeof logline - at, "  temp");
                    for (int z = 0; OFDM_N3 && z < 24 && at < sizeof logline; z++) {   /* zones, then hwmon sensors (N3 only: sysfs reads in this thread) */
                        char tp[64];
                        if (z < 12) snprintf(tp, sizeof tp, "/sys/class/thermal/thermal_zone%d/temp", z);
                        else snprintf(tp, sizeof tp, "/sys/class/hwmon/hwmon%d/temp1_input", z - 12);
                        FILE *tf = fopen(tp, "r");
                        if (!tf) continue;
                        long mc = 0;
                        if (fscanf(tf, "%ld", &mc) == 1)
                            at += (size_t)snprintf(logline + at, sizeof logline - at, " %ld", mc > 1000 ? mc / 1000 : mc);
                        fclose(tf);
                    }
                    if (at + 1 < sizeof logline) { logline[at] = '\n'; logline[at + 1] = 0; }
                    else logline[used] = 0;
                }
#if TG_CP_LAYOUT == 2
                {   /* Each antenna's own I/Q balance after the radio's calibration, from the combination's blocks in the
                     * last 2 s (hook: ap_mrc4.h g_ap_iqs): DC (I,Q, in steps of the 8-bit samples), the I/Q gain (dB,
                     * I over Q) and phase error (degrees), and the mirror image this leaves, dB under the signal
                     * (-25 or less: no matter at the EVM we have). Asked 2026-12-20: is the calibration off, for A3? */
                    double dq[21];
                    for (int i = 0; i < 21; i++) { dq[i] = rst.iqs[i] - iq_prev[i]; iq_prev[i] = rst.iqs[i]; }
                    const int trim_take = g_test.cal == 3 && dq[20] > 0.0 && now - stream_t0 >= 3000000u;
                    if (trim_take) {
                        for (int i = 0; i < 21; i++) g_trim.acc[i] += dq[i];
                        g_trim.lines++;
                        /* this reading's phase for each antenna (below); 0 for one without a reading */
                        if (g_trim.nph < 16u) for (int a = 0; a < 4; a++) g_trim.ph[a][g_trim.nph] = 0.0;
                    }
                    if (dq[20] > 0.0) {
                        const size_t used = strlen(logline);
                        size_t at = used;
                        at += (size_t)snprintf(logline + at, sizeof logline - at, "open_ofdm: iq by antenna (%.0f):", dq[20]);
                        for (int a = 0; a < 4 && at < sizeof logline; a++) {
                            const double n = dq[20], mi = dq[a] / n, mq = dq[4 + a] / n;
                            const double pii = (dq[16 + a] + dq[8 + a]) / (2.0 * n) - mi * mi;
                            const double pqq = (dq[16 + a] - dq[8 + a]) / (2.0 * n) - mq * mq;
                            const double piq = dq[12 + a] / n - mi * mq;
                            if (pii <= 0.0 || pqq <= 0.0) { at += (size_t)snprintf(logline + at, sizeof logline - at, " -"); continue; }
                            const double r = piq / sqrt(pii * pqq);
                            const double e2 = sqrt((pii - pqq) * (pii - pqq) + 4.0 * piq * piq) / (2.0 * (pii + pqq));
                            if (trim_take) {
                                const double ph = asin(r < -1.0 ? -1.0 : r > 1.0 ? 1.0 : r) * 57.29578;
                                if (ph < g_trim.phmin[a]) g_trim.phmin[a] = ph;
                                if (ph > g_trim.phmax[a]) g_trim.phmax[a] = ph;
                                if (g_trim.nph < 16u) g_trim.ph[a][g_trim.nph] = ph;
                            }
                            at += (size_t)snprintf(logline + at, sizeof logline - at, " %s dc=%.2f,%.2f gain=%+.2fdB ph=%+.1f img=%.1fdB",
                                                   (const char *[]){ "R0", "R1", "A3", "A2" }[a], mi, mq, 10.0 * log10(pii / pqq),
                                                   asin(r < -1.0 ? -1.0 : r > 1.0 ? 1.0 : r) * 57.29578,
                                                   e2 > 1e-6 ? 20.0 * log10(e2) : -120.0);
                        }
                        if (trim_take && g_trim.nph < 16u) g_trim.nph++;
                        if (at + 1 < sizeof logline) { logline[at] = '\n'; logline[at + 1] = 0; }
                        else logline[used] = 0;
                    }
                }
#endif
                {   /* every 10 s, what the pictures were like (why frames were given up, how many symbols took no cells, the channel around DC) */
                    static unsigned diag_n;
                    if (++diag_n % 5u == 0u) {
                        char dg[400];
                        g_rx->diag(fe, dg, sizeof dg);     /* the receiver in use: its state is its own (v4's on flown wrote over it) */
                        const size_t at = strlen(logline);      /* (the log queue holds one line: it goes with the stat line) */
                        snprintf(logline + at, sizeof logline - at, "open_ofdm: pictures: %s\n", dg);
                    }
                }
                {   /* did this thread stall (a freeze of the picture with it)? The longest pass of the loop in 2 s */
                    const size_t at = strlen(logline);
                    snprintf(logline + at, sizeof logline - at, "open_ofdm: main loop: longest pass %.1f ms, osd line %.1f ms\n",
                             (double)loop_gap * 1e-3, (double)osdlog_us * 1e-3);
                    loop_gap = osdlog_us = 0;
                }
                if (g_later.running) later_to(LATER_LOG, "", logline, 0);
                else fputs(logline, stderr);
                if (st.locked) {
                    char val[64];
                    snprintf(val, sizeof val, "%s %.0fdB", st.mode ? st.mode->name : "OFDM", -st.evm_db);
                    write_home_status("green", val, detail, "Live", link_bars(st.evm_db));
                } else {
                    write_home_status("amber", "Searching", detail, "Wait", 0);
                }
            }
        }
        hud_update_state(0u, cur_gain, ant, 0, NULL, 0.0, ch_idx);
        /* the same camera is looked for again: the panel stays as it is, changing it would make it black twice */
        pthread_mutex_lock(&G.mu);
        G.keep = !g_stop && lctx.freq_mhz == freq_mhz && (again || div_restart || radio_dead);
        if (!G.keep) __atomic_store_n(&g_ground, -1, __ATOMIC_RELAXED);
        pthread_mutex_unlock(&G.mu);
        pthread_mutex_lock(&wk.mu);
        wk.stop = 1;
        pthread_cond_signal(&wk.cv);
        pthread_mutex_unlock(&wk.mu);
        pthread_join(fe_th, NULL);
        g_rx->destroy(fe);
        lctx.fe = NULL;
        ps_stop(&pic.ps);
        pthread_join(pic_th, NULL);
        ps_free(&pic.ps);
        pthread_mutex_destroy(&pic.mu);
        __atomic_store_n(&lctx.shown_frames, 0u, __ATOMIC_RELAXED);
        __atomic_store_n(&lctx.last_frame_us, 0u, __ATOMIC_RELEASE);
        for (int s = 0; s < FE_Q_SLOTS; s++) {
            free(wk.buf[s]);
#if defined(__aarch64__)
            free(wk.buf_f16[s]);
#endif
            free(wk.iq_buf[s]);
        }
        pthread_mutex_destroy(&wk.mu);
        pthread_cond_destroy(&wk.cv);
        ofdm_resampler_free(&rs);
        radio_stop();
        if (radio_dead && !g_stop) {
            hook_now = hook_usual(hook_path, hook_now, &swapped);
            if (live_revive(&lctx, &rv, hook_now, detail, &loaded_here) < 0) break;
            again = 1;
            continue;
        }
        if (lctx.freq_mhz == freq_mhz && !again && !div_restart) break; /* exited due to stop or failure, not retune */
    }

live_done:
    cells_rec_end();                                           /* the file is closed while the radio is restored */
#if TG_TUNE_LAYOUT == 2
    avi_rec_end();
#endif
    radio_close();
    if (loaded_here) {
        draw_status_screen(&lctx, "Stopping", HUD_WHITE, g_to_analog ? "Analog takes over..." : "Giving the radio back to the goggles...", NULL);
        radio_give_back();
    }

out_screen:
    cells_rec_stop();
#if TG_TUNE_LAYOUT == 2
    avi_rec_stop();
#endif
    if (set.iq_rec && iq_rec_wait(8000) < 0) fprintf(stderr, "open_ofdm: iq recorder: still writing at the end, the rest is lost\n");
    if (!g_iq_mode) hud_stop();
    unlink(run_path(iq_key, sizeof iq_key, IQ_KEY_FILE));
    __atomic_store_n(&g_live, NULL, __ATOMIC_RELEASE);
    cam_stop();
    if (lctx.screen_ok) screen_close();
    panel_clock_end();                                         /* also if the screen never opened */
    pthread_mutex_destroy(&lctx.screen_mu);
    keys_stop();
    later_stop();
    write_home_status("grey", "Off", off_text(), "Off", 0);
    if (lock_fd >= 0) close(lock_fd);
    return 0;
}

#define ASSET(name) (TG_PATH_CURRENT "/mods/open_ofdm/assets/" name)

/* ---- Live receiver, DSP engine (ap_ofdm + cp_ofdm + CEVA-XC DSP demodulate on Sparrow2; from upstream's run_live_s2) ---- */
typedef struct {
    const char *ap, *cp, *l1c, *boot, *rpc;     /* l1c: the standalone L1C firmware instead of DJI's */
    int ants;                                   /* 2, or 4: needs l1c, all four antennas at any setting, 27 MS/s only */
    int upstream;                               /* "DSP 4 antennas (upstream)": ofdm_dsp_set_upstream */
} dsp_files_t;

static int dsp_load_files(const dsp_files_t *f) {
#if TG_TUNE_LAYOUT == 2
    return radio_load_s2_n3(f->ap, f->l1c, f->cp, &g_stop);     /* only n3_s2_live() comes here */
#endif
    if (f->ants == 4) return radio_load_s2_lite_cp(f->ap, f->l1c, f->cp, &g_stop);
    return f->l1c ? radio_load_s2_lite(f->ap, f->l1c, &g_stop) : radio_load_s2(f->ap, f->cp, &g_stop);
}

static int g_lo_given;                          /* --lo-offset-khz: over dev.conf's lo_offset */

/* The firmware's switches, to compare them on the bench; its defaults are s2_radio.c's */
static int dsp_option(s2_stream_opts_t *o, const char *name, const char *v) {
    const struct { const char *name; int *to; } T[] = {
        { "--iqmc", &o->iqmc_mode }, { "--track", &o->track }, { "--slip", &o->slip }, { "--level", &o->level },
        { "--catchup", &o->catchup }, { "--keep-shift", &o->keep_shift }, { "--skip-ahead", &o->skip_ahead },
        { "--agc-peaks", &o->agc_peaks }, { "--gain-hold", &o->gain_hold_db },
        { "--agc-max", &o->agc_max_db },
    };
    for (size_t i = 0; i < sizeof T / sizeof *T; i++) if (!strcmp(name, T[i].name)) { *T[i].to = atoi(v); return 1; }
    if (!strcmp(name, "--lo-offset-khz")) { (void)radio_set_s2_lo_khz(atoi(v)); g_lo_given = 1; return 1; }
    return 0;
}

static void read_for(int ms) {                  /* a message's time on the panel; BACK ends it */
    for (; ms > 0 && !g_stop; ms -= 50) usleep(50000);
}

/* The radio with the DSP engine's firmware, open. Always loaded afresh: what an earlier run left is in no known state.
 * -1: given up or g_stop; the radio is closed and in pieces, radio_stock() has to follow */
static int dsp_load(live_ctx_t *ctx, const dsp_files_t *f) {
    for (int t = 1; t <= 3 && !g_stop; t++) {
        fprintf(stderr, "open_ofdm (s2): loading %s, %s, try %d of 3\n", f->ap, f->l1c ? f->l1c : f->cp, t);
        if (dsp_load_files(f) == 0) {
            status_unless_held(ctx, "Starting", HUD_WHITE, "Starting the DSP engine...", NULL);
            if (s2_radio_open(f->boot, f->rpc) == 0) return 0;
        }
        if (t < 3 && !g_stop) status_unless_held(ctx, "Starting", HUD_WHITE, "Starting the radio again...", NULL);
    }
    return -1;
}

static void dsp_failed(live_ctx_t *ctx, const char *what) {
    if (g_stop) return;
    fprintf(stderr, "open_ofdm (s2): %s, giving up; the other engine is not tried (setting Reception engine)\n", what);
    write_home_status("red", "DSP failed", what, "Failed", 0);
    draw_status_screen(ctx, "DSP did not start", HUD_RED, "Press BACK and try again. If this repeats, set Engine to E3T.", NULL);
    read_for(6000);
}

/* What the packets tell about the firmware keeping up, since the last log line. Its own count of overruns comes only
 * when it stops: a lapped ring restarts its demodulator, which is a reset here. */
typedef struct { uint32_t next, got, lost, skips, resets; int have; } dsp_flow_t;

static void dsp_flow(dsp_flow_t *d, const struct s2_ofdm_sym_pkt *p) {
    const uint32_t gap = p->sym_idx - d->next;
    if (p->flags & S2_OFDM_SYM_FLAG_LOCK_RESET) d->resets++;
    else if (d->have && gap < 1u << 20) d->lost += gap;
    if (p->flags & S2_OFDM_SYM_FLAG_SKIP) d->skips++;
    d->next = p->sym_idx + 1u;
    d->have = 1;
    d->got++;
}

#define DSP_REVIVES 4           /* in a row, as REVIVE_MAX */

static int run_live_dsp(int freq_mhz, int band_sel, int use_nco, int gain_db, int show_osd, const dsp_files_t *files) {
    ofdm_band_t band = (band_sel == OFDM_BAND_NARROW) ? OFDM_BAND_NARROW : OFDM_BAND_WIDE;
    const char *run_dir = getenv("TG_RUN_DIR");
    if (run_dir && run_dir[0] && !isatty(STDERR_FILENO)) {
        char logp[256];
        snprintf(logp, sizeof logp, "%s/%s", run_dir, TG_OPEN_OFDM_LOG_FILE);
        if (freopen(logp, "a", stderr)) setvbuf(stderr, NULL, _IOLBF, 0);
    }
    sd_log_tee();
    ofdm_log_session(stderr, time(NULL));

    char lockp[256], cells_wish[256];
    snprintf(cells_wish, sizeof cells_wish, "%s/%s", (run_dir && run_dir[0]) ? run_dir : "/tmp", CELLS_WISH);
    snprintf(lockp, sizeof lockp, "%s/view.lock", (run_dir && run_dir[0]) ? run_dir : "/tmp");
    int lock_fd = open(lockp, O_CREAT | O_RDWR | O_CLOEXEC, 0666);
    if (lock_fd >= 0 && one_view(lock_fd) < 0) {
        fprintf(stderr, "open_ofdm: another instance is already running\n");
        close(lock_fd);
        return 1;
    }
    unlink(cells_wish);                                        /* left by a viewer that was killed */
    unlink(run_path(lockp, sizeof lockp, PANEL_FILE));         /* as in run_live */

    ofdm_settings_t set;
    const char *cfg_path = TG_PATH_CONFIG "/" OFDM_SETTINGS_FILE;
    ofdm_settings_read(cfg_path, &set);
    panel_clock_start(PANEL_CLOCK_MARK, set.panel_follow || set.pll_lock);     /* (ours alone by now: one_view) */
    hud_ui_read(cfg_path);                                     /* (the status page before the HUD runs) */
    if (!set.read) set.osd = show_osd;
    int back = 0;               /* the stock radio at the end: 0, or -1 */
    on_hud_settings(&set);
    __atomic_store_n(&g_rx_shown, RX_DSP, __ATOMIC_RELAXED);
    g_rx = &OFDM_RX_DSP;
    fprintf(stderr, "open_ofdm: viewer built %s %s\n", __DATE__, __TIME__);
    fprintf(stderr, "open_ofdm (s2): engine DSP%s\n", files->ants == 4 ? ", 4 antennas" : "");
    s2_radio_set_stop(&g_stop);

    live_ctx_t lctx = { .freq_mhz = freq_mhz, .band = band };
    pthread_mutex_init(&lctx.screen_mu, NULL);
    keys_start();
    cam_start();
    later_start();
    if (test_txt_on_card()) cpu_account_start();     /* the "cpu" lines, as with E3T */
    first_in_line(6);
    draw_status_screen(&lctx, "Starting", HUD_WHITE, "Starting the radio...", NULL);
    if (!lctx.screen_ok) {
        fprintf(stderr, "open_ofdm: failed to open display\n");
        goto out_screen;
    }
    ch_conf_load();
    __atomic_store_n(&g_live, &lctx, __ATOMIC_RELEASE);
    hud_start(hud_sample, cfg_path, on_hud_settings);
    osd_skin_start(getenv("TG_DATA_DIR"));

    const int can_narrow_dsp = !(files->ants == 4 && files->upstream);
    if (band_sel < 0 && can_narrow_dsp && set.video_mode == 5) band = OFDM_BAND_NARROW; /* Video mode = 540p60 starts on 17 MS/s */
    lctx.band = band;
    const char *eng = files->ants == 4 ? "DSP 4 ant." : "DSP";
    char detail[96];
    snprintf(detail, sizeof detail, "%s %d MHz (%s %s)", ofdm_ch_label(freq_mhz), freq_mhz, ofdm_band_name(band), eng);
    if (!can_narrow_dsp && band == OFDM_BAND_NARROW) {          /* ant4u (upstream 67d9f44) and ant4w (16-bit) are wide only; race ant4 does 17 MS/s */
        fprintf(stderr, "open_ofdm (s2): not started: this 4-antenna image receives the wide band only\n");
        write_home_status("red", "DSP failed", "4 antennas: wide band only", "Failed", 0);
        draw_status_screen(&lctx, "No narrow band", HUD_RED, "This DSP image receives the wide band only. Set Band to wide, or Engine to DSP (recommended) for 540p60.", NULL);
        read_for(6000);
        goto out_screen;
    }
    write_home_status("amber", "Starting", detail, "Start", 0);

    if (dsp_load(&lctx, files) < 0) {
        dsp_failed(&lctx, "the radio did not start");
        goto out_radio;
    }

    int ch_idx = ofdm_ch_index(freq_mhz);
    if (ch_idx < 0) ch_idx = 0;
    unsigned revived = 0, in_a_row = 0;
    uint64_t loaded_us = now_us();
    reacq_t rq = { .on = set.soft_reacq };          /* reacq.h: what the watchdog does */
    rq_time_t rqt = { 0 };                          /* and how long it took to the next picture */

    armed_t armed = { 0 };
    band_memo_t bmemo = { 0 };
    int auto_band_probe = 0;
    while (!g_stop) {
        hold_channel(&lctx, freq_mhz);
        if (band_sel < 0 && can_narrow_dsp && !auto_band_probe) {
            ofdm_band_t remembered = band;
            const int vm_now = __atomic_load_n(&g_video_mode, __ATOMIC_RELAXED);
            if (band_memo_take(&bmemo, freq_mhz, &remembered)) band = remembered;
            else band = (vm_now == 5) ? OFDM_BAND_NARROW : OFDM_BAND_WIDE;
        }
        auto_band_probe = 0;
        if (files->ants == 4 && !files->upstream && !g_lo_given && set.lo_offset == OFDM_LO_OFFSET_4ANT) {
            /* Keep DC spur centered at K = -4.49 across both 27 MS/s (-92 kHz) and 17 MS/s (-58 kHz) */
            (void)radio_set_s2_lo_khz(band == OFDM_BAND_NARROW ? OFDM_LO_OFFSET_4ANT_NARROW : OFDM_LO_OFFSET_4ANT);
        }
        lctx.freq_mhz = freq_mhz;
        lctx.band = band;
        lctx.tuned_us = now_us();
        /* 0, 1: one or two antennas, 4: four, s2_radio.c's meaning */
        const int ant_mode = files->ants == 4 ? 4 : __atomic_load_n(&g_diversity, __ATOMIC_RELAXED) ? 1 : 0;
        const int n_ants = ant_mode == 4 ? 4 : ant_mode ? 2 : 1;
        __atomic_store_n(&g_div_changed, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&g_hud_ants, ant_mode == 4 ? 0x0fu : ant_mode ? 0x0cu : 0x04u, __ATOMIC_RELAXED);
        for (int a = 0; a < 4; a++) __atomic_store_n(&g_hud_ant_dbm[a], 0, __ATOMIC_RELAXED);    /* nothing of the stream before */
#if TG_TUNE_LAYOUT == 2
        __atomic_store_n(&g_hud_ant_snr, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&g_hud_snr_best, -1, __ATOMIC_RELAXED);
#endif
        if (armed.freq != freq_mhz) __atomic_store_n(&g_armed, -1, __ATOMIC_RELAXED);      /* another quad */
        hud_update_state(0u, gain_db, 2, 0, NULL, 0.0, ch_idx);
        snprintf(detail, sizeof detail, "%s %d MHz (%s %s)", ofdm_ch_label(freq_mhz), freq_mhz, ofdm_band_name(band), eng);
        status_unless_held(&lctx, "Tuning", HUD_WHITE, "Tuning to the channel...", NULL);

        int dead = s2_radio_tune(freq_mhz, band == OFDM_BAND_NARROW, ant_mode, gain_db, use_nco, 1) < 0;
        if (rqt.how == RQ_FULL) rqt.tuned = now_us();
        dead = dead || s2_radio_start(ant_mode, 1) < 0;
        if (rqt.how == RQ_FULL) rqt.started = now_us();
        if (dead) fprintf(stderr, "open_ofdm (s2): tune/start failed at %d MHz\n", freq_mhz);

        ofdm_frontend_t *fe = dead ? NULL : ofdm_dsp_create(band);
        if (!dead && !fe) break;
        ofdm_dsp_set_upstream(fe, files->upstream);
        ofdm_dsp_set_fly_keep(fe, set.fly_keep);
        ofdm_dsp_set_mode(fe, __atomic_load_n(&g_video_mode, __ATOMIC_RELAXED));
        ofdm_dsp_set_carrier_marks(fe, set.carrier_marks);
#if TG_TUNE_LAYOUT == 2
        n3_back_t back = { 0 };         /* since the picture was lost, for the log */
#endif
        int div_restart = 0;
        if (!dead) {
            lctx.fe = fe;
            __atomic_store_n(&lctx.last_frame_us, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&lctx.shown_frames, 0u, __ATOMIC_RELAXED);

            pic_worker_t pic;
            memset(&pic, 0, sizeof pic);
            pthread_mutex_init(&pic.mu, NULL);
            pic.lctx = &lctx;
            ps_init(&pic.ps);
            inline_pic_init(&pic.inl);
            pthread_t pic_th;
            pthread_create(&pic_th, NULL, pic_worker_fn, &pic);
            ofdm_dsp_set_row_cb(fe, on_live_row, &pic);

            static FILE *dump;
            static int dumped;
            static uint64_t dump_bytes, dump_limit;
            if (!dumped && getenv("OFDM_DUMP")) {
                dump = fopen(getenv("OFDM_DUMP"), "wb");
                dumped = 1;
                long mb = getenv("OFDM_DUMP_MB") ? atol(getenv("OFDM_DUMP_MB")) : 16L;
                if (mb < 1L) mb = 1L;
                if (mb > 512L) mb = 512L;
                dump_limit = (uint64_t)mb << 20;
            }

            write_home_status("amber", "Searching", detail, "Search", 0);
            uint64_t last_ui = 0u, last_hud = now_us(), last_log = last_hud, logged = last_hud, log_drop = 0u;
            dsp_flow_t flow = { 0 };
            float last_bpwr = 0.0f;
#if TG_TUNE_LAYOUT == 2
            uint32_t lv[4] = { 0u, 0u, 0u, 0u };    /* per antenna, the level word of the AP test image (s2_level) */
            /* Each word is one average power of 256 samples: averaged again here, or the HUD jumps about. */
            double lv_sum[4] = { 0 }, lv_dbm[4] = { 0 };       /* lv_dbm: the average shown; 0: none yet */
            double lv_snr[4] = { 0 };                           /* dB, smoothed */
            unsigned lv_n[4] = { 0 }, lv_seen[4] = { 0 };
#endif
            double bpwr_sum = 0.0;
            uint32_t not_good = 0;
            link_evm_t evm_was = { { 0 } };
            ofdm_dsp_count_t cw = { 0 };
            static rl_t rl;                 /* stays empty with an image that says nothing (rxlog.h) */
            memset(&rl, 0, sizeof rl);
            int rl_odd = 0;
            /* dsp_watch.h: 4-antenna images, upstream's too (it sticks the same way); OFDM_WATCHDOG=0 turns it off */
            const char *wd_env = getenv("OFDM_WATCHDOG");
            const int wd_on = ant_mode == 4 && !(wd_env && wd_env[0] == '0');
            dsp_watch_t wd = { .storm_on = set.watch_storm };
            dw_start(&wd, now_us());
            rq.last = 0;                    /* a new stream: the next watchdog tries the soft way first */

            while (!g_stop) {
                int delta = __atomic_exchange_n(&g_ch_delta, 0, __ATOMIC_RELAXED);
                if (delta != 0) {
                    ch_idx = ofdm_ch_step(ch_idx, delta);
                    freq_mhz = OFDM_CH[ch_idx].freq_mhz;
                    ch_notice_set(ch_idx);
                    rqt.how = 0;            /* another channel: nothing of the watchdog's to measure */
                    break;
                }
                if (__atomic_exchange_n(&g_div_changed, 0, __ATOMIC_RELAXED) && ant_mode != 4) { div_restart = 1; break; }

                size_t cnt = 0u;
                const struct s2_ofdm_sym_pkt *pkts = s2_radio_next(200, &cnt);
                if (!pkts) {
                    s2_radio_stats_t rst;
                    s2_radio_stats(&rst);
                    if (rst.failed) { dead = 1; break; }
                    /* not one symbol: the last picture stands still and must not pass for a live one */
                    const uint64_t t = now_us(), shown_at = __atomic_load_n(&lctx.last_frame_us, __ATOMIC_ACQUIRE);
                    if (t > shown_at && t - shown_at >= 700000u && t - last_ui >= 250000u) {
                        last_ui = t;
                        status_unless_held(&lctx, "Picture lost", HUD_RED, "The radio went silent - waiting for it...", NULL);
                    }
                    continue;
                }

                if (dump) {
                    const size_t bytes = cnt * sizeof pkts[0];
                    if (fwrite(pkts, 1, bytes, dump) == bytes) dump_bytes += bytes;
                    if (dump_bytes >= dump_limit) {
                        fclose(dump);
                        dump = NULL;
                        fprintf(stderr, "open_ofdm (s2): dump done (%llu MiB)\n", (unsigned long long)(dump_bytes >> 20));
                    }
                }

                ofdm_dsp_came(fe, s2_radio_came());
#if TG_TUNE_LAYOUT == 2
                /* No picture for WARN_US: damaged ones are shown until good ones come again. The times, from the last
                 * picture on, go into the log then. */
                const uint64_t lost_now = now_us(), pic_last = __atomic_load_n(&lctx.pic_us, __ATOMIC_ACQUIRE);
                if (g_n3_show_lost && !back.since && pic_last && lost_now > pic_last + WARN_US && !panel_hides()) {
                    ofdm_dsp_set_lost(fe);
                    if (ofdm_dsp_lost(fe, NULL)) {
                        back = (n3_back_t){ .since = pic_last, .shown = __atomic_load_n(&lctx.shown_frames, __ATOMIC_RELAXED) };
                    }
                }
#endif
                const uint8_t *dbt = s2_radio_doubts();         /* "Hide (cells)": ap_ofdm4fd2/4sd2 */
                if ((dbt != NULL) != __atomic_load_n(&g_cells_live, __ATOMIC_RELAXED)) {
                    __atomic_store_n(&g_cells_live, dbt != NULL, __ATOMIC_RELAXED);
                    ofdm_dsp_set_doubt(fe, doubt_mode());
                }
                if (rl_chunk(&rl, pkts, cnt) < 0 && !rl_odd++)
                    fprintf(stderr, "open_ofdm (s2): rxlog of version %d, this viewer reads %u\n", rl.other, S2_RXLOG_VERSION);
                for (size_t i = 0; i < cnt; i++) {
                    if (pkts[i].magic != S2_OFDM_SYM_PKT_MAGIC) continue;
                    last_bpwr = pkts[i].band_pwr;
#if TG_TUNE_LAYOUT == 2
                    if (g_n3_s2_level && (pkts[i].reserved & 0x80000000u)) lv[(pkts[i].reserved >> 24) & 3u] = pkts[i].reserved;
#endif
                    bpwr_sum += last_bpwr;
                    not_good += !(pkts[i].flags & S2_OFDM_SYM_FLAG_GOOD);
#if TG_TUNE_LAYOUT == 2
                    if (back.since) {
                        back.syms++;
                        if (!back.reset && (pkts[i].flags & S2_OFDM_SYM_FLAG_LOCK_RESET)) back.reset = lost_now;
                        if (pkts[i].flags & S2_OFDM_SYM_FLAG_GOOD) { back.good++; if (!back.first_good) back.first_good = lost_now; }
                    }
#endif
                    dsp_flow(&flow, &pkts[i]);
                    uint8_t dq[S2_DOUBT_BYTES];
                    if (dbt) ofdm_dsp_doubt_of(dbt, (unsigned)i, dq);
                    ofdm_dsp_push_doubts(fe, pkts[i].sym_idx, pkts[i].ph, pkts[i].flags, pkts[i].inner_q15, pkts[i].evm_q15,
                                         pkts[i].band_pwr, pkts[i].dl_iq, pkts[i].nib, dbt ? dq : NULL, on_live_frame, &pic);
                    double err;
                    const int bad = ofdm_dsp_last(fe, &err);
                    rl_symbol(&rl, pkts[i].sym_idx, pkts[i].flags & S2_OFDM_SYM_FLAG_LOCK_RESET, bad, err);
                    dw_sym(&wd, pkts[i].band_pwr, pkts[i].flags & S2_OFDM_SYM_FLAG_GOOD, err);
                    if (pkts[i].flags & S2_OFDM_SYM_FLAG_LOCK_RESET) dw_reset(&wd);
                    if (rqt.how && !rqt.reset && (rqt.how == RQ_FULL || (pkts[i].flags & S2_OFDM_SYM_FLAG_LOCK_RESET)))
                        rqt.reset = now_us();
                }
                s2_radio_done();

                const uint64_t now = now_us();
                wd.shown = __atomic_load_n(&lctx.shown_frames, __ATOMIC_RELAXED);
#if TG_TUNE_LAYOUT == 2
                if (back.since) {
                    ofdm_dsp_lost_t lc;
                    const int still = ofdm_dsp_lost(fe, &lc);
                    if (!back.first_pic && wd.shown > back.shown) back.first_pic = now;
                    if (!still) {
                        fprintf(stderr, "open_ofdm (s2): picture back, ms after the last one: lock reset %u, good symbol %u, "
                                "picture %u, normal again %u; %u symbols (%u good), pictures begun %u, shown damaged %u, "
                                "all noise %u, cut off %u\n", rq_ms(back.since, back.reset), rq_ms(back.since, back.first_good),
                                rq_ms(back.since, back.first_pic), rq_ms(back.since, now), back.syms, back.good, lc.begun,
                                lc.damaged, lc.noise, lc.cut);
                        back.since = 0u;
                    }
                }
#endif
                const int wd_why = wd_on ? dw_tick(&wd, now) : 0;
                if (rq_time_pic(&rqt, wd.shown)) {
                    if (rqt.how == RQ_SOFT)
                        fprintf(stderr, "open_ofdm (s2): picture again %u ms after the watchdog (soft: radio answered after %u ms)\n",
                                rq_ms(rqt.t0, now), rq_ms(rqt.t0, rqt.reset));
                    else
                        fprintf(stderr, "open_ofdm (s2): picture again %u ms after the watchdog (full: stop %u, tune %u, start %u, "
                                "first symbol %u, picture %u ms)\n", rq_ms(rqt.t0, now), rq_ms(rqt.t0, rqt.stopped),
                                rq_ms(rqt.stopped, rqt.tuned), rq_ms(rqt.tuned, rqt.started), rq_ms(rqt.started, rqt.reset),
                                rq_ms(rqt.reset, now));
                    rqt.how = 0;
                }
                if (wd_why && rq_pick(&rq, wd.shown) == RQ_SOFT && s2_radio_reacq() == 0) {
                    fprintf(stderr, "open_ofdm: watchdog %s (band %.1f dB): searching anew in the running stream, no retune "
                            "(soft %u, full %u)\n", wd_why == 1 ? "reacquire" : "storm", wd.last_pwr_db, rq.soft + 1u, rq.full);
                    rq_did(&rq, RQ_SOFT, wd.shown);
                    rq_time_start(&rqt, RQ_SOFT, now, wd.shown);
                } else if (wd_why) {
                    rq_did(&rq, RQ_FULL, wd.shown);
                    rq_time_start(&rqt, RQ_FULL, now, 0u);
                }
                if (wd_why == 1 && rqt.how == RQ_FULL) {
                    fprintf(stderr, "open_ofdm: watchdog reacquire: strong band (%.1f dB) but %.0f %% of the symbols worse than -6.5 dB "
                            "for %.2f s, starting the stream anew\n", wd.last_pwr_db, wd.last_bad, DW_SLICES * DW_SLICE_US * 1e-6);
                    div_restart = 1;
                    break;
                }
                if (wd_why == 2 && rqt.how == RQ_FULL) {
                    fprintf(stderr, "open_ofdm: watchdog storm: lock resets and no picture for %d of %.2f s, band %.1f dB, "
                            "starting the stream anew\n", DW_STORM, DW_STORM_OF * DW_SLICE_US * 1e-6, wd.last_pwr_db);
                    div_restart = 1;
                    break;
                }
                uint32_t level = (last_bpwr > 1.0f) ? (uint32_t)sqrtf(last_bpwr) : 0u;    /* not the E3T engine's scale */
                if (level > 2048u) level = 2048u;
#if TG_TUNE_LAYOUT == 2
                /* N3: the band power does not follow the signal (it read -107 dBm with a clean picture). Only the AP test
                 * image (s2_level) sends a level: the antenna with the strongest input, its level and its gain. */
                uint32_t hud_level = 0u;
                int hud_gain = gain_db, hud_best = -1000;
                for (int a = 0; a < 4; a++) {
                    const int g = (int8_t)(lv[a] >> 16);
                    if (lv[a] & 0x80000000u) { lv_sum[a] += (double)((lv[a] >> 26) & 31u); lv_n[a]++; }   /* its SNR */
                    if (lv_dbm[a] != 0.0 && (int)lrint(lv_dbm[a]) > hud_best) {
                        hud_best = (int)lrint(lv_dbm[a]);
                        hud_gain = g;                   /* the "peak" that gives this figure at this gain, for est_dbm() */
                        const double p = pow(10.0, (lv_dbm[a] + 95.0 + (double)g) / 20.0);
                        hud_level = p < 2.0 ? 2u : p > 65535.0 ? 65535u : (uint32_t)lrint(p);
                    }
                }
#else
                const uint32_t hud_level = level;
                const int hud_gain = gain_db;
#endif
                ofdm_status_t st;
                if (now - last_hud >= 150000u) {
                    last_hud = now;
                    ofdm_dsp_set_doubt(fe, doubt_mode());
                    cells_rec_meta(doubt_mode() ? conceal_marks() : -1, -2, NULL);
                    ofdm_dsp_set_mode(fe, __atomic_load_n(&g_video_mode, __ATOMIC_RELAXED));
#if TG_TUNE_LAYOUT == 2
                    const int cells_on = __atomic_load_n(&g_cells, __ATOMIC_RELAXED), avi_on = __atomic_load_n(&g_avi, __ATOMIC_RELAXED);
                    cells_rec_poll(cells_wish, cells_on && !avi_on);
                    avi_rec_poll(cells_wish, cells_on && avi_on);
#else
                    cells_rec_poll(cells_wish, __atomic_load_n(&g_cells, __ATOMIC_RELAXED));
#endif
                    ofdm_dsp_status(fe, &st);
#if TG_TUNE_LAYOUT == 2
                    int best = -1;
                    for (int a = 0; a < 4; a++) {
                        if (lv_n[a]) {                  /* about half a second of averaging, in 150 ms steps */
                            const double x = lv_sum[a] / (double)lv_n[a];
                            lv_snr[a] = lv_seen[a] ? lv_snr[a] + 0.25 * (x - lv_snr[a]) : x;
                            lv_seen[a] = 1u;
                            lv_sum[a] = 0.0;
                            lv_n[a] = 0u;
                        }
                        if (lv_seen[a]) lv_dbm[a] = N3_NOISE_DBM + lv_snr[a];
                        if (lv_seen[a] && (int)lrint(lv_snr[a]) > best) best = (int)lrint(lv_snr[a]);
                        __atomic_store_n(&g_hud_ant_dbm[a], (int)lrint(lv_dbm[a]), __ATOMIC_RELAXED);
                    }
                    __atomic_store_n(&g_hud_ant_snr, 1, __ATOMIC_RELAXED);
                    __atomic_store_n(&g_hud_snr_best, best, __ATOMIC_RELAXED);
#endif
                    hud_update_state(hud_level, hud_gain, 2, st.locked, st.mode, st.evm_db, ch_idx);
                    if (st.locked && st.frames) {
                        osd_to_log(ofdm_dsp_osd(fe), now);
                        const int down = osd_disarmed(ofdm_dsp_osd(fe));
                        if (down || __atomic_load_n(&g_ground, __ATOMIC_RELAXED) >= 0) __atomic_store_n(&g_ground, down, __ATOMIC_RELAXED);
                        __atomic_store_n(&g_armed, armed_step(&armed, ofdm_dsp_osd(fe), freq_mhz, now), __ATOMIC_RELAXED);
                    }
                    if (!__atomic_load_n(&g_rec_by_osd, __ATOMIC_RELAXED)) g_rec_switch = (rec_switch_t){ -1, -1, 0 };
                    else if (st.locked && rec_switch_step(&g_rec_switch, rec_switch_read(ofdm_dsp_osd(fe)), 3)) {
                        fprintf(stderr, "open_ofdm: record switch %s\n", g_rec_switch.is ? "on" : "off");
                        last_log = 0;       /* the status file now, not in 2 s */
                    }
                    __atomic_store_n(&g_hud_rec_sw, g_rec_switch.is, __ATOMIC_RELAXED);
                }

                const uint64_t last_f = __atomic_load_n(&lctx.last_frame_us, __ATOMIC_ACQUIRE);
                const uint64_t shown_f = __atomic_load_n(&lctx.shown_frames, __ATOMIC_RELAXED);
                if (band_sel < 0 && can_narrow_dsp) {
                    if (shown_f >= BAND_FRAMES) {
                        band_memo_seen(&bmemo, freq_mhz, band);
                    } else if (shown_f == 0u && !(bmemo.known && bmemo.freq == freq_mhz && (bmemo.tries % BAND_RETRY) != 0)) {
                        const uint64_t wait_band_us = (band == OFDM_BAND_WIDE) ? 1800000u : 1500000u;
                        if (now > lctx.tuned_us + wait_band_us) {
                            ofdm_dsp_status(fe, &st);
                            if (!st.locked && st.frames == 0u) {
                                band = (band == OFDM_BAND_WIDE) ? OFDM_BAND_NARROW : OFDM_BAND_WIDE;
                                auto_band_probe = 1;
                                div_restart = 1;
                                break;
                            }
                        }
                    }
                }
                /* N3 with fly_keep: "picture lost" only after 3.5 s; the Goggles 3 as before */
                const uint64_t grace_us = shown_f ? ((TG_TUNE_LAYOUT == 2 && set.fly_keep) ? 3500000u : 1500000u) : 500000u;
                const int due = now - last_ui >= 250000u && (last_f == 0u || (now > last_f && now - last_f >= grace_us));
                if (due) last_ui = now;
                if (due && !view_holds(&lctx)) {
                    ofdm_dsp_status(fe, &st);
                    live_info_t in = { .gain_db = hud_gain, .peak = hud_level, .sync = st.locked,
                                       .locked = st.locked, .video = 0, .evm_db = st.evm_db, .cp = st.acq_cp };
                    char nopic[96];
                    const char *hint = panel_hides() ? HINT_PANEL
                                     : st.locked ? HINT_WHOLE
                                     : (now - lctx.tuned_us > 4000000u) ? hint_no_picture(nopic, sizeof nopic, lctx.freq_mhz)
                                     : HINT_LOOKING;
                    draw_status_screen(&lctx, shown_f ? "Picture lost" : st.locked ? "Locked" : "Searching",
                                       shown_f ? HUD_RED : st.locked ? HUD_GREEN : HUD_AMBER, hint, &in);
                }

                if (now - last_log >= 2000000u) {
#if TG_TUNE_LAYOUT == 2
                    if (g_n3_s2_level)
                        fprintf(stderr, "open_ofdm (s2): level rms/gain A0 %u/%+d A1 %u/%+d A2 %u/%+d A3 %u/%+d, snr %u %u %u %u, shown %d dBm, avg %d %d %d %d\n",
                                lv[0] & 0xffffu, (int8_t)(lv[0] >> 16), lv[1] & 0xffffu, (int8_t)(lv[1] >> 16), lv[2] & 0xffffu,
                                (int8_t)(lv[2] >> 16), lv[3] & 0xffffu, (int8_t)(lv[3] >> 16),
                                (lv[0] >> 26) & 31u, (lv[1] >> 26) & 31u, (lv[2] >> 26) & 31u, (lv[3] >> 26) & 31u, hud_level ? hud_best : 0,
                                (int)lrint(lv_dbm[0]), (int)lrint(lv_dbm[1]), (int)lrint(lv_dbm[2]), (int)lrint(lv_dbm[3]));
#endif
                    ofdm_dsp_status(fe, &st);
                    s2_radio_stats_t rst;
                    s2_radio_stats(&rst);
                    const ofdm_osd_t *osd = ofdm_dsp_osd(fe);
                    /* rt: of the symbols sent in this time how many arrived demodulated; 100 % is keeping up */
                    const double sent = (double)(now - logged) * ofdm_band_msps(band) / OFDM_T;
                    char logline[1500], pt[520], lk[128];
                    pic_times(&pic, pt, sizeof pt);
                    link_line(&pic, &st.evm, &evm_was, lk, sizeof lk);
                    /* pwr: the mean power in the band; ng: symbols the radio calls bad. pics: short of cells/of more than a
                     * row, with symbols kept that look like none (how many), with skipped ones (how many); symbols that came
                     * twice. ph: symbols with another pilot phase than the one due / times the count was changed */
                    ofdm_dsp_count_t c;
                    ofdm_dsp_count(fe, &c);
                    /* dcx: places in the symbol found bad in every symbol now (the stripes of broken blocks around the DC
                     * hole, view/bad_carriers.h) / looks that found some, of the looks in these two seconds */
                    static uint32_t bc_looks_was, bc_found_was;
                    uint32_t bc_looks, bc_found;
                    const int bc_now = ofdm_dsp_bad_carriers(fe, &bc_looks, &bc_found);
                    char dcx[48];
                    snprintf(dcx, sizeof dcx, " dcx=%d/%u/%u", bc_now, bc_found - bc_found_was, bc_looks - bc_looks_was);
                    bc_looks_was = bc_looks;
                    bc_found_was = bc_found;
                    snprintf(logline, sizeof logline,
                             "open_ofdm (s2): %dMHz engine=dsp ants=%d rt=%.1f%% chunks/2s=%u rdrop=%u lost=%u skips=%u resets=%u revived=%u locked=%d mode=%s frames=%llu shown=%llu rep=%llu evm=%.1fdB drop=%llu(+%llu) level=%u %s osd=%d/%llu/%llu pwr=%.1fdB ng=%.1f%% pics=%llu/%llu kept=%llu(%llu) gaps=%llu(%llu) twice=%llu ph=%llu/%llu%s%s\n",
                             freq_mhz, n_ants, sent > 0.0 ? 100.0 * flow.got / sent : 0.0,
                             rst.chunks && rst.syms >= rst.chunks ? (unsigned)(flow.got / (rst.syms / rst.chunks)) : (flow.got / S2_DEMOD_CHUNK_SYMS),
                             rst.ring_drops, flow.lost, flow.skips, flow.resets, revived, st.locked, st.mode ? st.mode->name : "?",
                             (unsigned long long)st.frames, (unsigned long long)shown_f,
                             (unsigned long long)__atomic_load_n(&pic.ps.replaced, __ATOMIC_RELAXED), st.evm_db,
                             (unsigned long long)st.dropped, (unsigned long long)(st.dropped - log_drop), level, pt,
                             __atomic_load_n(&g_show_osd, __ATOMIC_RELAXED), (unsigned long long)osd->packets, (unsigned long long)osd->bad,
                             flow.got && bpwr_sum > 0.0 ? 10.0 * log10(bpwr_sum / flow.got) : 0.0, flow.got ? 100.0 * not_good / flow.got : 0.0,
                             (unsigned long long)(c.short_pics - cw.short_pics), (unsigned long long)(c.lost_pics - cw.lost_pics),
                             (unsigned long long)(c.saved_pics - cw.saved_pics), (unsigned long long)(c.kept - cw.kept),
                             (unsigned long long)(c.gap_pics - cw.gap_pics), (unsigned long long)(c.filled - cw.filled),
                             (unsigned long long)(c.twice - cw.twice), (unsigned long long)(c.ph_odd - cw.ph_odd),
                             (unsigned long long)(c.ph_turns - cw.ph_turns), dcx, lk);
                    cw = c;
                    bpwr_sum = 0.0;
                    not_good = 0;
                    last_log = logged = now;
                    log_drop = st.dropped;
                    flow.got = flow.lost = flow.skips = flow.resets = 0;
                    if (remove(SHOT_DIR "shot.req") == 0) __atomic_store_n(&g_shot, 1, __ATOMIC_RELAXED);
                    if (g_later.running) later_to(LATER_LOG, "", logline, 0);
                    else fputs(logline, stderr);
                    if (rl_line(&rl, logline, sizeof logline)) rl_say(&rl, logline);
                    if (st.locked) {
                        char val[64];
                        snprintf(val, sizeof val, "%s %.0fdB", st.mode ? st.mode->name : "OFDM", -st.evm_db);
                        write_home_status("green", val, detail, "Live", link_bars(st.evm_db));
                    } else {
                        write_home_status("amber", "Searching", detail, "Wait", 0);
                    }
                }
                if (rl.out[0]) {            /* bursts and the line of the two seconds; what the writer is too busy for waits */
                    if (!g_later.running) fputs(rl.out, stderr);
                    if (!g_later.running || later_to(LATER_LOG2, "", rl.out, 0)) rl.out[0] = 0;
                }
            }

            hud_update_state(0u, gain_db, 2, 0, NULL, 0.0, ch_idx);
            pthread_mutex_lock(&G.mu);                      /* as in run_live: the same camera again, the panel stays as it is */
            G.keep = !g_stop && lctx.freq_mhz == freq_mhz && (div_restart || dead);
            if (!G.keep) __atomic_store_n(&g_ground, -1, __ATOMIC_RELAXED);
            pthread_mutex_unlock(&G.mu);
            ps_stop(&pic.ps);
            pthread_join(pic_th, NULL);
            inline_pic_free(&pic.inl);
            ps_free(&pic.ps);
            pthread_mutex_destroy(&pic.mu);
            ofdm_dsp_destroy(fe);
            lctx.fe = NULL;
            __atomic_store_n(&lctx.shown_frames, 0u, __ATOMIC_RELAXED);
            __atomic_store_n(&lctx.last_frame_us, 0u, __ATOMIC_RELEASE);
        }

        if (dead) {
            s2_radio_drop();
            if (g_stop) break;
            if (now_us() - loaded_us > REVIVE_FORGET) in_a_row = 0;
            if (in_a_row >= DSP_REVIVES) { dsp_failed(&lctx, "the radio stops again and again"); break; }
            in_a_row++;
            revived++;
            fprintf(stderr, "open_ofdm (s2): the radio stopped after %.1f s, starting it again (%u)\n",
                    (double)(now_us() - loaded_us) * 1e-6, revived);
            write_home_status("amber", "Radio restart", detail, "Wait", 0);
            status_unless_held(&lctx, "RADIO RESTARTS", HUD_RED, "Starting the radio again - the picture comes back by itself in about 10 s", NULL);
            if (dsp_load(&lctx, files) < 0) { dsp_failed(&lctx, "the radio does not start again"); break; }
            loaded_us = now_us();
            continue;
        }

        s2_radio_stop();
        if (rqt.how == RQ_FULL) rqt.stopped = now_us();
        if (rqt.how == RQ_SOFT) rqt.how = 0;          /* that stream is gone */
        s2_radio_stats_t fst;
        s2_radio_stats(&fst);
        const double syms_per_ck = (fst.chunks && fst.syms >= fst.chunks) ? (double)(fst.syms / fst.chunks) : (double)S2_DEMOD_CHUNK_SYMS;
        fprintf(stderr, "open_ofdm (s2): stopped (chunks=%llu ap_ovr=%u ap_avg=%u us [dsp=%u ap=%u] max=%u us, a chunk lasts %.0f us)\n",
                (unsigned long long)fst.chunks, fst.ap_overruns, fst.ap_avg_proc_us, fst.ap_avg_dsp_us, fst.ap_avg_ap_us,
                fst.ap_max_proc_us, syms_per_ck * OFDM_T / ofdm_band_msps(band));
        struct s2_ofdm_telem tm;
        const int have_tm = s2_radio_telem(&tm) == 0;
        if (have_tm && tm.ant_mask == 0x0fu)        /* cp: the time its processor takes for a set of weights (how many) */
            fprintf(stderr, "open_ofdm (s2): telem state=%u A0=%+d(rms=%u pk=%u) A1=%+d(rms=%u pk=%u) A2=%+d(rms=%u pk=%u) "
                    "A3=%+d(rms=%u pk=%u) clip=0x%x share=%u/%u/%u/%u cp=%uus(%u) nco=%+dHz cfo=%+dHz coh=%u/1024 "
                    "slip=%+d(cnt=%u rev=%u) agc=%u ovr=%u\n",
                    tm.state, tm.gain_a0, tm.rms_a0, tm.peak_a0, tm.gain_a1, tm.rms_a1, tm.peak_a1, tm.gain_a2, tm.rms_a2,
                    tm.peak_a2, tm.gain_a3, tm.rms_a3, tm.peak_a3, tm.clip_mask, tm.share_q8 & 0xffu,
                    (tm.share_q8 >> 8) & 0xffu, (tm.share_q8 >> 16) & 0xffu, tm.share_q8 >> 24, tm.cp_build_us, tm.cp_builds,
                    tm.nco_hz, tm.cfo_resid_hz, tm.cp_coh_q10, tm.slip_total, tm.slip_count, tm.slip_rev, tm.agc_updates,
                    tm.overruns);
        else if (have_tm)
            fprintf(stderr, "open_ofdm (s2): telem state=%u gA2=%+d(rms=%u pk=%u) gA3=%+d(rms=%u pk=%u) nco=%+dHz cfo=%+dHz "
                    "coh=%u/1024 slip=%+d(cnt=%u rev=%u) agc=%u ovr=%u\n",
                    tm.state, tm.gain_a2, tm.rms_a2, tm.peak_a2, tm.gain_a3, tm.rms_a3, tm.peak_a3, tm.nco_hz, tm.cfo_resid_hz,
                    tm.cp_coh_q10, tm.slip_total, tm.slip_count, tm.slip_rev, tm.agc_updates, tm.overruns);
        if (have_tm && (tm.reserved_d1 & 0x80000000u))      /* s2_relock_counts() */
            fprintf(stderr, "open_ofdm (s2): search for a weak signal: %u places found, gone there %u, already there %u, "
                    "carriers %s (each counts to 255)\n", tm.reserved_d1 & 0xffu, (tm.reserved_d1 >> 8) & 0xffu,
                    (tm.reserved_d1 >> 16) & 0xffu, (tm.reserved_d1 & (1u << 24)) ? "known" : "not known");
        if (lctx.freq_mhz == freq_mhz && !div_restart) break;
    }
    cells_rec_end();
#if TG_TUNE_LAYOUT == 2
    avi_rec_end();
#endif
    s2_radio_close();               /* nothing to do after s2_radio_drop() */

out_radio:
    draw_status_screen(&lctx, "Stopping", HUD_WHITE, g_to_analog ? "Analog takes over..." : "Giving the radio back to the goggles...", NULL);
    back = radio_give_back();
    if (back < 0) back = radio_give_back();
    if (!g_to_analog) fprintf(stderr, "open_ofdm: stock O4 radio firmware %s\n", back == 0 ? "is back" : "did NOT come back: switch the goggles off and on");

out_screen:
    cells_rec_stop();
#if TG_TUNE_LAYOUT == 2
    avi_rec_stop();
#endif
    hud_stop();
    __atomic_store_n(&g_live, NULL, __ATOMIC_RELEASE);
    cam_stop();
    if (lctx.screen_ok) screen_close();
    panel_clock_end();                                         /* also if the screen never opened */
    pthread_mutex_destroy(&lctx.screen_mu);
    keys_stop();
    later_stop();
    if (back < 0) write_home_status("red", "Radio off", "Switch the goggles off and on", "Off", 0);
    else write_home_status("grey", "Off", off_text(), "Off", 0);
    if (lock_fd >= 0) close(lock_fd);
    return 0;
}

/* keep (N3, dsp_live): after a PASS our DSP stays on instead of the stock one, the hook stays in, and the stream looks at
 * it between its requests (radio.c dsp_live_step); the radio's next reset brings the stock DSP back */
/* OP_FE27 on one fixed block (fw/dsp/fe27_kernels.py make_device_test): write the inputs and tables, run the op,
 * compare what each kernel left in DMEM with the model. The first stage that differs is the kernel to look at. */
#define DSP_OP_FE27 26u
static int run_fe27_test(const char *path) {
    FILE *f = fopen(path, "rb");
    if (!f) { fprintf(stderr, "dsp-fe27: cannot open %s\n", path); return 1; }
    static uint8_t blob[64 * 1024], got[8 * 1024];
    const size_t len = fread(blob, 1, sizeof blob, f);
    fclose(f);
    uint32_t h[8];
    if (len < sizeof h) { fprintf(stderr, "dsp-fe27: short file\n"); return 1; }
    memcpy(h, blob, sizeof h);
    if (h[0] != 0x37324546u || h[1] != 1u) { fprintf(stderr, "dsp-fe27: bad file 0x%08x v%u\n", h[0], h[1]); return 1; }
    size_t o = sizeof h;
    for (uint32_t i = 0; i < h[2]; i++) {
        uint32_t a, n;
        if (o + 8 > len) goto bad;
        memcpy(&a, blob + o, 4); memcpy(&n, blob + o + 4, 4);
        if (o + 8 + n > len) goto bad;
        if (radio_dsp_write(a, blob + o + 8, n) < 0) { fprintf(stderr, "dsp-fe27: write 0x%05x (%u B) failed\n", a, n); return 1; }
        o += 8 + n;
    }
    uint32_t cyc = 0u;
    if (radio_dsp_rpc(h[4], h[5], h[6], h[7], 0u, 0u, &cyc, NULL) < 0) { fprintf(stderr, "dsp-fe27: OP_FE27 failed (no answer)\n"); return 1; }
    char line[320];
    int pos = snprintf(line, sizeof line, "dsp-fe27: op=%.1fus (block 50.0us)", (double)cyc / 624.0);
    int fail = 0;
    for (uint32_t i = 0; i < h[3]; i++) {
        uint32_t a, n;
        char name[5] = { 0 };
        if (o + 12 > len) goto bad;
        memcpy(&a, blob + o, 4); memcpy(&n, blob + o + 4, 4); memcpy(name, blob + o + 8, 4);
        if (o + 12 + n > len || n > sizeof got) goto bad;
        const uint8_t *exp = blob + o + 12;
        if (radio_dsp_read(a, got, n) < 0) { fprintf(stderr, "dsp-fe27: read %s failed\n", name); return 1; }
        uint32_t bad_w = 0u, first = 0u, gw = 0u, ew = 0u;
        for (uint32_t w = 0; w < n / 4; w++) {
            if (memcmp(got + 4 * w, exp + 4 * w, 4) == 0) continue;
            if (!bad_w) { first = w; memcpy(&gw, got + 4 * w, 4); memcpy(&ew, exp + 4 * w, 4); }
            bad_w++;
        }
        if (pos < (int)sizeof line) pos += snprintf(line + pos, sizeof line - (size_t)pos, " %s=%u/%u", name, bad_w, n / 4);
        if (bad_w) {
            fprintf(stderr, "dsp-fe27: %s first wrong word %u: got 0x%08x want 0x%08x\n", name, first, gw, ew);
            fail = 1;
        }
        o += 12 + n;
    }
    fprintf(stderr, "%s %s\n", line, fail ? "FAIL" : "PASS");
    return fail;
bad:
    fprintf(stderr, "dsp-fe27: file cut short at %zu of %zu B\n", o, len);
    return 1;
}

#if TG_TUNE_LAYOUT == 2
/* N3, dsp_live after the front end's PASS: the tables of OP 27 (fe27_live.bin, next to fe27_test.bin) into the DSP, then
 * the hook's stream through it (fw/hook/fe27_run.h) */
static int start_fe27_live(const char *test_path) {
    char path[300];
    snprintf(path, sizeof path, "%s", test_path);
    char *p = strstr(path, "fe27_test.bin");
    if (!p) return 1;
    memcpy(p, "fe27_live.bin", 13);
    FILE *f = fopen(path, "rb");
    if (!f) { fprintf(stderr, "dsp-fe27: cannot open %s: not in the stream\n", path); return 1; }
    static uint8_t blob[32 * 1024];
    const size_t len = fread(blob, 1, sizeof blob, f);
    fclose(f);
    uint32_t h[3];
    if (len < sizeof h) goto bad;
    memcpy(h, blob, sizeof h);
    if (h[0] != 0x4C374546u || h[1] != 4u) goto bad;      /* v4: the DSP packs the 6+6 bits (v3: 12-bit words, v2: the slots in SHARERAM) */
    size_t o = sizeof h;
    for (uint32_t i = 0; i < h[2]; i++) {
        uint32_t a, n;
        if (o + 8 > len) goto bad;
        memcpy(&a, blob + o, 4); memcpy(&n, blob + o + 4, 4);
        if (o + 8 + n > len) goto bad;
        if (radio_dsp_write(a, blob + o + 8, n) < 0) { fprintf(stderr, "dsp-fe27: live write 0x%05x failed\n", a); return 1; }
        o += 8 + n;
    }
    uint32_t w0 = 0u;
    if (radio_dsp_fe27(1u, &w0, NULL, NULL) < 0 || !(w0 & 1u)) {
        fprintf(stderr, "dsp-fe27: the hook did not take the front end (0x%08x)\n", w0);
        return 1;
    }
    fprintf(stderr, "dsp-fe27: live tables in (%u parts), the stream goes through the DSP\n", h[2]);
    return 0;
bad:
    fprintf(stderr, "dsp-fe27: %s is not a front-end table file\n", path);
    return 1;
}
#endif

static int run_dsp_test(const char *hook_path, const char *boot_path, const char *rpc_path, const char *fe_path, int keep) {
    int loaded_here = 0, rc = 1;
    /* Always a fresh hook: one left in the radio by an earlier run may be an older build */
    if (radio_hooked()) {
        fprintf(stderr, "dsp-test: the radio has a hook of an earlier run: back to stock, then a fresh hook\n");
        if (radio_stock(1) < 0) { fprintf(stderr, "dsp-test: back to stock failed\n"); return 1; }
    }
    if (radio_load(hook_path, &g_stop) < 0) { fprintf(stderr, "dsp-test: radio_load failed (hook %s)\n", hook_path); radio_stock(1); return 1; }
    fprintf(stderr, "dsp-test: fresh hook loaded (%s)\n", hook_path);
    loaded_here = 1;
    if (radio_open() < 0) { fprintf(stderr, "dsp-test: radio_open failed (USB attach)\n"); if (loaded_here) radio_stock(1); return 1; }

    uint32_t boot_cyc = 0u, noop_cyc = 0u, fft_cyc = 0u;
    if (radio_dsp_load(boot_path, rpc_path, &boot_cyc) < 0) { fprintf(stderr, "dsp-test: radio_dsp_load failed (boot %s, rpc %s)\n", boot_path, rpc_path); goto out; }
    if (radio_dsp_rpc(DSP_OP_NOOP, 0u, 0u, 0u, 0u, 0u, &noop_cyc, NULL) < 0) {
        fprintf(stderr, "dsp-test: OP_NOOP failed\n");
        goto out;
    }

    int16_t in_iq[1024 * 2], out_iq[1024 * 2];
    const int k0 = 37;
    for (int n = 0; n < 1024; n++) {
        const double ang = 2.0 * M_PI * (double)(k0 * n) / 1024.0;
        in_iq[2 * n]     = (int16_t)lrint(1536.0 * cos(ang));
        in_iq[2 * n + 1] = (int16_t)lrint(1536.0 * sin(ang));
    }
    if (radio_dsp_write(0x20000u, in_iq, sizeof in_iq) < 0 ||
        radio_dsp_rpc(DSP_OP_FFT1024, 0x20000u, 0x22000u, 0x24000u, 0u, 0u, &fft_cyc, NULL) < 0 ||
        radio_dsp_read(0x22000u, out_iq, sizeof out_iq) < 0) {
        fprintf(stderr, "dsp-test: OP_FFT1024 transfer/RPC failed\n");
        goto out;
    }
    int best_k = 0;
    double best_p = -1.0, max_spur = 0.0;
    for (int k = 0; k < 1024; k++) {
        const double re = (double)out_iq[2 * k], im = (double)out_iq[2 * k + 1];
        const double p = re * re + im * im;
        if (p > best_p) { best_p = p; best_k = k; }
    }
    for (int k = 0; k < 1024; k++) {
        if (k == best_k) continue;
        const double re = (double)out_iq[2 * k], im = (double)out_iq[2 * k + 1];
        const double p = re * re + im * im;
        if (p > max_spur) max_spur = p;
    }
    const double sfdr_db = 10.0 * log10(best_p / (max_spur > 1e-12 ? max_spur : 1e-12));
    const int pass = (best_k == k0 && sfdr_db >= 65.0);
    fprintf(stderr, "dsp-test: boot=%.1fus noop=%.2fus fft1024=%.2fus peak_bin=%d/%d sfdr=%.1fdB %s\n",
            (double)boot_cyc / 624.0, (double)noop_cyc / 624.0, (double)fft_cyc / 624.0,
            best_k, k0, sfdr_db, pass ? "PASS" : "FAIL");
    rc = pass ? 0 : 1;
    const int fe_ok = pass && fe_path && run_fe27_test(fe_path) == 0;
#if TG_TUNE_LAYOUT == 2
    if (keep && pass) {
        const int fe_on = fe_ok && g_test.dsp_fe && start_fe27_live(fe_path) == 0;
        radio_close();
        radio_dsp_live(fe_on ? 2 : 1);
        fprintf(stderr, "dsp-live: our DSP stays on%s; the stream starts with it, first look after 5 s\n",
                fe_on ? " as the stream's front end (four combined, 27 MS/s)" : "");
        return 0;
    }
#else
    (void)keep;
    (void)fe_ok;
#endif
out:
    (void)radio_dsp_halt();
    radio_close();
    if (loaded_here) radio_stock(1);
    return rc;
}

#if TG_TUNE_LAYOUT == 2
/* N3, the menu's Engine = DSP (the default): the channel is received by the 4-antenna DSP engine under our own radio
 * firmware, the images s2_iq_check() ran. test.txt s2_live = 0 or 1 overrides the menu. Factory trims (s2_trim = 1) and
 * analog DC calibration (s2_dcoc = 1) are off until each is tried */
static int g_n3_s2_dcoc;     /* test.txt s2_dcoc = 1: with the analog DC calibration */
static int g_n3_s2_dcdiag;   /* test.txt s2_dcdiag = 1: log a DC diagnostic at the start of the channel */
static int g_n3_s2_trim;     /* test.txt s2_trim = 1: with this goggles' factory gain trims */
static int g_n3_steadier = -1;  /* test.txt steadier = 0: weights as before (Faster), 1: symbols wait 0.47 ms, 2: 0.31 ms; -1: the settings */
static int g_n3_s2_plain;    /* test.txt s2_plain = 1: the images without weights that follow, whatever the settings say */
/* test.txt amt_copy = 1: the factory calibration file onto the SD card, to look up where the N3 keeps its trims. Only read
 * from /cali. It is this goggles' own data: not for the repository or for anyone else */
static void n3_amt_copy(void) {
    FILE *in = fopen("/cali/sdr/nvram/amt.bin", "rb"), *out = in ? fopen(SD_LOG_DIR "/amt.bin", "wb") : NULL;
    char buf[4096];
    size_t n, all = 0;
    int ok = out != NULL;
    while (ok && (n = fread(buf, 1, sizeof buf, in)) > 0) { ok = fwrite(buf, 1, n, out) == n; all += n; }
    if (in) { ok = ok && !ferror(in); fclose(in); }
    if (out) { ok = fclose(out) == 0 && ok; sync(); }
    fprintf(stderr, "open_ofdm: amt.bin copy to the SD card: %s, %zu bytes\n", ok ? "done" : "FAILED", all);
}

/* test.txt's s2_* keys; returns s2_live, or -1 when the file does not set it */
static int n3_s2_test_keys(void) {
    FILE *f = fopen(SD_LOG_DIR "/test.txt", "r");
    if (!f) return -1;
    char ln[96];
    int v, on = -1, amt = 0;
    while (fgets(ln, sizeof ln, f)) {
        if (sscanf(ln, " s2_live = %d", &v) == 1) on = !!v;
        else if (sscanf(ln, " s2_dcoc = %d", &v) == 1) g_n3_s2_dcoc = !!v;
        else if (sscanf(ln, " s2_dcdiag = %d", &v) == 1) g_n3_s2_dcdiag = !!v;
        else if (sscanf(ln, " s2_trim = %d", &v) == 1) g_n3_s2_trim = !!v;
        else if (sscanf(ln, " s2_plain = %d", &v) == 1) g_n3_s2_plain = !!v;
        else if (sscanf(ln, " s2_level = %d", &v) == 1) g_n3_s2_level = !!v;
        else if (sscanf(ln, " show_lost = %d", &v) == 1) g_n3_show_lost = !!v;
        else if (sscanf(ln, " steadier = %d", &v) == 1) g_n3_steadier = v < 0 || v > 2 ? -1 : v;
        else if (sscanf(ln, " relock = %d", &v) == 1) {     /* 0: the radio without its search for a weak signal */
            s2_stream_opts_t o;
            s2_radio_get_opts(&o);
            o.no_relock = !v;
            s2_radio_set_opts(&o);
        }
        else if (sscanf(ln, " rf_pins = %d", &v) == 1) s2_radio_set_rf_pins(v);
        else if (sscanf(ln, " adc_dji = %d", &v) == 1) s2_radio_set_adc_dji(v);
        else if (sscanf(ln, " lna = %d", &v) == 1) s2_radio_set_lna(v);
        else if (sscanf(ln, " avi = %d", &v) == 1) g_n3_avi = !!v;
        else if (sscanf(ln, " amt_copy = %d", &v) == 1) amt = !!v;
    }
    fclose(f);
    if (amt) n3_amt_copy();
    return on;
}

static int n3_s2_live(int freq_mhz, int gain_db, int show_osd, const char *hook_path, const ofdm_settings_t *set) {
    /* the AP and CP images as the settings ask (weights that follow, the slicer's doubts), as on the Goggles 3; the L1C is
     * the N3's own */
    const char *ap_name = NULL, *cp_name = NULL;
    const int fol = !g_n3_s2_plain && ofdm_dsp4_images(set, &ap_name, &cp_name);
    const int doubts = fol && ofdm_dsp4_doubts(set);
    const char *const name[5] = { fol ? ap_name : "ap_ofdm4.bin", fol ? cp_name : "cp_ofdm4.bin", "l1c_ofdm4n.bin",
                                  "dsp_boot.bin", doubts ? "dsp_rpc4d.bin" : "dsp_rpc4.bin" };
    static char file[5][320];
    /* the N3's level version of the AP image, "..._lv.bin". The extra-log images (rx_log) have none. */
    if (fol && set->rx_log) g_n3_s2_level = 0;
    char ap_level[64];
    snprintf(ap_level, sizeof ap_level, "%.*s_lv.bin", (int)(strlen(name[0]) - 4u), name[0]);
    const char *slash = strrchr(hook_path, '/');     /* next to the hook image, as s2_load_test() */
    for (int f = 0; f < 5; f++)
        snprintf(file[f], sizeof file[f], "%.*s%s", slash ? (int)(slash + 1 - hook_path) : 0, hook_path,
                 f == 0 && g_n3_s2_level ? ap_level : name[f]);
    const dsp_files_t files = { file[0], file[1], file[2], file[3], file[4], 4, 0 };
    if (g_n3_s2_trim) unsetenv("OFDM_NO_AMT_TRIM");
    else setenv("OFDM_NO_AMT_TRIM", "1", 1);
    if (g_n3_s2_dcoc) unsetenv("OFDM_NO_DCOC");
    else setenv("OFDM_NO_DCOC", "1", 1);
    if (g_n3_s2_dcdiag) setenv("OFDM_DC_DIAG", "1", 1);
    else unsetenv("OFDM_DC_DIAG");
    s2_radio_set_upstream_cal(1);                    /* for the RC calibration */
    fprintf(stderr, "open_ofdm: N3 DSP engine: analog DC calibration %s, factory trims %s\n",
            g_n3_s2_dcoc ? "on" : "off", g_n3_s2_trim ? "on" : "off");
    fprintf(stderr, "open_ofdm: N3 DSP engine: weights %s%s (%s, %s, %s)\n", !fol ? "as upstream" :
            set->steady == 2 ? "follow, symbols wait 0.31 ms for them" : set->steady ? "follow, symbols wait 0.47 ms for them" : "follow",
            doubts ? ", with the slicer's doubts" : "", g_n3_s2_level ? ap_level : name[0], name[1], name[4]);
    cells_rec_meta(-2, OFDM_ENGINE_DSP4, g_n3_s2_level ? ap_level : name[0]);    /* the lossless recording tells what it was received with */
    return run_live_dsp(freq_mhz, OFDM_BAND_WIDE, 1, gain_db, show_osd, &files);
}
#endif

int main(int argc, char **argv) {
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    ofdm_blocks_init();

    static char hook_b[256], ap_b[256], cp_b[256], l1c_b[256], boot_b[256], rpc_b[256];
    const char *hook_path = ofdm_file(hook_b, sizeof hook_b, "assets/radio_hook.bin");
    const char *const ap_std = ofdm_file(ap_b, sizeof ap_b, "assets/ap_ofdm.bin"), *const cp_std = ofdm_file(cp_b, sizeof cp_b, "assets/cp_ofdm.bin");
    const char *const l1c_std = ofdm_file(l1c_b, sizeof l1c_b, "assets/l1c_ofdm.bin"), *const rpc_std = ofdm_file(rpc_b, sizeof rpc_b, "assets/dsp_rpc.bin");
    const char *ap_path = ap_std, *cp_path = cp_std, *l1c_path = l1c_std, *rpc_path = rpc_std;
    const char *boot_path = ofdm_file(boot_b, sizeof boot_b, "assets/dsp_boot.bin");
    if (argc >= 2 && strcmp(argv[1], "convert") == 0) return convert_main(argc - 2, argv + 2);
    if (argc >= 2 && strcmp(argv[1], "play") == 0) return play_main(argc - 2, argv + 2);
    if (argc >= 2 && strcmp(argv[1], "thumbs") == 0) return thumbs_main(argc - 2, argv + 2);
    if (argc >= 2 && strcmp(argv[1], "c2d-test") == 0) return screen_c2d_test();
    if (argc >= 2 && strcmp(argv[1], "stock") == 0) return radio_stock(1) == 0 ? 0 : 1;
    if (argc >= 3 && strcmp(argv[1], "load") == 0) return radio_load(argv[2], &g_stop) == 0 ? 0 : 1;
    if (argc >= 4 && strcmp(argv[1], "load-s2") == 0) return radio_load_s2(argv[2], argv[3], &g_stop) == 0 ? 0 : 1;
    if (argc >= 4 && strcmp(argv[1], "load-s2-lite") == 0) return radio_load_s2_lite(argv[2], argv[3], &g_stop) == 0 ? 0 : 1;
    if (argc >= 2 && strcmp(argv[1], "demod-batch") == 0) {
        s2_demod_batch_cfg_t cfg;
        memset(&cfg, 0, sizeof cfg);
        cfg.ants      = 2;
        cfg.offset_hz = -487000.0;
        cfg.boot_path = boot_path;
        cfg.rpc_path  = rpc_path;
        int batch_l1c_lite = 0;
        for (int i = 2; i < argc; i++) {
            if (strcmp(argv[i], "--ant1") == 0) cfg.ants = 1;
            else if (strcmp(argv[i], "--ant2") == 0) cfg.ants = 2;
            else if (strcmp(argv[i], "--ant4") == 0) cfg.ants = 4;
            else if (strcmp(argv[i], "--wrap") == 0) cfg.wrap_test = 1;
            else if (strcmp(argv[i], "--live-fe") == 0) cfg.live_fe = 1;
            else if (strcmp(argv[i], "--offset") == 0 && i + 1 < argc) cfg.offset_hz = atof(argv[++i]);
            else if (strcmp(argv[i], "--max-syms") == 0 && i + 1 < argc) cfg.max_syms = (uint32_t)strtoul(argv[++i], NULL, 0);
            else if (strcmp(argv[i], "--loop-syms") == 0 && i + 1 < argc) cfg.loop_syms = (uint32_t)strtoul(argv[++i], NULL, 0);
            else if (strcmp(argv[i], "--sec") == 0 && i + 1 < argc) cfg.dur_sec = atof(argv[++i]);
            else if (strcmp(argv[i], "--loop-sec") == 0 && i + 1 < argc) cfg.loop_sec = atof(argv[++i]);
            else if (strcmp(argv[i], "--cfo-hz") == 0 && i + 1 < argc) cfg.inj_cfo_hz = atof(argv[++i]);
            else if (strcmp(argv[i], "--drift-hz-s") == 0 && i + 1 < argc) cfg.drift_hz_s = atof(argv[++i]);
            else if (strcmp(argv[i], "--cp-off") == 0 && i + 1 < argc) cfg.cp_off = atoi(argv[++i]);
            else if ((strcmp(argv[i], "-o") == 0 || strcmp(argv[i], "--out") == 0) && i + 1 < argc) cfg.out_path = argv[++i];
            else if (strcmp(argv[i], "--ap") == 0 && i + 1 < argc) ap_path = argv[++i];
            else if (strcmp(argv[i], "--cp") == 0 && i + 1 < argc) cp_path = argv[++i];
            else if (strcmp(argv[i], "--l1c") == 0 && i + 1 < argc) { l1c_path = argv[++i]; batch_l1c_lite = 1; }
            else if (strcmp(argv[i], "--l1c-lite") == 0) batch_l1c_lite = 1;
            else if (strcmp(argv[i], "--boot") == 0 && i + 1 < argc) cfg.boot_path = argv[++i];
            else if (strcmp(argv[i], "--rpc") == 0 && i + 1 < argc) cfg.rpc_path = argv[++i];
            else if (argv[i][0] != '-') cfg.iq_path = argv[i];
            else { fprintf(stderr, "[demod-batch] unknown arg: %s\n", argv[i]); return 1; }
        }
        if (!cfg.iq_path || !cfg.out_path) {
            fprintf(stderr, "Usage: open_ofdm_view demod-batch <file.iq> [--ant1|--ant2|--ant4] [--offset HZ] [--live-fe] "
                            "[--loop-syms N] [--sec S|--max-syms N] [--cfo-hz HZ] [--drift-hz-s HZ/S] "
                            "[--cp-off SAMPS] [--l1c-lite] -o <out.s2sym|->\n");
            return 1;
        }
        if (cfg.ants == 4) {
            if (ap_path == ap_std) ap_path = ASSET("ap_ofdm4.bin");
            if (cp_path == cp_std) cp_path = ASSET("cp_ofdm4.bin");
            if (l1c_path == l1c_std) l1c_path = ASSET("l1c_ofdm4.bin");
            if (cfg.rpc_path == rpc_std) cfg.rpc_path = ASSET("dsp_rpc4.bin");
        }
        int loaded_here = 0;
        if (!s2_radio_present()) {
            int lrc = cfg.ants == 4 ? radio_load_s2_lite_cp(ap_path, l1c_path, cp_path, &g_stop)
                    : batch_l1c_lite ? radio_load_s2_lite(ap_path, l1c_path, &g_stop)
                                     : radio_load_s2(ap_path, cp_path, &g_stop);
            if (lrc < 0) return 1;
            loaded_here = 1;
        }
        int rc = s2_radio_demod_batch(&cfg);
        if (loaded_here) radio_stock(1);
        return rc == 0 ? 0 : 1;
    }
    if (argc >= 2 && strcmp(argv[1], "dsp-test") == 0) {
        for (int i = 2; i < argc; i++) {
            if (strcmp(argv[i], "--hook") == 0 && i + 1 < argc) hook_path = argv[++i];
            else if (strcmp(argv[i], "--boot") == 0 && i + 1 < argc) boot_path = argv[++i];
            else if (strcmp(argv[i], "--rpc") == 0 && i + 1 < argc) rpc_path = argv[++i];
        }
        return run_dsp_test(hook_path, boot_path, rpc_path, NULL, 0);
    }

    if (argc >= 2 && strcmp(argv[1], "scan") == 0) {
        int gain_db = 12;
        const char *out_path = NULL;
        for (int i = 2; i < argc; i++) {
            if (strcmp(argv[i], "--gain") == 0 && i + 1 < argc) gain_db = atoi(argv[++i]);
            else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) out_path = argv[++i];
            else if (strcmp(argv[i], "--hook") == 0 && i + 1 < argc) hook_path = argv[++i];
        }
        char def_out[256];
        if (!out_path) {
            const char *dd = getenv("TG_DATA_DIR");
            snprintf(def_out, sizeof def_out, "%s/scan-results.txt", dd && *dd ? dd : "/tmp");
            out_path = def_out;
        }
        return run_scan(gain_db, hook_path, out_path);
    }

    int freq_mhz = TG_OPEN_OFDM_DEFAULT_FREQ;
    int gain_db = 12, show_osd = 1, rf_bw = 0, use_nco = 1;
    int band_sel = -1;
    int engine = -1;    /* OFDM_ENGINE_*; -1: not given, the settings decide */
    s2_stream_opts_t s2_opts;
    s2_radio_get_opts(&s2_opts);
    int use_l1c_lite = 0; /* WIP opt-in: standalone l1c_ofdm.bin instead of stock l1c.img + cp_ofdm.bin */
    const char *replay_path = NULL, *ppm_path = NULL, *best_ppm = NULL, *worst_ppm = NULL;
    int bench_nv12 = 0, do_qa = 0, do_video0 = 0, save_at = 0, iq_capture = 0;
    uint32_t replay_rate = 40000000u;
    double offset_hz = 0.0;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--iq-capture") == 0 || (i == 1 && strcmp(argv[i], "iq-capture") == 0)) iq_capture = 1;
        else if ((strcmp(argv[i], "-f") == 0 || strcmp(argv[i], "--freq") == 0) && i + 1 < argc) freq_mhz = atoi(argv[++i]);
        else if (strcmp(argv[i], "--band") == 0 && i + 1 < argc) {
            const char *b = argv[++i];
            band_sel = (strcmp(b, "wide") == 0) ? OFDM_BAND_WIDE : (strcmp(b, "narrow") == 0) ? OFDM_BAND_NARROW : -1;
        }
        else if (strcmp(argv[i], "--engine") == 0 && i + 1 < argc) {
            const char *e = argv[++i];
            engine = (strcmp(e, "s2") == 0) ? OFDM_ENGINE_DSP : (strcmp(e, "s2-4ant") == 0) ? OFDM_ENGINE_DSP4
                   : (strcmp(e, "s2-4ant-up") == 0) ? OFDM_ENGINE_DSP4U : (strcmp(e, "hook") == 0) ? OFDM_ENGINE_E3T : -1;
        }
        else if (strcmp(argv[i], "--bw") == 0 && i + 1 < argc) {
            const char *v = argv[++i];
            rf_bw = (strcmp(v, "27cp") == 0) ? 270 : atoi(v);
        }
        else if (strcmp(argv[i], "--nco") == 0 && i + 1 < argc) use_nco = atoi(argv[++i]) ? 1 : 0;
        else if (strcmp(argv[i], "--gain") == 0 && i + 1 < argc) gain_db = atoi(argv[++i]);
        else if (strcmp(argv[i], "--osd") == 0 && i + 1 < argc) show_osd = atoi(argv[++i]);
        else if (strcmp(argv[i], "--hook") == 0 && i + 1 < argc) hook_path = argv[++i];
        else if (strcmp(argv[i], "--ap") == 0 && i + 1 < argc) ap_path = argv[++i];
        else if (strcmp(argv[i], "--cp") == 0 && i + 1 < argc) cp_path = argv[++i];
        else if (strcmp(argv[i], "--l1c") == 0 && i + 1 < argc) { l1c_path = argv[++i]; use_l1c_lite = 1; }
        else if (strcmp(argv[i], "--l1c-lite") == 0) use_l1c_lite = 1;
        else if (strcmp(argv[i], "--boot") == 0 && i + 1 < argc) boot_path = argv[++i];
        else if (strcmp(argv[i], "--rpc") == 0 && i + 1 < argc) rpc_path = argv[++i];
        else if (i + 1 < argc && dsp_option(&s2_opts, argv[i], argv[i + 1])) i++;
        else if (strcmp(argv[i], "--replay") == 0 && i + 1 < argc) replay_path = argv[++i];
        else if (strcmp(argv[i], "--rate") == 0 && i + 1 < argc) replay_rate = (uint32_t)strtoul(argv[++i], NULL, 10);
        else if (strcmp(argv[i], "--offset") == 0 && i + 1 < argc) offset_hz = atof(argv[++i]);
        else if (strcmp(argv[i], "--ppm") == 0 && i + 1 < argc) ppm_path = argv[++i];
        else if (strcmp(argv[i], "--save-best") == 0 && i + 1 < argc) { best_ppm = argv[++i]; do_qa = 1; }
        else if (strcmp(argv[i], "--save-worst") == 0 && i + 1 < argc) { worst_ppm = argv[++i]; do_qa = 1; }
        else if (strcmp(argv[i], "--save-at") == 0 && i + 1 < argc) save_at = atoi(argv[++i]);
        else if (strcmp(argv[i], "--bench-nv12") == 0) bench_nv12 = 1;
        else if (strcmp(argv[i], "--qa") == 0) do_qa = 1;
        else if (strcmp(argv[i], "--iq") == 0) g_iq_mode = 1;
        else if (strcmp(argv[i], "--video0") == 0) do_video0 = 1;
    }

    if (replay_path) return run_replay(replay_path, replay_rate, band_sel, offset_hz,
                                       ppm_path, best_ppm, worst_ppm, save_at, bench_nv12, do_qa, do_video0);
    if (rf_bw != 0 && rf_bw != 20 && rf_bw != 27 && rf_bw != 270 && rf_bw != 30) {
        fprintf(stderr, "open_ofdm: invalid --bw %d (expected 20, 27, 27cp, or 30)\n", rf_bw);
        return 1;
    }
    if (freq_mhz < TG_OPEN_OFDM_MIN_FREQ || freq_mhz > TG_OPEN_OFDM_MAX_FREQ) return 1;
    /* Goggles N3 (contract.json caps): the patches of the wideband path (L1C's filters, its 27 MS/s resampler and NCO) and
     * the on-chip engine are at the Goggles 3's addresses only. Wideband is received there as the raw 30.72 MS/s ring
     * through the stock 20 MHz filters (--bw 30), resampled to 27 MS/s here: the outer subcarriers come weaker. Narrowband
     * as on the Goggles 3. No NCO: the decoder's integer CFO search takes the offset */
    if (!TG_CAPS_WIDE) {
        if (rf_bw == 27 || rf_bw == 270) {
            fprintf(stderr, "open_ofdm: --bw %d needs the Goggles 3; wideband through the stock filters (--bw 30)\n", rf_bw);
            rf_bw = 30;
        }
        use_nco = 0;
    }

    if (g_iq_mode) {                            /* the hook's engine, whatever the settings say */
        if (!TG_CAPS_WIDE) { fprintf(stderr, "open_ofdm: the IQ recorder needs the Goggles 3\n"); return 1; }
        engine = OFDM_ENGINE_E3T;
    }
    ofdm_settings_t set;
    ofdm_settings_read(TG_PATH_CONFIG "/" OFDM_SETTINGS_FILE, &set);
    if (set.read) engine_note(&set);
    iq_capture_net(set.iq_net);
    if (iq_capture) return run_iq_capture(freq_mhz, band_sel, gain_db, hook_path, &set, &g_stop);
    g_iq_live = set.iq_live && !g_iq_mode && !set.iq_rec;      /* the recorder needs the time for its card */
    g_iq_port = set.iq_port;
#if TG_TUNE_LAYOUT == 2
    const int s2_key = n3_s2_test_keys();
    if (g_n3_steadier >= 0) {
        set.follow = set.follow_fast = 1;
        set.follow_fix = 0;
        set.steady = g_n3_steadier;
    }
    if (s2_key >= 0 ? s2_key : ofdm_engine_pick(engine, rf_bw != 0, &set) != OFDM_ENGINE_E3T)
        return n3_s2_live(freq_mhz, gain_db, show_osd, hook_path, &set);
#endif
    const int picked = OPENOFDM_G3_S2_ENGINE_SUPPORTED ? ofdm_engine_pick(engine, rf_bw != 0, &set) : OFDM_ENGINE_E3T;
    if (set.agc_max > 0 && s2_opts.agc_max_db == 0) s2_opts.agc_max_db = set.agc_max;      /* (--agc-max wins) */
    if (picked != OFDM_ENGINE_E3T) {
        dsp_files_t files = { ap_path, cp_path, use_l1c_lite ? l1c_path : NULL, boot_path, rpc_path, 2, 0 };
        if (picked == OFDM_ENGINE_DSP4) {       /* its own firmware, unless one was given */
            static char ap_buf[160], cp_buf[160];
            const char *ap_name, *cp_name;
            const int ours = ap_path == ap_std && cp_path == cp_std;       /* they belong together */
            const int fol = ours && ofdm_dsp4_images(&set, &ap_name, &cp_name);
            /* the firmware of fw/ant4w/: its five images belong together, so none of them may be another one given */
            const int wide = fol && l1c_path == l1c_std && rpc_path == rpc_std && ofdm_dsp4_bits16(&set);
            if (wide) {
                ap_name = ofdm_dsp4_doubts(&set) ? "ap_ofdm4wd.bin" : "ap_ofdm4w.bin";
                cp_name = "cp_ofdm4w.bin";
            } else if (set.bits16) fprintf(stderr, "open_ofdm (s2): no 16-bit images for these settings, the usual engine\n");
            if (fol) {
                snprintf(ap_buf, sizeof ap_buf, "%s%s", ASSET(""), ap_name);
                snprintf(cp_buf, sizeof cp_buf, "%s%s", ASSET(""), cp_name);
            }
            if (ap_path == ap_std) files.ap = fol ? ap_buf : ASSET("ap_ofdm4.bin");
            if (cp_path == cp_std) files.cp = fol ? cp_buf : ASSET("cp_ofdm4.bin");
            fprintf(stderr, "open_ofdm (s2): 4 antennas, weights %s%s%s%s (%s, %s)\n", !fol ? "as upstream" : set.steady == 2 ? "follow, symbols wait 0.31 ms for them" : set.steady ? "follow, symbols wait 0.47 ms for them"
                    : set.follow_fast ? "follow, faster" : "follow", fol && set.follow_fix ? ", corrected after combining" : "",
                    fol && set.rx_log ? ", extra log" : "", fol ? " (our firmware)" : "", files.ap, files.cp);
            files.l1c = l1c_path == l1c_std ? ASSET("l1c_ofdm4.bin") : l1c_path;
            if (rpc_path == rpc_std) files.rpc = fol && ofdm_dsp4_doubts(&set) ? ASSET("dsp_rpc4d.bin") : ASSET("dsp_rpc4.bin");
            if (wide) {
                files.l1c = ASSET("l1c_ofdm4w.bin");
                files.rpc = ofdm_dsp4_doubts(&set) ? ASSET("dsp_rpc4wd.bin") : ASSET("dsp_rpc4w.bin");
                fprintf(stderr, "open_ofdm (s2): 16-bit samples of all 4 antennas (ant4w/, test)\n");
            }
            s2_radio_set_bits16(wide);
            s2_radio_set_chunk(wide || TG_PANEL_FIXED ? 0 : set.race);
            if (set.race && !wide) fprintf(stderr, "open_ofdm (s2): race mode: %s (%d-symbol chunks)\n", set.race == 2 ? "ultra" : "race", set.race == 2 ? 4 : 8);
            if (fol && ofdm_dsp4_doubts(&set)) fprintf(stderr, "open_ofdm (s2): with the slicer's doubts (%s)\n", files.rpc);
            files.ants = 4;
            s2_radio_set_upstream_cal(1);   /* earlynerd RF frontend: dual-port live RC cal + factory Band 4 trims + analog DCOC */
            if (!g_lo_given && radio_set_s2_lo_khz(set.lo_offset) == 0 && set.lo_offset != 0)
                fprintf(stderr, "open_ofdm (s2): LO %+d kHz from the channel, the receiver's DC at carrier %+.1f\n",
                        set.lo_offset, -1.0 + set.lo_offset / 26.3671875);
        } else if (picked == OFDM_ENGINE_DSP4U) {      /* earlynerd's of 67d9f44, pilot fit fixed: fw/ant4u/README.md */
            if (ap_path == ap_std) files.ap = ASSET("ap_ofdm4u3.bin");
            if (cp_path == cp_std) files.cp = ASSET("cp_ofdm4u2.bin");
            files.l1c = l1c_path == l1c_std ? ASSET("l1c_ofdm4u.bin") : l1c_path;
            if (rpc_path == rpc_std) files.rpc = ASSET("dsp_rpc4.bin");    /* his dsp/ is unchanged since 8d7c166 */
            files.ants = 4;
            files.upstream = 1;
            s2_radio_set_upstream_cal(1);
            fprintf(stderr, "open_ofdm (s2): 4 antennas, upstream's firmware of 67d9f44 unchanged, with its calibration (%s, %s)\n",
                    files.ap, files.cp);
        }
        if (picked != OFDM_ENGINE_DSP4 && radio_s2_lo_khz() < 0) {   /* only our 4-antenna L1C takes it below zero */
            fprintf(stderr, "open_ofdm (s2): LO offset %d kHz needs DSP 4 antennas, 0 taken\n", radio_s2_lo_khz());
            (void)radio_set_s2_lo_khz(0);
        }
        if (files.ap) {                                   /* the lossless recording tells what it was received with */
            const char *slash = strrchr(files.ap, '/');
            cells_rec_meta(-2, picked, slash ? slash + 1 : files.ap);
        } else cells_rec_meta(-2, picked, NULL);
        s2_radio_set_opts(&s2_opts);
        return run_live_dsp(freq_mhz, band_sel, use_nco, gain_db, show_osd, &files);
    }
    if ((engine < 0 || g_iq_mode) && rf_bw == 0) rf_bw = 27;
    cells_rec_meta(-2, OFDM_ENGINE_E3T, "");
    return run_live(freq_mhz, band_sel, rf_bw, use_nco, gain_db, show_osd, hook_path);
}
