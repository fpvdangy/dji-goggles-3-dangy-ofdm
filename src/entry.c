/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * entry.c — tinkerglass preload module for OpenOFDM.
 * Runs inside dji_glasses: wires background-clip poll caching, hides O4 UI clutter,
 * keeps the goggles awake while open_ofdm_view holds its run lock, and makes way for DJI's camera view (see_through.c).
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

#include "tg.h"
#include "tg_open_ofdm_contract.h"
#include "clip_poll.h"
#include "stock_ui.h"
#include "aircraft.h"
#include "record.h"
#include "see_through.h"

TG_MOD("open_ofdm");

static const tg_host *g_host;
static char g_lock[256], g_status[256], g_opened[256], g_log[256], g_restart[256];

static int view_running(void) {
    if (!g_lock[0]) return 0;
    int fd = open(g_lock, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    int held = flock(fd, LOCK_SH | LOCK_NB) != 0;
    close(fd);
    return held;
}

/* The battery the overlay shows; *record: the pilot's switch, -1 not known; *refresh: the panel's, us, 0 not known;
 * *live: the viewer shows a picture */
static int read_hud_battery(int *record, int *refresh, int *live) {
    *record = -1;
    *refresh = 0;
    *live = 0;
    if (!g_status[0]) return 0;
    int fd = open(g_status, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    char buf[512];
    ssize_t n = read(fd, buf, sizeof buf - 1);
    close(fd);
    if (n <= 0) return 0;
    buf[n] = 0;
    *live = strstr(buf, "tone=green\n") != NULL;       /* view.c: green only while live */
    const char *p = strstr(buf, "\nrecord=");
    if (p) *record = atoi(p + 8);
    p = strstr(buf, "\nrefresh=");
    if (p) *refresh = atoi(p + 9);
    p = strstr(buf, "hud_battery=");
    return p ? atoi(p + 12) : 0;
}

/* Once each power-on, not once each start of the UI: a pilot who left OpenOFDM stays in DJI's menus */
static int first_of_boot(void) {
    char id[64] = "", was[64] = "";
    int fd = open(TG_OPEN_OFDM_BOOT_ID, O_RDONLY | O_CLOEXEC);
    if (fd < 0 || !g_opened[0]) { if (fd >= 0) close(fd); return 0; }
    ssize_t n = read(fd, id, sizeof id - 1);
    close(fd);
    if (n <= 0) return 0;
    if ((fd = open(g_opened, O_RDONLY | O_CLOEXEC)) >= 0) {
        if (read(fd, was, sizeof was - 1) < 0) was[0] = 0;
        close(fd);
    }
    if (!strcmp(id, was)) return 0;
    if ((fd = open(g_opened, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644)) < 0) return 0;
    const int ok = write(fd, id, (size_t)n) == n;
    close(fd);
    return ok;      /* not noted: rather not at all than again and again */
}

#define OPEN_ROUNDS 40      /* 10 s after the UI is up: DJI's own start-up is through with the radio */
#define AGAIN_ROUNDS 20     /* 5 s after a viewer whose radio was not ready, before it is opened again */
#define AGAIN_TRIES 2
#define BEGIN_ROUNDS 120    /* 30 s for the launched viewer to begin at all */

static long log_size(void) {
    struct stat st;
    return g_log[0] && stat(g_log, &st) == 0 ? (long)st.st_size : 0;
}

/* Is `what` in the log since byte `at`? */
static int log_since(long at, const char *what) {
    static char buf[32768];
    const int fd = g_log[0] ? open(g_log, O_RDONLY | O_CLOEXEC) : -1;
    if (fd < 0) return 0;
    const ssize_t n = pread(fd, buf, sizeof buf - 1, (off_t)at);
    close(fd);
    if (n <= 0) return 0;
    buf[n] = 0;
    return strstr(buf, what) != NULL;
}

/* The power-on opening, and a few more if the radio was not ready for the DSP engine yet ("IPC not ready" in the log:
 * the radio's own processors were not through with their start), instead of leaving the pilot in DJI's menus */
static struct { int watch, began, rounds, tries; long log_at; } g_po;

static void power_on_open(void) {
    g_po.log_at = log_size();
    const int r = ofdm_open_last();
    TG_LOG(g_host, r < 0 ? TG_WARN : TG_INFO, "power-on: %s", r > 0 ? "opening the last channel" :
           r == 0 ? "not opened, radio unavailable" : "the launch request cannot be written");
    g_po.watch = r > 0;
    g_po.began = g_po.rounds = 0;
}

static void power_on_watch(int on, int live) {
    if (on) {
        g_po.began = 1;
        g_po.rounds = 0;
        if (live) g_po.watch = 0;               /* a picture: done */
        return;
    }
    if (!g_po.began) {                          /* not begun yet, or never */
        if (++g_po.rounds > BEGIN_ROUNDS) g_po.watch = 0;
        return;
    }
    if (!g_po.rounds && !log_since(g_po.log_at, "IPC not ready")) { g_po.watch = 0; return; }   /* left by the pilot */
    if (g_po.tries >= AGAIN_TRIES) {
        TG_LOG(g_host, TG_WARN, "power-on: the radio was not ready %d times, not opened again", g_po.tries + 1);
        g_po.watch = 0;
        return;
    }
    if (++g_po.rounds < AGAIN_ROUNDS) return;
    g_po.tries++;
    TG_LOG(g_host, TG_INFO, "power-on: the radio was not ready, opening again (%d of %d)", g_po.tries, AGAIN_TRIES);
    power_on_open();
}

static void open_at_power_on(int on, int live) {
    static int rounds;
    if (g_po.watch) { power_on_watch(on, live); return; }
    if (rounds > OPEN_ROUNDS || ++rounds <= OPEN_ROUNDS) return;
    char v[8] = "";
    g_host->cfg_get(NULL, "at_start", v, sizeof v);
    if (v[0] != '1' || on || !first_of_boot()) return;
    power_on_open();
}

/* The view stops by itself when the engine is changed in the menu (view.c engine_check) and leaves g_restart: it is set
 * up only at its start, so the channel is opened again, with the new engine, as at power-on */
static void engine_restart(int on) {
    if (on || !g_restart[0] || access(g_restart, F_OK) != 0) return;
    unlink(g_restart);
    const int r = ofdm_open_last();
    TG_LOG(g_host, r < 0 ? TG_WARN : TG_INFO, "engine changed: %s", r > 0 ? "opening the last channel again" :
           r == 0 ? "not opened again, radio unavailable" : "the launch request cannot be written");
}

static void *worker(void *arg) {
    (void)arg;
    for (int i = 0; i < 160; i++) {
        void *h = dlopen("libew_gls.so", RTLD_NOW | RTLD_NOLOAD);
        if (!h) h = dlopen("/system/lib64/libew_gls.so", RTLD_NOW | RTLD_NOLOAD);
        if (h) {
            ofdm_record_start(g_host);
            ofdm_stock_ui_start(g_host);
            break;
        }
        usleep(250 * 1000);
    }
    for (;;) {
        const int on = view_running();
        int sw = -1, refresh = 0, live = 0;
        const int batt = on ? read_hud_battery(&sw, &refresh, &live) : 0;
        ofdm_stock_ui_set(on, batt);
        ofdm_record_live(live);
        ofdm_record_step(on, sw, refresh);
        ofdm_see_through_step(on);
        open_at_power_on(on, live);
        engine_restart(on);
        usleep(250 * 1000);
    }
    return NULL;
}

__attribute__((visibility("default")))
int tg_mod_init(const tg_host *h) {
    g_host = h;
    char run[200] = "";
    if (h->path(TG_PATH_KIND_RUN, NULL, run, sizeof run) > 0) {
        snprintf(g_lock, sizeof g_lock, "%s/view.lock", run);
        snprintf(g_status, sizeof g_status, "%s/status", run);
        snprintf(g_log, sizeof g_log, "%s/%s", run, TG_OPEN_OFDM_LOG_FILE);
        snprintf(g_restart, sizeof g_restart, "%s/engine-restart", run);
        unlink(g_restart);                  /* left by a view before the UI started again */
        ofdm_record_files(run);
#if TG_CAPS_CAMVIEW                     /* the Goggles 3's only so far (contract.json caps.camview): elsewhere taps go on to DJI */
        ofdm_see_through_start(h, run);
#endif
    }
    char data[200] = "";
    if (h->path(TG_PATH_KIND_DATA, NULL, data, sizeof data) > 0)
        snprintf(g_opened, sizeof g_opened, "%s/opened-at-boot", data);
    ofdm_clip_poll_start(h);
    ofdm_aircraft_start(h);

    char band[32] = "", engine[32] = "", rx[16] = "";
    h->cfg_get(NULL, "band", band, sizeof band);
    h->cfg_get(NULL, "engine", engine, sizeof engine);
    h->cfg_get(NULL, "rx", rx, sizeof rx);
    TG_LOG(h, TG_INFO, "ready (engine %s, receiver %s, band=%s)", engine, rx, band);

    pthread_t th;
    pthread_attr_t a;
    pthread_attr_init(&a);
    pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
    int r = pthread_create(&th, &a, worker, NULL);
    pthread_attr_destroy(&a);
    (void)r;
    return 0;
}

__attribute__((visibility("default")))
void tg_mod_changed(int what) {
    if (!g_host || !(what & TG_CHANGED_CONFIG)) return;
    char band[32] = "", engine[32] = "", rx[16] = "";
    g_host->cfg_get(NULL, "band", band, sizeof band);
    g_host->cfg_get(NULL, "engine", engine, sizeof engine);
    g_host->cfg_get(NULL, "rx", rx, sizeof rx);
    TG_LOG(g_host, TG_INFO, "config updated (engine %s, receiver %s, band=%s)", engine, rx, band);
}
