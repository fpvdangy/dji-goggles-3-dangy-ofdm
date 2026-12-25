// SPDX-License-Identifier: AGPL-3.0-or-later
/* log_rec.c — Record Logs (log_rec.h): the live log ring of iq_capture.c, appended to a file by its own thread. */
#include "log_rec.h"

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <dirent.h>

#include "cells_list.h"   /* CELLS_FOLDER: the SD card's OpenOFDM */
#include "cells_rec.h"    /* cells_card_there */
#include "dev_conf.h"     /* OFDM_DEV_PATH */
#include "iq_capture.h"   /* iq_log_head, iq_log_read, iq_log_tee_start, iq_diag_session */

#if defined(TG_PATH_DATA)
#define DATA_LOG_DIR TG_PATH_DATA "/open_ofdm/" LOGREC_DATA_DIR_NAME
#else
#define DATA_LOG_DIR "open_ofdm/" LOGREC_DATA_DIR_NAME
#endif
#define SD_LOG_DIR      CELLS_FOLDER "/logs"
#define DATA_CAP        (32ull << 20)  /* data/ is small: the files there stay under this, oldest removed first */
#define FILE_CAP_SD     (2ull << 30)   /* one file on the card at most this */
#define BACKLOG         16384u         /* a new file starts with this much of what came before */

static pthread_mutex_t g_mu = PTHREAD_MUTEX_INITIALIZER;
static int      g_on, g_auto, g_rxlog, g_rxlog_now, g_sd, g_thread;
static uint64_t g_bytes;
static char     g_path[192];

int log_rec_active(void) { return __atomic_load_n(&g_on, __ATOMIC_ACQUIRE); }

uint32_t log_rec_state(uint64_t *bytes, char *path, size_t cap) {
    pthread_mutex_lock(&g_mu);
    uint32_t f = (g_on ? LOGREC_ON : 0) | (g_rxlog ? LOGREC_RXLOG : 0) | (g_auto ? LOGREC_AUTO : 0)
               | (g_rxlog_now ? LOGREC_RXLOG_NOW : 0) | (g_on && g_sd ? LOGREC_SD : 0);
    if (bytes) *bytes = g_bytes;
    if (path && cap) { strncpy(path, g_on ? g_path : "", cap - 1); path[cap - 1] = 0; }
    pthread_mutex_unlock(&g_mu);
    return f;
}

/* ---- dev.conf: key=value lines; one key replaced or added, the rest kept as it was ---- */
static int conf_get(const char *key, int dflt) {
    FILE *f = fopen(OFDM_DEV_PATH, "r");
    if (!f) return dflt;
    char line[256];
    const size_t kl = strlen(key);
    int v = dflt;
    while (fgets(line, sizeof line, f))
        if (!strncmp(line, key, kl) && line[kl] == '=') v = atoi(line + kl + 1);
    fclose(f);
    return v;
}

static int conf_put(const char *key, int value) {
    char *old = NULL;
    size_t n = 0;
    FILE *f = fopen(OFDM_DEV_PATH, "r");
    if (f) {
        fseek(f, 0, SEEK_END);
        long sz = ftell(f);
        fseek(f, 0, SEEK_SET);
        if (sz > 0 && sz < 65536) {
            old = (char *)malloc((size_t)sz + 1);
            if (old) { n = fread(old, 1, (size_t)sz, f); old[n] = 0; }
        }
        fclose(f);
    }
    char tmp[256];
    snprintf(tmp, sizeof tmp, "%s.tmp", OFDM_DEV_PATH);
    FILE *o = fopen(tmp, "w");
    if (!o) { free(old); return -1; }
    const size_t kl = strlen(key);
    int done = 0;
    for (char *p = old; p && *p;) {
        char *e = strchr(p, '\n');
        const size_t ll = e ? (size_t)(e - p) : strlen(p);
        if (ll > kl && !strncmp(p, key, kl) && p[kl] == '=') {
            if (!done) fprintf(o, "%s=%d\n", key, value);
            done = 1;
        } else {
            fwrite(p, 1, ll, o);
            fputc('\n', o);
        }
        p = e ? e + 1 : p + ll;
    }
    if (!done) fprintf(o, "%s=%d\n", key, value);
    free(old);
    if (fflush(o) != 0 || fsync(fileno(o)) != 0) { fclose(o); unlink(tmp); return -1; }
    fclose(o);
    return rename(tmp, OFDM_DEV_PATH) == 0 ? 0 : -1;
}

/* ---- the files ---- */
static void mkdirs(const char *path) {
    char p[192];
    snprintf(p, sizeof p, "%s", path);
    for (char *s = p + 1; *s; s++)
        if (*s == '/') { *s = 0; mkdir(p, 0775); *s = '/'; }
    mkdir(p, 0775);
}

/* data/: the oldest oolog_* files removed until the rest is under DATA_CAP - room */
static void data_trim(uint64_t room) {
    for (int guard = 0; guard < 64; guard++) {
        DIR *d = opendir(DATA_LOG_DIR);
        if (!d) return;
        uint64_t total = 0;
        char oldest[128] = "";
        struct dirent *e;
        while ((e = readdir(d))) {
            if (strncmp(e->d_name, "oolog_", 6)) continue;
            char p[320];
            snprintf(p, sizeof p, "%s/%s", DATA_LOG_DIR, e->d_name);
            struct stat st;
            if (stat(p, &st) != 0) continue;
            total += (uint64_t)st.st_size;
            if (!oldest[0] || strcmp(e->d_name, oldest) < 0) snprintf(oldest, sizeof oldest, "%s", e->d_name);
        }
        closedir(d);
        if (total + room <= DATA_CAP || !oldest[0]) return;
        char p[320];
        snprintf(p, sizeof p, "%s/%s", DATA_LOG_DIR, oldest);
        if (!strcmp(p, g_path) || unlink(p) != 0) return;
    }
}

static int open_file(void) {
    const int sd = cells_card_there();
    const char *dir = sd ? SD_LOG_DIR : DATA_LOG_DIR;
    mkdirs(dir);
    tgiq_session_t ses;
    memset(&ses, 0, sizeof ses);
    iq_diag_session(&ses);
    time_t t = time(NULL);
    struct tm tm;
    localtime_r(&t, &tm);
    char name[96], stamp[32];
    strftime(stamp, sizeof stamp, "%Y%m%d-%H%M%S", &tm);
    snprintf(name, sizeof name, "oolog_flight%04u_%s.log", ses.session_no, stamp);
    pthread_mutex_lock(&g_mu);
    snprintf(g_path, sizeof g_path, "%s/%s", dir, name);
    g_sd = sd;
    g_bytes = 0;
    pthread_mutex_unlock(&g_mu);
    if (!sd) data_trim(4u << 20);
    return open(g_path, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0664);
}

static void *rec_thread(void *arg) {
    (void)arg;
    pthread_setname_np(pthread_self(), "oo_log_rec");
    char *buf = (char *)malloc(64 * 1024);
    if (!buf) { __atomic_store_n(&g_thread, 0, __ATOMIC_RELEASE); return NULL; }
    int fd = -1;
    uint64_t pos = 0, since_sync = 0;
    time_t last_sync = time(NULL);
    while (log_rec_active()) {
        if (fd < 0) {
            fd = open_file();
            if (fd < 0) {
                fprintf(stderr, "open_ofdm: Record Logs: cannot open %s (%s); retrying in 10 s\n", g_path, strerror(errno));
                for (int i = 0; i < 100 && log_rec_active(); i++) usleep(100000);
                continue;
            }
            const uint64_t head = iq_log_head();
            pos = head > BACKLOG ? head - BACKLOG : 0;
            fprintf(stderr, "open_ofdm: Record Logs: on, to %s%s\n", g_path, g_rxlog_now ? " (radio detail on)" : "");
        }
        const size_t n = iq_log_read(&pos, buf, 64 * 1024);
        if (n == 0) { usleep(200000); continue; }
        size_t off = 0;
        while (off < n) {
            ssize_t w = write(fd, buf + off, n - off);
            if (w <= 0) break;
            off += (size_t)w;
        }
        pthread_mutex_lock(&g_mu);
        g_bytes += off;
        const uint64_t bytes = g_bytes;
        const int sd = g_sd;
        pthread_mutex_unlock(&g_mu);
        since_sync += off;
        if (off < n) {                             /* card full or pulled out: a new file, maybe in data/ */
            fprintf(stderr, "open_ofdm: Record Logs: write failed (%s), starting a new file\n", strerror(errno));
            close(fd);
            fd = -1;
            continue;
        }
        if (time(NULL) - last_sync >= 5 || since_sync >= (1u << 20)) { fdatasync(fd); last_sync = time(NULL); since_sync = 0; }
        if ((sd && bytes >= FILE_CAP_SD) || (!sd && bytes >= DATA_CAP / 2)) { close(fd); fd = -1; }
        else if (!sd && bytes % (1u << 20) < off) data_trim(0);
    }
    if (fd >= 0) {
        const char *bye = "open_ofdm: Record Logs: off\n";
        (void)!write(fd, bye, strlen(bye));
        fdatasync(fd);
        close(fd);
    }
    free(buf);
    __atomic_store_n(&g_thread, 0, __ATOMIC_RELEASE);
    return NULL;
}

static void start(void) {
    iq_log_tee_start();          /* the live log ring, with the goggles' log sources (iq_diag) */
    __atomic_store_n(&g_on, 1, __ATOMIC_RELEASE);
    for (int i = 0; i < 50 && __atomic_load_n(&g_thread, __ATOMIC_ACQUIRE); i++) usleep(20000); /* an old one ending */
    if (__atomic_load_n(&g_thread, __ATOMIC_ACQUIRE)) return;
    pthread_t th;
    __atomic_store_n(&g_thread, 1, __ATOMIC_RELEASE);
    if (pthread_create(&th, NULL, rec_thread, NULL) != 0) { __atomic_store_n(&g_thread, 0, __ATOMIC_RELEASE); return; }
    pthread_detach(th);
}

void log_rec_boot(void) {
    static int booted;
    if (booted) return;
    booted = 1;
    g_auto = conf_get("log_rec", 0) != 0;
    g_rxlog = g_rxlog_now = conf_get("rx_log", 0) != 0;
    if (g_auto) start();
}

int log_rec_set(uint32_t mask, uint32_t value) {
    int rc = 0;
    if (mask & LOGREC_AUTO) {
        const int v = (value & LOGREC_AUTO) != 0;
        if (conf_put("log_rec", v) != 0) rc = -1; else g_auto = v;
    }
    if (mask & LOGREC_RXLOG) {
        const int v = (value & LOGREC_RXLOG) != 0;
        if (conf_put("rx_log", v) != 0) rc = -1; else g_rxlog = v;
        if (g_rxlog != g_rxlog_now)
            fprintf(stderr, "open_ofdm: Record Logs: radio detail %s from the next start of the view\n", v ? "on" : "off");
    }
    if (mask & LOGREC_ON) {
        if (value & LOGREC_ON) start();
        else __atomic_store_n(&g_on, 0, __ATOMIC_RELEASE);
    }
    return rc;
}
