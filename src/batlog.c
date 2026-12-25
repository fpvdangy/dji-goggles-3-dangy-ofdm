/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * batlog.c — the goggles' health over time: battery, temperatures, fan, CPU and memory, for finding what drains
 * the battery or heats them.
 *
 * Every 30 s, for the whole session (the preload runs from boot start), one CSV row goes to
 * data/open_ofdm/health.csv. Each row is written and synced on its own, so a power loss costs at most the row
 * being written; a row with event "start" marks each session start, so restarts and shutdowns show up as gaps
 * followed by "start". 2 MB per file, one older file kept (health.csv.1): about a week of rows.
 *
 * Nothing of this has a sysfs node or a service on the Goggles 3 (no /sys/class/power_supply, no thermal zones):
 * DJI's own services log it, and the blackbox log (TG_PATH_BLACKBOX_LOG) keeps those lines. The last of each in
 * its tail:
 *   battery (dji_sys, ~2 s)     "DUSS7F  : 1,10,real_soc:59,bat_on_charge:1,...,current:0,temperature:400,..."
 *   battery (dji_glasses)       "IntegratedBatteryManager: get battery dynamic info: voltage[7558mv], percent[59], temp[400]"
 *   fan (1 s)                   "fan capture cnt[..]: period[..], cycle[..], duty[50], target[60], rps[131], rpm[7860]"
 *   fan control inputs          "e3t_temperature_group, 0<-> 612,  60, ..." (0.1 °C; also s2_, rf_, panel_)
 * CPU (all cores, since the last row) and memory come from /proc/stat, /proc/loadavg and /proc/meminfo; the
 * USB-C port's state (who powers whom: on a USB-C to USB-C cable the goggles are host and charge the phone) from
 * DJI's typec_usb node.
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "tg.h"
#include "tg_contract.h"
#include "batlog.h"

#define BAT_PERIOD_S 30
#define BAT_FILE_MAX (2 * 1024 * 1024)
#define BAT_TAIL (256 * 1024)
#define TYPEC "/sys/devices/virtual/typec_usb_0/typec_usb/"
#ifndef BAT_LOG_SRC
#define BAT_LOG_SRC TG_PATH_BLACKBOX_LOG          /* the host test points it at a file of its own */
#endif

static char bat_csv[220], bat_old[224], bat_lock[220];

static void bat_read_small(const char *path, char *out, size_t n) {
    out[0] = 0;
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return;
    ssize_t r = read(fd, out, n - 1);
    close(fd);
    if (r <= 0) { out[0] = 0; return; }
    out[r] = 0;
    for (char *c = out; *c; c++) if (*c == '\n' || *c == '\r' || *c == ',' || *c == '"') { *c = 0; break; }
}

/* The last occurrence of key in buf, or NULL */
static const char *bat_last(const char *buf, const char *key) {
    const char *last = NULL;
    for (const char *q = strstr(buf, key); q; q = strstr(q + 1, key)) last = q;
    return last;
}

/* "name[123]" or "name:123" after p (within the line), as an int; def if missing */
static int bat_field(const char *p, const char *name, int def) {
    if (!p) return def;
    const char *e = strchr(p, '\n');
    const char *q = strstr(p, name);
    if (!q || (e && q > e)) return def;
    q += strlen(name);
    int v;
    return sscanf(q, "%d", &v) == 1 ? v : def;
}

typedef struct {
    int soc, chg, cur, bt10, mv;                  /* battery: %, charging, current, temperature 0.1 °C, mV */
    int rpm, duty, target;                        /* fan */
    int t_e3t, t_s2, t_rf, t_panel;               /* fan control inputs, 0.1 °C */
} bat_dji;

static int bat_group(const char *buf, const char *name) {
    const char *p = bat_last(buf, name);
    if (!p) return -1;
    p = strstr(p, "<->");
    int v;
    return p && sscanf(p + 3, "%d", &v) == 1 ? v : -1;
}

/* DJI's latest reports from the blackbox log's tail; fields not found stay -1 */
static void bat_read_dji(bat_dji *d) {
    memset(d, 0xff, sizeof *d);
    FILE *f = fopen(BAT_LOG_SRC, "re");
    if (!f) return;
    char *buf = NULL;
    if (fseek(f, 0, SEEK_END) == 0) {
        long n = ftell(f), take = n > BAT_TAIL ? BAT_TAIL : n;
        buf = take > 0 ? malloc((size_t)take + 1) : NULL;
        if (buf && fseek(f, n - take, SEEK_SET) == 0) {
            size_t got = fread(buf, 1, (size_t)take, f);
            buf[got] = 0;
            const char *b = bat_last(buf, "real_soc:");
            d->soc = bat_field(b, "real_soc:", -1);
            d->chg = bat_field(b, "bat_on_charge:", -1);
            d->cur = bat_field(b, "current:", -1);
            d->bt10 = bat_field(b, "temperature:", -1);
            d->mv = bat_field(bat_last(buf, "get battery dynamic info"), "voltage[", -1);
            const char *fan = bat_last(buf, "fan capture");
            d->rpm = bat_field(fan, "rpm[", -1);
            d->duty = bat_field(fan, "duty[", -1);
            d->target = bat_field(fan, "target[", -1);
            d->t_e3t = bat_group(buf, "e3t_temperature_group");
            d->t_s2 = bat_group(buf, "s2_temperature_group");
            d->t_rf = bat_group(buf, "rf_temperature_group");
            d->t_panel = bat_group(buf, "panel_temperature_group");
        }
    }
    free(buf);
    fclose(f);
}

/* CPU busy % over all cores since the previous call (-1 the first time) */
static double bat_cpu(void) {
    static unsigned long long p_busy, p_total;
    char s[256];
    bat_read_small("/proc/stat", s, sizeof s);           /* first line: "cpu  user nice system idle iowait irq softirq steal" */
    unsigned long long v[8] = { 0 };
    if (sscanf(s, "cpu %llu %llu %llu %llu %llu %llu %llu %llu", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7]) < 4) return -1;
    unsigned long long idle = v[3] + v[4], total = 0;
    for (int i = 0; i < 8; i++) total += v[i];
    unsigned long long busy = total - idle;
    double r = -1;
    if (p_total && total > p_total) r = 100.0 * (double)(busy - p_busy) / (double)(total - p_total);
    p_busy = busy;
    p_total = total;
    return r;
}

static long bat_meminfo(const char *key) {
    FILE *f = fopen("/proc/meminfo", "re");
    if (!f) return -1;
    char line[128];
    long v = -1;
    size_t k = strlen(key);
    while (fgets(line, sizeof line, f)) if (!strncmp(line, key, k) && line[k] == ':') { v = atol(line + k + 1); break; }
    fclose(f);
    return v;
}

static double bat_uptime(void) {
    struct timespec ts;
    clock_gettime(CLOCK_BOOTTIME, &ts);
    return ts.tv_sec + ts.tv_nsec / 1e9;
}

static int bat_view_running(void) {
    /* open_ofdm_view holds a lock on run/view.lock while it runs */
    int fd = open(bat_lock, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    int held = flock(fd, LOCK_SH | LOCK_NB) != 0;
    if (!held) flock(fd, LOCK_UN);
    close(fd);
    return held;
}

/* an int field, empty when unknown (-1) */
static const char *bat_i(char *b, int v) {
    if (v == -1) b[0] = 0; else snprintf(b, 12, "%d", v);
    return b;
}

/* a 0.1-unit field as a decimal, empty when unknown */
static const char *bat_d(char *b, int v) {
    if (v == -1) b[0] = 0; else snprintf(b, 12, "%.1f", v / 10.0);
    return b;
}

#define BAT_HEADER "time_unix,uptime_s,event,soc_pct,charging,batt_mv,batt_current,batt_temp_c,fan_rpm,fan_duty,fan_target," \
                   "temp_e3t_c,temp_s2_c,temp_rf_c,temp_panel_c,cpu_pct,load1,mem_avail_mb,usb_attach,usb_role,vbus,view\n"

static void bat_row(const char *event) {
    struct stat st;
    if (stat(bat_csv, &st) == 0 && st.st_size > BAT_FILE_MAX) rename(bat_csv, bat_old);
    int fresh = stat(bat_csv, &st) != 0;
    int fd = open(bat_csv, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
    if (fd < 0) return;
    bat_dji d;
    bat_read_dji(&d);
    char attach[24], role[24], vbus[8], load[64];
    bat_read_small(TYPEC "attach_state", attach, sizeof attach);
    bat_read_small(TYPEC "otg_state_str", role, sizeof role);
    bat_read_small(TYPEC "vbus_state", vbus, sizeof vbus);
    bat_read_small("/proc/loadavg", load, sizeof load);
    char *sp = strchr(load, ' ');
    if (sp) *sp = 0;
    double cpu = bat_cpu();
    long avail = bat_meminfo("MemAvailable");
    char cpus[16] = "", mems[16] = "";
    if (cpu >= 0) snprintf(cpus, sizeof cpus, "%.1f", cpu);
    if (avail >= 0) snprintf(mems, sizeof mems, "%.1f", avail / 1024.0);
    char b[13][12];
    char line[700];
    int n = fresh ? snprintf(line, sizeof line, "%s", BAT_HEADER) : 0;
    n += snprintf(line + n, sizeof line - (size_t)n, "%ld,%.0f,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%d\n",
                  (long)time(NULL), bat_uptime(), event, bat_i(b[0], d.soc), bat_i(b[1], d.chg), bat_i(b[2], d.mv),
                  bat_i(b[3], d.cur), bat_d(b[4], d.bt10), bat_i(b[5], d.rpm), bat_i(b[6], d.duty), bat_i(b[7], d.target),
                  bat_d(b[8], d.t_e3t), bat_d(b[9], d.t_s2), bat_d(b[10], d.t_rf), bat_d(b[11], d.t_panel),
                  cpus, load, mems, attach, role, vbus, bat_view_running());
    if (n > (int)sizeof line) n = (int)sizeof line;
    ssize_t w = write(fd, line, (size_t)n);
    (void)w;
    fdatasync(fd);
    close(fd);
}

static void *bat_thread(void *arg) {
    (void)arg;
    bat_cpu();                                  /* the first CPU sample: the first row has a real figure */
    sleep(2);
    bat_row("start");
    for (;;) {
        sleep(BAT_PERIOD_S);
        bat_row("tick");
    }
    return NULL;
}

void ofdm_batlog_start(const tg_host *h, const char *data_dir, const char *run_dir) {
    if (!data_dir || !data_dir[0]) return;
    snprintf(bat_csv, sizeof bat_csv, "%s/" OFDM_BATLOG_FILE, data_dir);
    snprintf(bat_old, sizeof bat_old, "%s.1", bat_csv);
    snprintf(bat_lock, sizeof bat_lock, "%s/view.lock", run_dir ? run_dir : "");
    pthread_t th;
    pthread_attr_t a;
    pthread_attr_init(&a);
    pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
    if (pthread_create(&th, &a, bat_thread, NULL) == 0) TG_LOG(h, TG_INFO, "health log: every %d s to %s", BAT_PERIOD_S, bat_csv);
    pthread_attr_destroy(&a);
}
