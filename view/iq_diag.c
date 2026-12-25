/* Goggles diagnostics for IQ clients (v025).
 *
 * 1. Telemetry: while a client is connected, once a second one "tele:" line (uptime, load, CPU, memory, the
 *    receiver's status file) and every new line of the goggles' own logs (kernel, SDR control, control-link
 *    radio, DSP monitor, interconnect, Tinkerglass), each prefixed "[source] ", go into the streamed log ring.
 *    Nothing is written to the goggles' storage.
 * 2. Log pull: on TGIQ_CMD_PULL_LOGS the sender streams every log file of the current power-on session
 *    (/blackbox/flightNNNN), Tinkerglass and open_ofdm logs, crash logs, and generated snapshots (logcat,
 *    dmesg, system state) as FILE_BEGIN / FILE_DATA / FILE_END packets.
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE /* pipe2 */
#endif
#include "iq_capture.h"
#include "log_rec.h"
#include "cells_list.h"
#include "dev_conf.h"   /* tg_contract.h: TG_PATH_DATA */

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define BLACKBOX      "/blackbox"
#define TG_LOG_DIR    "/data/tinkerglass/log"
#define OO_RUN_DIR    "/data/tinkerglass/run/open_ofdm"
#define FOLLOW_MAX    (16 * 1024) /* bytes per source per second */
#define PULL_CHUNK    (32 * 1024)

static int session_id(void) {
    char b[16] = {0};
    int fd = open(BLACKBOX "/flight_latest", O_RDONLY);
    if (fd < 0) return -1;
    ssize_t n = read(fd, b, sizeof b - 1);
    close(fd);
    if (n <= 0) return -1;
    return atoi(b);
}

static void ring_printf(const char *fmt, ...) {
    char line[1024];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n >= (int)sizeof line) n = (int)sizeof line - 1;
    iq_log_write(line, (size_t)n);
}

static size_t read_small(const char *path, char *out, size_t cap) {
    int fd = open(path, O_RDONLY);
    if (fd < 0) { out[0] = 0; return 0; }
    ssize_t n = read(fd, out, cap - 1);
    close(fd);
    if (n < 0) n = 0;
    out[n] = 0;
    return (size_t)n;
}

/* Which goggles and which power-on session. The serial is hashed: uploads leave the user's hands. */
void iq_diag_session(tgiq_session_t *out) {
    memset(out, 0, sizeof *out);
    const int s = session_id();
    out->session_no = s > 0 ? (uint32_t)s : 0u;
    char b[2048];
    read_small(BLACKBOX "/info/boot_index", b, sizeof b);
    out->boot_index = (uint32_t)atoi(b);
    read_small("/proc/cmdline", b, sizeof b);
    const char *sn = strstr(b, "production_sn=");
    if (!sn) sn = strstr(b, "board_sn=");
    uint64_t h = 1469598103934665603ULL; /* FNV-1a 64, salted */
    const char *salt = "open-ofdm-goggles:";
    for (const char *c = salt; *c; c++) { h ^= (uint8_t)*c; h *= 1099511628211ULL; }
    if (sn) {
        for (const char *c = strchr(sn, '=') + 1; *c && *c != ' ' && *c != '\n'; c++) { h ^= (uint8_t)*c; h *= 1099511628211ULL; }
    }
    char hex[17];
    snprintf(hex, sizeof hex, "%016llx", (unsigned long long)h);
    memcpy(out->goggles_id, hex, 16);
}

/* ===================================================================== telemetry */

typedef struct {
    const char *tag;
    const char *sub;     /* under the session dir, or NULL for an absolute path in prefix */
    const char *prefix;  /* file name prefix, newest (by name) wins */
    char path[256];
    off_t pos;
    int  inited;
} follow_t;

static follow_t g_follow[] = {
    { "sdruart", "sdrs",         "SDRUART-", {0}, 0, 0 },
    { "gfsk",    "gls_gfsk",     "GFSK-",    {0}, 0, 0 },
    { "dsp",     "dji_dsp",      "dsp-",     {0}, 0, 0 },
    { "inter",   "interconnect", "INTER-",   {0}, 0, 0 },
    { "tinkerglass", NULL, TG_LOG_DIR "/tinkerglass.log", {0}, 0, 0 },
};
#define N_FOLLOW (sizeof g_follow / sizeof g_follow[0])

static volatile int g_clients;
static pthread_t g_tele_th;
static int g_tele_started;

void iq_diag_set_clients(int n) { __atomic_store_n(&g_clients, n, __ATOMIC_RELEASE); }

static int newest_in(const char *dir, const char *prefix, char *out, size_t cap) {
    DIR *d = opendir(dir);
    if (!d) return -1;
    char best[128] = {0};
    struct dirent *e;
    const size_t pl = strlen(prefix);
    while ((e = readdir(d))) {
        if (strncmp(e->d_name, prefix, pl) || strlen(e->d_name) >= sizeof best) continue;
        if (strcmp(e->d_name, best) > 0) snprintf(best, sizeof best, "%s", e->d_name);
    }
    closedir(d);
    if (!best[0]) return -1;
    snprintf(out, cap, "%s/%s", dir, best);
    return 0;
}

/* Re-resolve which file each source is writing (rotation, new session). New files are read from the start,
 * files already open when the client connected from their current end. */
static void follow_resolve(int sess, int first) {
    char dir[96];
    snprintf(dir, sizeof dir, BLACKBOX "/flight%04d", sess);
    for (size_t i = 0; i < N_FOLLOW; i++) {
        follow_t *f = &g_follow[i];
        char path[256];
        if (f->sub) {
            char sd[160];
            snprintf(sd, sizeof sd, "%s/%s", dir, f->sub);
            if (newest_in(sd, f->prefix, path, sizeof path) < 0) continue;
        } else {
            snprintf(path, sizeof path, "%s", f->prefix);
        }
        struct stat st;
        if (stat(path, &st) < 0) continue;
        if (strcmp(path, f->path) != 0) {
            snprintf(f->path, sizeof f->path, "%s", path);
            f->pos = (first || !f->inited) ? st.st_size : 0;
            f->inited = 1;
        } else if (st.st_size < f->pos) {
            f->pos = 0; /* truncated / rotated in place */
        }
    }
}

static void follow_pump(follow_t *f, char *buf) {
    if (!f->path[0]) return;
    int fd = open(f->path, O_RDONLY);
    if (fd < 0) return;
    ssize_t n = pread(fd, buf, FOLLOW_MAX, f->pos);
    close(fd);
    if (n <= 0) return;
    ssize_t end = n;
    if ((size_t)n < FOLLOW_MAX) { /* keep a partial last line for the next round */
        while (end > 0 && buf[end - 1] != '\n') end--;
        if (end == 0) return;
    }
    f->pos += end;
    char out[1200];
    ssize_t s = 0;
    for (ssize_t i = 0; i < end; i++) {
        if (buf[i] != '\n' && i != end - 1) continue;
        ssize_t len = i - s + (buf[i] == '\n' ? 0 : 1);
        while (len > 0 && (buf[s + len - 1] == '\r' || buf[s + len - 1] == 0)) len--;
        if (len > 1000) len = 1000;
        if (len > 0) {
            int m = snprintf(out, sizeof out, "[%s] %.*s\n", f->tag, (int)len, buf + s);
            if (m > 0) iq_log_write(out, (size_t)(m < (int)sizeof out ? m : (int)sizeof out - 1));
        }
        s = i + 1;
    }
}

static void kmsg_pump(int kfd) {
    char rec[1100];
    for (int k = 0; k < 200; k++) {
        ssize_t n = read(kfd, rec, sizeof rec - 1);
        if (n < 0) { if (errno == EPIPE) continue; break; } /* EPIPE: records overwritten, go on */
        if (n == 0) break;
        rec[n] = 0;
        char *msg = strchr(rec, ';');
        if (!msg) continue;
        msg++;
        char *nl = strchr(msg, '\n');
        if (nl) *nl = 0;
        ring_printf("[kmsg] %s\n", msg);
    }
}

static void cpu_sample(unsigned long long *busy, unsigned long long *total) {
    char b[256];
    read_small("/proc/stat", b, sizeof b);
    unsigned long long u = 0, ni = 0, sy = 0, id = 0, io = 0, irq = 0, sirq = 0;
    sscanf(b, "cpu %llu %llu %llu %llu %llu %llu %llu", &u, &ni, &sy, &id, &io, &irq, &sirq);
    *busy = u + ni + sy + irq + sirq;
    *total = *busy + id + io;
}

static void status_field(const char *st, const char *key, char *out, size_t cap) {
    out[0] = 0;
    const size_t kl = strlen(key);
    for (const char *p = st; p && *p;) {
        if (!strncmp(p, key, kl) && p[kl] == '=') {
            const char *v = p + kl + 1, *e = strchr(v, '\n');
            size_t l = e ? (size_t)(e - v) : strlen(v);
            if (l >= cap) l = cap - 1;
            memcpy(out, v, l);
            out[l] = 0;
            return;
        }
        p = strchr(p, '\n');
        if (p) p++;
    }
}

static void tele_line(unsigned long long *pb, unsigned long long *pt) {
    char up[64], load[64], mem[2048], st[1024];
    read_small("/proc/uptime", up, sizeof up);
    read_small("/proc/loadavg", load, sizeof load);
    read_small("/proc/meminfo", mem, sizeof mem);
    read_small(OO_RUN_DIR "/status", st, sizeof st);
    unsigned long avail = 0;
    char *ma = strstr(mem, "MemAvailable:");
    if (ma) sscanf(ma, "MemAvailable: %lu", &avail);
    char *sp = strchr(load, ' ');
    for (int k = 0; sp && k < 2; k++) sp = strchr(sp + 1, ' ');
    if (sp) *sp = 0; /* keep the three averages */
    unsigned long long b, t;
    cpu_sample(&b, &t);
    double cpu = (t > *pt) ? 100.0 * (double)(b - *pb) / (double)(t - *pt) : 0.0;
    *pb = b; *pt = t;
    char value[64], detail[64], level[16], tone[16];
    status_field(st, "value", value, sizeof value);
    status_field(st, "detail", detail, sizeof detail);
    status_field(st, "level", level, sizeof level);
    status_field(st, "tone", tone, sizeof tone);
    ring_printf("tele: up=%.1f load=%s cpu=%.0f%% mem_avail=%luMB rx=\"%s\" ch=\"%s\" level=%s tone=%s\n",
                atof(up), load, cpu, avail / 1024, value, detail, level, tone);
}

static void *tele_thread(void *arg) {
    (void)arg;
    pthread_setname_np(pthread_self(), "oo_iq_tele");
    char *buf = (char *)malloc(FOLLOW_MAX);
    if (!buf) return NULL;
    int kfd = -1, was_on = 0, tick = 0, sess = -1;
    unsigned long long pb = 0, pt = 0;
    for (;;) {
        sleep(1);
        const int on = __atomic_load_n(&g_clients, __ATOMIC_ACQUIRE) > 0 || log_rec_active(); /* also for Record Logs */
        if (!on) {
            if (was_on) {
                if (kfd >= 0) close(kfd);
                kfd = -1;
                for (size_t i = 0; i < N_FOLLOW; i++) { g_follow[i].path[0] = 0; g_follow[i].inited = 0; }
            }
            was_on = 0;
            continue;
        }
        if (!was_on) { /* client just connected: only new lines from here on */
            kfd = open("/dev/kmsg", O_RDONLY | O_NONBLOCK);
            if (kfd >= 0) lseek(kfd, 0, SEEK_END);
            sess = session_id();
            if (sess >= 0) follow_resolve(sess, 1);
            cpu_sample(&pb, &pt);
            ring_printf("tele: diagnostics on, session flight%04d; lines from the goggles' logs follow as [source]\n", sess);
            was_on = 1;
            tick = 0;
            continue;
        }
        if (++tick % 5 == 0) {
            const int s = session_id();
            if (s >= 0) { if (s != sess) for (size_t i = 0; i < N_FOLLOW; i++) g_follow[i].path[0] = 0; sess = s; follow_resolve(sess, 0); }
        }
        tele_line(&pb, &pt);
        if (kfd >= 0) kmsg_pump(kfd);
        for (size_t i = 0; i < N_FOLLOW; i++) follow_pump(&g_follow[i], buf);
    }
    return NULL;
}

void iq_diag_start(void) {
    if (g_tele_started) return;
    if (pthread_create(&g_tele_th, NULL, tele_thread, NULL) == 0) {
        pthread_detach(g_tele_th);
        g_tele_started = 1;
    }
}

/* ===================================================================== log pull */

typedef struct {
    char name[200];     /* as the client stores it */
    char path[256];     /* file to read, or empty for a command */
    const char *cmd;    /* shell command whose output is the file */
} pull_item_t;

struct iq_pull {
    pull_item_t *items;
    int n, cap, cur;
    int fd;             /* current file */
    char *mem;          /* current command output */
    size_t mem_len, mem_pos;
    int state;          /* 0 begin next, 1 data, 2 end, 3 done sent */
    uint64_t file_bytes, total_bytes;
    uint32_t files, errors, status;
};

static void add_item(iq_pull_t *p, const char *name, const char *path, const char *cmd) {
    if (p->n == p->cap) {
        int nc = p->cap ? p->cap * 2 : 64;
        pull_item_t *ni = (pull_item_t *)realloc(p->items, (size_t)nc * sizeof *ni);
        if (!ni) return;
        p->items = ni;
        p->cap = nc;
    }
    pull_item_t *it = &p->items[p->n++];
    snprintf(it->name, sizeof it->name, "%s", name);
    snprintf(it->path, sizeof it->path, "%s", path ? path : "");
    it->cmd = cmd;
}

static int cmp_str(const void *a, const void *b) { return strcmp(*(char *const *)a, *(char *const *)b); }

/* every regular file under dir (sorted), stored as prefix/<relative path>; skip(name) filters */
static void add_tree(iq_pull_t *p, const char *dir, const char *prefix, int depth, int (*skip)(const char *)) {
    if (depth > 4) return;
    DIR *d = opendir(dir);
    if (!d) return;
    char *names[512];
    int nn = 0;
    struct dirent *e;
    while ((e = readdir(d)) && nn < 512) {
        if (e->d_name[0] == '.') continue;
        names[nn++] = strdup(e->d_name);
    }
    closedir(d);
    qsort(names, (size_t)nn, sizeof names[0], cmp_str);
    for (int i = 0; i < nn; i++) {
        char path[256], name[200];
        snprintf(path, sizeof path, "%s/%s", dir, names[i]);
        snprintf(name, sizeof name, "%s/%s", prefix, names[i]);
        struct stat st;
        if (lstat(path, &st) == 0) {
            if (S_ISDIR(st.st_mode)) {
                if (strcmp(names[i], "idx") != 0) add_tree(p, path, name, depth + 1, skip);
            } else if (S_ISREG(st.st_mode) && !(skip && skip(path))) {
                add_item(p, name, path, NULL);
            }
        }
        free(names[i]);
    }
}

static uint32_t g_pull_flags;
static int is_flight_dir(const char *n) {
    if (strncmp(n, "flight", 6) || strlen(n) != 10) return 0;
    for (int i = 6; i < 10; i++) if (n[i] < '0' || n[i] > '9') return 0;
    return 1;
}
/* SD card log folder: logs only, never the recordings (cells, IQ, video) */
static int skip_recording(const char *path) {
    const char *dot = strrchr(path, '.');
    return dot && (!strcasecmp(dot, ".cells") || !strcasecmp(dot, ".iqp") || !strcasecmp(dot, ".iq") || !strcasecmp(dot, ".mov") || !strcasecmp(dot, ".mp4"));
}
static int skip_session(const char *path) {
    if (g_pull_flags & TGIQ_PULL_ALL) return 0;
    const int radio = (g_pull_flags & TGIQ_PULL_RADIO_BIN) != 0, flight = (g_pull_flags & TGIQ_PULL_FLIGHT) != 0;
    if (strstr(path, "/diag/") || strstr(path, "/S2Whole-")) return !radio;
    if (strstr(path, "/gls_flyctrl/") || strstr(path, "/flyctrl/")) return !flight;
    return 0;
}
static int skip_big(const char *path) {
    struct stat st;
    return stat(path, &st) == 0 && st.st_size > 8 * 1024 * 1024;
}

static const char SNAPSHOT_CMD[] =
    "echo '## date'; date; echo '## uptime'; cat /proc/uptime /proc/loadavg; "
    "echo '## open_ofdm status'; cat " OO_RUN_DIR "/status; echo '## tinkerglass health'; cat /data/tinkerglass/run/health; "
    "echo '## tinkerglass versions'; ls -la /vendor/tinkerglass; "
    "echo '## memory'; head -20 /proc/meminfo; echo '## storage'; df -h; "
    "echo '## build'; getprop ro.build.display.id; getprop | grep -iE 'dji|version|hw|board' | head -80; "
    "echo '## top'; top -b -n 1 | head -60; echo '## processes'; ps -A -o PID,PPID,RSS,NI,PRI,TIME,CMD 2>/dev/null || ps -A; "
    "echo '## interrupts'; cat /proc/interrupts; echo '## usb'; ls -la /dev/usb-ffs 2>/dev/null; cat /sys/class/udc/*/state 2>/dev/null; "
    "echo '## network'; ip addr 2>/dev/null; echo '## blackbox'; cat " BLACKBOX "/flight_latest " BLACKBOX "/last_drone_info; "
    "ls -la " BLACKBOX " " BLACKBOX "/flight$(cat " BLACKBOX "/flight_latest)/*; echo '## boot list'; tail -c 4000 " BLACKBOX "/info/boot_list.json";

iq_pull_t *iq_pull_begin(uint32_t flags) {
    iq_pull_t *p = (iq_pull_t *)calloc(1, sizeof *p);
    if (!p) return NULL;
    p->fd = -1;
    g_pull_flags = flags;
    add_item(p, "goggles/snapshot.txt", NULL, SNAPSHOT_CMD);
    add_item(p, "goggles/logcat.txt", NULL, "logcat -d -v threadtime -t 30000");
    add_item(p, "goggles/dmesg.txt", NULL, "dmesg");
    add_tree(p, TG_LOG_DIR, "tinkerglass", 0, NULL);
    add_item(p, "open_ofdm/open_ofdm.log", OO_RUN_DIR "/open_ofdm.log", NULL);
    add_item(p, "open_ofdm/health.csv", TG_PATH_DATA "/open_ofdm/health.csv", NULL);        /* src/batlog.c */
    if (access(TG_PATH_DATA "/open_ofdm/health.csv.1", R_OK) == 0)
        add_item(p, "open_ofdm/health.csv.1", TG_PATH_DATA "/open_ofdm/health.csv.1", NULL);
    {   /* Record Logs: the file being written now (all of them with TGIQ_PULL_ALL, below) */
        static char cur[160];
        if ((log_rec_state(NULL, cur, sizeof cur) & LOGREC_ON) && cur[0] && !(flags & TGIQ_PULL_ALL))
            add_item(p, "open_ofdm/recorded_log_now.log", cur, NULL);
    }
    const int sess = session_id();
    const int all = (flags & TGIQ_PULL_ALL) != 0;
    if (all) {
        /* every flight session kept, oldest first */
        DIR *fd = opendir(BLACKBOX);
        if (fd) {
            char *fl[1024];
            int nf = 0;
            struct dirent *e;
            while ((e = readdir(fd)) && nf < 1024) if (is_flight_dir(e->d_name)) fl[nf++] = strdup(e->d_name);
            closedir(fd);
            qsort(fl, (size_t)nf, sizeof fl[0], cmp_str);
            for (int i = 0; i < nf; i++) {
                char dir[64];
                snprintf(dir, sizeof dir, BLACKBOX "/%s", fl[i]);
                add_tree(p, dir, fl[i], 0, skip_session);
                free(fl[i]);
            }
        }
        add_tree(p, BLACKBOX "/info", "blackbox_info", 0, NULL);
        add_tree(p, CELLS_FOLDER, "sdcard_OpenOFDM", 0, skip_recording);     /* its logs/ holds Record Logs files */
        add_tree(p, TG_PATH_DATA "/open_ofdm/" LOGREC_DATA_DIR_NAME, "open_ofdm/recorded_logs", 0, NULL);
    }
    for (int k = 0; !all && k < ((flags & TGIQ_PULL_PREV) ? 2 : 1) && sess >= 0; k++) {
        char dir[64], name[32];
        snprintf(dir, sizeof dir, BLACKBOX "/flight%04d", sess - k);
        snprintf(name, sizeof name, "flight%04d", sess - k);
        add_tree(p, dir, name, 0, skip_session);
    }
    add_tree(p, BLACKBOX "/system/crash_log", "system/crash_log", 0, all ? NULL : skip_big);
    /* DJI's system log: their services' lines (battery, fan, temperatures, USB role) kept over power cycles;
     * the newest file always, the rotated ones with TGIQ_PULL_ALL */
    add_item(p, "system/system.log", BLACKBOX "/system/system.log", NULL);
    /* the newest watchdog reports */
    DIR *d = opendir(BLACKBOX "/system");
    if (d) {
        char *names[256];
        int nn = 0;
        struct dirent *e;
        while ((e = readdir(d)) && nn < 256) {
            if (!strncmp(e->d_name, "ew_wdg_anr_", 11)) names[nn++] = strdup(e->d_name);
            else if (all && !strncmp(e->d_name, "system.log", 10) && e->d_name[10]) {      /* system.log.1, ... */
                char path[256], name[200];
                snprintf(path, sizeof path, BLACKBOX "/system/%s", e->d_name);
                snprintf(name, sizeof name, "system/%s", e->d_name);
                add_item(p, name, path, NULL);
            }
        }
        closedir(d);
        qsort(names, (size_t)nn, sizeof names[0], cmp_str);
        for (int i = 0; i < nn; i++) {
            if (all || i >= nn - 10) {
                char path[256], name[200];
                snprintf(path, sizeof path, BLACKBOX "/system/%s", names[i]);
                snprintf(name, sizeof name, "system/%s", names[i]);
                add_item(p, name, path, NULL);
            }
            free(names[i]);
        }
    }
    fprintf(stderr, "open_ofdm_iq: log pull of %d files (flags 0x%x, session flight%04d)\n", p->n, flags, sess);
    return p;
}

/* Output (stdout + stderr) of /system/bin/sh -c cmd, at most 16 MB. Never empty: when the command prints
 * nothing the buffer says how it ended, so a pulled file always explains itself. */
static char *run_cmd(const char *cmd, size_t *len) {
    size_t cap = 1 << 20, n = 0;
    char *b = (char *)malloc(cap);
    if (!b) return NULL;
    int pfd[2];
    if (pipe2(pfd, O_CLOEXEC) < 0) {
        n = (size_t)snprintf(b, cap, "pipe failed: %s\n", strerror(errno));
        *len = n;
        return b;
    }
    const pid_t pid = fork();
    if (pid == 0) {
        dup2(pfd[1], STDOUT_FILENO); /* dup2 clears CLOEXEC on the copies */
        dup2(pfd[1], STDERR_FILENO);
        const int nul = open("/dev/null", O_RDONLY);
        if (nul >= 0) dup2(nul, STDIN_FILENO);
        execl("/system/bin/sh", "sh", "-c", cmd, (char *)NULL);
        _exit(127);
    }
    close(pfd[1]);
    if (pid < 0) {
        close(pfd[0]);
        n = (size_t)snprintf(b, cap, "fork failed: %s\n", strerror(errno));
        *len = n;
        return b;
    }
    for (;;) {
        if (n == cap) {
            if (cap >= (16u << 20)) break; /* 16 MB is plenty; the rest is drained below */
            char *nb = (char *)realloc(b, cap * 2);
            if (!nb) break;
            b = nb;
            cap *= 2;
        }
        ssize_t r = read(pfd[0], b + n, cap - n);
        if (r < 0 && errno == EINTR) continue;
        if (r <= 0) break;
        n += (size_t)r;
    }
    char sink[4096];
    while (read(pfd[0], sink, sizeof sink) > 0) {}
    close(pfd[0]);
    int st = 0;
    pid_t w;
    do { w = waitpid(pid, &st, 0); } while (w < 0 && errno == EINTR);
    if (n == 0) {
        n = (size_t)snprintf(b, cap, "no output from: %s\nwaitpid=%d status=0x%x errno=%s\n", cmd, (int)w, st,
                             w < 0 ? strerror(errno) : "-");
    }
    *len = n;
    return b;
}

int iq_pull_next(iq_pull_t *p, void *buf, uint32_t cap, uint32_t *len) {
    uint8_t *out = (uint8_t *)buf;
    for (;;) {
        if (p->state == 3) return 0;
        if (p->cur >= p->n) {
            tgiq_pull_done_t d = { .files = p->files, .errors = p->errors, .bytes = p->total_bytes };
            memcpy(out, &d, sizeof d);
            *len = sizeof d;
            p->state = 3;
            fprintf(stderr, "open_ofdm_iq: log pull done: %u files, %.1f MB, %u errors\n", p->files, (double)p->total_bytes / 1e6, p->errors);
            return TGIQ_PKT_PULL_DONE;
        }
        pull_item_t *it = &p->items[p->cur];
        if (p->state == 0) {
            tgiq_file_begin_t b = { .id = (uint32_t)p->cur };
            p->status = 0;
            p->file_bytes = 0;
            if (it->cmd) {
                p->mem = run_cmd(it->cmd, &p->mem_len);
                p->mem_pos = 0;
                if (!p->mem) p->status = ENOMEM;
            } else {
                p->fd = open(it->path, O_RDONLY);
                if (p->fd < 0) {
                    p->status = (uint32_t)errno;
                } else {
                    struct stat st;
                    if (fstat(p->fd, &st) == 0) b.size = (uint64_t)st.st_size;
                }
            }
            const size_t nl = strlen(it->name) + 1;
            memcpy(out, &b, sizeof b);
            memcpy(out + sizeof b, it->name, nl);
            *len = (uint32_t)(sizeof b + nl);
            p->state = (p->status == 0) ? 1 : 2;
            return TGIQ_PKT_FILE_BEGIN;
        }
        if (p->state == 1) {
            const uint32_t id = (uint32_t)p->cur;
            uint32_t room = cap - 4u;
            if (room > PULL_CHUNK) room = PULL_CHUNK;
            ssize_t n;
            if (p->mem) {
                n = (ssize_t)(p->mem_len - p->mem_pos);
                if (n > (ssize_t)room) n = (ssize_t)room;
                memcpy(out + 4, p->mem + p->mem_pos, (size_t)n);
                p->mem_pos += (size_t)n;
            } else {
                n = read(p->fd, out + 4, room);
                if (n < 0) { p->status = (uint32_t)errno; n = 0; }
            }
            if (n == 0) { p->state = 2; continue; }
            memcpy(out, &id, 4);
            p->file_bytes += (uint64_t)n;
            p->total_bytes += (uint64_t)n;
            *len = 4u + (uint32_t)n;
            return TGIQ_PKT_FILE_DATA;
        }
        /* state 2: end of this file */
        tgiq_file_end_t e = { .id = (uint32_t)p->cur, .status = p->status, .bytes = p->file_bytes };
        if (p->fd >= 0) { close(p->fd); p->fd = -1; }
        free(p->mem);
        p->mem = NULL;
        if (p->status) p->errors++; else p->files++;
        p->cur++;
        p->state = 0;
        memcpy(out, &e, sizeof e);
        *len = sizeof e;
        return TGIQ_PKT_FILE_END;
    }
}

void iq_pull_free(iq_pull_t *p) {
    if (!p) return;
    if (p->fd >= 0) close(p->fd);
    free(p->mem);
    free(p->items);
    free(p);
}
