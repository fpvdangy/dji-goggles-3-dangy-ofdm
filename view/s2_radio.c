/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * s2_radio.c — Async Linux usbfs USB 3.0 SuperSpeed client for standalone Sparrow2 ap_ofdm.
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "s2_radio.h"
#include "load.h"
#include "tg_contract.h"
#include "../gen/tg_open_ofdm_contract.h"    /* TG_TUNE_LAYOUT */
#include "../fw/ant4/hook/s2/s2_l1c_amt_lite.h"
#include "amt_trim.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/usbdevice_fs.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>

#define S2_DSP_BOOT_ADDR  0x73340000u
#define S2_DSP_STAGE_ADDR 0x73350000u
#define S2_RING_SLOTS     1024u /* 1024 x 4 syms = 4096 syms (~160 ms @ 27 MS/s) */
#define S2_NURBS          24

typedef struct {
    int             fd;
    unsigned int    iface;
    int             amt_lite;
    int             streaming;
    volatile int    stop_req;
    int             thread_started;
    pthread_t       th;

    uint8_t        *ring;      /* S2_RING_SLOTS * S2_DEMOD_CHUNK_DBT_SZ */
    uint32_t        chunk_sz;  /* what one URB brings: 3840 / 4736 B (8-sym Race Mode) or 15360 / 18944 B (32-sym) */
    uint32_t        chunk_syms;/* symbols per URB: 8 or 32 */
    int             has_doubts;/* 1 when URB carries chunk_syms x 112 B slicer doubts after packets */
    uint64_t        came[S2_RING_SLOTS];       /* when, us */
    uint32_t        head;      /* producer slot */
    uint32_t        tail;      /* consumer slot */
    pthread_mutex_t mu;
    pthread_cond_t  cv;

    s2_radio_stats_t st;
    struct s2_ofdm_telem telem;
    int             have_telem;
} s2_state_t;

static s2_state_t g_s2 = { .fd = -1 };
static s2_stream_opts_t g_s2_opts = {
    .track        = -1, /* Auto: 13 (REFRESH=1|XSIGN|RECOVER) for 2 antennas (upstream: 12, weights less often),
                           * 15 for 4 (as upstream since 8d7c166), 10 (REFRESH=2|RECOVER) for 1 */
    .slip         = 1,
    .level        = 1,
    .catchup      = 1,
    .keep_shift   = 1,
    .skip_ahead   = 1,
    .agc_peaks    = 1,
    .gain_hold_db = S2_GAIN_HOLD_OFF,
    .agc_max_db   = 0,
    .iqmc_mode    = 2,  /* neutral words (valid=0): avoids AUTO_IQMC corrupting L1C_CAL_RESULT (-10..12 dB EVM!) */
};

void s2_radio_get_opts(s2_stream_opts_t *out) {
    if (out) *out = g_s2_opts;
}

void s2_radio_set_opts(const s2_stream_opts_t *opts) {
    if (opts) g_s2_opts = *opts;
}

static int usb_find_s2(char path[64]) {
    DIR *d = opendir(TG_PATH_USB_SYSFS);
    path[0] = '\0';
    for (struct dirent *e; d && !path[0] && (e = readdir(d));) {
        long v[4];
        static const char *const F[4] = { "idVendor", "idProduct", "busnum", "devnum" };
        if (e->d_name[0] == '.' || strchr(e->d_name, ':')) continue;
        for (int i = 0; i < 4; i++) {
            char p[300], b[16] = "";
            snprintf(p, sizeof p, TG_PATH_USB_SYSFS "/%s/%s", e->d_name, F[i]);
            int fd = open(p, O_RDONLY | O_CLOEXEC);
            ssize_t n = fd >= 0 ? read(fd, b, sizeof b - 1) : -1;
            if (fd >= 0) close(fd);
            v[i] = n > 0 ? strtol(b, NULL, i < 2 ? 16 : 10) : -1;
        }
        if (v[0] == S2_USB_PROTO_VID && v[1] == S2_USB_PROTO_PID)
            snprintf(path, 64, TG_PATH_USB_NODES "/%03ld/%03ld", v[2], v[3]);
    }
    if (d) closedir(d);
    return path[0] != '\0';
}

int s2_radio_present(void) {
    char path[64];
    return usb_find_s2(path);
}

static int bulk_xfer(int fd, unsigned int ep, void *buf, unsigned int len, unsigned int timeout_ms) {
    struct usbdevfs_bulktransfer b = {
        .ep = ep,
        .len = len,
        .timeout = timeout_ms,
        .data = buf,
    };
    return ioctl(fd, USBDEVFS_BULK, &b);
}

#define S2_STOP_MS 700u
#define S2_DATA_MS 1000u        /* a block of 16 KiB takes well under 1 ms */
static const volatile int *g_s2_stop;
void s2_radio_set_stop(const volatile int *stop) { g_s2_stop = stop; }
static int s2_stopped(void) { return g_s2_stop && *g_s2_stop; }

/* A command or an answer, one packet each: waited for in slices, so that a stop is seen in between (the kernel's wait
 * itself cannot be broken off). A slice that ends empty has taken nothing from the radio. */
static int bulk_short(int fd, unsigned int ep, void *buf, unsigned int len, unsigned int timeout_ms) {
    unsigned stopping = 0;
    for (unsigned t = 0; t < timeout_ms && stopping < S2_STOP_MS; t += 100u) {
        const int n = bulk_xfer(fd, ep, buf, len, 100u);
        if (n >= 0 || errno != ETIMEDOUT) return n;
        if (s2_stopped()) stopping += 100u;
    }
    errno = ETIMEDOUT;
    return -1;
}

static int g_s2_silent;     /* a call ran into its timeout: the next ones fail at once instead of after 7 s each */

static int s2_rpc(int fd, uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3,
                  struct s2_usb_rsp *rsp, void *extra_buf, uint32_t extra_cap) {
    struct s2_usb_cmd cmd = {
        .magic = S2_USB_PROTO_MAGIC,
        .op    = op,
        .a0    = a0,
        .a1    = a1,
        .a2    = a2,
        .a3    = a3,
    };
    if (g_s2_silent) return -1;
    if (bulk_short(fd, S2_USB_EP_OUT, &cmd, sizeof cmd, 2000u) != (int)sizeof cmd) { g_s2_silent = errno == ETIMEDOUT; return -1; }
    struct s2_usb_rsp tmp;
    memset(&tmp, 0, sizeof tmp);
    int n = bulk_short(fd, S2_USB_EP_IN, &tmp, sizeof tmp, 5000u);
    if (n < 0 && errno == ETIMEDOUT) g_s2_silent = 1;
    if (n != (int)sizeof tmp || tmp.magic != S2_USB_PROTO_MAGIC || tmp.op != op) return -2;
    if (rsp) *rsp = tmp;
    if (tmp.extra_len > 0u) {
        uint32_t want = tmp.extra_len;
        uint8_t *dst = (uint8_t *)extra_buf;
        uint32_t got = 0u;
        uint8_t sink[1024];
        while (got < want) {
            uint32_t rem = want - got;
            uint32_t chunk = (dst && got < extra_cap)
                           ? ((rem > extra_cap - got) ? (extra_cap - got) : rem)
                           : ((rem > sizeof sink) ? (uint32_t)sizeof sink : rem);
            if (chunk > 16384u) chunk = 16384u;
            void *p = (dst && got < extra_cap) ? (void *)(dst + got) : (void *)sink;
            int r = bulk_xfer(fd, S2_USB_EP_IN, p, chunk, S2_DATA_MS);
            if (r <= 0) return -3;
            got += (uint32_t)r;
        }
    }
    return 0;
}

static int s2_mem_write(int fd, uint32_t dst_addr, const void *src, uint32_t len) {
    uint32_t aligned = (len + 3u) & ~3u;
    if (aligned == 0u || aligned > 0x00040000u) return -1;
    uint8_t *buf = (uint8_t *)calloc(1u, aligned);
    if (!buf) return -1;
    memcpy(buf, src, len);

    struct s2_usb_rsp rsp;
    int rc = s2_rpc(fd, S2_USB_OP_MEM_WRITE, dst_addr, aligned, 0u, 0u, &rsp, NULL, 0u);
    if (rc != 0 || rsp.status != 0u) { free(buf); return -2; }

    uint32_t off = 0u;
    while (off < aligned) {
        uint32_t chunk = (aligned - off > 16384u) ? 16384u : (aligned - off);
        if (bulk_xfer(fd, S2_USB_EP_OUT, buf + off, chunk, S2_DATA_MS) != (int)chunk) {
            free(buf);
            return -3;
        }
        off += chunk;
    }
    free(buf);

    memset(&rsp, 0, sizeof rsp);
    int n = bulk_short(fd, S2_USB_EP_IN, &rsp, sizeof rsp, 5000u);
    if (n != (int)sizeof rsp || rsp.magic != S2_USB_PROTO_MAGIC ||
        rsp.op != S2_USB_OP_MEM_WRITE || rsp.status != 0u) {
        return -4;
    }
    return 0;
}

static int s2_mem_read_raw(int fd, uint32_t src_addr, uint8_t *dst, uint32_t len) {
    for (uint32_t off = 0u; off < len;) {
        uint32_t chunk = len - off;
        if (chunk > 0x40000u) chunk = 0x40000u;
        struct s2_usb_rsp rsp;
        if (s2_rpc(fd, S2_USB_OP_MEM_READ, src_addr + off, chunk, 0u, 0u, &rsp, dst + off, chunk) != 0 ||
            rsp.status != 0u) {
            return -1;
        }
        off += chunk;
    }
    return 0;
}

static uint8_t *read_file_all(const char *path, size_t max_bytes, size_t *out_len) {
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return NULL;
    struct stat st;
    if (fstat(fd, &st) != 0 || st.st_size <= 0 || (size_t)st.st_size > max_bytes) {
        close(fd);
        return NULL;
    }
    size_t sz = (size_t)st.st_size;
    uint8_t *buf = (uint8_t *)malloc(sz);
    if (!buf) { close(fd); return NULL; }
    size_t got = 0u;
    while (got < sz) {
        ssize_t n = read(fd, buf + got, sz - got);
        if (n <= 0) { free(buf); close(fd); return NULL; }
        got += (size_t)n;
    }
    close(fd);
    *out_len = sz;
    return buf;
}

int s2_radio_probe(void) {
    char path[64];
    if (!usb_find_s2(path)) return -1;
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) return -1;
    unsigned int iface = 0u;
    if (ioctl(fd, USBDEVFS_CLAIMINTERFACE, &iface) != 0) { close(fd); return -1; }
    g_s2_silent = 0;

    /* mailbox words 0..2 are magic, version, heartbeat; PING's v3 is the CP's heartbeat */
    uint32_t magic = 0u, ver = 0u, hb[2] = { 0u, 0u }, cp[2] = { 0u, 0u }, state = ~0u, status = ~0u;
    struct s2_usb_rsp rsp;
    int ok = 1;
#define ASK(op, a0, out) \
    do { memset(&rsp, 0, sizeof rsp); \
         if (ok && s2_rpc(fd, op, a0, 0u, 0u, 0u, &rsp, NULL, 0u) == 0) { out; } else ok = 0; } while (0)
    ASK(S2_USB_OP_READ32, S2_AMT_LITE_MAILBOX_GLOBAL, magic = rsp.v0);
    ASK(S2_USB_OP_READ32, S2_AMT_LITE_MAILBOX_GLOBAL + 4u, ver = rsp.v0);
    for (int i = 0; i < 2; i++) {
        ASK(S2_USB_OP_READ32, S2_AMT_LITE_MAILBOX_GLOBAL + 8u, hb[i] = rsp.v0);
        ASK(S2_USB_OP_PING, 0u, cp[i] = rsp.v3);
        usleep(100000);
    }
    ASK(S2_USB_OP_AMT_LITE, S2_AMT_LITE_QUERY, (status = rsp.status, state = rsp.v0));
#undef ASK
    ioctl(fd, USBDEVFS_RELEASEINTERFACE, &iface);
    close(fd);

    ok = ok && magic == S2_AMT_LITE_MAGIC && ver == S2_AMT_LITE_VERSION && hb[1] != hb[0] && cp[1] != cp[0] &&
         status == 0u && state == S2_AMT_LITE_IDLE;
    fprintf(stderr, "s2_radio: probe %s: answered=%d magic=0x%08x ver=%u l1c_hb=%u->%u cp_hb=%u->%u query=0x%08x state=%u\n",
            ok ? "ok" : "FAILED", status != ~0u, magic, ver, hb[0], hb[1], cp[0], cp[1], status, state);
    return ok ? 0 : -1;
}

static uint32_t s2_fnv1a_32(const uint8_t *buf, size_t n) {     /* earlynerd's 71618ce: which image ran, in the log */
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < n; i++) {
        h ^= buf[i];
        h *= 16777619u;
    }
    return h;
}

int s2_radio_open(const char *dsp_boot_path, const char *dsp_rpc_path) {
    if (g_s2.fd >= 0) s2_radio_drop();
    char path[64];
    if (!usb_find_s2(path)) {
        fprintf(stderr, "s2_radio: device 1209:5332 not found\n");
        return -1;
    }
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        fprintf(stderr, "s2_radio: open(%s): %s\n", path, strerror(errno));
        return -1;
    }
    unsigned int iface = 0u;
    if (ioctl(fd, USBDEVFS_CLAIMINTERFACE, &iface) != 0) {
        fprintf(stderr, "s2_radio: claim interface 0 failed: %s\n", strerror(errno));
        close(fd);
        return -1;
    }

    memset(&g_s2, 0, sizeof g_s2);
    g_s2_silent = 0;
    g_s2.fd = fd;
    g_s2.iface = iface;
    pthread_mutex_init(&g_s2.mu, NULL);
    pthread_cond_init(&g_s2.cv, NULL);

    /* Detect standalone L1C AMT Lite mailbox at 0x71200000 before checking CP <-> stock L1C IPC. */
    struct s2_usb_rsp rsp;
    memset(&rsp, 0, sizeof rsp);
    if (s2_rpc(fd, S2_USB_OP_READ32, S2_AMT_LITE_MAILBOX_GLOBAL, 0u, 0u, 0u, &rsp, NULL, 0u) == 0 &&
        rsp.status == 0u && rsp.v0 == S2_AMT_LITE_MAGIC) {
        g_s2.amt_lite = 1;
        if (s2_rpc(fd, S2_USB_OP_PING, 0u, 0u, 0u, 0u, &rsp, NULL, 0u) == 0 && rsp.status == 0u) {
            g_s2.st.usb_speed = rsp.v2 >> 16;
        }
        if (s2_rpc(fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_QUERY, 0u, 0u, 0u, &rsp, NULL, 0u) != 0 ||
            rsp.status != 0u) {
            fprintf(stderr, "s2_radio: L1C AMT Lite QUERY failed (st=0x%08x)\n", rsp.status);
            s2_radio_drop();
            return -1;
        }
        fprintf(stderr, "s2_radio: L1C AMT Lite detected (speed=%u state=%u lo=%u kHz rc=%d)\n",
                g_s2.st.usb_speed, rsp.v0, rsp.v1, (int32_t)rsp.v3);
    } else {
        /* Wait up to 3 s for CP <-> stock L1C IPC handshake to report ready. */
        int ipc_ok = 0;
        const uint64_t ipc_end = now_us() + 3000000u;       /* a call to a radio that hangs takes 7 s by itself */
        for (int i = 0; i < 60 && (!i || now_us() < ipc_end) && !s2_stopped(); i++) {
            g_s2_silent = 0;
            if (s2_rpc(fd, S2_USB_OP_PING, 0u, 0u, 0u, 0u, &rsp, NULL, 0u) == 0 && rsp.status == 0u) {
                g_s2.st.usb_speed = rsp.v2 >> 16;
                if ((rsp.v2 & 0xffffu) != 0u) { ipc_ok = 1; break; }
            }
            usleep(50000);
        }
        if (!ipc_ok) {
            fprintf(stderr, "s2_radio: CP <-> L1C IPC not ready (v2=0x%08x v3=0x%08x)\n", rsp.v2, rsp.v3);
            s2_radio_drop();
            return -1;
        }
        fprintf(stderr, "s2_radio: PING ok (speed=%u, cp_hb=%u)\n", g_s2.st.usb_speed, rsp.v3);
    }

    /* The AP's build stamp in SHARERAM (71618ce; only the 4-antenna AP writes it, the others say untagged) */
    {
        uint8_t binfo[S2_BUILD_INFO_LEN];
        memset(binfo, 0, sizeof binfo);
        if (s2_mem_read_raw(fd, S2_BUILD_INFO_ADDR, binfo, S2_BUILD_INFO_LEN) == 0 &&
            memcmp(binfo, "S2BUILD:", 8) == 0) {
            binfo[S2_BUILD_INFO_LEN - 1u] = '\0';
            for (size_t i = 8; i < S2_BUILD_INFO_LEN && binfo[i]; i++) {
                if (binfo[i] < 0x20u || binfo[i] > 0x7eu) { binfo[i] = '\0'; break; }
            }
            fprintf(stderr, "s2_radio: ap_fw=%s\n", (const char *)(binfo + 8));
        } else {
            fprintf(stderr, "s2_radio: ap_fw=untagged\n");
        }
    }

    /* Upload clean-room dsp_boot.bin -> 0x73340000 and dsp_rpc.bin -> 0x73350000. */
    size_t boot_sz = 0u, rpc_sz = 0u;
    uint8_t *boot_buf = read_file_all(dsp_boot_path, 4096u, &boot_sz);
    uint8_t *rpc_buf  = boot_buf ? read_file_all(dsp_rpc_path, 0x40000u, &rpc_sz) : NULL;
    if (!boot_buf || !rpc_buf) {
        fprintf(stderr, "s2_radio: cannot read DSP assets (%s, %s)\n", dsp_boot_path, dsp_rpc_path);
        free(boot_buf); free(rpc_buf);
        s2_radio_drop();
        return -1;
    }
    /* Upload & boot CEVA-XC DSP (up to 3 tries with SHARERAM readback verification on failure). */
    int booted = 0, w_ok = 1;
    for (int attempt = 1; attempt <= 3 && !booted && w_ok && !s2_stopped(); attempt++) {
        w_ok = (s2_mem_write(fd, S2_DSP_BOOT_ADDR, boot_buf, (uint32_t)boot_sz) == 0) &&
               (s2_mem_write(fd, S2_DSP_STAGE_ADDR, rpc_buf, (uint32_t)rpc_sz) == 0);
        if (!w_ok) break;
        memset(&rsp, 0, sizeof rsp);
        if (s2_rpc(fd, S2_USB_OP_DSP_BOOT, 1u, 0u, 0u, 0u, &rsp, NULL, 0u) == 0 && rsp.status == 0u) {
            booted = 1;
            if (attempt > 1) fprintf(stderr, "s2_radio: DSP booted on attempt %d\n", attempt);
            break;
        }
        fprintf(stderr, "s2_radio: DSP_BOOT failed (st=0x%08x magic=0x%08x), attempt %d/3\n",
                rsp.status, rsp.v0, attempt);
        const struct { uint32_t at; const uint8_t *buf; size_t n; const char *what; } imgs[2] = {
            { S2_DSP_BOOT_ADDR, boot_buf, boot_sz, "bootstrap" },
            { S2_DSP_STAGE_ADDR, rpc_buf, rpc_sz, "program" },
        };
        for (int k = 0; k < 2; k++) {
            const uint32_t rn = (uint32_t)((imgs[k].n + 3u) & ~3u);
            uint8_t *got = (uint8_t *)malloc(rn);
            if (!got || s2_mem_read_raw(fd, imgs[k].at, got, rn) != 0) {
                fprintf(stderr, "s2_radio: DSP %s readback failed at 0x%08x\n", imgs[k].what, imgs[k].at);
            } else {
                uint32_t first = (uint32_t)imgs[k].n, diff = 0u;
                for (uint32_t i = 0u; i < (uint32_t)imgs[k].n; i++) {
                    if (got[i] != imgs[k].buf[i]) {
                        if (first == (uint32_t)imgs[k].n) first = i;
                        diff++;
                    }
                }
                if (diff == 0u) fprintf(stderr, "s2_radio: DSP %s reads back intact\n", imgs[k].what);
                else fprintf(stderr, "s2_radio: DSP %s corrupted (%u/%zu B, first +0x%x)\n",
                             imgs[k].what, diff, imgs[k].n, first);
            }
            free(got);
        }
    }
    const uint32_t rpc_fnv = s2_fnv1a_32(rpc_buf, rpc_sz);
    free(boot_buf);
    free(rpc_buf);
    if (!w_ok) fprintf(stderr, "s2_radio: DSP asset upload failed\n");
    if (!booted) {
        s2_radio_drop();
        return -1;
    }
    fprintf(stderr, "s2_radio: CEVA-XC DSP booted in %.1f us (magic=0x%08x, rpc_fnv=%08x)\n",
            (double)rsp.v1 / 416.0, rsp.v0, rpc_fnv);

    if (!g_s2.amt_lite) {
        if (s2_rpc(fd, S2_USB_OP_AMT_MODE, 1u, 0u, 0u, 0u, &rsp, NULL, 0u) != 0 || rsp.status != 0u) {
            fprintf(stderr, "s2_radio: AMT_MODE(1) failed (st=0x%08x)\n", rsp.status);
            s2_radio_drop();
            return -1;
        }
    }

    g_s2.ring = (uint8_t *)malloc((size_t)S2_RING_SLOTS * S2_DEMOD_CHUNK_DBT_SZ);
    if (!g_s2.ring) {
        s2_radio_drop();
        return -1;
    }
    return 0;
}

static inline uint32_t s2_ant_mask_from_mode(int ant_mode) {
    if (ant_mode == 4) return 0x0fu;
    return ant_mode ? 0x0cu : 0x04u;
}

static inline int s2_ant_count_from_mode(int ant_mode) {
    if (ant_mode == 4) return 4;
    return ant_mode ? 2 : 1;
}

/* "DSP 4 antennas (upstream)": the calibration that earlynerd's view does with his L1C firmware of 1d34efe (fw/ant4u/), as there:
 * each RFIC's own RC code instead of 16 for both, the goggles' factory gain trims, and the analog DC offset after the
 * start. Our L1C (fw/ant4/) does not know these commands, so only that engine asks for them. OFDM_NO_RC_CAL,
 * OFDM_NO_AMT_TRIM and OFDM_NO_DCOC=1 leave a step out, as upstream. Numbers from fw/ant4u/hook/s2/s2_l1c_amt_lite.h. */
#define S2_U_AMT_RC_BOTH     2u     /* S2_AMT_LITE_MEASURE_RC: port 2 = both RFICs */
#define S2_U_AMT_SET_RX_TRIM 9u
#define S2_U_AMT_CAL_DCOC    10u
static int g_s2_ucal;
void s2_radio_set_upstream_cal(int on) { g_s2_ucal = on ? 1 : 0; }
static int g_s2_bits16;
void s2_radio_set_bits16(int on) { g_s2_bits16 = on ? 1 : 0; }
#define S2_AMT_LITE_ANT_SIDES_OP 24u            /* as fw/ant4/hook/s2/s2_l1c_amt_lite.h S2_AMT_LITE_ANT_SIDES */
static int g_s2_ant_sides = -1;
void s2_radio_set_ant_sides(int sides) { g_s2_ant_sides = sides >= 0 && sides <= 4 ? sides : -1; }
static int g_s2_chunk_mode;                     /* 0: 32-symbol chunks, 1: 8 (race), 2: 4 (race ultra) */
void s2_radio_set_chunk(int mode) { g_s2_chunk_mode = mode < 0 ? 0 : mode > 2 ? 2 : mode; }

/* Before START: the side receivers' antennas. A refusal costs only the choice, not the picture */
static void s2_ant_sides_set(void) {
    struct s2_usb_rsp r;
    if (g_s2_ant_sides < 0) return;
    if (s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_ANT_SIDES_OP, (uint32_t)g_s2_ant_sides, 0u, 0u, &r, NULL, 0u) != 0 || r.status != 0u)
        fprintf(stderr, "s2_radio: side antennas: not taken\n");
}

/* After START: the switches as they are now */
static void s2_ant_sides_log(void) {
    struct s2_usb_rsp sw, l, rt;
    if (g_s2_ant_sides < 0) return;
    if (s2_rpc(g_s2.fd, S2_USB_OP_READ32, 0x5200c818u, 0u, 0u, 0u, &sw, NULL, 0u) != 0 || sw.status != 0u ||
        s2_rpc(g_s2.fd, S2_USB_OP_READ32, 0x40005110u, 0u, 0u, 0u, &l, NULL, 0u) != 0 || l.status != 0u ||
        s2_rpc(g_s2.fd, S2_USB_OP_READ32, 0x40005114u, 0u, 0u, 0u, &rt, NULL, 0u) != 0 || rt.status != 0u) return;
    fprintf(stderr, "s2_radio: side antennas: %d asked, now left %s, right %s (5200c818=%02x, pads %08x %08x)\n", g_s2_ant_sides,
            sw.v0 & 1u ? "headband" : "fold-out", sw.v0 & 2u ? "fold-out" : "headband", sw.v0, l.v0, rt.v0);
}

static int env_off(const char *name) {
    const char *v = getenv(name);
    return v && atoi(v) != 0;
}

/* Before CONFIGURE. need_rc: the L1C has no calibration yet. 0, or -1 as SET_CALIBRATION failing in the plain path */
static int s2_ucal_before(int freq_mhz, int need_rc) {
    struct s2_usb_rsp rsp;
    if (need_rc) {
        int rc_ok = 0;
        if (!env_off("OFDM_NO_RC_CAL")) {
            if (s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_MEASURE_RC, S2_U_AMT_RC_BOTH, 0u, 0u, &rsp, NULL, 0u) == 0 &&
                rsp.status == 0u) {
                fprintf(stderr, "s2_radio: AMT Lite live RC cal ok (mask=0x%x rc0=%u rc1=%u)\n",
                        rsp.v1, rsp.v2 & 0xffu, (rsp.v2 >> 8) & 0xffu);
                rc_ok = 1;
            } else {
                fprintf(stderr, "s2_radio: AMT Lite MEASURE_RC(both) failed (st=0x%08x), falling back to rc=16\n", rsp.status);
            }
        }
        if (!rc_ok) {
            if (s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_SET_CALIBRATION, 0u, 16u, 0u, &rsp, NULL, 0u) != 0 ||
                rsp.status != 0u) {
                fprintf(stderr, "s2_radio: AMT Lite SET_CALIBRATION failed st=0x%08x\n", rsp.status);
                return -1;
            }
        }
    }
    if (!env_off("OFDM_NO_AMT_TRIM")) {
        const char *amt_path = getenv("OFDM_AMT_BIN");
        if (!amt_path || !amt_path[0]) amt_path = "/cali/sdr/nvram/amt.bin";
        uint8_t buf[AMT_TRIM_FILE_MIN];
        size_t got = 0;
        FILE *f = fopen(amt_path, "rb");
        if (f) {
            got = fread(buf, 1, sizeof buf, f);
            fclose(f);
        }
        int8_t trims[4];
        if (amt_trim_parse(f ? buf : NULL, got, freq_mhz, trims) &&
            s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_U_AMT_SET_RX_TRIM, amt_trim_pack(trims), 0u, 0u, &rsp, NULL, 0u) == 0 &&
            rsp.status == 0u) {
            fprintf(stderr, "s2_radio: AMT Lite factory Band 4 trims @ %d MHz: [%+d, %+d, %+d, %+d] steps\n",
                    freq_mhz, (int)trims[0], (int)trims[1], (int)trims[2], (int)trims[3]);
        }
#if TG_TUNE_LAYOUT == 2
        else
            fprintf(stderr, "s2_radio: factory trims NOT applied (%s: %zu bytes read, magic %s)\n", amt_path, got,
                    got >= 4u && memcmp(buf, "SDRH", 4) == 0 ? "ok" : "not SDRH");
#endif
    }
    return 0;
}

#if TG_TUNE_LAYOUT == 2
#define S2_AMT_LITE_N3_RF_PINS 21                /* as fw/ant4u/hook/s2/s2_l1c_amt_lite.h */
static int g_n3_rf_pins = 1;                     /* test.txt rf_pins = 0: the pin routing as found */

void s2_radio_set_rf_pins(int on) { g_n3_rf_pins = !!on; }

#define S2_AMT_LITE_N3_ADC 22                    /* as fw/ant4u/hook/s2/s2_l1c_amt_lite.h */
static int g_n3_adc_dji;                         /* test.txt adc_dji = 1: ADC lane reg 0x10 as DJI has it */

void s2_radio_set_adc_dji(int on) { g_n3_adc_dji = !!on; }

/* Before START, which sets the ADC lanes up */
static void s2_n3_adc_set(void) {
    struct s2_usb_rsp r;
    if (s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_N3_ADC, (uint32_t)g_n3_adc_dji, 0u, 0u, &r, NULL, 0u) != 0 ||
        r.status != 0u)
        fprintf(stderr, "s2_radio: ADC setting: no answer\n");
}

/* After START: what the four ADC lanes hold, at the registers where DJI's firmware and ours were seen to differ */
static void s2_n3_adc_log(void) {
    static const uint32_t at[4] = { 0x10u, 0x20u, 0x50u, 0x5cu };
    for (uint32_t lane = 0u; lane < 4u; lane++) {
        uint32_t v[4] = { 0u, 0u, 0u, 0u };
        struct s2_usb_rsp r;
        for (unsigned i = 0; i < 4u; i++) {
            if (s2_rpc(g_s2.fd, S2_USB_OP_READ32, 0x48059000u + lane * 0x100u + at[i], 0u, 0u, 0u, &r, NULL, 0u) != 0 ||
                r.status != 0u) {
                fprintf(stderr, "s2_radio: ADC lane %u unread\n", lane);
                return;
            }
            v[i] = r.v0;
        }
        fprintf(stderr, "s2_radio: ADC lane %u (adc_dji = %d): 0x10=%u 0x20=%u 0x50=%u 0x5c=%u (DJI: 2 3 1 0)\n", lane,
                g_n3_adc_dji, v[0], v[1], v[2], v[3]);
    }
}

#define S2_AMT_LITE_N3_LNA 23                    /* as fw/ant4u/hook/s2/s2_l1c_amt_lite.h */
static int g_n3_lna = 1;                         /* test.txt lna: 1 DJI's values, 0 as before, 2 DJI's with the old switches */

void s2_radio_set_lna(int v) { g_n3_lna = v == 0 || v == 2 ? v : 1; }

/* Before START: the external receive amplifiers, with the factory trims for while one is bypassed */
static void s2_n3_lna_set(int freq_mhz) {
    const char *path = getenv("OFDM_AMT_BIN");
    if (!path || !path[0]) path = "/cali/sdr/nvram/amt.bin";
    uint8_t buf[AMT_TRIM_FILE_MIN];
    size_t got = 0;
    FILE *f = fopen(path, "rb");
    if (f) {
        got = fread(buf, 1, sizeof buf, f);
        fclose(f);
    }
    int8_t byp[4];
    const int known = amt_trim_parse_lna(f ? buf : NULL, got, freq_mhz, 1, byp);
    if (!known)
        for (int a = 0; a < 4; a++) byp[a] = -4;     /* one N3 had -3 to -6 */
    struct s2_usb_rsp r;
    const int ok = s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_N3_LNA, g_n3_lna == 1 ? 0u : g_n3_lna == 0 ? 1u : 2u,
                          amt_trim_pack(byp), 0u, &r, NULL, 0u) == 0 && r.status == 0u;
    fprintf(stderr, "s2_radio: receive amplifiers: lna = %d (%s)%s, bypass trims%s [%+d %+d %+d %+d] steps%s\n", g_n3_lna,
            g_n3_lna == 0 ? "as before, bypassed" : g_n3_lna == 2 ? "on, old switches" : "on, as DJI", ok ? "" : " NO ANSWER",
            known ? "" : " (not read, assumed)", byp[0], byp[1], byp[2], byp[3], g_n3_lna ? ", gain at most 39 dB" : "");
}

/* While the receiver runs: the pins as they are now, and how often the L1C changed an amplifier over */
static void s2_n3_lna_log(const char *when) {
    struct s2_usb_rsp amp, sw, r;
    if (s2_rpc(g_s2.fd, S2_USB_OP_READ32, 0x5200c814u, 0u, 0u, 0u, &amp, NULL, 0u) != 0 || amp.status != 0u ||
        s2_rpc(g_s2.fd, S2_USB_OP_READ32, 0x5200c818u, 0u, 0u, 0u, &sw, NULL, 0u) != 0 || sw.status != 0u ||
        s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_N3_LNA, 3u, 0u, 0u, &r, NULL, 0u) != 0 || r.status != 0u ||
        s2_rpc(g_s2.fd, S2_USB_OP_READ32, S2_AMT_LITE_MAILBOX_GLOBAL + 0xccu, 0u, 0u, 0u, &r, NULL, 0u) != 0 ||
        r.status != 0u) {
        fprintf(stderr, "s2_radio: receive amplifiers %s: unread\n", when);
        return;
    }
    fprintf(stderr, "s2_radio: receive amplifiers %s (lna = %d): 5200c814=%02x 5200c818=%02x, bypassed 0x%x, changed over A0 %u A1 %u A2 %u A3 %u\n",
            when, g_n3_lna, amp.v0, sw.v0, r.v0 & 0xfu, (r.v0 >> 8) & 63u, (r.v0 >> 14) & 63u, (r.v0 >> 20) & 63u, r.v0 >> 26);
}

/* The pin outputs, after START, which writes the amplifier enables (...814) and antenna switches (...818) */
static void s2_n3_pin_outputs(void) {
    struct s2_usb_rsp r;
    static const uint32_t out[] = { 0x5200c810u, 0x5200c814u, 0x5200c818u, 0x5200c81cu, 0x5200c820u, 0x5200c82cu,
                                    0x5200c834u, 0x5200c868u, 0x5200c86cu, 0x5200c870u };
    for (unsigned i = 0; i < sizeof out / sizeof out[0]; i++) {
        if (s2_rpc(g_s2.fd, S2_USB_OP_READ32, out[i], 0u, 0u, 0u, &r, NULL, 0u) != 0 || r.status != 0u) break;
        fprintf(stderr, "s2_radio: pin output (our firmware) %08x: %08x\n", out[i], r.v0);
    }
}

/* The routing of the front end's pins (fw/ant4u/hook/l1c/rfic.c), and what it was before the L1C first wrote it */
static void s2_n3_rf_pins(void) {
    struct s2_usb_rsp r;
    if (s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_N3_RF_PINS, g_n3_rf_pins ? 0u : 1u, 0u, 0u, &r, NULL, 0u) != 0 ||
        r.status != 0u ||
        s2_rpc(g_s2.fd, S2_USB_OP_READ32, S2_AMT_LITE_MAILBOX_GLOBAL + 0xccu, 0u, 0u, 0u, &r, NULL, 0u) != 0 ||
        r.status != 0u) {
        fprintf(stderr, "s2_radio: RF pin routing: no answer\n");
        return;
    }
    fprintf(stderr, "s2_radio: RF pin routing (0x400050d0..0x40005148): first was 0x%08x, now %s\n", r.v0,
            g_n3_rf_pins ? "all 0x00010060 (RF GPIO)" : "as found (rf_pins = 0)");
    /* all the routing words DJI's N3 code writes, to compare with view.c's reading under DJI's firmware */
    for (uint32_t at = 0x400050d0u; at <= 0x400051dcu; at += 16u) {
        uint32_t w[4] = { 0u, 0u, 0u, 0u };
        for (unsigned i = 0; i < 4u && at + 4u * i <= 0x400051dcu; i++) {
            if (s2_rpc(g_s2.fd, S2_USB_OP_READ32, at + 4u * i, 0u, 0u, 0u, &r, NULL, 0u) != 0 || r.status != 0u) {
                fprintf(stderr, "s2_radio: pin words: 0x%08x unread\n", at + 4u * i);
                return;
            }
            w[i] = r.v0;
        }
        fprintf(stderr, "s2_radio: pin words (our firmware) %08x: %08x %08x %08x %08x\n", at, w[0], w[1], w[2], w[3]);
    }
}
#endif

/* After START: the analog DC offset of the active antennas. Its result is only logged */
static void s2_ucal_after(uint32_t ant_mask) {
    if (env_off("OFDM_NO_DCOC")) return;
    struct s2_usb_rsp d;
    if (s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_U_AMT_CAL_DCOC, ant_mask, 0u, 0u, &d, NULL, 0u) == 0 && d.status == 0u) {
#if TG_TUNE_LAYOUT == 2
        /* our AP's reply does not carry these: valid mask and the residuals before and after are in the L1C mailbox */
        uint32_t *const word[3] = { &d.v1, &d.v2, &d.v3 };
        for (unsigned w = 0; w < 3u; w++) {
            struct s2_usb_rsp r;
            if (s2_rpc(g_s2.fd, S2_USB_OP_READ32, S2_AMT_LITE_MAILBOX_GLOBAL + 0xc0u + 4u * w, 0u, 0u, 0u,
                       &r, NULL, 0u) != 0 || r.status != 0u) return;
            *word[w] = r.v0;
        }
#endif
        fprintf(stderr, "s2_radio: AMT Lite analog DCOC (valid=0x%x) before=[%u,%u,%u,%u] after=[%u,%u,%u,%u]\n", d.v1,
                (d.v2 >> 0) & 0xffu, (d.v2 >> 8) & 0xffu, (d.v2 >> 16) & 0xffu, (d.v2 >> 24) & 0xffu,
                (d.v3 >> 0) & 0xffu, (d.v3 >> 8) & 0xffu, (d.v3 >> 16) & 0xffu, (d.v3 >> 24) & 0xffu);
    }
}

#if TG_TUNE_LAYOUT == 2
/* test.txt s2_dcdiag = 1: the N3's L1C measures the DC and what each register does to it; the result is only logged */
#define S2_AMT_LITE_N3_DC_DIAG 20                /* as fw/ant4u/hook/s2/s2_l1c_amt_lite.h, which explains the words */
#define S2_N3_DC_DIAG_BLOCK (4u + 3u * 4u * 4u)
#define S2_N3_DC_DIAG_WORDS (4u * S2_N3_DC_DIAG_BLOCK)
static void s2_n3_dc_diag(uint32_t ant_mask) {
    static uint32_t w[S2_N3_DC_DIAG_WORDS];
    struct s2_usb_rsp r;
    if (s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_N3_DC_DIAG, 0u, 0u, 0u, &r, NULL, 0u) != 0 || r.status != 0u) {
        fprintf(stderr, "s2_radio: DC diagnostic failed st=0x%08x\n", r.status);
        return;
    }
    for (unsigned i = 0u; i < S2_N3_DC_DIAG_WORDS; i++) {
        if (s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_N3_DC_DIAG, 1u, i, 0u, &r, NULL, 0u) != 0 || r.status != 0u) return;
        if (s2_rpc(g_s2.fd, S2_USB_OP_READ32, S2_AMT_LITE_MAILBOX_GLOBAL + 0xccu, 0u, 0u, 0u, &r, NULL, 0u) != 0 ||
            r.status != 0u) return;
        w[i] = r.v0;
    }
    for (unsigned blk = 0u; blk < 4u; blk++) {
        const uint32_t *p = w + blk * S2_N3_DC_DIAG_BLOCK;
        for (unsigned line = 0u; line < 1u + 3u * 4u; line++) {
            char what[24], v[160];
            if (!line) snprintf(what, sizeof what, "DC");
            else snprintf(what, sizeof what, "bank %u reg 0x%02x", 5u + (line - 1u) / 4u, 0x4eu + (line - 1u) % 4u);
            int o = 0;
            for (unsigned a = 0u; a < 4u; a++) {
                const uint32_t x = p[line * 4u + a];
                o += snprintf(v + o, sizeof v - (size_t)o, " L%u=%+.1f,%+.1f", a, (int16_t)(x & 0xffffu) / 16.0,
                              (int16_t)(x >> 16) / 16.0);
            }
            fprintf(stderr, "s2_radio: DC diag (ants 0x%x) %s gain, digital removal %s, %s%s:%s\n", ant_mask,
                    blk < 2u ? "tuned" : "36 dB", (blk & 1u) ? "off" : "on", what, line ? " moves" : "", v);
        }
    }
}
#endif

int s2_radio_tune(int freq_mhz, int band_narrow, int two_ant, int gain_db, int use_nco, int do_iqmc) {
    if (g_s2.fd < 0 || g_s2.streaming) return -1;
    struct s2_usb_rsp rsp;

    if (g_s2.amt_lite) {
        const uint32_t ant_mask = s2_ant_mask_from_mode(two_ant);
        const int n_ants = s2_ant_count_from_mode(two_ant);
        if (s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_QUERY, 0u, 0u, 0u, &rsp, NULL, 0u) != 0 ||
            rsp.status != 0u) {
            fprintf(stderr, "s2_radio: AMT Lite QUERY failed st=0x%08x\n", rsp.status);
            return -1;
        }
        if (rsp.v0 == S2_AMT_LITE_RUNNING) {
            (void)s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_STOP, 0u, 0u, 0u, &rsp, NULL, 0u);
        }
        if (g_s2_ucal) {
            if (s2_ucal_before(freq_mhz, rsp.v3 == 0xffffffffu) < 0) return -1;
        } else if (rsp.v3 == 0xffffffffu) {
            if (s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_SET_CALIBRATION, 0u, 16u, 0u, &rsp, NULL, 0u) != 0 ||
                rsp.status != 0u) {
                fprintf(stderr, "s2_radio: AMT Lite SET_CALIBRATION failed st=0x%08x\n", rsp.status);
                return -1;
            }
        }
        if (s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_CONFIGURE, (uint32_t)freq_mhz * 1000u,
#if TG_TUNE_LAYOUT == 2
                   (ant_mask & 0xffffu) | (((uint32_t)radio_s2_lo_khz() & 0x7fffu) << 16) | (band_narrow ? (1u << 31) : 0u),
#else
                   s2_amt_lite_cfg_arg_ex(ant_mask, radio_s2_lo_khz(), band_narrow),
#endif
                   (uint32_t)(int32_t)gain_db, &rsp, NULL, 0u) != 0 ||
            rsp.status != 0u) {
            fprintf(stderr, "s2_radio: AMT Lite CONFIGURE(%d MHz) failed st=0x%08x\n", freq_mhz, rsp.status);
            return -1;
        }
#if TG_TUNE_LAYOUT == 2
        s2_n3_rf_pins();                    /* before START: the front end's pins reach the amplifiers */
        s2_n3_adc_set();
        s2_n3_lna_set(freq_mhz);
#endif
        s2_ant_sides_set();
        if (s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_START, 0u, 0u, 0u, &rsp, NULL, 0u) != 0 ||
            rsp.status != 0u) {
            fprintf(stderr, "s2_radio: AMT Lite START failed st=0x%08x\n", rsp.status);
            return -1;
        }
#if TG_TUNE_LAYOUT == 2
        s2_n3_pin_outputs();
        s2_n3_adc_log();
        s2_n3_lna_log("at start");
#endif
        if (!use_nco) {
            (void)s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_SET_NCO, 0u, 0u, 0u, &rsp, NULL, 0u);
        }
        const uint32_t tuned_lo_khz   = rsp.v1;
        const uint32_t tuned_nco_step = rsp.v2;
        usleep(5000);
        s2_ant_sides_log();
#if TG_TUNE_LAYOUT == 2
        if (getenv("OFDM_DC_DIAG")) s2_n3_dc_diag(ant_mask);
#endif
        /* Only calibrate pre-ADC analog RFIC DCOC when RXDFE d[29] == 0 (e4f47d2 DC-hole mode). */
        if (g_s2_ucal && tuned_nco_step == 0u) s2_ucal_after(ant_mask);
        fprintf(stderr, "s2_radio: AMT Lite tuned %d MHz (lo=%u kHz, nco_step=0x%08x, %s MS/s, %d-ant mask=0x%x, gain=%d dB, nco=%d)\n",
                freq_mhz, tuned_lo_khz, tuned_nco_step, band_narrow ? "17.0" : "27.0", n_ants, ant_mask, gain_db, use_nco);
        return 0;
    }

    const double base_mhz = 5470.0 + (double)radio_s2_lo_khz() / 1000.0;
    int nf_i = (int)llround((double)freq_mhz - base_mhz) + 0x08ec;
    if (nf_i < 0x08ec || nf_i > 0x0adf) {
        fprintf(stderr, "s2_radio: freq %d MHz out of Band 4 range\n", freq_mhz);
        return -1;
    }
    const uint32_t nf = (uint32_t)nf_i;
    const double actual_mhz = base_mhz + (double)(nf - 0x08ecu);
    const double nco_hz = use_nco ? ((actual_mhz - (double)freq_mhz) * 1e6) : 0.0;
    const uint32_t nco_step = (use_nco && fabs(nco_hz) > 10.0)
                            ? (uint32_t)(int64_t)llround((nco_hz / 247000000.0) * 4294967296.0)
                            : 0u;
    const uint32_t fs_hz = band_narrow ? 17000000u : 27000000u;
    const uint32_t filt_flags = two_ant ? 7u : 3u; /* ChFIR bypass + HW DCOC [+ BW5_2ANT] */

    /* IQMC mode: 2 = neutral words (valid=0, default — avoids AUTO_IQMC degrading EVM by ~10-12 dB!),
     * 1 = run legacy AUTO_IQMC on live samples, 0 = leave L1C calibration untouched. */
    int iqmc_mode = g_s2_opts.iqmc_mode;
    if (getenv("OFDM_IQMC")) iqmc_mode = atoi(getenv("OFDM_IQMC"));
    const int iqmc_neutral = do_iqmc && (iqmc_mode == 1 || iqmc_mode == 2);
    const int iqmc_auto    = do_iqmc && (iqmc_mode == 1);

    (void)s2_rpc(g_s2.fd, S2_USB_OP_RXDFE_NCO_WRITE, 0u, 0u, 0u, 0u, &rsp, NULL, 0u);
    if (iqmc_neutral) {
        (void)s2_rpc(g_s2.fd, S2_USB_OP_SET_IQMC, 0u, 0x08000000u, 0x000401ffu, 0u, &rsp, NULL, 0u);
    }
    if (s2_rpc(g_s2.fd, S2_USB_OP_RXDFE_RESAMP_WRITE, fs_hz, 0u, 0u, 0u, &rsp, NULL, 0u) != 0 || rsp.status != 0u) {
        fprintf(stderr, "s2_radio: RXDFE_RESAMP_WRITE(%u) failed st=0x%08x\n", fs_hz, rsp.status);
        return -1;
    }
    if (s2_rpc(g_s2.fd, S2_USB_OP_SET_RX_FILTER, 0x00014000u, filt_flags, 0u, 0u, &rsp, NULL, 0u) != 0 || rsp.status != 0u) {
        fprintf(stderr, "s2_radio: SET_RX_FILTER failed st=0x%08x\n", rsp.status);
        return -1;
    }
    if (s2_rpc(g_s2.fd, S2_USB_OP_AMT_TUNE, nf, 0x0c05u, 0x0cu, (uint32_t)gain_db, &rsp, NULL, 0u) != 0 || rsp.status != 0u) {
        fprintf(stderr, "s2_radio: AMT_TUNE(%d MHz, nf=0x%x) failed st=0x%08x\n", freq_mhz, nf, rsp.status);
        return -1;
    }
    if (iqmc_auto) {
        if (s2_rpc(g_s2.fd, S2_USB_OP_AUTO_IQMC, 0x0cu, 16384u, 0u, 0u, &rsp, NULL, 0u) == 0 && rsp.status == 0u) {
            fprintf(stderr, "s2_radio: HW AUTO_IQMC ok A2(w5=%+d w6=0x%04x) A3(w5=%+d w6=0x%04x)\n",
                    (int)(int16_t)(rsp.v0 & 0xffffu), (unsigned)(rsp.v0 >> 16),
                    (int)(int16_t)(rsp.v1 & 0xffffu), (unsigned)(rsp.v1 >> 16));
        }
    } else {
        fprintf(stderr, "s2_radio: IQMC %s (--iqmc %d)\n",
                iqmc_neutral ? "neutral/bypass (valid=0)" : "left as L1C has it", iqmc_mode);
    }
    if (nco_step != 0u) {
        (void)s2_rpc(g_s2.fd, S2_USB_OP_RXDFE_NCO_WRITE, nco_step, 1u, 0u, 0u, &rsp, NULL, 0u);
    }
    usleep(5000); /* let L1C latch live IQMC + atomic NCO */
    fprintf(stderr, "s2_radio: tuned %d MHz (LO=%.3f MHz, NCO=%+.0f Hz, fs=%.1f MS/s, %d-ant, gain=%d dB)\n",
            freq_mhz, actual_mhz, nco_hz, (double)fs_hz / 1e6, two_ant ? 2 : 1, gain_db);
    return 0;
}

static void send_midstream_stop(int fd) {
    struct s2_usb_cmd cmd = {
        .magic = S2_USB_PROTO_MAGIC,
        .op    = S2_USB_OP_DSP_HALT,
    };
    (void)bulk_xfer(fd, S2_USB_EP_OUT, &cmd, sizeof cmd, 250u);
}

int s2_radio_gain(int gain_db, int two_ant) {
    if (g_s2.fd < 0) return -1;
    uint32_t ant_mask = s2_ant_mask_from_mode(two_ant);
    if (g_s2.streaming) {
        struct s2_usb_cmd cmd = {
            .magic = S2_USB_PROTO_MAGIC,
            .op    = S2_USB_OP_SET_GAIN,
            .a0    = ant_mask,
            .a1    = (uint32_t)(int32_t)gain_db,
            .a2    = 0u, /* hardware one-shot 0x000100ac latch */
            .a3    = 0u,
        };
        return bulk_xfer(g_s2.fd, S2_USB_EP_OUT, &cmd, sizeof cmd, 250u) == (int)sizeof cmd ? 0 : -1;
    }
    struct s2_usb_rsp rsp;
    return (s2_rpc(g_s2.fd, S2_USB_OP_SET_GAIN, ant_mask, (uint32_t)(int32_t)gain_db, 0u, 0u, &rsp, NULL, 0u) == 0 &&
            rsp.status == 0u) ? 0 : -1;
}

int s2_radio_reacq(void) {
    if (g_s2.fd < 0 || !g_s2.streaming) return -1;
    struct s2_usb_cmd cmd = {
        .magic = S2_USB_PROTO_MAGIC,
        .op    = S2_USB_OP_REACQ,
    };
    return bulk_xfer(g_s2.fd, S2_USB_EP_OUT, &cmd, sizeof cmd, 250u) == (int)sizeof cmd ? 0 : -1;
}

static void *s2_reader_fn(void *arg) {
    (void)arg;
    const struct sched_param sp = { .sched_priority = 10 };
    (void)pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);

    const uint32_t csz = g_s2.chunk_sz ? g_s2.chunk_sz : (uint32_t)S2_DEMOD_CHUNK_SZ;
    uint8_t *urb_mem = (uint8_t *)malloc((size_t)S2_NURBS * S2_DEMOD_CHUNK_DBT_SZ);
    if (!urb_mem) {
        pthread_mutex_lock(&g_s2.mu);
        g_s2.st.failed = 1;
        pthread_cond_broadcast(&g_s2.cv);
        pthread_mutex_unlock(&g_s2.mu);
        return NULL;
    }

    struct usbdevfs_urb urbs[S2_NURBS];
    int active[S2_NURBS];
    memset(active, 0, sizeof active);
    int inflight = 0, fail = 0, stop_sent = 0;
    uint64_t stop_deadline = 0u, last_rx = now_us();

    for (int i = 0; i < S2_NURBS; i++) {
        memset(&urbs[i], 0, sizeof urbs[i]);
        urbs[i].type          = USBDEVFS_URB_TYPE_BULK;
        urbs[i].endpoint      = S2_USB_EP_IN;
        urbs[i].buffer        = urb_mem + (size_t)i * S2_DEMOD_CHUNK_DBT_SZ;
        urbs[i].buffer_length = (int)csz;
        urbs[i].usercontext   = (void *)(uintptr_t)i;
        if (ioctl(g_s2.fd, USBDEVFS_SUBMITURB, &urbs[i]) != 0) { fail = 1; break; }
        active[i] = 1;
        inflight++;
    }

    while (!fail && inflight > 0) {
        if (!stop_sent && g_s2.stop_req) {
            send_midstream_stop(g_s2.fd);
            stop_sent = 1;
            stop_deadline = now_us() + 150000u;
        }
        int poll_ms = 50;
        if (stop_sent) {
            uint64_t now = now_us();
            if (now >= stop_deadline) break;
            poll_ms = (int)((stop_deadline - now) / 1000u) + 1;
        } else if (now_us() > last_rx + 3000000u) {
            fprintf(stderr, "s2_radio: stream timeout\n");
            fail = 1;
            break;
        }

        struct pollfd pfd = { .fd = g_s2.fd, .events = POLLOUT };
        int prc = poll(&pfd, 1, poll_ms);
        if (prc < 0) { if (errno == EINTR) continue; fail = 1; break; }
        if (prc == 0) continue;

        struct usbdevfs_urb *reaped = NULL;
        if (ioctl(g_s2.fd, USBDEVFS_REAPURBNDELAY, &reaped) != 0) {
            if (errno == EAGAIN) continue;
            fail = 1;
            break;
        }
        int idx = (int)(uintptr_t)reaped->usercontext;
        if (idx >= 0 && idx < S2_NURBS) active[idx] = 0;
        inflight--;

        if (reaped->status != 0) {
            if (stop_sent) continue;
            fprintf(stderr, "s2_radio: URB error %d\n", reaped->status);
            fail = 1;
            break;
        }
        last_rx = now_us();

        if ((uint32_t)reaped->actual_length == csz) {
            pthread_mutex_lock(&g_s2.mu);
            uint32_t used = g_s2.head - g_s2.tail;
            if (used < S2_RING_SLOTS) {
                uint32_t slot = g_s2.head & (S2_RING_SLOTS - 1u);
                memcpy(g_s2.ring + (size_t)slot * S2_DEMOD_CHUNK_DBT_SZ, reaped->buffer, csz);
                g_s2.came[slot] = last_rx;
                __atomic_store_n(&g_s2.head, g_s2.head + 1u, __ATOMIC_RELEASE);
                g_s2.st.chunks++;
                g_s2.st.syms += g_s2.chunk_syms ? g_s2.chunk_syms : S2_DEMOD_CHUNK_SYMS;
                pthread_cond_signal(&g_s2.cv);
            } else {
                g_s2.st.ring_drops++;
            }
            pthread_mutex_unlock(&g_s2.mu);
        }

        if (!stop_sent && !g_s2.stop_req) {
            reaped->buffer_length = (int)csz;
            reaped->actual_length = 0;
            reaped->status = 0;
            if (ioctl(g_s2.fd, USBDEVFS_SUBMITURB, reaped) != 0) { fail = 1; break; }
            if (idx >= 0 && idx < S2_NURBS) active[idx] = 1;
            inflight++;
        }
    }

    for (int i = 0; i < S2_NURBS; i++) {
        if (active[i]) (void)ioctl(g_s2.fd, USBDEVFS_DISCARDURB, &urbs[i]);
    }
    uint64_t disc_dl = now_us() + 120000u;
    while (inflight > 0 && now_us() < disc_dl) {
        struct usbdevfs_urb *reaped = NULL;
        if (ioctl(g_s2.fd, USBDEVFS_REAPURBNDELAY, &reaped) == 0) inflight--;
        else usleep(1000);
    }

    free(urb_mem);
    pthread_mutex_lock(&g_s2.mu);
    if (fail) g_s2.st.failed = 1;
    pthread_cond_broadcast(&g_s2.cv);
    pthread_mutex_unlock(&g_s2.mu);
    return NULL;
}

int s2_radio_start(int two_ant, int auto_fe) {
    if (g_s2.fd < 0 || g_s2.streaming) return -1;
    const uint32_t ant_mask = s2_ant_mask_from_mode(two_ant);
    const int n_ants = s2_ant_count_from_mode(two_ant);
    const uint32_t track = (g_s2_opts.track >= 0)
                         ? ((uint32_t)g_s2_opts.track & S2_DEMOD_TRACK_MASK)
                         : ((n_ants > 2) ? (3u | S2_DEMOD_TRACK_XSIGN | S2_DEMOD_TRACK_RECOVER)
                          : (n_ants == 2) ? (1u | S2_DEMOD_TRACK_XSIGN | S2_DEMOD_TRACK_RECOVER)
                                          : (2u | S2_DEMOD_TRACK_RECOVER));
    const int dc_hole = abs(radio_s2_lo_khz()) < 250 ? 1 : 0;   /* the receiver's DC still in the hole */
    const int do_hold = (g_s2_opts.gain_hold_db != S2_GAIN_HOLD_OFF) ? 1 : 0;
    const int fast_chunk  = g_s2_chunk_mode >= 1 && !env_off("OFDM_NO_FAST_CHUNK");
    const int ultra_chunk = fast_chunk && g_s2_chunk_mode >= 2 && !env_off("OFDM_NO_ULTRA_CHUNK");
    uint32_t a0 = ant_mask
                | S2_FFT_FLAG_SHL3
                | (auto_fe ? S2_FFT_FLAG_AUTO_FE : 0u)
                | (track << S2_DEMOD_TRACK_SHIFT)
                | (ultra_chunk          ? S2_DEMOD_ULTRA_CHUNK : 0u)
                | (fast_chunk           ? S2_DEMOD_FAST_CHUNK  : 0u)
                | (g_s2_opts.slip       ? S2_DEMOD_SLIP       : 0u)
                | (g_s2_opts.level      ? S2_DEMOD_LEVEL      : 0u)
                | (g_s2_opts.catchup    ? S2_DEMOD_CATCHUP    : 0u)
                | (g_s2_opts.keep_shift ? S2_DEMOD_KEEP_SHIFT : 0u)
                | (g_s2_opts.skip_ahead ? S2_DEMOD_SKIP_AHEAD : 0u)
                | (g_s2_opts.agc_peaks  ? S2_DEMOD_AGC_PEAKS  : 0u)
                | (g_s2_opts.no_relock  ? S2_DEMOD_NO_RELOCK  : 0u)
                | (do_hold              ? S2_DEMOD_GAIN_HOLD  : 0u)
                | (dc_hole              ? S2_DEMOD_DC_HOLE    : 0u);
    uint32_t a3 = (24u << 16) | 1056u;
    if (do_hold) {
        a3 |= ((uint32_t)(uint8_t)(int8_t)g_s2_opts.gain_hold_db) << S2_DEMOD_HOLD_SHIFT;
#if TG_TUNE_LAYOUT == 2
    } else {
        int top = g_s2_opts.agc_max_db > 0 && g_s2_opts.agc_max_db < 45 ? g_s2_opts.agc_max_db : 0;
        /* With the amplifiers on the noise alone is strong. From 40 dB up the AP takes that for an overload
         * (S2_AGC_OVER_DB) and cuts the gain by 12 dB; the amplifiers give far more than these 6 dB */
        if (g_n3_lna != 0 && (top == 0 || top > 39)) top = 39;
        /* the same bits without S2_DEMOD_GAIN_HOLD: the AGC's top (fw/ant4/ images; the others never read them then) */
        if (top) a3 |= ((uint32_t)(uint8_t)(int8_t)top) << S2_DEMOD_HOLD_SHIFT;
    }
#else
    } else if (g_s2_opts.agc_max_db > 0 && g_s2_opts.agc_max_db < 45) {
        /* the same bits without S2_DEMOD_GAIN_HOLD: the AGC's top (fw/ant4/ images; the others never read them then) */
        a3 |= ((uint32_t)(uint8_t)(int8_t)g_s2_opts.agc_max_db) << S2_DEMOD_HOLD_SHIFT;
    }
#endif
    struct s2_usb_rsp rsp;
    if (s2_rpc(g_s2.fd, S2_USB_OP_DEMOD_STREAM, a0, 1u, 0xfffffffeu, a3, &rsp, NULL, 0u) != 0 ||
        rsp.status != 0u) {
        fprintf(stderr, "s2_radio: DEMOD_STREAM start failed st=0x%08x\n", rsp.status);
        return -1;
    }
    /* v1 = the AP's chunk: 4, 8 or 32 x 480 B (or 480 + 112 B with doubt images); legacy APs ignore micro-chunk bits */
    if (rsp.v1 == (uint32_t)S2_DEMOD_ULTRA_SZ) {
        g_s2.chunk_sz = (uint32_t)S2_DEMOD_ULTRA_SZ; g_s2.chunk_syms = S2_DEMOD_ULTRA_SYMS; g_s2.has_doubts = 0;
    } else if (rsp.v1 == (uint32_t)S2_DEMOD_ULTRA_DBT_SZ) {
        g_s2.chunk_sz = (uint32_t)S2_DEMOD_ULTRA_DBT_SZ; g_s2.chunk_syms = S2_DEMOD_ULTRA_SYMS; g_s2.has_doubts = 1;
    } else if (rsp.v1 == (uint32_t)S2_DEMOD_FAST_SZ) {
        g_s2.chunk_sz = (uint32_t)S2_DEMOD_FAST_SZ; g_s2.chunk_syms = S2_DEMOD_FAST_SYMS; g_s2.has_doubts = 0;
    } else if (rsp.v1 == (uint32_t)S2_DEMOD_FAST_DBT_SZ) {
        g_s2.chunk_sz = (uint32_t)S2_DEMOD_FAST_DBT_SZ; g_s2.chunk_syms = S2_DEMOD_FAST_SYMS; g_s2.has_doubts = 1;
    } else if (rsp.v1 == (uint32_t)S2_DEMOD_CHUNK_DBT_SZ) {
        g_s2.chunk_sz = (uint32_t)S2_DEMOD_CHUNK_DBT_SZ; g_s2.chunk_syms = S2_DEMOD_CHUNK_SYMS; g_s2.has_doubts = 1;
    } else {
        g_s2.chunk_sz = (uint32_t)S2_DEMOD_CHUNK_SZ; g_s2.chunk_syms = S2_DEMOD_CHUNK_SYMS; g_s2.has_doubts = 0;
        if (rsp.v1 != (uint32_t)S2_DEMOD_CHUNK_SZ)
            fprintf(stderr, "s2_radio: DEMOD_STREAM chunk of %u B, reading %u\n", rsp.v1, g_s2.chunk_sz);
    }
    if (g_s2.has_doubts)
        fprintf(stderr, "s2_radio: DEMOD_STREAM with the slicer's doubts (%u B, %u-sym chunks)\n", g_s2.chunk_sz, g_s2.chunk_syms);
    fprintf(stderr,
            "s2_radio: DEMOD_STREAM started (%d-ant%s %u-sym/%uB track=%u slip=%d level=%d catchup=%d keep_shift=%d "
            "skip_ahead=%d agc_peaks=%d dc_hole=%d%s)\n",
            n_ants, !g_s2_bits16 ? "" : (rsp.v2 & (1u << 2)) ? " 16-bit" : " 8-bit",     /* ant4w: S2_DEMOD_RSP2_DOOR2 */
            g_s2.chunk_syms, g_s2.chunk_sz, (rsp.v3 >> 27) & 0x1fu,
            (rsp.v3 & S2_DEMOD_RSP_SLIP) ? 1 : 0,
            (rsp.v3 & S2_DEMOD_RSP_LEVEL) ? 1 : 0,
            (rsp.v3 & S2_DEMOD_RSP_CATCHUP) ? 1 : 0,
            (rsp.v3 & S2_DEMOD_RSP_KEEP_SHIFT) ? 1 : 0,
            (rsp.v2 & S2_DEMOD_RSP2_SKIP_AHEAD) ? 1 : 0,
            g_s2_opts.agc_peaks ? 1 : 0,
            (rsp.v2 & S2_DEMOD_RSP2_DC_HOLE) ? 1 : 0,
            (rsp.v3 & S2_DEMOD_RSP_GAIN_HOLD) ? " gain_hold=1" : "");

    pthread_mutex_lock(&g_s2.mu);
    g_s2.head = g_s2.tail = 0u;
    g_s2.stop_req = 0;
    g_s2.st.failed = 0;
    g_s2.st.chunks = 0u;
    g_s2.st.syms = 0u;
    g_s2.st.ring_drops = 0u;
    g_s2.streaming = 1;
    pthread_mutex_unlock(&g_s2.mu);

    if (pthread_create(&g_s2.th, NULL, s2_reader_fn, NULL) != 0) {
        g_s2.streaming = 0;
        send_midstream_stop(g_s2.fd);
        return -1;
    }
    g_s2.thread_started = 1;
    return 0;
}

const struct s2_ofdm_sym_pkt *s2_radio_next(int timeout_ms, size_t *out_count) {
    pthread_mutex_lock(&g_s2.mu);
    if (g_s2.tail == g_s2.head && g_s2.streaming && !g_s2.st.failed) {
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_sec  += timeout_ms / 1000;
        ts.tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
        if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
        pthread_cond_timedwait(&g_s2.cv, &g_s2.mu, &ts);
    }
    if (g_s2.tail == g_s2.head) {
        pthread_mutex_unlock(&g_s2.mu);
        if (out_count) *out_count = 0u;
        return NULL;
    }
    uint32_t slot = g_s2.tail & (S2_RING_SLOTS - 1u);
    const struct s2_ofdm_sym_pkt *p =
        (const struct s2_ofdm_sym_pkt *)(g_s2.ring + (size_t)slot * S2_DEMOD_CHUNK_DBT_SZ);
    pthread_mutex_unlock(&g_s2.mu);
    if (out_count) *out_count = g_s2.chunk_syms ? g_s2.chunk_syms : S2_DEMOD_CHUNK_SYMS;
    return p;
}

uint64_t s2_radio_came(void) { return g_s2.came[g_s2.tail & (S2_RING_SLOTS - 1u)]; }

uint32_t s2_radio_depth(void) {
    return __atomic_load_n(&g_s2.head, __ATOMIC_ACQUIRE) - __atomic_load_n(&g_s2.tail, __ATOMIC_RELAXED);
}

const uint8_t *s2_radio_doubts(void) {
    if (!g_s2.has_doubts || !g_s2.ring) return NULL;
    const size_t pkt_bytes = (size_t)(g_s2.chunk_syms ? g_s2.chunk_syms : S2_DEMOD_CHUNK_SYMS) * sizeof(struct s2_ofdm_sym_pkt);
    return g_s2.ring + (size_t)(g_s2.tail & (S2_RING_SLOTS - 1u)) * S2_DEMOD_CHUNK_DBT_SZ + pkt_bytes;
}

void s2_radio_done(void) {
    pthread_mutex_lock(&g_s2.mu);
    if (g_s2.tail != g_s2.head) __atomic_store_n(&g_s2.tail, g_s2.tail + 1u, __ATOMIC_RELEASE);
    pthread_mutex_unlock(&g_s2.mu);
}

void s2_radio_stats(s2_radio_stats_t *out) {
    if (!out) return;
    pthread_mutex_lock(&g_s2.mu);
    *out = g_s2.st;
    pthread_mutex_unlock(&g_s2.mu);
}

int s2_radio_telem(struct s2_ofdm_telem *out) {
    if (!out || g_s2.fd < 0) return -1;
    if (!g_s2.streaming) {
        struct s2_usb_rsp rsp;
        struct s2_ofdm_telem tm = { 0 };      /* the 2-antenna firmware fills the first 80 bytes */
        if (s2_rpc(g_s2.fd, S2_USB_OP_TELEM, 0u, 0u, 0u, 0u, &rsp, &tm, sizeof tm) == 0 &&
            rsp.status == 0u && tm.magic == S2_OFDM_TELEM_MAGIC) {
            g_s2.telem = tm;
            g_s2.have_telem = 1;
        }
    }
    if (!g_s2.have_telem) return -1;
    *out = g_s2.telem;
    return 0;
}

int s2_radio_csi_snap(struct s2_csi_snap *out) {
    if (!out || g_s2.fd < 0 || g_s2.streaming) return -1;
    struct s2_usb_rsp rsp;
    for (int tries = 0; tries < 3; tries++) {
        struct s2_csi_snap tmp;
        if (s2_rpc(g_s2.fd, S2_USB_OP_MEM_READ, S2_CSI_SNAP_GLOBAL,
                   (uint32_t)sizeof tmp, 0u, 0u, &rsp, &tmp, sizeof tmp) != 0 || rsp.status != 0u) {
            return -1;
        }
        if (tmp.magic == S2_CSI_SNAP_MAGIC && tmp.gen_start != 0u && tmp.gen_start == tmp.gen_end) {
            *out = tmp;
            return 0;
        }
    }
    return -1;
}

void s2_radio_stop(void) {
    if (!g_s2.streaming) return;
    g_s2.stop_req = 1;
    if (g_s2.thread_started) {
        pthread_join(g_s2.th, NULL);
        g_s2.thread_started = 0;
    }
    g_s2.streaming = 0;

    if (g_s2.fd >= 0) {
        struct s2_usb_rsp rsp;
        if (s2_rpc(g_s2.fd, S2_USB_OP_DEMOD_STREAM, 0u, 0u, 0u, 0u, &rsp, NULL, 0u) == 0) {
            pthread_mutex_lock(&g_s2.mu);
            g_s2.st.ap_avg_proc_us = rsp.v1;
            g_s2.st.ap_overruns    = rsp.v2 >> 16;
            g_s2.st.ap_max_proc_us = rsp.v2 & 0xffffu;
            g_s2.st.ap_avg_ap_us   = rsp.v3 >> 16;
            g_s2.st.ap_avg_dsp_us  = rsp.v3 & 0xffffu;
            pthread_mutex_unlock(&g_s2.mu);
        }
        struct s2_ofdm_telem tm = { 0 };      /* the 2-antenna firmware fills the first 80 bytes */
        if (s2_rpc(g_s2.fd, S2_USB_OP_TELEM, 0u, 0u, 0u, 0u, &rsp, &tm, sizeof tm) == 0 &&
            rsp.status == 0u && tm.magic == S2_OFDM_TELEM_MAGIC) {
            g_s2.telem = tm;
            g_s2.have_telem = 1;
        }
#if TG_TUNE_LAYOUT == 2
        if (g_s2.amt_lite) s2_n3_lna_log("at the end");
#endif
    }
}

void s2_radio_close(void) {
    if (g_s2.fd < 0) return;
    s2_radio_stop();
    struct s2_usb_rsp rsp;
    if (g_s2.amt_lite) {
        (void)s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_STOP, 0u, 0u, 0u, &rsp, NULL, 0u);
    } else {
        (void)s2_rpc(g_s2.fd, S2_USB_OP_RXDFE_NCO_WRITE, 0u, 0u, 0u, 0u, &rsp, NULL, 0u);
        (void)s2_rpc(g_s2.fd, S2_USB_OP_RXDFE_RESAMP_WRITE, 0u, 0u, 0u, 0u, &rsp, NULL, 0u);
        (void)s2_rpc(g_s2.fd, S2_USB_OP_SET_RX_FILTER, 0u, 0u, 0u, 0u, &rsp, NULL, 0u);
        (void)s2_rpc(g_s2.fd, S2_USB_OP_AMT_MODE, 0u, 0u, 0u, 0u, &rsp, NULL, 0u);
    }
    (void)s2_rpc(g_s2.fd, S2_USB_OP_DSP_HALT, 0u, 0u, 0u, 0u, &rsp, NULL, 0u);
    (void)ioctl(g_s2.fd, USBDEVFS_RELEASEINTERFACE, &g_s2.iface);
    close(g_s2.fd);
    g_s2.fd = -1;
    free(g_s2.ring);
    g_s2.ring = NULL;
    pthread_mutex_destroy(&g_s2.mu);
    pthread_cond_destroy(&g_s2.cv);
}

void s2_radio_drop(void) {
    if (g_s2.fd < 0) return;
    if (g_s2.thread_started) {
        g_s2.stop_req = 1;
        pthread_join(g_s2.th, NULL);
        g_s2.thread_started = 0;
    }
    g_s2.streaming = 0;
    (void)ioctl(g_s2.fd, USBDEVFS_RELEASEINTERFACE, &g_s2.iface);
    close(g_s2.fd);
    g_s2.fd = -1;
    free(g_s2.ring);
    g_s2.ring = NULL;
    pthread_mutex_destroy(&g_s2.mu);
    pthread_cond_destroy(&g_s2.cv);
}

static uint32_t s2_read32(int fd, uint32_t addr) {
    struct s2_usb_rsp rsp;
    memset(&rsp, 0, sizeof rsp);
    if (s2_rpc(fd, S2_USB_OP_READ32, addr, 0u, 0u, 0u, &rsp, NULL, 0u) == 0 && rsp.status == 0u) {
        return rsp.v0;
    }
    return 0u;
}

int s2_radio_demod_batch(const s2_demod_batch_cfg_t *cfg) {
    if (!cfg || !cfg->iq_path || !cfg->out_path || !cfg->boot_path || !cfg->rpc_path) return -1;
    const int is_stdout = (strcmp(cfg->out_path, "-") == 0);
    FILE *logf = is_stdout ? stderr : stdout;
    const int ants = (cfg->ants == 4) ? 4 : ((cfg->ants == 1) ? 1 : 2);
    const int fmt_4x8b = (ants == 4) ? 1 : 0;
    const double fs = 27.0e6;
    uint32_t max_syms = cfg->max_syms;
    if (cfg->dur_sec > 0.0 && max_syms == 0u) {
        max_syms = (uint32_t)llround(cfg->dur_sec * (fs / 1056.0));
        max_syms = ((max_syms + 15u) / 16u) * 16u;
    }

    FILE *fi = fopen(cfg->iq_path, "rb");
    if (!fi) { fprintf(stderr, "[demod-batch] cannot open %s: %s\n", cfg->iq_path, strerror(errno)); return -1; }
    fseek(fi, 0, SEEK_END);
    long fsz = ftell(fi);
    fseek(fi, 0, SEEK_SET);
    size_t n_samps = (fsz > 0) ? ((size_t)fsz / 8u) : 0u;
    if (cfg->loop_sec > 0.0) {
        size_t lim = (size_t)llround(cfg->loop_sec * fs);
        if (lim > 65536u && lim < n_samps) n_samps = lim;
    }
    if (n_samps < 16384u) {
        fprintf(stderr, "[demod-batch] IQ file too short (%zu samples)\n", n_samps);
        fclose(fi);
        return -1;
    }

    size_t ncal = (n_samps < 32768u) ? n_samps : 32768u;
    int16_t *cal_raw = (int16_t *)malloc(ncal * 8u);
    if (!cal_raw || fread(cal_raw, 8u, ncal, fi) != ncal) {
        fprintf(stderr, "[demod-batch] failed reading calibration header from %s\n", cfg->iq_path);
        free(cal_raw);
        fclose(fi);
        return -1;
    }

    double mi[4] = { 0, 0, 0, 0 }, mq[4] = { 0, 0, 0, 0 }, ciq[4] = { 0, 0, 0, 0 }, gq[4] = { 1, 1, 1, 1 };
    const int n_cal_ants = fmt_4x8b ? 4 : 2;
    const int8_t *cal_s8 = (const int8_t *)cal_raw;
    for (int a = 0; a < n_cal_ants; a++) {
        for (size_t i = 0; i < ncal; i++) {
            mi[a] += fmt_4x8b ? (double)cal_s8[8u * i + 2u * a]      : (double)cal_raw[4u * i + 2u * a];
            mq[a] += fmt_4x8b ? (double)cal_s8[8u * i + 2u * a + 1u] : (double)cal_raw[4u * i + 2u * a + 1u];
        }
        mi[a] /= (double)ncal;
        mq[a] /= (double)ncal;
        double vi = 0.0, vq = 0.0, cov = 0.0;
        for (size_t i = 0; i < ncal; i++) {
            double di = (fmt_4x8b ? (double)cal_s8[8u * i + 2u * a]      : (double)cal_raw[4u * i + 2u * a]) - mi[a];
            double dq = (fmt_4x8b ? (double)cal_s8[8u * i + 2u * a + 1u] : (double)cal_raw[4u * i + 2u * a + 1u]) - mq[a];
            vi += di * di;
            vq += dq * dq;
            cov += di * dq;
        }
        if (fmt_4x8b) {
            ciq[a] = 0.0;
            gq[a]  = 1.0;
        } else {
            ciq[a] = cov / (vi + 1e-12);
            double rho = cov / sqrt(vi * vq + 1e-12);
            gq[a] = sqrt(vi / (vq * (1.0 - rho * rho) + 1e-12));
        }
    }

    const double w0 = -2.0 * 3.14159265358979323846 * cfg->offset_hz / fs;
    const int acq_a = fmt_4x8b ? 0 : 1;
    size_t np12 = (ncal < 12u * 1056u) ? ncal : (12u * 1056u);
    double *p_re = (double *)malloc(np12 * sizeof(double));
    double *p_im = (double *)malloc(np12 * sizeof(double));
    if (!p_re || !p_im) {
        free(p_re); free(p_im); free(cal_raw); fclose(fi);
        return -1;
    }
    for (size_t i = 0; i < np12; i++) {
        double di = (fmt_4x8b ? (double)cal_s8[8u * i + 2u * acq_a]      : (double)cal_raw[4u * i + 2u * acq_a]) - mi[acq_a];
        double dq = ((fmt_4x8b ? (double)cal_s8[8u * i + 2u * acq_a + 1u] : (double)cal_raw[4u * i + 2u * acq_a + 1u]) - mq[acq_a] - ciq[acq_a] * di) * gq[acq_a];
        double ang = w0 * (double)i;
        double cs = cos(ang), sn = sin(ang);
        p_re[i] = di * cs - dq * sn;
        p_im[i] = di * sn + dq * cs;
    }
    double best_m2 = -1.0, best_r = 0.0, best_i = 0.0;
    int best_off = 0;
    for (int off = 0; off < 1056; off += 2) {
        double ar = 0.0, ai = 0.0;
        for (int sym = 0; sym < 8; sym++) {
            int b = sym * 1056 + off;
            for (int k = 0; k < 32; k++) {
                ar += p_re[b + k] * p_re[b + k + 1024] + p_im[b + k] * p_im[b + k + 1024];
                ai += p_re[b + k] * p_im[b + k + 1024] - p_im[b + k] * p_re[b + k + 1024];
            }
        }
        double m2 = ar * ar + ai * ai;
        if (m2 > best_m2) { best_m2 = m2; best_r = ar; best_i = ai; best_off = off; }
    }
    free(p_re); free(p_im); free(cal_raw);

    const double cfo_est = atan2(best_i, best_r) * fs / (2.0 * 3.14159265358979323846 * 1024.0);
    const double base_nco = -cfg->offset_hz - cfo_est;
    fprintf(logf, "[demod-batch] %s (%zu samps, %d-ant): best_off=%d cfo_est=%+.1f Hz base_nco=%+.1f Hz "
                  "live_fe=%d inj_cfo=%+.1f Hz drift=%+.1f Hz/s cp_off=%+d dur=%.2fs\n",
            cfg->iq_path, n_samps, ants, best_off, cfo_est, base_nco, cfg->live_fe,
            cfg->inj_cfo_hz, cfg->drift_hz_s, cfg->cp_off,
            (max_syms > 0u) ? ((double)max_syms * 1056.0 / fs) : ((double)n_samps / fs));
    fflush(logf);

    if (s2_radio_open(cfg->boot_path, cfg->rpc_path) != 0) {
        fclose(fi);
        return -1;
    }
    const int fd = g_s2.fd;

    FILE *fo = is_stdout ? stdout : fopen(cfg->out_path, "wb");
    if (!fo) {
        fprintf(stderr, "[demod-batch] cannot create %s: %s\n", cfg->out_path, strerror(errno));
        s2_radio_close();
        fclose(fi);
        return -1;
    }

    const uint32_t BATCH_SYMS = 16u;
    const uint32_t BATCH_SAMPS = BATCH_SYMS * 1056u;
    int16_t *raw_batch = (int16_t *)malloc(BATCH_SAMPS * 8u);
    int16_t *iq_batch  = (int16_t *)malloc(BATCH_SAMPS * 8u);
    struct s2_ofdm_sym_pkt *pkts = (struct s2_ofdm_sym_pkt *)malloc(BATCH_SYMS * sizeof(struct s2_ofdm_sym_pkt));
    if (!raw_batch || !iq_batch || !pkts) {
        free(raw_batch); free(iq_batch); free(pkts);
        if (!is_stdout) fclose(fo);
        s2_radio_close();
        fclose(fi);
        return -1;
    }

    int fail = 0;
    int64_t init_pos = (int64_t)best_off + (int64_t)((cfg->cp_off / 2) * 2);
    if (init_pos < 0) init_pos += 1056;
    size_t pos = (size_t)init_pos;
    const size_t loop_wrap_start = (size_t)best_off;
    uint32_t total_syms = 0u, loop_pos_syms = 0u, batches = 0u, relocks = 0u, loops = 0u;
    int32_t total_slips = 0;
    uint64_t sum_tot_cyc = 0ULL, sum_dsp_cyc = 0ULL;
    uint32_t max_tot_cyc = 0u;
    int need_init = 1, need_relock = 0;
    double global_samp = 0.0, inj_phi = 0.0;
    const double two_pi_over_fs = 2.0 * 3.14159265358979323846 / fs;
    const double w_base = two_pi_over_fs * base_nco;
    struct s2_usb_rsp rsp;

    const uint64_t t_wall0 = now_us();
    for (;;) {
        if (max_syms > 0u && total_syms >= max_syms) break;
        uint32_t cur_syms = BATCH_SYMS;
        if (cfg->loop_syms > 0u) {
            if (loop_pos_syms >= cfg->loop_syms) {
                pos = loop_wrap_start;
                loop_pos_syms = 0u;
                loops++;
            }
            if (loop_pos_syms + cur_syms > cfg->loop_syms) {
                cur_syms = cfg->loop_syms - loop_pos_syms;
            }
        } else if (pos + (size_t)BATCH_SAMPS > n_samps - 2048u) {
            if (max_syms == 0u) break;
            pos = loop_wrap_start;
            loops++;
        }
        uint32_t cur_samps = cur_syms * 1056u;
        if (fseeko(fi, (off_t)pos * 8, SEEK_SET) != 0 ||
            fread(raw_batch, 8u, cur_samps, fi) != cur_samps) {
            fprintf(stderr, "[demod-batch] disk read failed at pos=%zu\n", pos);
            fail = 1;
            break;
        }

        double f_inj_mid = cfg->live_fe ? (cfg->inj_cfo_hz + cfg->drift_hz_s * ((global_samp + 0.5 * cur_samps) / fs)) : 0.0;
        double w_tot = w_base + two_pi_over_fs * f_inj_mid;
        double step_cs = cos(w_tot), step_sn = sin(w_tot);
        double phi0 = w_base * (double)pos + inj_phi;
        double cs = cos(phi0), sn = sin(phi0);
        for (uint32_t i = 0u; i < cur_samps; i++) {
            if ((i & 511u) == 0u && i > 0u) {
                double t_s = (global_samp + (double)i) / fs;
                double f_now = cfg->live_fe ? (cfg->inj_cfo_hz + cfg->drift_hz_s * t_s) : 0.0;
                double w_now = w_base + two_pi_over_fs * f_now;
                step_cs = cos(w_now);
                step_sn = sin(w_now);
                double a = w_base * (double)(pos + (size_t)i) + inj_phi +
                           two_pi_over_fs * ((cfg->inj_cfo_hz * (double)i) +
                           0.5 * cfg->drift_hz_s * ((2.0 * global_samp + (double)i) * (double)i / fs)) *
                           (cfg->live_fe ? 1.0 : 0.0);
                cs = cos(a);
                sn = sin(a);
            }
            if (fmt_4x8b) {
                const int8_t *r8 = (const int8_t *)raw_batch;
                int8_t *o8 = (int8_t *)iq_batch;
                for (int a = 0; a < 4; a++) {
                    double di = (double)r8[8u * i + 2u * a] - mi[a];
                    double dq = (double)r8[8u * i + 2u * a + 1u] - mq[a];
                    double yr = di * cs - dq * sn;
                    double yi = di * sn + dq * cs;
                    if (yr > 127.0) yr = 127.0; else if (yr < -128.0) yr = -128.0;
                    if (yi > 127.0) yi = 127.0; else if (yi < -128.0) yi = -128.0;
                    o8[8u * i + 2u * a]      = (int8_t)llround(yr);
                    o8[8u * i + 2u * a + 1u] = (int8_t)llround(yi);
                }
            } else {
                for (int a = 0; a < 2; a++) {
                    double di = raw_batch[4u * i + 2u * a] - mi[a];
                    double dq = (raw_batch[4u * i + 2u * a + 1u] - mq[a] - ciq[a] * di) * gq[a];
                    double yr = di * cs - dq * sn;
                    double yi = di * sn + dq * cs;
                    if (yr > 2047.0) yr = 2047.0; else if (yr < -2048.0) yr = -2048.0;
                    if (yi > 2047.0) yi = 2047.0; else if (yi < -2048.0) yi = -2048.0;
                    iq_batch[4u * i + 2u * a]      = (int16_t)llround(yr);
                    iq_batch[4u * i + 2u * a + 1u] = (int16_t)llround(yi);
                }
            }
            double ncs = cs * step_cs - sn * step_sn;
            sn = cs * step_sn + sn * step_cs;
            cs = ncs;
        }

        uint32_t stage_addr = cfg->wrap_test ? 0x732c0000u : 0x73280000u;
        if (s2_mem_write(fd, stage_addr, iq_batch, cur_samps * 8u) != 0) {
            fprintf(stderr, "[demod-batch] MEM_WRITE failed at batch %u\n", batches);
            fail = 1;
            break;
        }
        uint32_t a0 = (uint32_t)ants | S2_FFT_FLAG_SHL3
                    | (need_init       ? (1u << 12) : 0u)
                    | (need_relock     ? (1u << 13) : 0u)
                    | (cfg->wrap_test  ? (1u << 14) : 0u)
                    | (cfg->live_fe    ? (1u << 15) : 0u);
        need_init = 0;
        need_relock = 0;
        /* e4f47d2: an injected offset beyond one carrier (the -92 kHz DC shift) goes to the AP as the baseband offset in
         * kHz (a3 bits 16..23), so its CP CFO estimate is unwrapped around it (s2_unwrap_cp_cfo_hz) */
        int batch_base_khz = 0;
        if (cfg->live_fe && fabs(cfg->inj_cfo_hz) > 13000.0) {
            if (fabs(cfg->inj_cfo_hz - 92000.0) <= 12000.0)       batch_base_khz =  92;
            else if (fabs(cfg->inj_cfo_hz + 92000.0) <= 12000.0)  batch_base_khz = -92;
            else {
                long bk = lround(cfg->inj_cfo_hz / 1000.0);
                if (bk > 127) bk = 127; else if (bk < -127) bk = -127;
                batch_base_khz = (int)bk;
            }
        }
        const uint32_t a3 = ((uint32_t)(uint8_t)(int8_t)batch_base_khz) << 16;
        uint32_t out_bytes = cur_syms * (uint32_t)sizeof(struct s2_ofdm_sym_pkt);
        if (s2_rpc(fd, S2_USB_OP_DEMOD_BATCH, a0, cur_syms, (1056u << 16) | 24u, a3,
                   &rsp, pkts, out_bytes) != 0 || rsp.status != 0u) {
            fprintf(stderr, "[demod-batch] DEMOD_BATCH RPC failed at batch %u st=0x%08x\n", batches, rsp.status);
            fail = 1;
            break;
        }
        (void)fwrite(pkts, sizeof(struct s2_ofdm_sym_pkt), cur_syms, fo);
        if (batches < 6u) {
            uint32_t fr_ap = s2_read32(fd, 0x733f0208u);
            int32_t  fr_nc = (int32_t)s2_read32(fd, 0x733f0220u);
            uint32_t fr_cp = s2_read32(fd, 0x733f0230u);
            uint32_t fr_cb = s2_read32(fd, 0x733f0234u);
            uint32_t fr_ti = s2_read32(fd, 0x733f0238u);
            uint32_t fr_tp = s2_read32(fd, 0x733f023cu);
            uint32_t fr_ts = s2_read32(fd, 0x733f0240u);
            uint32_t fr_tc = s2_read32(fd, 0x733f0244u);
            uint32_t fr_ci = s2_read32(fd, 0x733f0248u);
            fprintf(logf, "[demod-batch] b=%2u tot32=%6.1f dsp32=%6.1f ap32=%6.1f [inv=%.0f pre=%.0f slc=%.0f cpw=%.0f] cp=%.0f(%u) ing=%.1f slip=%+d nco=%+.1fHz\n",
                    batches, 2.0 * (double)rsp.v0 / 416.0, 2.0 * (double)rsp.v1 / 416.0,
                    2.0 * (double)fr_ap / 416.0,
                    2.0 * (double)fr_ti / 416.0, 2.0 * (double)fr_tp / 416.0,
                    2.0 * (double)fr_ts / 416.0, 2.0 * (double)fr_tc / 416.0,
                    (double)fr_cp / 416.0, fr_cb, (double)fr_ci / 416.0,
                    (int32_t)rsp.v2, (double)fr_nc / 16.0);
        }
        if (cur_syms == BATCH_SYMS) {
            sum_tot_cyc += rsp.v0;
            sum_dsp_cyc += rsp.v1;
            if (rsp.v0 > max_tot_cyc) max_tot_cyc = rsp.v0;
        }

        int32_t slip = (int32_t)rsp.v2;
        uint32_t bad_streak = rsp.v3 >> 16;
        double adv = (double)cur_samps + (double)slip;
        if (cfg->live_fe) {
            inj_phi += two_pi_over_fs * (cfg->inj_cfo_hz * adv +
                       0.5 * cfg->drift_hz_s * ((2.0 * global_samp + adv) * adv / fs));
            inj_phi = fmod(inj_phi, 2.0 * 3.14159265358979323846);
        }
        global_samp += adv;
        pos += (size_t)cur_samps;
        if (slip != 0) {
            if (slip < 0 && pos >= (size_t)(-slip)) pos -= (size_t)(-slip);
            else if (slip > 0) pos += (size_t)slip;
            total_slips += slip;
        }
        total_syms += cur_syms;
        loop_pos_syms += cur_syms;
        batches++;
        if (!cfg->live_fe && bad_streak >= 8u && pos + 8u * 1056u < n_samps) {
            if (fseeko(fi, (off_t)pos * 8, SEEK_SET) == 0 &&
                fread(raw_batch, 8u, 8u * 1056u, fi) == 8u * 1056u) {
                const int8_t *r8 = (const int8_t *)raw_batch;
                double bm = -1.0; int bo = 0;
                for (int off = 0; off < 1056; off += 2) {
                    double ar = 0.0, ai = 0.0;
                    for (int sym = 0; sym < 6; sym++) {
                        size_t b = (size_t)(sym * 1056 + off);
                        for (int k = 0; k < 32; k++) {
                            double di0 = (fmt_4x8b ? (double)r8[8u * (b + k) + 2u * acq_a]      : (double)raw_batch[4u * (b + k) + 2u * acq_a]) - mi[acq_a];
                            double dq0 = ((fmt_4x8b ? (double)r8[8u * (b + k) + 2u * acq_a + 1u] : (double)raw_batch[4u * (b + k) + 2u * acq_a + 1u]) - mq[acq_a] - ciq[acq_a] * di0) * gq[acq_a];
                            double di1 = (fmt_4x8b ? (double)r8[8u * (b + k + 1024) + 2u * acq_a]      : (double)raw_batch[4u * (b + k + 1024) + 2u * acq_a]) - mi[acq_a];
                            double dq1 = ((fmt_4x8b ? (double)r8[8u * (b + k + 1024) + 2u * acq_a + 1u] : (double)raw_batch[4u * (b + k + 1024) + 2u * acq_a + 1u]) - mq[acq_a] - ciq[acq_a] * di1) * gq[acq_a];
                            ar += di0 * di1 + dq0 * dq1;
                            ai += di0 * dq1 - dq0 * di1;
                        }
                    }
                    double m2 = ar * ar + ai * ai;
                    if (m2 > bm) { bm = m2; bo = off; }
                }
                int dist = (bo < 1056 - bo) ? bo : (1056 - bo);
                if (dist > 8) {
                    pos += (size_t)bo;
                    need_relock = 1;
                    relocks++;
                    fprintf(logf, "[demod-batch] CP gap re-lock at sym=%u -> shifted +%d samps\n", total_syms, bo);
                    fflush(logf);
                }
            }
        }
        if ((batches % 200u) == 0u) {
            int32_t fr_nc = (int32_t)s2_read32(fd, 0x733f0220u);
            int32_t fr_cf = (int32_t)s2_read32(fd, 0x733f0224u);
            fprintf(logf, "[demod-batch] progress: %u syms (32-sym avg=%.1f us, nco=%+.1fHz, cfo=%+.1fHz, loops=%u)...\n",
                    total_syms, 2.0 * ((double)sum_tot_cyc / (double)batches) / 416.0,
                    (double)fr_nc / 16.0, (double)fr_cf / 16.0, loops);
            fflush(logf);
        }
    }

    int32_t  final_nco_q4 = (int32_t)s2_read32(fd, 0x733f0220u);
    int32_t  final_cfo_q4 = (int32_t)s2_read32(fd, 0x733f0224u);
    int32_t  final_cp_tot = (int32_t)s2_read32(fd, 0x733f0228u);
    uint32_t final_cp_cnt = s2_read32(fd, 0x733f022cu);
    uint32_t final_cp_bld = s2_read32(fd, 0x733f0230u);
    uint32_t final_cp_cnt2 = s2_read32(fd, 0x733f0234u);
    struct s2_csi_snap csi;
    int have_csi = (s2_radio_csi_snap(&csi) == 0);
    const double wall_s = (double)(now_us() - t_wall0) / 1e6;

    if (!is_stdout) fclose(fo);
    else fflush(fo);
    fclose(fi);
    free(raw_batch);
    free(iq_batch);
    free(pkts);
    s2_radio_close();

    double avg32_us = batches ? (2.0 * ((double)sum_tot_cyc / (double)batches) / 416.0) : 0.0;
    double dsp32_us = batches ? (2.0 * ((double)sum_dsp_cyc / (double)batches) / 416.0) : 0.0;
    double max32_us = 2.0 * (double)max_tot_cyc / 416.0;
    if (have_csi) {
        double h_rms[4] = { 0.0, 0.0, 0.0, 0.0 };
        for (int a = 0; a < 4; a++) {
            double acc = 0.0;
            for (int k = 0; k < 112; k++) {
                uint32_t hw = csi.h_comb_q15[a][k];
                double hr = (double)(int16_t)(hw & 0xffffu);
                double hi = (double)(int16_t)(hw >> 16);
                acc += hr * hr + hi * hi;
            }
            h_rms[a] = sqrt(acc / 112.0);
        }
        fprintf(logf, "[demod-batch] csi-snap: gen=%u sym=%u ants=%u sh=%d clip=0x%x cp_bld=%.1fus(%u) h_rms=%.0f/%.0f/%.0f/%.0f\n",
                csi.w_gen, csi.sym_idx, csi.ants, csi.sh, csi.clip_mask,
                (double)final_cp_bld / 416.0, final_cp_cnt2,
                h_rms[0], h_rms[1], h_rms[2], h_rms[3]);
    }
    fprintf(logf, "[demod-batch] DONE: syms=%u (%.2fs, loops=%u) in %.2fs | 32-sym avg=%.1f us (%.1f%% RT) [DSP=%.1f us] max=%.1f us | slips=%+d relocks=%u | nco=%+.1f Hz cfo=%+.1f Hz cp_anchor=%+d(cnt=%u)\n",
            total_syms, (double)total_syms * 1056.0 / fs, loops, wall_s,
            avg32_us, 100.0 * avg32_us / 1251.56, dsp32_us, max32_us,
            total_slips, relocks, (double)final_nco_q4 / 16.0, (double)final_cfo_q4 / 16.0,
            final_cp_tot, final_cp_cnt);
    return fail ? -1 : 0;
}

int s2_radio_dsp_write(uint32_t dmem_off, const void *buf, uint32_t len) {
    if (g_s2.fd < 0 || g_s2.streaming || !buf || len == 0u) return -1;
    return s2_mem_write(g_s2.fd, 0x72000000u + dmem_off, buf, len);
}

int s2_radio_dsp_read(uint32_t dmem_off, void *buf, uint32_t len) {
    if (g_s2.fd < 0 || g_s2.streaming || !buf || len == 0u) return -1;
    return s2_mem_read_raw(g_s2.fd, 0x72000000u + dmem_off, (uint8_t *)buf, len);
}

int s2_radio_dsp_call(uint32_t op, uint32_t in_dmem, uint32_t out_dmem, uint32_t scratch_dmem,
                      uint32_t *exec_cyc) {
    if (g_s2.fd < 0 || g_s2.streaming) return -1;
    struct s2_usb_rsp rsp;
    memset(&rsp, 0, sizeof rsp);
    if (s2_rpc(g_s2.fd, S2_USB_OP_DSP_CALL, op, in_dmem, out_dmem, scratch_dmem, &rsp, NULL, 0u) != 0 ||
        rsp.status != 0u) {
        return -1;
    }
    if (exec_cyc) *exec_cyc = rsp.v0;
    return 0;
}

/* All four antennas at once. One sample is 8 bytes: int8 I,Q of A0, A1, A2, A3 (s2_ring_read_iq() in the AP). The AP
 * takes whatever the L1C's receive set-up dumps, so no antenna can be picked here. Samples written to out, or -1 */
int s2_radio_iq_capture(int8_t *out, size_t max_samples) {
    if (g_s2.fd < 0 || g_s2.streaming || !out || max_samples == 0u) return -1;
    uint32_t want_bytes = (uint32_t)(max_samples * 8u);
    if (want_bytes < 0x10000u) want_bytes = 0x10000u;
    if (want_bytes > 0x40000u) want_bytes = 0x40000u;
    want_bytes &= ~0xfffu;
    int8_t *tmp = (int8_t *)malloc(want_bytes);
    if (!tmp) return -1;
    struct s2_usb_rsp rsp;
    memset(&rsp, 0, sizeof rsp);
    if (s2_rpc(g_s2.fd, S2_USB_OP_IQ_CAPTURE, 0x0fu, 1u, want_bytes, 0u, &rsp, tmp, want_bytes) != 0 ||
        rsp.status != 0u) {
        free(tmp);
        return -1;
    }
    size_t n = (rsp.extra_len < want_bytes ? rsp.extra_len : want_bytes) / 8u;
    if (n > max_samples) n = max_samples;
    memcpy(out, tmp, n * 8u);
    free(tmp);
    return (int)n;
}

/* The RC calibration codes of the two RF chips, from the mailbox of the ant4u L1C (the N3's image; the other L1C has no
 * such fields). The AMT Lite reply of the ant4 AP carries only one of them */
int s2_radio_rc_codes(uint32_t *rc0, uint32_t *rc1, uint32_t *mask) {
    uint32_t *const out[3] = { rc0, rc1, mask };
    for (unsigned w = 0; w < 3u; w++) {
        struct s2_usb_rsp rsp;
        if (g_s2.fd < 0 || s2_rpc(g_s2.fd, S2_USB_OP_READ32, S2_AMT_LITE_MAILBOX_GLOBAL + 0xa0u + 4u * w, 0u, 0u, 0u,
                                  &rsp, NULL, 0u) != 0 || rsp.status != 0u)
            return -1;
        *out[w] = rsp.v0;
    }
    return 0;
}
