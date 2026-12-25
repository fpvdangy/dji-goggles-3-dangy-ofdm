/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * iq_capture.c — Pure Raw IQ Capture & Phone Streaming mode for OpenOFDM on DJI Goggles 3 / N3.
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "iq_capture.h"

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <math.h>
#include <net/if.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/uio.h>
#include <time.h>
#include <unistd.h>

#include "tg_contract.h"
#include "tg_open_ofdm_contract.h"
#include "tg_status.h"
#include "tg_stream.h"
#include "../paths.h"

#include "ch_memo.h"
#include "log_rec.h"
#include "hud.h"
#include "load.h"
#include "session_log.h"
#include "ofdm_channels.h"
#include "ofdm_frontend.h"
#include "ofdm_hud.h"
#include "one_view.h"
#include "radio.h"
#include "s2_radio.h"
#include "screen.h"

#define IQ_RING_SLOTS 512u /* 512 * 32 KiB = 16 MiB RAM buffer (~400 ms @ 40.5 MB/s) */

typedef struct {
    uint32_t len;
    uint8_t  data[RADIO_FRAME_MAX];
} iq_slot_t;

enum {
    IQ_CLIENT_NONE   = 0,
    IQ_CLIENT_TCP    = 1,
    IQ_CLIENT_STREAM = 2,
    IQ_CLIENT_USBFFS = 3
};

typedef struct {
    volatile int   *stop_flag;
    int             tcp_port;
    int             ls_tcp;
    int             ls_udp;
    int             ls_stream;

    pthread_mutex_t mu;
    pthread_cond_t  cv;

    int             client_kind;
    int             client_rfd;
    int             client_wfd;
    char            client_desc[64];

    /* Shared radio state & pending remote control requests */
    int             cur_freq_mhz;
    int             cur_gain_db;
    int             cur_fast_agc;
    int             cur_mode_id;
    int             cur_ant_mask;
    uint32_t        cur_rate_hz;
    uint32_t        cur_iqp_fmt;
    uint32_t        cur_rflags;
    uint32_t        cur_hw27;

    int             req_reopen;
    int             req_freq_mhz;
    int             req_gain_db;
    int             req_fast_agc;
    int             req_mode_id;
    int             req_ant_mask;
    int             req_send_info;

    /* Ring buffer (producer: radio loop, consumer: transport writer thread) */
    iq_slot_t      *ring;
    uint32_t        wr;
    uint32_t        rd;

    /* Telemetry counters */
    uint64_t        sent_frames;
    uint64_t        sent_samples;
    uint64_t        sent_bytes;
    uint64_t        host_drops;
    uint64_t        radio_lost;
    uint32_t        ant_pwr[4];
    uint32_t        last_peak;
    int             active_ant;
    double          tx_mbps;

    /* Key handling */
    int             ch_delta;
    int             screen_ok;

    /* Video + IQ (iq_tap_*): frames come from the video receiver; the client cannot retune */
    int             video_mode;
    uint64_t        radio_frames;  /* frames the radio delivered (atomic) */
    uint64_t        log_pos;       /* how much of the log ring this client has been sent */
    uint32_t        quiet;         /* TGIQ_QUIET_* in force; a new client starts at TGIQ_QUIET_DEFAULT */
    iq_pull_t      *pull;          /* log pull in progress (writer thread only) */
    uint32_t        req_pull;      /* TGIQ_PULL_* flags | 0x80000000 when requested; under mu */
} iq_cap_ctx_t;

/* ---- open_ofdm's log, mirrored for the client (iq_log_tee_start) ---- */
#define IQ_LOG_RING    65536u
#define IQ_LOG_BACKLOG 16384u
static char            g_log_ring[IQ_LOG_RING];
static uint64_t        g_log_wr;      /* bytes ever written; under g_log_mu */
static pthread_mutex_t g_log_mu = PTHREAD_MUTEX_INITIALIZER;
static int             g_log_fd = -1; /* where stderr went before the tee */

static void iq_log_append(const char *b, size_t n) {
    pthread_mutex_lock(&g_log_mu);
    if (n > IQ_LOG_RING) { b += n - IQ_LOG_RING; g_log_wr += n - IQ_LOG_RING; n = IQ_LOG_RING; }
    while (n) {
        const size_t at = (size_t)(g_log_wr % IQ_LOG_RING), k = n < IQ_LOG_RING - at ? n : IQ_LOG_RING - at;
        memcpy(g_log_ring + at, b, k);
        g_log_wr += k; b += k; n -= k;
    }
    pthread_mutex_unlock(&g_log_mu);
}

void iq_log_write(const char *b, size_t n) { iq_log_append(b, n); }

/* where a new client's log starts: the last IQ_LOG_BACKLOG bytes */
static uint64_t iq_log_backlog_start(void) {
    pthread_mutex_lock(&g_log_mu);
    const uint64_t w = g_log_wr;
    pthread_mutex_unlock(&g_log_mu);
    return w > IQ_LOG_BACKLOG ? w - IQ_LOG_BACKLOG : 0u;
}

static int iq_log_pending(uint64_t pos) {
    pthread_mutex_lock(&g_log_mu);
    const int r = g_log_wr != pos;
    pthread_mutex_unlock(&g_log_mu);
    return r;
}

/* the client's next log bytes (at most cap); advances *pos, skipping what the ring lost */
static size_t iq_log_take(uint64_t *pos, char *out, size_t cap) {
    pthread_mutex_lock(&g_log_mu);
    if (g_log_wr - *pos > IQ_LOG_RING) *pos = g_log_wr - IQ_LOG_RING;
    size_t n = (size_t)(g_log_wr - *pos), done = 0;
    if (n > cap) n = cap;
    while (done < n) {
        const size_t at = (size_t)((*pos + done) % IQ_LOG_RING), k = n - done < IQ_LOG_RING - at ? n - done : IQ_LOG_RING - at;
        memcpy(out + done, g_log_ring + at, k);
        done += k;
    }
    *pos += n;
    pthread_mutex_unlock(&g_log_mu);
    return n;
}

uint64_t iq_log_head(void) {
    pthread_mutex_lock(&g_log_mu);
    const uint64_t w = g_log_wr;
    pthread_mutex_unlock(&g_log_mu);
    return w;
}
size_t iq_log_read(uint64_t *pos, char *out, size_t cap) { return iq_log_take(pos, out, cap); }

static int send_pkt(int fd, int is_sock, uint16_t type, uint16_t flags, const void *payload, uint32_t len, volatile int *stop_flag);
static int send_logrec_state(int wfd, int is_sock, uint32_t error, volatile int *stop_flag) {
    tgiq_logrec_state_t s;
    memset(&s, 0, sizeof s);
    s.flags = log_rec_state(&s.bytes, s.path, sizeof s.path);
    s.error = error;
    return send_pkt(wfd, is_sock, TGIQ_PKT_LOGREC_STATE, 0, &s, sizeof s, stop_flag);
}

static void *iq_log_tee_thread(void *arg) {
    const int rfd = (int)(intptr_t)arg;
    pthread_setname_np(pthread_self(), "oo_iq_log");
    char b[4096];
    for (;;) {
        const ssize_t n = read(rfd, b, sizeof b);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) break;
        for (ssize_t off = 0; off < n;) {             /* the log file first: it must never miss a line */
            const ssize_t w = write(g_log_fd, b + off, (size_t)(n - off));
            if (w < 0 && errno == EINTR) continue;
            if (w <= 0) break;
            off += w;
        }
        iq_log_append(b, (size_t)n);
    }
    return NULL;
}

void iq_log_tee_start(void) {
    static int started;
    if (started) return;
    started = 1;
    iq_diag_start();
    fflush(stderr);
    int pfd[2];
    const int real = dup(STDERR_FILENO);
    if (real < 0) return;
    if (pipe2(pfd, O_CLOEXEC) < 0) { close(real); return; }
    g_log_fd = real;
    (void)fcntl(real, F_SETFD, FD_CLOEXEC);
    pthread_t th;
    pthread_attr_t at;
    pthread_attr_init(&at);
    pthread_attr_setdetachstate(&at, PTHREAD_CREATE_DETACHED);
    if (pthread_create(&th, &at, iq_log_tee_thread, (void *)(intptr_t)pfd[0]) != 0) {
        close(pfd[0]); close(pfd[1]); close(real); g_log_fd = -1;
        pthread_attr_destroy(&at);
        return;
    }
    pthread_attr_destroy(&at);
    dup2(pfd[1], STDERR_FILENO);
    close(pfd[1]);
}

static volatile int *g_iq_stop_ptr = NULL;

static int iq_screen_wait(void) {
    return (g_iq_stop_ptr && *g_iq_stop_ptr) ? 0 : 1;
}

static const char *mode_short_name(int m) {
    switch (m) {
    case TGIQ_MODE_WIDE_27M_MRC:    return "27.00 MS/S IQ66 4-ANT MRC";
    case TGIQ_MODE_WIDE_27M_SINGLE: return "27.00 MS/S IQ66 1-ANT PURE";
    case TGIQ_MODE_NARROW_20M:      return "20.48 MS/S IQ44 NARROW";
    case TGIQ_MODE_WIDE_30M:        return "30.72 MS/S IQ44 WIDE";
    case TGIQ_MODE_QUAD_15M_IQ8X4:  return "15.36 MS/S IQ8X4 4-ANT SNAP";
    default:                        return "27.00 MS/S IQ66";
    }
}

static void mode_radio_params(int mode_id, int fast_agc, int req_ant_mask,
                              int *out_ants, uint32_t *out_flags, uint32_t *out_rate, uint32_t *out_fmt) {
    int ants = (req_ant_mask == 1 || req_ant_mask == 2 || req_ant_mask == 4 || req_ant_mask == 8)
             ? req_ant_mask : RADIO_ALL;
    uint32_t flags = 0, rate = RADIO_RATE_OFDM27, fmt = IQP_FMT_IQ66_27M;

    switch (mode_id) {
    case TGIQ_MODE_WIDE_27M_MRC:
        ants = RADIO_ALL;
        if (TG_CAPS_WIDE) {
            flags = RADIO_FLAGS_OFDM27_HW | IQP_F_FOUR | IQP_F_MRC_FAST;
            rate  = RADIO_RATE_OFDM27;
            fmt   = IQP_FMT_IQ66_27M;
        } else {
            flags = (RADIO_FLAGS_OFDM30 & ~(IQP_F_WIDE_RF | IQP_F_NCO_500K)) | (TG_CAPS_CP ? IQP_F_FOUR : 0u);
            rate  = RADIO_RATE_OFDM30;
            fmt   = IQP_FMT_IQ44_30M;
        }
        break;
    case TGIQ_MODE_WIDE_27M_SINGLE:
        if (TG_CAPS_WIDE) {
            flags = RADIO_FLAGS_OFDM27_HW | (ants == RADIO_ALL ? IQP_F_ANT_SLOW : 0u);
            rate  = RADIO_RATE_OFDM27;
            fmt   = IQP_FMT_IQ66_27M;
        } else {
            flags = (RADIO_FLAGS_OFDM30 & ~(IQP_F_WIDE_RF | IQP_F_NCO_500K));
            rate  = RADIO_RATE_OFDM30;
            fmt   = IQP_FMT_IQ44_30M;
        }
        break;
    case TGIQ_MODE_NARROW_20M:
        flags = TG_CAPS_WIDE ? RADIO_FLAGS_OFDM20 : (RADIO_FLAGS_OFDM20 & ~IQP_F_NCO_500K);
        if (ants == RADIO_ALL) flags |= IQP_F_ANT_SLOW;
        rate  = RADIO_RATE_OFDM20;
        fmt   = IQP_FMT_IQ44_20M;
        break;
    case TGIQ_MODE_WIDE_30M:
        flags = TG_CAPS_WIDE ? RADIO_FLAGS_OFDM30 : (RADIO_FLAGS_OFDM30 & ~(IQP_F_WIDE_RF | IQP_F_NCO_500K));
        if (ants == RADIO_ALL) flags |= IQP_F_ANT_SLOW;
        rate  = RADIO_RATE_OFDM30;
        fmt   = IQP_FMT_IQ44_30M;
        break;
    case TGIQ_MODE_QUAD_15M_IQ8X4:
        ants  = RADIO_ALL;
        flags = RADIO_FLAGS | IQP_F_FOUR;
        rate  = RADIO_RATE;
        fmt   = IQP_FMT_IQ8X4;
        break;
    default:
        flags = TG_CAPS_WIDE ? (RADIO_FLAGS_OFDM27_HW | IQP_F_FOUR | IQP_F_MRC_FAST)
                             : (RADIO_FLAGS_OFDM30 & ~(IQP_F_WIDE_RF | IQP_F_NCO_500K));
        rate  = TG_CAPS_WIDE ? RADIO_RATE_OFDM27 : RADIO_RATE_OFDM30;
        fmt   = TG_CAPS_WIDE ? IQP_FMT_IQ66_27M : IQP_FMT_IQ44_30M;
        break;
    }
    if (fast_agc && OFDM_N3) flags |= IQP_F_FAST_GAIN;
    *out_ants  = ants;
    *out_flags = flags;
    *out_rate  = rate;
    *out_fmt   = fmt;
}

static int iq_buttons_taken(void) {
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

static void *iq_key_thread(void *arg) {
    iq_cap_ctx_t *ctx = (iq_cap_ctx_t *)arg;
    pthread_setname_np(pthread_self(), "oo_iq_key");
    char dev_b[64], dev_u[64];
    snprintf(dev_b, sizeof dev_b, "/dev/input/%s", TG_KEY_BACK_DEV);
    snprintf(dev_u, sizeof dev_u, "/dev/input/%s", TG_KEY_UP_DEV);
    int fd_b = open(dev_b, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    int fd_u = (strcmp(dev_b, dev_u) == 0) ? fd_b : open(dev_u, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    struct pollfd pfds[2];
    int nfds = 0;
    if (fd_b >= 0) { pfds[nfds].fd = fd_b; pfds[nfds].events = POLLIN; nfds++; }
    if (fd_u >= 0 && fd_u != fd_b) { pfds[nfds].fd = fd_u; pfds[nfds].events = POLLIN; nfds++; }

    while (!*(ctx->stop_flag) && nfds > 0) {
        if (poll(pfds, (nfds_t)nfds, 150) <= 0) continue;
        for (int k = 0; k < nfds; k++) {
            if (!(pfds[k].revents & POLLIN)) continue;
            struct input_event ev[16];
            ssize_t n = read(pfds[k].fd, ev, sizeof ev);
            for (ssize_t i = 0; i < n / (ssize_t)sizeof ev[0]; i++) {
                if (ev[i].type != EV_KEY || ev[i].value != 1) continue;
                if (iq_buttons_taken()) continue;
                if (ev[i].code == TG_KEY_BACK_CODE) { *(ctx->stop_flag) = 1; break; }
                if (ev[i].code == TG_KEY_UP_CODE)   __atomic_fetch_add(&ctx->ch_delta, -1, __ATOMIC_RELAXED);
                if (ev[i].code == TG_KEY_DOWN_CODE) __atomic_fetch_add(&ctx->ch_delta, +1, __ATOMIC_RELAXED);
            }
        }
    }
    if (fd_u >= 0 && fd_u != fd_b) close(fd_u);
    if (fd_b >= 0) close(fd_b);
    return NULL;
}

static void write_iq_home_status(const char *tone, const char *value, const char *detail, int level) {
    const char *run_dir = getenv("TG_RUN_DIR");
    if (!run_dir || !run_dir[0]) return;
    char path[256], body[512], self[64];
    snprintf(path, sizeof path, "%s/status", run_dir);
    tg_status_self(self, sizeof self);
    snprintf(body, sizeof body,
             "%stone=%s\nvalue=%s\ndetail=%s\nshort=IQ\nlevel=%d\npill=signal %s - %d\n",
             self, tone, value, detail, level, tone, level);
    tg_status_store(path, body);
}

static void write_ready_marker(void) {
    const char *run_dir = getenv("TG_RUN_DIR");
    if (!run_dir || !run_dir[0]) return;
    char path[256];
    snprintf(path, sizeof path, "%s/%s", run_dir, TG_FILE_APP_READY);
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd >= 0) {
        (void)write(fd, "1\n", 2);
        close(fd);
    }
}

static void probe_local_ips(char *out, size_t n) {
    static const char *const ifnames[] = { "wlan0", "ap0", "p2p0", "rndis0", "usb0", "eth0", NULL };
    out[0] = 0;
    int s = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (s < 0) { snprintf(out, n, "192.168.4.1"); return; }
    size_t pos = 0;
    for (int i = 0; ifnames[i]; i++) {
        struct ifreq ifr;
        memset(&ifr, 0, sizeof ifr);
        snprintf(ifr.ifr_name, sizeof ifr.ifr_name, "%s", ifnames[i]);
        if (ioctl(s, SIOCGIFADDR, &ifr) == 0) {
            const struct sockaddr_in *sin = (const struct sockaddr_in *)&ifr.ifr_addr;
            char ip[INET_ADDRSTRLEN];
            if (inet_ntop(AF_INET, &sin->sin_addr, ip, sizeof ip) && strcmp(ip, "0.0.0.0") != 0) {
                int w = snprintf(out + pos, n - pos, "%s%s:%s", pos ? "  " : "", ifnames[i], ip);
                if (w > 0 && pos + (size_t)w < n) pos += (size_t)w;
            }
        }
    }
    close(s);
    if (!pos) snprintf(out, n, "USB-C LINK / 192.168.4.1");
}

/* The stream has no password, and it hands out the logs and takes orders for the radio: so the network (Wi-Fi, USB network)
 * is left out unless dev.conf says iq_net=1. The USB-C link and a port that adb forwards need no network. */
static int g_iq_net;
void iq_capture_net(int on) { g_iq_net = on ? 1 : 0; }

static int open_tcp_listener(int port) {
    int fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (fd < 0) return -1;
    int one = 1;
    (void)setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in a;
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_port = htons((uint16_t)port);
    a.sin_addr.s_addr = htonl(g_iq_net ? INADDR_ANY : INADDR_LOOPBACK);
    if (bind(fd, (struct sockaddr *)&a, sizeof a) < 0 || listen(fd, 4) < 0) {
        close(fd);
        return -1;
    }
    return fd;
}

static volatile uint64_t g_picture_us;           /* when the view last showed a picture (0: never) */
void iq_capture_picture(void) { __atomic_store_n(&g_picture_us, now_us(), __ATOMIC_RELAXED); }
static int picture_live(void) {
    const uint64_t t = __atomic_load_n(&g_picture_us, __ATOMIC_RELAXED);
    return t && now_us() - t < 2000000u;
}

/* Announce: the discovery answer, unasked, to the Wi-Fi neighbours, the subnet's .1 and its broadcast (iq_capture.h) */
static void announce_to(int fd, uint32_t ip_be, const char *msg, int len) {
    struct sockaddr_in to;
    memset(&to, 0, sizeof to);
    to.sin_family = AF_INET;
    to.sin_port = htons(TGIQ_DISC_PORT);
    to.sin_addr.s_addr = ip_be;
    (void)sendto(fd, msg, (size_t)len, MSG_DONTWAIT, (struct sockaddr *)&to, sizeof to);
}
static void announce(iq_cap_ctx_t *ctx) {
    static uint64_t last;
    const uint64_t t = now_us();
    if (!g_iq_net || ctx->ls_udp < 0 || t - last < 2000000u) return;
    last = t;
    struct ifaddrs *ifs = NULL;
    if (getifaddrs(&ifs) != 0) return;
    pthread_mutex_lock(&ctx->mu);
    const int freq = ctx->cur_freq_mhz, mode = ctx->cur_mode_id, port = ctx->tcp_port;
    pthread_mutex_unlock(&ctx->mu);
    for (struct ifaddrs *i = ifs; i; i = i->ifa_next) {
        if (!i->ifa_addr || i->ifa_addr->sa_family != AF_INET || !i->ifa_netmask || strncmp(i->ifa_name, "wlan", 4)) continue;
        const uint32_t ip = ((struct sockaddr_in *)i->ifa_addr)->sin_addr.s_addr;
        const uint32_t mask = ((struct sockaddr_in *)i->ifa_netmask)->sin_addr.s_addr;
        char ips[INET_ADDRSTRLEN], msg[128];
        inet_ntop(AF_INET, &ip, ips, sizeof ips);
        const int len = snprintf(msg, sizeof msg, "TGIQ! %s %d %s %d %d\n", ips, port, ofdm_ch_label(freq), freq, mode);
        if (len <= 0) continue;
        const uint32_t net = ip & mask, dot1 = net | htonl(1u), bcast = net | ~mask;
        if (dot1 != ip) announce_to(ctx->ls_udp, dot1, msg, len);
        announce_to(ctx->ls_udp, bcast, msg, len);
        FILE *arp = fopen("/proc/net/arp", "r");   /* "IP HWtype Flags HWaddress Mask Device": complete entries on this interface */
        if (arp) {
            char line[256], a[64], hw[32], fl[16], mac[32], mk[16], dev[32];
            if (fgets(line, sizeof line, arp)) {
                while (fgets(line, sizeof line, arp)) {
                    if (sscanf(line, "%63s %31s %15s %31s %15s %31s", a, hw, fl, mac, mk, dev) != 6) continue;
                    struct in_addr n;
                    if (strcmp(dev, i->ifa_name) || strtoul(fl, NULL, 16) == 0 || inet_pton(AF_INET, a, &n) != 1) continue;
                    if (n.s_addr != dot1 && n.s_addr != ip && (n.s_addr & mask) == net) announce_to(ctx->ls_udp, n.s_addr, msg, len);
                }
            }
            fclose(arp);
        }
    }
    freeifaddrs(ifs);
}

static int open_udp_discovery(int port) {
    if (!g_iq_net) return -1;                   /* nothing to be found on the network */
    int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (fd < 0) return -1;
    int one = 1;
    (void)setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    (void)setsockopt(fd, IPPROTO_IP, IP_PKTINFO, &one, sizeof one);
    struct sockaddr_in a;
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_port = htons((uint16_t)port);
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(fd, (struct sockaddr *)&a, sizeof a) < 0) {
        close(fd);
        return -1;
    }
    return fd;
}

static void tune_socket(int fd, int is_tcp) {
    int sndbuf = 2 * 1024 * 1024;
    (void)setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof sndbuf);
    if (is_tcp) {
        int one = 1, idle = 4, intvl = 2, cnt = 3;
        (void)setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
        (void)setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof one);
        (void)setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof idle);
        (void)setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof intvl);
        (void)setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof cnt);
    }
}

static void handle_udp_discovery(iq_cap_ctx_t *ctx) {
    if (ctx->ls_udp < 0) return;
    char req[64];
    struct sockaddr_in peer;
    union {
        char buf[CMSG_SPACE(sizeof(struct in_pktinfo))];
        struct cmsghdr align;
    } cbuf;
    struct iovec iov = { req, sizeof req - 1 };
    struct msghdr m;
    memset(&m, 0, sizeof m);
    m.msg_name = &peer;
    m.msg_namelen = sizeof peer;
    m.msg_iov = &iov;
    m.msg_iovlen = 1;
    m.msg_control = cbuf.buf;
    m.msg_controllen = sizeof cbuf.buf;

    ssize_t n = recvmsg(ctx->ls_udp, &m, MSG_DONTWAIT);
    if (n < 5) return;
    req[n] = 0;
    if (strncmp(req, "TGIQ?", 5) != 0) return;

    char local_ip[INET_ADDRSTRLEN] = "0.0.0.0";
    struct in_pktinfo *pi = NULL;
    for (struct cmsghdr *cm = CMSG_FIRSTHDR(&m); cm; cm = CMSG_NXTHDR(&m, cm)) {
        if (cm->cmsg_level == IPPROTO_IP && cm->cmsg_type == IP_PKTINFO) {
            pi = (struct in_pktinfo *)CMSG_DATA(cm);
            inet_ntop(AF_INET, &pi->ipi_spec_dst, local_ip, sizeof local_ip);
            break;
        }
    }
    pthread_mutex_lock(&ctx->mu);
    const int freq = ctx->cur_freq_mhz;
    const int mode = ctx->cur_mode_id;
    const int port = ctx->tcp_port;
    pthread_mutex_unlock(&ctx->mu);

    char resp[128];
    int rlen = snprintf(resp, sizeof resp, "TGIQ! %s %d %s %d %d\n",
                        local_ip, port, ofdm_ch_label(freq), freq, mode);
    if (rlen <= 0) return;

    if (pi) {
        union {
            char buf[CMSG_SPACE(sizeof(struct in_pktinfo))];
            struct cmsghdr align;
        } out_cb;
        memset(&out_cb, 0, sizeof out_cb);
        struct iovec out_iov = { resp, (size_t)rlen };
        struct msghdr out_m;
        memset(&out_m, 0, sizeof out_m);
        out_m.msg_name = &peer;
        out_m.msg_namelen = sizeof peer;
        out_m.msg_iov = &out_iov;
        out_m.msg_iovlen = 1;
        out_m.msg_control = out_cb.buf;
        out_m.msg_controllen = sizeof out_cb.buf;
        struct cmsghdr *cm = CMSG_FIRSTHDR(&out_m);
        cm->cmsg_level = IPPROTO_IP;
        cm->cmsg_type = IP_PKTINFO;
        cm->cmsg_len = CMSG_LEN(sizeof(struct in_pktinfo));
        struct in_pktinfo out_pi;
        memset(&out_pi, 0, sizeof out_pi);
        out_pi.ipi_ifindex = pi->ipi_ifindex;
        out_pi.ipi_spec_dst = pi->ipi_spec_dst;
        memcpy(CMSG_DATA(cm), &out_pi, sizeof out_pi);
        (void)sendmsg(ctx->ls_udp, &out_m, MSG_DONTWAIT);
    } else {
        (void)sendto(ctx->ls_udp, resp, (size_t)rlen, MSG_DONTWAIT,
                     (const struct sockaddr *)&peer, sizeof peer);
    }
}

static void build_info_pkt(iq_cap_ctx_t *ctx, tgiq_info_t *info) {
    memset(info, 0, sizeof *info);
    info->proto_ver      = TGIQ_PROTO_VER;
    info->mode_id        = (uint32_t)ctx->cur_mode_id;
    info->sample_rate_hz = ctx->cur_rate_hz;
    info->iqp_fmt        = ctx->cur_iqp_fmt;
    info->freq_mhz       = (uint32_t)ctx->cur_freq_mhz;
    info->gain_db        = ctx->cur_gain_db;
    info->fast_agc       = (uint32_t)ctx->cur_fast_agc;
    info->ant_mask       = (uint32_t)ctx->cur_ant_mask;
    info->radio_flags    = ctx->cur_rflags;
    info->hw27           = ctx->cur_hw27;
    snprintf(info->ch_label, sizeof info->ch_label, "%s", ofdm_ch_label(ctx->cur_freq_mhz));
    snprintf(info->board, sizeof info->board, "%s", OFDM_N3 ? "zv300" : "zv902");
}

static int write_all_fd(int fd, int is_sock, const void *buf, size_t len, volatile int *stop_flag) {
    const uint8_t *p = (const uint8_t *)buf;
    size_t off = 0;
    while (off < len && !*stop_flag) {
        ssize_t w = is_sock ? send(fd, p + off, len - off, MSG_NOSIGNAL)
                            : write(fd, p + off, len - off);
        if (w > 0) { off += (size_t)w; continue; }
        if (w < 0 && errno == EINTR) continue;
        if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            struct pollfd pfd = { .fd = fd, .events = POLLOUT };
            if (poll(&pfd, 1, 500) <= 0) return -1;
            continue;
        }
        return -1;
    }
    return off == len ? 0 : -1;
}

static int send_pkt(int fd, int is_sock, uint16_t type, uint16_t flags,
                    const void *payload, uint32_t len, volatile int *stop_flag) {
    tgiq_pkt_hdr_t hdr = {
        .magic = TGIQ_MAGIC,
        .type  = type,
        .flags = flags,
        .len   = len
    };
    if (!payload || len == 0) {
        return write_all_fd(fd, is_sock, &hdr, sizeof hdr, stop_flag);
    }
    if (is_sock) {
        struct iovec iov[2] = {
            { .iov_base = &hdr, .iov_len = sizeof hdr },
            { .iov_base = (void *)payload, .iov_len = len }
        };
        struct msghdr m;
        memset(&m, 0, sizeof m);
        m.msg_iov = iov;
        m.msg_iovlen = 2;
        ssize_t w = sendmsg(fd, &m, MSG_NOSIGNAL);
        if (w == (ssize_t)(sizeof hdr + len)) return 0;
        if (w < 0 && errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK) return -1;
        size_t sent = w > 0 ? (size_t)w : 0;
        if (sent < sizeof hdr) {
            if (write_all_fd(fd, 1, (const uint8_t *)&hdr + sent, sizeof hdr - sent, stop_flag) < 0) return -1;
            sent = sizeof hdr;
        }
        return write_all_fd(fd, 1, (const uint8_t *)payload + (sent - sizeof hdr),
                            len - (sent - sizeof hdr), stop_flag);
    }
    if (write_all_fd(fd, 0, &hdr, sizeof hdr, stop_flag) < 0) return -1;
    return write_all_fd(fd, 0, payload, len, stop_flag);
}

static void close_client_locked(iq_cap_ctx_t *ctx) {
    if (ctx->client_rfd >= 0) {
        close(ctx->client_rfd);
    }
    if (ctx->client_wfd >= 0 && ctx->client_wfd != ctx->client_rfd) {
        close(ctx->client_wfd);
    }
    ctx->client_rfd = -1;
    ctx->client_wfd = -1;
    ctx->client_kind = IQ_CLIENT_NONE;
    ctx->client_desc[0] = 0;
    ctx->tx_mbps = 0.0;
    ctx->req_pull = 0;
    ctx->quiet = TGIQ_QUIET_DEFAULT;
    iq_diag_set_clients(0);
}

/* Parse non-blocking incoming control commands from connected phone */
static int poll_client_commands(iq_cap_ctx_t *ctx, int rfd, int wfd, int is_sock,
                                uint8_t *rxbuf, size_t *rxlen) {
    for (;;) {
        ssize_t n = is_sock ? recv(rfd, rxbuf + *rxlen, 512 - *rxlen, MSG_DONTWAIT)
                            : read(rfd, rxbuf + *rxlen, 512 - *rxlen);
        if (n == 0) return -1; /* EOF */
        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) break;
            return -1;
        }
        *rxlen += (size_t)n;
        while (*rxlen >= sizeof(tgiq_pkt_hdr_t)) {
            tgiq_pkt_hdr_t h;
            memcpy(&h, rxbuf, sizeof h);
            if (h.magic != TGIQ_MAGIC || h.len > 256u) {
                /* Resync by sliding 1 byte */
                memmove(rxbuf, rxbuf + 1, *rxlen - 1);
                (*rxlen)--;
                continue;
            }
            if (*rxlen < sizeof h + h.len) break;
            const uint8_t *pl = rxbuf + sizeof h;
            if (h.type == TGIQ_CMD_BYE) {
                return -1;
            } else if (h.type == TGIQ_CMD_PING && h.len >= sizeof(tgiq_cmd_ping_t)) {
                tgiq_cmd_ping_t cp;
                memcpy(&cp, pl, sizeof cp);
                tgiq_pkt_pong_t pong = { .t_client_us = cp.t_client_us, .t_goggles_us = now_us() };
                if (send_pkt(wfd, is_sock, TGIQ_PKT_PONG, 0, &pong, sizeof pong, ctx->stop_flag) < 0) return -1;
            } else if (h.type == TGIQ_CMD_QUIET && h.len >= sizeof(tgiq_cmd_quiet_t)) {
                tgiq_cmd_quiet_t cq;
                memcpy(&cq, pl, sizeof cq);
                const uint32_t q = cq.flags & (TGIQ_QUIET_IQ | TGIQ_QUIET_LOG);
                if ((ctx->quiet & TGIQ_QUIET_LOG) && !(q & TGIQ_QUIET_LOG)) ctx->log_pos = iq_log_backlog_start();
                ctx->quiet = q;
            } else if (h.type == TGIQ_CMD_LOGREC && h.len >= sizeof(tgiq_cmd_logrec_t)) {
                tgiq_cmd_logrec_t cl;
                memcpy(&cl, pl, sizeof cl);
                const int rc = log_rec_set(cl.mask & LOGREC_SETTABLE, cl.value);
                fprintf(stderr, "open_ofdm_iq: Record Logs set mask=0x%x value=0x%x%s\n", cl.mask, cl.value, rc ? " (dev.conf write failed)" : "");
                if (send_logrec_state(wfd, is_sock, rc ? 1u : 0u, ctx->stop_flag) < 0) return -1;
            } else if (h.type == TGIQ_CMD_PULL_LOGS && h.len >= sizeof(tgiq_cmd_pull_t)) {
                tgiq_cmd_pull_t cp;
                memcpy(&cp, pl, sizeof cp);
                pthread_mutex_lock(&ctx->mu);
                ctx->req_pull = 0x80000000u | (cp.flags & 0xffffu);
                pthread_mutex_unlock(&ctx->mu);
            } else if (ctx->video_mode && (h.type == TGIQ_CMD_TUNE || h.type == TGIQ_CMD_GAIN || h.type == TGIQ_CMD_MODE)) {
                pthread_mutex_lock(&ctx->mu);
                ctx->req_send_info = 1;          /* refused: the unchanged INFO (flag TGIQ_INFO_F_VIDEO) says why */
                pthread_mutex_unlock(&ctx->mu);
            } else if (h.type == TGIQ_CMD_TUNE && h.len >= sizeof(tgiq_cmd_tune_t)) {
                tgiq_cmd_tune_t ct;
                memcpy(&ct, pl, sizeof ct);
                if (ct.freq_mhz >= TG_OPEN_OFDM_MIN_FREQ && ct.freq_mhz <= TG_OPEN_OFDM_MAX_FREQ) {
                    pthread_mutex_lock(&ctx->mu);
                    ctx->req_freq_mhz = (int)ct.freq_mhz;
                    ctx->req_reopen   = 1;
                    pthread_mutex_unlock(&ctx->mu);
                }
            } else if (h.type == TGIQ_CMD_GAIN && h.len >= sizeof(tgiq_cmd_gain_t)) {
                tgiq_cmd_gain_t cg;
                memcpy(&cg, pl, sizeof cg);
                int g = cg.gain_db < RADIO_GAIN_MIN ? RADIO_GAIN_MIN
                      : cg.gain_db > RADIO_GAIN_MAX ? RADIO_GAIN_MAX : (int)cg.gain_db;
                pthread_mutex_lock(&ctx->mu);
                ctx->req_gain_db = g;
                int new_fast = cg.fast_agc ? 1 : 0;
                if (new_fast != ctx->cur_fast_agc && OFDM_N3) {
                    ctx->req_fast_agc = new_fast;
                    ctx->req_reopen   = 1;
                } else {
                    ctx->cur_fast_agc = new_fast;
                    ctx->cur_gain_db  = g;
                    radio_gain(g);
                    ctx->req_send_info = 1;
                }
                pthread_mutex_unlock(&ctx->mu);
            } else if (h.type == TGIQ_CMD_MODE && h.len >= sizeof(tgiq_cmd_mode_t)) {
                tgiq_cmd_mode_t cm;
                memcpy(&cm, pl, sizeof cm);
                if (cm.mode_id < TGIQ_MODE_COUNT) {
                    pthread_mutex_lock(&ctx->mu);
                    ctx->req_mode_id  = (int)cm.mode_id;
                    ctx->req_ant_mask = (int)cm.ant_mask;
                    ctx->req_reopen   = 1;
                    pthread_mutex_unlock(&ctx->mu);
                }
            }
            const size_t consumed = sizeof h + h.len;
            memmove(rxbuf, rxbuf + consumed, *rxlen - consumed);
            *rxlen -= consumed;
        }
    }
    return 0;
}

static void accept_new_clients(iq_cap_ctx_t *ctx) {
    handle_udp_discovery(ctx);

    pthread_mutex_lock(&ctx->mu);
    const int has_client = (ctx->client_kind != IQ_CLIENT_NONE);
    pthread_mutex_unlock(&ctx->mu);
    if (has_client) return;
    announce(ctx);

    /* 1. Check Tinkerglass USB-C Link Stream (`run/open_ofdm/stream.sock`) */
    if (ctx->ls_stream >= 0) {
        int sfd = tg_stream_accept(ctx->ls_stream, 0);
        if (sfd >= 0) {
            tune_socket(sfd, 0);
            pthread_mutex_lock(&ctx->mu);
            ctx->client_kind = IQ_CLIENT_STREAM;
            ctx->client_rfd  = sfd;
            ctx->client_wfd  = sfd;
            snprintf(ctx->client_desc, sizeof ctx->client_desc, "USB-C LINK STREAM");
            ctx->rd = ctx->wr;
            ctx->quiet = TGIQ_QUIET_DEFAULT;
            ctx->sent_frames = 0;
            ctx->sent_samples = 0;
            ctx->sent_bytes = 0;
            ctx->host_drops = 0;
            ctx->req_send_info = 2; /* send HELLO */
            ctx->log_pos = iq_log_backlog_start();
            iq_diag_set_clients(1);
            pthread_mutex_unlock(&ctx->mu);
            fprintf(stderr, "open_ofdm_iq: phone connected via USB-C Link stream\n");
            return;
        }
    }

    /* 2. Legacy Tinkerglass v0.4.0 FunctionFS raw bulk (/dev/usb-ffs/tgv/ep1 & ep2): only with OFDM_IQ_FFS=1.
     * Its probe read blocks for ever once the endpoint is up (FunctionFS ignores O_NONBLOCK there), which
     * stopped every later accept; the endpoints also belong to the video interface other mods use. */
    static int ffs_ok = -1;
    if (ffs_ok < 0) { const char *e = getenv("OFDM_IQ_FFS"); ffs_ok = e && e[0] == '1'; }
    if (ffs_ok && access("/dev/usb-ffs/tgv/ep2", F_OK) == 0 && access("/dev/usb-ffs/tgv/ep1", F_OK) == 0) {
        int rfd = open("/dev/usb-ffs/tgv/ep1", O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        int wfd = rfd >= 0 ? open("/dev/usb-ffs/tgv/ep2", O_WRONLY | O_NONBLOCK | O_CLOEXEC) : -1;
        if (rfd >= 0 && wfd >= 0) {
            uint8_t probe[64];
            ssize_t pn = read(rfd, probe, sizeof probe);
            if (pn >= (ssize_t)sizeof(tgiq_pkt_hdr_t)) {
                tgiq_pkt_hdr_t ph;
                memcpy(&ph, probe, sizeof ph);
                if (ph.magic == TGIQ_MAGIC) {
                    pthread_mutex_lock(&ctx->mu);
                    ctx->client_kind = IQ_CLIENT_USBFFS;
                    ctx->client_rfd  = rfd;
                    ctx->client_wfd  = wfd;
                    snprintf(ctx->client_desc, sizeof ctx->client_desc, "USB-C BULK");
                    ctx->rd = ctx->wr;
                    ctx->quiet = TGIQ_QUIET_DEFAULT;
                    ctx->sent_frames = 0;
                    ctx->sent_samples = 0;
                    ctx->sent_bytes = 0;
                    ctx->host_drops = 0;
                    ctx->req_send_info = 2;
                    ctx->log_pos = iq_log_backlog_start();
            iq_diag_set_clients(1);
                    pthread_mutex_unlock(&ctx->mu);
                    fprintf(stderr, "open_ofdm_iq: phone connected via USB-C FunctionFS bulk\n");
                    return;
                }
            }
        }
        if (wfd >= 0) close(wfd);
        if (rfd >= 0) close(rfd);
    }

    /* 3. Check TCP listener (`:47820`) */
    if (ctx->ls_tcp >= 0) {
        struct sockaddr_in peer;
        socklen_t plen = sizeof peer;
        int cfd = accept4(ctx->ls_tcp, (struct sockaddr *)&peer, &plen, SOCK_CLOEXEC);
        if (cfd >= 0) {
            tune_socket(cfd, 1);
            char ip[INET_ADDRSTRLEN] = "phone";
            inet_ntop(AF_INET, &peer.sin_addr, ip, sizeof ip);
            pthread_mutex_lock(&ctx->mu);
            ctx->client_kind = IQ_CLIENT_TCP;
            ctx->client_rfd  = cfd;
            ctx->client_wfd  = cfd;
            snprintf(ctx->client_desc, sizeof ctx->client_desc, "TCP %s", ip);
            ctx->rd = ctx->wr;
            ctx->quiet = TGIQ_QUIET_DEFAULT;
            ctx->sent_frames = 0;
            ctx->sent_samples = 0;
            ctx->sent_bytes = 0;
            ctx->host_drops = 0;
            ctx->req_send_info = 2; /* send HELLO */
            ctx->log_pos = iq_log_backlog_start();
            iq_diag_set_clients(1);
            pthread_mutex_unlock(&ctx->mu);
            fprintf(stderr, "open_ofdm_iq: phone connected via TCP from %s:%u\n", ip, ntohs(peer.sin_port));
            return;
        }
    }
}

static void iq_drop_client(iq_cap_ctx_t *ctx, const char *why) {
    pthread_mutex_lock(&ctx->mu);
    if (why) fprintf(stderr, "open_ofdm_iq: %s (%s): sent %llu frames, %.1f MB, dropped %llu\n", why, ctx->client_desc,
                     (unsigned long long)ctx->sent_frames, (double)ctx->sent_bytes / 1e6, (unsigned long long)ctx->host_drops);
    close_client_locked(ctx);
    pthread_mutex_unlock(&ctx->mu);
}

/* every 2 s in the log: what the radio delivers and what reaches the client */
static void iq_log_stats(iq_cap_ctx_t *ctx, uint64_t *last_frames) {
    pthread_mutex_lock(&ctx->mu);
    const uint64_t rf = __atomic_load_n(&ctx->radio_frames, __ATOMIC_RELAXED);
    const uint32_t queued = __atomic_load_n(&ctx->wr, __ATOMIC_ACQUIRE) - ctx->rd;
    char desc[64];
    snprintf(desc, sizeof desc, "%s", ctx->client_kind != IQ_CLIENT_NONE ? ctx->client_desc : "none");
    const uint64_t sf = ctx->sent_frames, hd = ctx->host_drops, rl = ctx->radio_lost;
    const double mbps = ctx->tx_mbps;
    const uint32_t pk = ctx->last_peak;
    const int fq = ctx->cur_freq_mhz;
    pthread_mutex_unlock(&ctx->mu);
    fprintf(stderr, "open_ofdm_iq: %s%d MHz radio %llu frames (+%llu) peak %u lost %llu | client %s: sent %llu frames %.1f MB/s queued %u dropped %llu\n",
            ctx->video_mode ? "video+IQ " : "", fq, (unsigned long long)rf, (unsigned long long)(rf - *last_frames), pk,
            (unsigned long long)rl, desc, (unsigned long long)sf, mbps * 1.048576, queued, (unsigned long long)hd);
    *last_frames = rf;
}

static void *iq_writer_thread(void *arg) {
    iq_cap_ctx_t *ctx = (iq_cap_ctx_t *)arg;
    pthread_setname_np(pthread_self(), "oo_iq_tx");

    uint8_t rxbuf[512];
    size_t  rxlen = 0;
    uint64_t last_stat_us = now_us(), last_log_us = last_stat_us, last_frames = 0;
    uint64_t bw_t0 = last_stat_us;
    uint64_t bw_bytes0 = 0;
    char *logbuf = (char *)malloc(4096);
    uint8_t *pullbuf = (uint8_t *)malloc(40 * 1024);
    iq_slot_t *local_slot = (iq_slot_t *)malloc(sizeof *local_slot);
    if (!local_slot || !logbuf || !pullbuf) { free(local_slot); free(logbuf); free(pullbuf); return NULL; }

    while (!*(ctx->stop_flag)) {
        if (now_us() - last_log_us >= 2000000u) {
            last_log_us = now_us();
            iq_log_stats(ctx, &last_frames);
        }
        accept_new_clients(ctx);

        pthread_mutex_lock(&ctx->mu);
        if (ctx->client_kind == IQ_CLIENT_NONE) {
            pthread_mutex_unlock(&ctx->mu);
            if (ctx->pull) { iq_pull_free(ctx->pull); ctx->pull = NULL; }
            rxlen = 0;
            usleep(25000);
            continue;
        }

        const int ckind   = ctx->client_kind;
        const int rfd     = ctx->client_rfd;
        const int wfd     = ctx->client_wfd;
        const int is_sock = (ckind == IQ_CLIENT_TCP || ckind == IQ_CLIENT_STREAM);
        int send_info     = ctx->req_send_info;
        ctx->req_send_info = 0;
        tgiq_info_t info;
        if (send_info) build_info_pkt(ctx, &info);

        /* nothing to send: wait for a frame (or 20 ms, for commands, STAT and the log) */
        uint32_t want_pull = ctx->req_pull;
        ctx->req_pull = 0;
        if (!send_info && !ctx->pull && !want_pull && ctx->rd == __atomic_load_n(&ctx->wr, __ATOMIC_ACQUIRE) && ((ctx->quiet & TGIQ_QUIET_LOG) || !iq_log_pending(ctx->log_pos))) {
            struct timespec ts;
            clock_gettime(CLOCK_REALTIME, &ts);
            ts.tv_nsec += 20000000L;
            if (ts.tv_nsec >= 1000000000L) { ts.tv_nsec -= 1000000000L; ts.tv_sec++; }
            pthread_cond_timedwait(&ctx->cv, &ctx->mu, &ts);
            if (ctx->req_send_info && !send_info) {
                send_info = ctx->req_send_info;
                ctx->req_send_info = 0;
                build_info_pkt(ctx, &info);
            }
        }
        pthread_mutex_unlock(&ctx->mu);

        /* single producer / single consumer: the copy runs without the lock, so the radio never waits for it */
        int have_frame = 0;
        if (ctx->rd != __atomic_load_n(&ctx->wr, __ATOMIC_ACQUIRE)) {
            const iq_slot_t *src = &ctx->ring[ctx->rd % IQ_RING_SLOTS];
            local_slot->len = src->len;
            if (!(ctx->quiet & TGIQ_QUIET_IQ)) memcpy(local_slot->data, src->data, src->len);   /* quiet: dropped unread */
            __atomic_store_n(&ctx->rd, ctx->rd + 1u, __ATOMIC_RELEASE);
            have_frame = 1;
        }

        if (poll_client_commands(ctx, rfd, wfd, is_sock, rxbuf, &rxlen) < 0) {
            iq_drop_client(ctx, "phone client disconnected");
            rxlen = 0;
            continue;
        }

        if (send_info) {
            const uint16_t ptype = (send_info == 2) ? TGIQ_PKT_HELLO : TGIQ_PKT_INFO;
            if (send_pkt(wfd, is_sock, ptype, ctx->video_mode ? TGIQ_INFO_F_VIDEO : 0u, &info, sizeof info, ctx->stop_flag) < 0) {
                iq_drop_client(ctx, "write failed (info)");
                rxlen = 0;
                continue;
            }
            if (ptype == TGIQ_PKT_HELLO) {
                tgiq_session_t ses;
                iq_diag_session(&ses);
                if (send_pkt(wfd, is_sock, TGIQ_PKT_SESSION, 0, &ses, sizeof ses, ctx->stop_flag) < 0
                    || send_logrec_state(wfd, is_sock, 0, ctx->stop_flag) < 0) {
                    iq_drop_client(ctx, "write failed (session)");
                    rxlen = 0;
                    continue;
                }
            }
            bw_t0 = now_us();
            bw_bytes0 = 0;
        }

        if (have_frame && !(ctx->quiet & TGIQ_QUIET_IQ)) {
            const struct iqp_frame_hdr *fh = (const struct iqp_frame_hdr *)local_slot->data;
            const uint16_t n_samp = fh->n;
            if (send_pkt(wfd, is_sock, TGIQ_PKT_IQ_FRAME, 0,
                         local_slot->data, local_slot->len, ctx->stop_flag) < 0) {
                iq_drop_client(ctx, "write failed, closing phone client");
                rxlen = 0;
                continue;
            }
            pthread_mutex_lock(&ctx->mu);
            ctx->sent_frames++;
            ctx->sent_samples += n_samp;
            ctx->sent_bytes   += local_slot->len + sizeof(tgiq_pkt_hdr_t);
            pthread_mutex_unlock(&ctx->mu);
        }

        /* rate, STAT (5 Hz) and the log: also while no frame comes, so the client sees why */
        const uint64_t now = now_us();
        int do_stat = 0;
        tgiq_stat_t st;
        pthread_mutex_lock(&ctx->mu);
        if (now - bw_t0 >= 400000u) {
            const uint64_t db = ctx->sent_bytes - bw_bytes0;
            ctx->tx_mbps = ((double)db / (1024.0 * 1024.0)) / ((double)(now - bw_t0) * 1e-6);
            bw_t0 = now;
            bw_bytes0 = ctx->sent_bytes;
        }
        if (now - last_stat_us >= 200000u) {
            last_stat_us = now;
            do_stat = 1;
            st = (tgiq_stat_t){
                .total_frames    = ctx->sent_frames,
                .total_samples   = ctx->sent_samples,
                .total_bytes     = ctx->sent_bytes,
                .radio_ring_lost = ctx->radio_lost,
                .host_ring_drops = ctx->host_drops,
                .ant_pwr         = { ctx->ant_pwr[0], ctx->ant_pwr[1], ctx->ant_pwr[2], ctx->ant_pwr[3] },
                .cur_gain_db     = ctx->cur_gain_db,
                .last_peak       = ctx->last_peak
            };
        }
        pthread_mutex_unlock(&ctx->mu);
        static uint64_t last_logrec_us;
        if (do_stat && now - last_logrec_us >= 2000000u) {
            last_logrec_us = now;
            if (send_logrec_state(wfd, is_sock, 0, ctx->stop_flag) < 0) {
                iq_drop_client(ctx, "write failed (logrec)");
                rxlen = 0;
                continue;
            }
        }
        if (do_stat && send_pkt(wfd, is_sock, TGIQ_PKT_STAT, 0, &st, sizeof st, ctx->stop_flag) < 0) {
            iq_drop_client(ctx, "write failed (stat)");
            rxlen = 0;
            continue;
        }
        const size_t ln = (ctx->quiet & TGIQ_QUIET_LOG) ? 0 : iq_log_take(&ctx->log_pos, logbuf, 4096);
        if (ln && send_pkt(wfd, is_sock, TGIQ_PKT_LOG, 0, logbuf, (uint32_t)ln, ctx->stop_flag) < 0) {
            iq_drop_client(ctx, "write failed (log)");
            rxlen = 0;
            continue;
        }

        /* log pull: one file packet per round, between IQ frames */
        if (want_pull && picture_live()) {
            /* never compete with flying: refused while pictures come (PULL_DONE, flag TGIQ_PULL_F_REFUSED_LIVE, 0 files) */
            if (ctx->pull) { iq_pull_free(ctx->pull); ctx->pull = NULL; }
            const tgiq_pull_done_t rd = { 0, 0, 0 };
            fprintf(stderr, "open_ofdm_iq: log pull refused: a live picture is on the screen\n");
            if (send_pkt(wfd, is_sock, TGIQ_PKT_PULL_DONE, TGIQ_PULL_F_REFUSED_LIVE, &rd, sizeof rd, ctx->stop_flag) < 0) {
                iq_drop_client(ctx, "write failed (log pull)");
                rxlen = 0;
                continue;
            }
        } else if (want_pull) {
            if (ctx->pull) iq_pull_free(ctx->pull); /* a new request restarts */
            ctx->pull = iq_pull_begin(want_pull & 0xffffu);
        }
        if (ctx->pull) {
            uint32_t plen = 0;
            const int ptype = iq_pull_next(ctx->pull, pullbuf, 40 * 1024, &plen);
            if (ptype == 0) {
                iq_pull_free(ctx->pull);
                ctx->pull = NULL;
            } else if (send_pkt(wfd, is_sock, (uint16_t)ptype, 0, pullbuf, plen, ctx->stop_flag) < 0) {
                iq_drop_client(ctx, "write failed (log pull)");
                iq_pull_free(ctx->pull);
                ctx->pull = NULL;
                rxlen = 0;
                continue;
            }
        }
    }

    if (ctx->pull) { iq_pull_free(ctx->pull); ctx->pull = NULL; }
    free(pullbuf);
    free(local_slot);
    free(logbuf);
    return NULL;
}

static int iq_est_dbm(uint32_t peak, int gain_db) {
    return (int)(-95.0 + 20.0 * log10(peak > 1u ? (double)peak : 1.0) - (double)gain_db);
}

static void draw_iq_dashboard(iq_cap_ctx_t *ctx, const char *headline, hud_color_t tone,
                              const char *subline, const char *ip_hint) {
    if (!ctx->screen_ok) {
        if (screen_open(1280, 720, iq_screen_wait) == 0) ctx->screen_ok = 1;
        else return;
    }
    screen_buf_t *b = screen_get();
    if (!b) return;

    pthread_mutex_lock(&ctx->mu);
    const int freq        = ctx->cur_freq_mhz;
    const int gain        = ctx->cur_gain_db;
    const int mode_id     = ctx->cur_mode_id;
    const int connected   = (ctx->client_kind != IQ_CLIENT_NONE);
    const uint32_t peak   = ctx->last_peak;
    const uint64_t bytes  = ctx->sent_bytes;
    const uint64_t rlost  = ctx->radio_lost;
    const uint64_t hdrops = ctx->host_drops;
    const double mbps     = ctx->tx_mbps;
    uint32_t apwr[4]      = { ctx->ant_pwr[0], ctx->ant_pwr[1], ctx->ant_pwr[2], ctx->ant_pwr[3] };
    char cdesc[64];
    snprintf(cdesc, sizeof cdesc, "%s", ctx->client_desc);
    const int port        = ctx->tcp_port;
    pthread_mutex_unlock(&ctx->mu);

    const int W = 1280, H = 720, S = b->stride;
    uint8_t *Y = b->y, *UV = b->uv;
    const int px = 24, pw = W - 2 * px, ix = px + 30, iw = pw - 60;
    const int ch = ofdm_ch_index(freq);
    const char *label = ch < 0 ? "CH" : OFDM_CH[ch].label;
    char t[160];

    hud_fill(Y, UV, W, H, S, 0, 0, W, H, HUD_BG);

    /* Top status bar */
    hud_fill(Y, UV, W, H, S, 0, 0, W, 40, HUD_BAR);
    hud_text(Y, W, H, S, 14, 10, 3, "OPENOFDM", 235);
    hud_text_c(Y, UV, W, H, S, 188, 13, 2, "PURE IQ CAPTURE MODE", HUD_AMBER);
    snprintf(t, sizeof t, "PORT :%d", port);
    hud_text(Y, W, H, S, W - 14 - hud_text_w(t, 2), 13, 2, t, 150);

    /* Main panel with cyan accent rules */
    hud_fill(Y, UV, W, H, S, px, 40, pw, H - 40, HUD_PANEL);
    hud_fill(Y, UV, W, H, S, px, 40, 2, H - 40, HUD_CYAN);
    hud_fill(Y, UV, W, H, S, px + pw - 2, 40, 2, H - 40, HUD_CYAN);

    /* Channel + Frequency + Format */
    hud_text(Y, W, H, S, ix, 66, 8, label, 235);
    snprintf(t, sizeof t, "%d MHZ", freq);
    hud_text(Y, W, H, S, ix + hud_text_w(label, 8) + 28, 74, 3, t, 235);
    hud_text(Y, W, H, S, ix + hud_text_w(label, 8) + 28, 108, 2, mode_short_name(mode_id), 170);

    /* 4-step pipeline progress bar: RADIO -> IQ RING -> PHONE LINK -> STREAMING */
    const int dbm = iq_est_dbm(peak, gain);
    const int steps = headline ? (connected ? 4 : peak > 0 ? 2 : 1) : 0;
    hud_fill(Y, UV, W, H, S, ix, 152, iw, 20, HUD_WHITE);
    if (steps) hud_fill(Y, UV, W, H, S, ix, 152, iw * steps / 4, 20, connected ? HUD_GREEN : HUD_AMBER);
    static const char *const st_names[4] = { "RADIO", "IQ RING", "PHONE LINK", "STREAMING" };
    for (int i = 0; i < 4; i++) {
        const int sx = ix + iw * (i + 1) / 4;
        hud_text(Y, W, H, S, sx - hud_text_w(st_names[i], 2) - 6, 182, 2, st_names[i], i < steps ? 235 : 90);
    }

    /* Headline & connection status */
    if (connected) {
        snprintf(t, sizeof t, "STREAMING TO PHONE (%s)  |  %.1f MB/S", cdesc, mbps);
        hud_text_c(Y, UV, W, H, S, ix, 224, 3, t, HUD_GREEN);
        snprintf(t, sizeof t, "SENT %.1f MB   RADIO LOST %llu   NET DROPS %llu",
                 (double)bytes / (1024.0 * 1024.0),
                 (unsigned long long)rlost, (unsigned long long)hdrops);
        hud_text(Y, W, H, S, ix, 266, 2, t, 235);
    } else {
        hud_text_c(Y, UV, W, H, S, ix, 224, 3,
                   headline ? headline : "WAITING FOR PHONE RECORDER", tone);
        if (subline) {
            hud_text(Y, W, H, S, ix, 264, 2, subline, 235);
        } else {
            if (g_iq_net) snprintf(t, sizeof t, "PLUG USB-C TO PHONE OR CONNECT WIFI (%s)", ip_hint);
            else snprintf(t, sizeof t, "PLUG USB-C TO PHONE OR COMPUTER");
            hud_text(Y, W, H, S, ix, 264, 2, t, 210);
        }
    }

    /* Live RF Signal & 4-Antenna Power meters */
    if (peak > 0) {
        const int lvl = hud_signal_bars(dbm);
        hud_text(Y, W, H, S, ix, 324, 2, "SIGNAL", 150);
        for (int i = 0; i < 5; i++) {
            const int bh = 10 + i * 7;
            hud_fill(Y, UV, W, H, S, ix + 100 + i * 14, 346 - bh, 9, bh, i < lvl ? HUD_GREEN : HUD_LINE);
        }
        snprintf(t, sizeof t, "%d DBM   GAIN %d DB   PEAK %u", dbm, gain, (unsigned)peak);
        hud_text(Y, W, H, S, ix + 190, 324, 2, t, 235);

        uint32_t max_p = 1u;
        for (int a = 0; a < 4; a++) if (apwr[a] > max_p) max_p = apwr[a];
        for (int a = 0; a < 4; a++) {
            const int ay = 378 + a * 34;
            snprintf(t, sizeof t, "ANT %d", a + 1);
            hud_text(Y, W, H, S, ix, ay + 3, 2, t, 170);
            const int bw_max = 360;
            const int fill = (int)((uint64_t)apwr[a] * (uint64_t)bw_max / (uint64_t)max_p);
            hud_fill(Y, UV, W, H, S, ix + 90, ay, bw_max, 20, HUD_BAR);
            if (fill > 0) hud_fill(Y, UV, W, H, S, ix + 90, ay, fill, 20, HUD_CYAN);
            snprintf(t, sizeof t, "%u", (unsigned)apwr[a]);
            hud_text(Y, W, H, S, ix + 470, ay + 3, 2, t, 150);
        }
    }

    /* Footer controls */
    hud_fill(Y, UV, W, H, S, ix, H - 58, iw, 2, HUD_LINE);
    hud_text(Y, W, H, S, ix, H - 40, 2,
             "UP/DOWN STEP CHANNEL   PHONE APP CONTROLS CHANNEL/GAIN/FORMAT/RECORD   BACK EXIT", 150);
    screen_push(b);
}

int run_iq_capture(int freq_mhz, int band_sel, int gain_db, const char *hook_path,
                   const ofdm_settings_t *set, volatile int *stop_flag) {
    g_iq_stop_ptr = stop_flag;

    const char *run_dir = getenv("TG_RUN_DIR");
    if (run_dir && run_dir[0] && !isatty(STDERR_FILENO)) {
        char logp[256];
        snprintf(logp, sizeof logp, "%s/%s", run_dir, TG_OPEN_OFDM_LOG_FILE);
        if (freopen(logp, "a", stderr)) setvbuf(stderr, NULL, _IOLBF, 0);
    }
    iq_log_tee_start();
    ofdm_log_session(stderr, time(NULL));

    char lockp[256];
    snprintf(lockp, sizeof lockp, "%s/view.lock", (run_dir && run_dir[0]) ? run_dir : "/tmp");
    int lock_fd = open(lockp, O_CREAT | O_RDWR | O_CLOEXEC, 0666);
    if (lock_fd >= 0 && one_view(lock_fd) < 0) {
        fprintf(stderr, "open_ofdm_iq: another OpenOFDM instance is already running\n");
        close(lock_fd);
        return 1;
    }

    iq_cap_ctx_t ctx;
    memset(&ctx, 0, sizeof ctx);
    ctx.stop_flag    = stop_flag;
    ctx.tcp_port     = (set && set->iq_port > 1024 && set->iq_port < 65535) ? set->iq_port : TGIQ_DEFAULT_PORT;
    ctx.ls_tcp       = -1;
    ctx.ls_udp       = -1;
    ctx.ls_stream    = -1;
    ctx.client_rfd   = -1;
    ctx.quiet        = TGIQ_QUIET_DEFAULT;
    ctx.client_wfd   = -1;
    ctx.cur_freq_mhz = freq_mhz;
    ctx.cur_gain_db  = gain_db;
    ctx.cur_fast_agc = set ? set->iq_fast_gain : 1;
    ctx.cur_mode_id  = (set && set->iq_format >= 0 && set->iq_format < TGIQ_MODE_COUNT)
                     ? set->iq_format
                     : (band_sel == OFDM_BAND_NARROW ? TGIQ_MODE_NARROW_20M : TGIQ_MODE_WIDE_27M_MRC);
    ctx.cur_ant_mask = RADIO_ALL;
    ctx.req_freq_mhz = ctx.cur_freq_mhz;
    ctx.req_gain_db  = ctx.cur_gain_db;
    ctx.req_fast_agc = ctx.cur_fast_agc;
    ctx.req_mode_id  = ctx.cur_mode_id;
    ctx.req_ant_mask = ctx.cur_ant_mask;
    pthread_mutex_init(&ctx.mu, NULL);
    pthread_cond_init(&ctx.cv, NULL);

    ctx.ring = (iq_slot_t *)calloc(IQ_RING_SLOTS, sizeof(iq_slot_t));
    if (!ctx.ring) {
        if (lock_fd >= 0) close(lock_fd);
        return 1;
    }

    pthread_t key_th;
    const int key_ok = (pthread_create(&key_th, NULL, iq_key_thread, &ctx) == 0);

    const struct sched_param sp = { .sched_priority = 7 };
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) setpriority(PRIO_PROCESS, 0, -10);

    char ip_hint[128] = "192.168.4.1";
    probe_local_ips(ip_hint, sizeof ip_hint);
    draw_iq_dashboard(&ctx, "STARTING RADIO FOR IQ CAPTURE", HUD_WHITE, "Loading Sparrow2 receive hook...", ip_hint);
    write_ready_marker();

    char detail[96];
    snprintf(detail, sizeof detail, "IQ Capture %s %d MHz", ofdm_ch_label(freq_mhz), freq_mhz);
    write_iq_home_status("amber", "IQ Capture", detail, 1);

    int loaded_here = 0;
    if (s2_radio_present()) radio_stock(1);
    if (!radio_hooked()) {
        fprintf(stderr, "open_ofdm_iq: loading Sparrow2 receive hook from %s\n", hook_path);
        int hooked = -1;
        for (int t = 1; t <= 3 && !*stop_flag && (hooked = radio_load(hook_path, stop_flag)) < 0; t++) {
            fprintf(stderr, "open_ofdm_iq: failed to load hook (try %d/3)\n", t);
        }
        if (hooked < 0) {
            draw_iq_dashboard(&ctx, "RADIO DID NOT START", HUD_RED, "Press BACK and reopen IQ Capture", ip_hint);
            for (int ms = 0; ms < 2000 && !*stop_flag; ms += 50) usleep(50000);
            (void)viewer_radio_back();
            goto cleanup;
        }
        loaded_here = 1;
        draw_iq_dashboard(&ctx, "PARKING STOCK O4 SEARCH", HUD_WHITE, "Preparing gapless IQ ring...", ip_hint);
        if (radio_park(8000, stop_flag) < 0) {
            (void)viewer_radio_back();
            goto cleanup;
        }
    } else if (run_dir && run_dir[0]) {
        loaded_here = 1;
    }

    if (radio_open() < 0) {
        draw_iq_dashboard(&ctx, "RADIO USB OPEN FAILED", HUD_RED, "Press BACK and restart goggles if needed", ip_hint);
        for (int ms = 0; ms < 2000 && !*stop_flag; ms += 50) usleep(50000);
        if (loaded_here) (void)viewer_radio_back();
        goto cleanup;
    }

    /* Open USB-C Link stream + TCP + UDP discovery listeners */
    ctx.ls_stream = tg_stream_listen("open_ofdm");
    ctx.ls_tcp    = open_tcp_listener(ctx.tcp_port);
    ctx.ls_udp    = open_udp_discovery(TGIQ_DISC_PORT);
    fprintf(stderr, "open_ofdm_iq: listeners stream_fd=%d tcp_fd=%d(:%d) udp_fd=%d(:%d)\n",
            ctx.ls_stream, ctx.ls_tcp, ctx.tcp_port, ctx.ls_udp, TGIQ_DISC_PORT);

    pthread_t tx_th;
    const int tx_ok = (pthread_create(&tx_th, NULL, iq_writer_thread, &ctx) == 0);

    uint64_t last_ui_us = 0, last_ip_us = 0;

    while (!*stop_flag) {
        viewer_analog_round();
        int ants = RADIO_ALL;
        uint32_t rflags = 0, rate_hz = RADIO_RATE_OFDM27, exp_fmt = IQP_FMT_IQ66_27M;

        pthread_mutex_lock(&ctx.mu);
        ctx.req_reopen   = 0;
        ctx.cur_freq_mhz = ctx.req_freq_mhz;
        ctx.cur_gain_db  = ctx.req_gain_db;
        ctx.cur_fast_agc = ctx.req_fast_agc;
        ctx.cur_mode_id  = ctx.req_mode_id;
        ctx.cur_ant_mask = ctx.req_ant_mask;
        mode_radio_params(ctx.cur_mode_id, ctx.cur_fast_agc, ctx.cur_ant_mask,
                          &ants, &rflags, &rate_hz, &exp_fmt);
        ctx.cur_rate_hz  = rate_hz;
        ctx.cur_iqp_fmt  = exp_fmt;
        ctx.cur_rflags   = rflags;
        const int tune_mhz = ctx.cur_freq_mhz;
        const int tune_gain = ctx.cur_gain_db;
        pthread_mutex_unlock(&ctx.mu);

#if TG_TUNE_LAYOUT == 2 && !TG_CAPS_WIDE
        (void)radio_n3_filter(ctx.cur_mode_id != TGIQ_MODE_NARROW_20M);
#endif
        radio_gain(tune_gain);
        if (radio_tune(tune_mhz) < 0) {
            fprintf(stderr, "open_ofdm_iq: radio_tune(%d) failed\n", tune_mhz);
            usleep(200000);
            continue;
        }
        if (radio_start(ants, rflags) < 0) {
            fprintf(stderr, "open_ofdm_iq: radio_start(ants=0x%x, flags=0x%08x) failed\n", ants, (unsigned)rflags);
            usleep(200000);
            continue;
        }

        fprintf(stderr, "open_ofdm_iq: streaming %s %d MHz mode=%d (%s) gain=%d dB flags=0x%08x\n",
                ofdm_ch_label(tune_mhz), tune_mhz, ctx.cur_mode_id,
                mode_short_name(ctx.cur_mode_id), tune_gain, (unsigned)rflags);

        int first_seen = 0;
        while (!*stop_flag) {
            /* Check hardware UP/DOWN channel step */
            const int d = __atomic_exchange_n(&ctx.ch_delta, 0, __ATOMIC_RELAXED);
            if (d != 0) {
                int idx = ofdm_ch_index(ctx.cur_freq_mhz);
                if (idx < 0) idx = 0;
                idx = (idx + d) % OFDM_NUM_CH;
                if (idx < 0) idx += OFDM_NUM_CH;
                pthread_mutex_lock(&ctx.mu);
                ctx.req_freq_mhz = OFDM_CH[idx].freq_mhz;
                ctx.req_reopen   = 1;
                pthread_mutex_unlock(&ctx.mu);
            }

            pthread_mutex_lock(&ctx.mu);
            const int reopen = ctx.req_reopen;
            pthread_mutex_unlock(&ctx.mu);
            if (reopen) break;

            radio_frame_t *f = radio_next(200);
            if (!f) {
                radio_stats_t rst;
                radio_stats(&rst);
                if (rst.failed) {
                    fprintf(stderr, "open_ofdm_iq: radio stream stalled, restarting\n");
                    break;
                }
            } else {
                const uint8_t actual_fmt = f->u.h.fmt & IQP_FMT_MASK;
                const uint32_t plen = iqp_payload_bytes(f->u.h.fmt, f->u.h.n);
                const uint32_t flen = (uint32_t)sizeof(struct iqp_frame_hdr) + plen;
                radio_stats_t rst;
                radio_stats(&rst);

                pthread_mutex_lock(&ctx.mu);
                ctx.last_peak  = f->u.h.peak;
                ctx.radio_lost = rst.ring_lost;
                ctx.cur_hw27   = rst.hw27;
                for (int a = 0; a < 4; a++) ctx.ant_pwr[a] = rst.ant_pwr[a];
                if (!first_seen) {
                    first_seen = 1;
                    ctx.cur_iqp_fmt = actual_fmt;
                    if (ctx.client_kind != IQ_CLIENT_NONE && !ctx.req_send_info) {
                        ctx.req_send_info = 1;
                    }
                }
                __atomic_fetch_add(&ctx.radio_frames, 1u, __ATOMIC_RELAXED);
                if (ctx.client_kind != IQ_CLIENT_NONE && flen <= RADIO_FRAME_MAX) {
                    if (ctx.wr - __atomic_load_n(&ctx.rd, __ATOMIC_ACQUIRE) < IQ_RING_SLOTS) {
                        iq_slot_t *dst = &ctx.ring[ctx.wr % IQ_RING_SLOTS];
                        dst->len = flen;
                        memcpy(dst->data, f->u.bytes, flen);
                        __atomic_store_n(&ctx.wr, ctx.wr + 1u, __ATOMIC_RELEASE);
                        pthread_cond_signal(&ctx.cv);
                    } else {
                        ctx.host_drops++;
                    }
                }
                pthread_mutex_unlock(&ctx.mu);
                radio_done();
            }

            const uint64_t now = now_us();
            if (now - last_ip_us >= 2000000u) {
                last_ip_us = now;
                probe_local_ips(ip_hint, sizeof ip_hint);
            }
            if (now - last_ui_us >= 100000u) {
                last_ui_us = now;
                viewer_analog_round();
                draw_iq_dashboard(&ctx, "WAITING FOR PHONE RECORDER", HUD_AMBER, NULL, ip_hint);
                pthread_mutex_lock(&ctx.mu);
                const int conn = (ctx.client_kind != IQ_CLIENT_NONE);
                const double mbps = ctx.tx_mbps;
                const int fq = ctx.cur_freq_mhz;
                pthread_mutex_unlock(&ctx.mu);
                if (conn) {
                    snprintf(detail, sizeof detail, "%s %d MHz · %.1f MB/s", ofdm_ch_label(fq), fq, mbps);
                    write_iq_home_status("green", "Streaming IQ", detail, 4);
                } else {
                    snprintf(detail, sizeof detail, "%s %d MHz · Waiting for phone", ofdm_ch_label(fq), fq);
                    write_iq_home_status("amber", "IQ Capture", detail, 2);
                }
            }
        }
        radio_stop();
    }

    *(ctx.stop_flag) = 1;
    pthread_mutex_lock(&ctx.mu);
    pthread_cond_broadcast(&ctx.cv);
    pthread_mutex_unlock(&ctx.mu);
    if (tx_ok) pthread_join(tx_th, NULL);

    pthread_mutex_lock(&ctx.mu);
    close_client_locked(&ctx);
    pthread_mutex_unlock(&ctx.mu);

    if (ctx.ls_stream >= 0) {
        char spath[256];
        if (tg_stream_path("open_ofdm", spath, sizeof spath) == 0) unlink(spath);
        close(ctx.ls_stream);
    }
    if (ctx.ls_tcp >= 0) close(ctx.ls_tcp);
    if (ctx.ls_udp >= 0) close(ctx.ls_udp);

    radio_close();
    if (loaded_here) {
        draw_iq_dashboard(&ctx, "RESTORING DJI O4 RADIO", HUD_WHITE, "Returning radio to stock firmware...", ip_hint);
        (void)viewer_radio_back();
    }

cleanup:
    *(ctx.stop_flag) = 1;
    if (key_ok) pthread_join(key_th, NULL);
    if (ctx.screen_ok) screen_close();
    if (run_dir && run_dir[0]) {
        char p[256];
        snprintf(p, sizeof p, "%s/status", run_dir);
        unlink(p);
        snprintf(p, sizeof p, "%s/%s", run_dir, TG_FILE_APP_READY);
        unlink(p);
    }
    free(ctx.ring);
    if (lock_fd >= 0) close(lock_fd);
    return 0;
}

/* ---- Video + IQ: the video receiver's frames to a client ---- */

static iq_cap_ctx_t *g_tap;
static pthread_t     g_tap_th;
static int           g_tap_th_ok;

int iq_tap_start(int freq_mhz, int gain_db, int tcp_port, volatile int *stop_flag) {
    if (g_tap) return 0;
    iq_cap_ctx_t *ctx = (iq_cap_ctx_t *)calloc(1, sizeof *ctx);
    if (!ctx) return -1;
    ctx->stop_flag    = stop_flag;
    ctx->tcp_port     = (tcp_port > 1024 && tcp_port < 65535) ? tcp_port : TGIQ_DEFAULT_PORT;
    ctx->ls_tcp = ctx->ls_udp = ctx->ls_stream = -1;
    ctx->client_rfd = ctx->client_wfd = -1;
    ctx->video_mode   = 1;
    ctx->cur_freq_mhz = ctx->req_freq_mhz = freq_mhz;
    ctx->cur_gain_db  = ctx->req_gain_db = gain_db;
    ctx->cur_mode_id  = ctx->req_mode_id = TGIQ_MODE_WIDE_27M_MRC;
    ctx->cur_ant_mask = ctx->req_ant_mask = RADIO_ALL;
    ctx->cur_rate_hz  = RADIO_RATE_OFDM27;
    ctx->cur_iqp_fmt  = IQP_FMT_IQ66_27M;
    pthread_mutex_init(&ctx->mu, NULL);
    pthread_cond_init(&ctx->cv, NULL);
    ctx->ring = (iq_slot_t *)calloc(IQ_RING_SLOTS, sizeof(iq_slot_t));
    if (!ctx->ring) { free(ctx); return -1; }
    ctx->ls_stream = tg_stream_listen("open_ofdm");
    ctx->ls_tcp    = open_tcp_listener(ctx->tcp_port);
    ctx->ls_udp    = open_udp_discovery(TGIQ_DISC_PORT);
    fprintf(stderr, "open_ofdm_iq: video + IQ: listeners stream_fd=%d tcp_fd=%d(:%d) udp_fd=%d(:%d)\n",
            ctx->ls_stream, ctx->ls_tcp, ctx->tcp_port, ctx->ls_udp, TGIQ_DISC_PORT);
    g_tap = ctx;
    g_tap_th_ok = pthread_create(&g_tap_th, NULL, iq_writer_thread, ctx) == 0;
    return 0;
}

static uint32_t rate_of_fmt(uint32_t f, uint32_t fallback) {
    switch (f) {
    case IQP_FMT_IQ44_20M: return RADIO_RATE_OFDM20;
    case IQP_FMT_IQ44_30M: return RADIO_RATE_OFDM30;
    case IQP_FMT_IQ44_27M: case IQP_FMT_IQ66_27M: case IQP_FMT_IQ88_27M: return RADIO_RATE_OFDM27;
    case IQP_FMT_IQ8X4: return RADIO_RATE;
    default: return fallback;
    }
}

void iq_tap_frame(const void *frame, uint32_t len, int freq_mhz, int gain_db) {
    iq_cap_ctx_t *ctx = g_tap;
    if (!ctx || len < sizeof(struct iqp_frame_hdr)) return;
    __atomic_fetch_add(&ctx->radio_frames, 1u, __ATOMIC_RELAXED);
    const struct iqp_frame_hdr *h = (const struct iqp_frame_hdr *)frame;
    const uint32_t fmt = h->fmt & IQP_FMT_MASK;
    /* the few fields INFO and STAT carry; a change of channel or format is announced (never blocks: trylock) */
    if (pthread_mutex_trylock(&ctx->mu) == 0) {
        ctx->last_peak = h->peak;
        if (freq_mhz != ctx->cur_freq_mhz || fmt != ctx->cur_iqp_fmt || gain_db != ctx->cur_gain_db) {
            ctx->cur_freq_mhz = freq_mhz;
            ctx->cur_gain_db  = gain_db;
            ctx->cur_iqp_fmt  = fmt;
            ctx->cur_rate_hz  = rate_of_fmt(fmt, ctx->cur_rate_hz);
            if (ctx->client_kind != IQ_CLIENT_NONE) ctx->req_send_info = 1;
        }
        const int has_client = ctx->client_kind != IQ_CLIENT_NONE;
        pthread_mutex_unlock(&ctx->mu);
        if (!has_client) return;
    } else if (__atomic_load_n(&ctx->client_kind, __ATOMIC_RELAXED) == IQ_CLIENT_NONE) {
        return;
    }
    if (len > RADIO_FRAME_MAX) return;
    const uint32_t wr = ctx->wr;
    if (wr - __atomic_load_n(&ctx->rd, __ATOMIC_ACQUIRE) >= IQ_RING_SLOTS) {
        __atomic_fetch_add(&ctx->host_drops, 1u, __ATOMIC_RELAXED);
        return;
    }
    iq_slot_t *dst = &ctx->ring[wr % IQ_RING_SLOTS];
    dst->len = len;
    memcpy(dst->data, frame, len);
    __atomic_store_n(&ctx->wr, wr + 1u, __ATOMIC_RELEASE);
    pthread_cond_signal(&ctx->cv);
}

void iq_tap_stop(void) {
    iq_cap_ctx_t *ctx = g_tap;
    if (!ctx) return;
    pthread_mutex_lock(&ctx->mu);
    pthread_cond_broadcast(&ctx->cv);
    pthread_mutex_unlock(&ctx->mu);
    if (g_tap_th_ok) pthread_join(g_tap_th, NULL);   /* the thread ends with *stop_flag */
    pthread_mutex_lock(&ctx->mu);
    close_client_locked(ctx);
    pthread_mutex_unlock(&ctx->mu);
    if (ctx->ls_stream >= 0) {
        char spath[256];
        if (tg_stream_path("open_ofdm", spath, sizeof spath) == 0) unlink(spath);
        close(ctx->ls_stream);
    }
    if (ctx->ls_tcp >= 0) close(ctx->ls_tcp);
    if (ctx->ls_udp >= 0) close(ctx->ls_udp);
    g_tap = NULL;
    free(ctx->ring);
    free(ctx);
}
