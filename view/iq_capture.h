/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * iq_capture.h — Pure Raw IQ Capture & Phone Streaming mode for OpenOFDM on DJI Goggles 3 / N3.
 *
 * Streams raw packed Sparrow2 IQ frames (`struct iqp_frame_hdr` + payload, directly compatible with
 * `open_ofdm_view --replay`) wrapped in 12-byte `TGIQ` transport packets over:
 *   1. USB-C Direct via Tinkerglass Link stream (`tg_stream_listen("open_ofdm")` -> `stream.sock`)
 *   2. USB-C FunctionFS bulk (`/dev/usb-ffs/tgv/ep1` & `ep2` on Tinkerglass v0.4.0)
 *   3. TCP (`0.0.0.0:<iq_port>`, default 47820) + UDP auto-discovery (`0.0.0.0:47821`, `TGIQ?` -> `TGIQ!`)
 *      over Wi-Fi Hotspot (192.168.4.1), Wi-Fi LAN or USB RNDIS: only with iq_net=1 in dev.conf. Without it the port is
 *      open on 127.0.0.1 alone, for ADB port-forward.
 */
#ifndef OFDM_IQ_CAPTURE_H
#define OFDM_IQ_CAPTURE_H

#include <stdint.h>
#include "settings.h"

#define TGIQ_MAGIC        0x51494754u /* "TGIQ" little-endian */
#define TGIQ_PROTO_VER    1u
#define TGIQ_DEFAULT_PORT 47820
#define TGIQ_DISC_PORT    47821

enum {
    TGIQ_PKT_HELLO    = 1, /* Server -> Client on connect (tgiq_info_t, 64 B) */
    TGIQ_PKT_INFO     = 2, /* Server -> Client on retune / mode / gain change (tgiq_info_t, 64 B) */
    TGIQ_PKT_IQ_FRAME = 3, /* Server -> Client: struct iqp_frame_hdr (16 B) + iqp_payload_bytes(fmt, n) */
    TGIQ_PKT_STAT     = 4, /* Server -> Client: periodic 5 Hz RF & drop telemetry (tgiq_stat_t, 64 B) */
    TGIQ_CMD_TUNE     = 5, /* Client -> Server: tgiq_cmd_tune_t (4 B) */
    TGIQ_CMD_GAIN     = 6, /* Client -> Server: tgiq_cmd_gain_t (8 B) */
    TGIQ_CMD_MODE     = 7, /* Client -> Server: tgiq_cmd_mode_t (8 B) */
    TGIQ_CMD_PING     = 8, /* Client -> Server: tgiq_cmd_ping_t (8 B) */
    TGIQ_PKT_PONG     = 9, /* Server -> Client: tgiq_pkt_pong_t (16 B) */
    TGIQ_CMD_BYE      = 10, /* Client -> Server: 0 B graceful disconnect */
    TGIQ_PKT_LOG      = 11, /* Server -> Client: the next bytes of open_ofdm's log (UTF-8 text, lines as written);
                             * on connect the last <= 16 KiB first. Old clients skip unknown types.
                             * Since v025 it also carries, while a client is connected, one "tele:" line a second
                             * (load, CPU, memory, receiver status) and new lines of the goggles' own logs, each
                             * prefixed "[source] " (kmsg, sdruart, gfsk, dsp, inter, tinkerglass). */
    TGIQ_CMD_PULL_LOGS = 12, /* Client -> Server: tgiq_cmd_pull_t; the server answers with FILE_* packets for every
                              * log of the current power-on session, then PULL_DONE. IQ keeps flowing in between. */
    TGIQ_PKT_FILE_BEGIN = 13, /* tgiq_file_begin_t + NUL-terminated relative name, e.g. "flight0313/sdrs/SDRUART-0313-01.log" */
    TGIQ_PKT_FILE_DATA  = 14, /* u32 id + up to 32 KiB of the file, in order */
    TGIQ_PKT_FILE_END   = 15, /* tgiq_file_end_t */
    TGIQ_PKT_PULL_DONE  = 16, /* tgiq_pull_done_t */
    TGIQ_PKT_SESSION    = 17  /* Server -> Client right after HELLO: tgiq_session_t, which goggles and which
                               * power-on session (the /blackbox/flightNNNN the logs belong to) */
};

typedef struct __attribute__((packed)) {
    uint32_t session_no;     /* /blackbox/flight_latest, e.g. 313 */
    uint32_t boot_index;     /* /blackbox/info/boot_index */
    char     goggles_id[16]; /* 16 hex chars: FNV-1a 64 of the DJI production serial, so the serial stays private */
    uint32_t reserved[2];
} tgiq_session_t;

/* tgiq_cmd_pull_t.flags: without any, text logs only (a few MB) */
#define TGIQ_PULL_RADIO_BIN 0x0001u /* + DJI diag stream and radio-firmware binaries (~200 MB a session) */
#define TGIQ_PULL_FLIGHT    0x0002u /* + flight-controller logs (gls_flyctrl, can be ~700 MB) */
#define TGIQ_PULL_PREV      0x0004u /* + the previous power-on session too */
#define TGIQ_PULL_ALL       0x0008u /* everything kept: every /blackbox flight session (radio and flight-controller logs
                                       included), all crash and watchdog reports, the SD card's log folder. Can be GBs.
                                       A goggles build without it sends the current session, as for 0 */

typedef struct __attribute__((packed)) {
    uint32_t flags;
} tgiq_cmd_pull_t;

/* TGIQ_CMD_QUIET (Client -> Server, 4 B): what this connection is not sent until the next QUIET. HELLO, SESSION, INFO,
 * STAT, PONG and log pulls are always sent. A new connection starts quiet (TGIQ_QUIET_DEFAULT: no IQ, no log): a client
 * that wants them sends QUIET with 0 (the log then starts with its last 16 KiB). Before this, every connection got IQ
 * and log at once; a client written for that gets only status now. A server without QUIET ignores the packet. */
#define TGIQ_QUIET_IQ  0x0001u
#define TGIQ_QUIET_LOG 0x0002u
#define TGIQ_QUIET_DEFAULT (TGIQ_QUIET_IQ | TGIQ_QUIET_LOG)
#define TGIQ_CMD_QUIET 18

/* Record Logs (log_rec.h): the goggles write their live log to a file (SD card OpenOFDM/logs, else data/open_ofdm/logs).
 * CMD_LOGREC changes the LOGREC_* bits of mask to those of value: LOGREC_ON 1 records now, LOGREC_RXLOG 2 radio detail
 * (dev.conf rx_log, from the next start of the view), LOGREC_AUTO 4 records at every start (dev.conf log_rec); the last
 * two stay over power cycles. The server answers LOGREC_STATE, also after HELLO and every 2 s. Older servers ignore it. */
#define TGIQ_CMD_LOGREC       19
#define TGIQ_PKT_LOGREC_STATE 20
typedef struct __attribute__((packed)) { uint32_t mask, value; } tgiq_cmd_logrec_t;
typedef struct __attribute__((packed)) {
    uint32_t flags;      /* LOGREC_ON | RXLOG | AUTO | RXLOG_NOW (8: radio detail in effect now) | SD (16: the file is on the card) */
    uint32_t error;      /* 0, or 1: dev.conf could not be written */
    uint64_t bytes;      /* written to the current file */
    char     path[160];  /* the current file, "" when not recording */
} tgiq_logrec_state_t;
typedef struct __attribute__((packed)) {
    uint32_t flags;
} tgiq_cmd_quiet_t;

typedef struct __attribute__((packed)) {
    uint32_t id;
    uint32_t reserved;
    uint64_t size; /* bytes on disk when opened; generated files (logcat...) report 0 */
} tgiq_file_begin_t;

typedef struct __attribute__((packed)) {
    uint32_t id;
    uint32_t status; /* 0 ok, else errno */
    uint64_t bytes;
} tgiq_file_end_t;

typedef struct __attribute__((packed)) {
    uint32_t files;
    uint32_t errors;
    uint64_t bytes;
} tgiq_pull_done_t;
/* tgiq_pkt_hdr_t.flags of PULL_DONE: the pull was refused (files 0) because the goggles showed a live picture in the last
 * 2 s; a log pull never competes with flying. Older servers never set it. */
#define TGIQ_PULL_F_REFUSED_LIVE 0x0001u

/* Announce (iq_net=1, Wi-Fi only, while no client is connected): every 2 s the server sends its discovery answer
 * "TGIQ! <ip> <port> <ch> <freq> <mode>\n" unasked, from UDP TGIQ_DISC_PORT to TGIQ_DISC_PORT of the Wi-Fi neighbours it
 * knows (its ARP table: on a phone's hotspot, the phone), the subnet's .1 and the subnet broadcast. A client listens on
 * UDP TGIQ_DISC_PORT; it need not search. */

/* tgiq_pkt_hdr_t.flags of HELLO / INFO */
#define TGIQ_INFO_F_VIDEO 0x0001u /* video mode: the stream is what the video receiver decodes; TUNE, GAIN and
                                   * MODE are refused (answered with an unchanged INFO) */

enum {
    TGIQ_MODE_WIDE_27M_MRC    = 0, /* 27.00 MS/s IQ66 (4-antenna MRC combined, gapless ~40.5 MB/s) */
    TGIQ_MODE_WIDE_27M_SINGLE = 1, /* 27.00 MS/s IQ66 (pure single-antenna HW RXDFE, gapless ~40.5 MB/s) */
    TGIQ_MODE_NARROW_20M      = 2, /* 20.48 MS/s IQ44 (narrowband 3:2 decimated, gapless ~20.5 MB/s) */
    TGIQ_MODE_WIDE_30M        = 3, /* 30.72 MS/s IQ44 (direct wideband ring, gapless ~30.7 MB/s) */
    TGIQ_MODE_QUAD_15M_IQ8X4  = 4, /* 15.36 MS/s IQ8x4 (all 4 antennas [I0,Q0..I3,Q3] 8-bit snapshots) */
    TGIQ_MODE_COUNT           = 5
};

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t type;
    uint16_t flags;
    uint32_t len;
} tgiq_pkt_hdr_t;

typedef struct __attribute__((packed)) {
    uint32_t proto_ver;
    uint32_t mode_id;
    uint32_t sample_rate_hz;
    uint32_t iqp_fmt;
    uint32_t freq_mhz;
    int32_t  gain_db;
    uint32_t fast_agc;
    uint32_t ant_mask;
    uint32_t radio_flags;
    uint32_t hw27;
    char     ch_label[8];
    char     board[16];
} tgiq_info_t;

typedef struct __attribute__((packed)) {
    uint64_t total_frames;
    uint64_t total_samples;
    uint64_t total_bytes;
    uint64_t radio_ring_lost;
    uint64_t host_ring_drops;
    uint32_t ant_pwr[4];
    int32_t  cur_gain_db;
    uint32_t last_peak;
} tgiq_stat_t;

typedef struct __attribute__((packed)) {
    uint32_t freq_mhz;
} tgiq_cmd_tune_t;

typedef struct __attribute__((packed)) {
    int32_t  gain_db;
    uint32_t fast_agc;
} tgiq_cmd_gain_t;

typedef struct __attribute__((packed)) {
    uint32_t mode_id;
    uint32_t ant_mask;
} tgiq_cmd_mode_t;

typedef struct __attribute__((packed)) {
    uint64_t t_client_us;
} tgiq_cmd_ping_t;

typedef struct __attribute__((packed)) {
    uint64_t t_client_us;
    uint64_t t_goggles_us;
} tgiq_pkt_pong_t;

_Static_assert(sizeof(tgiq_pkt_hdr_t) == 12u, "tgiq_pkt_hdr_t must be 12 bytes");
_Static_assert(sizeof(tgiq_info_t) == 64u, "tgiq_info_t must be 64 bytes");
_Static_assert(sizeof(tgiq_stat_t) == 64u, "tgiq_stat_t must be 64 bytes");
_Static_assert(sizeof(tgiq_session_t) == 32u, "tgiq_session_t must be 32 bytes");

/* 1: also over the network (dev.conf iq_net=1), without a password; 0, the default: USB-C link and this device only */
void iq_capture_net(int on);
/* The view calls this for every picture it shows: log pulls wait while pictures come (TGIQ_PULL_F_REFUSED_LIVE) */
void iq_capture_picture(void);

/* view.c: Analog wants the radio: the program ends; and the way out, which leaves the radio to Analog then */
void viewer_analog_round(void);
int viewer_radio_back(void);

int run_iq_capture(int freq_mhz, int band_sel, int gain_db, const char *hook_path,
                   const ofdm_settings_t *set, volatile int *stop_flag);

/* Video + IQ: while the E3T receiver shows video, the same raw frames go to a connected client.
 * iq_tap_start opens the listeners (USB-C link stream, TCP port, UDP discovery) and the sender
 * thread; iq_tap_frame never blocks: with no client it returns at once, when the client falls
 * behind the frame is dropped and counted (STAT host_ring_drops). 0 or -1. */
int  iq_tap_start(int freq_mhz, int gain_db, int tcp_port, volatile int *stop_flag);
void iq_tap_frame(const void *frame, uint32_t len, int freq_mhz, int gain_db);
void iq_tap_stop(void);

/* Mirror everything written to stderr (open_ofdm's log) into a ring the IQ sender streams as
 * TGIQ_PKT_LOG, still writing it where stderr went. Call after stderr is redirected; once. */
void iq_log_tee_start(void);

/* ---- iq_diag.c: goggles diagnostics for IQ clients ---- */
/* Append text to the streamed log ring only (not to open_ofdm.log on the goggles' nearly full /data). */
void iq_log_write(const char *b, size_t n);
/* The live log ring for Record Logs (log_rec.c): bytes ever written; the next bytes from *pos (skipping what was lost) */
uint64_t iq_log_head(void);
size_t   iq_log_read(uint64_t *pos, char *out, size_t cap);
/* Telemetry thread: while iq_diag_set_clients(n>0), one "tele:" line a second plus new lines of the goggles' logs. */
void iq_diag_start(void);
void iq_diag_set_clients(int n);

void iq_diag_session(tgiq_session_t *out);

typedef struct iq_pull iq_pull_t;
iq_pull_t *iq_pull_begin(uint32_t flags);
/* Next packet of the pull into buf (cap >= 33 KiB): returns its type (TGIQ_PKT_FILE_*, TGIQ_PKT_PULL_DONE) and
 * length, or 0 when the pull is over (after PULL_DONE). */
int  iq_pull_next(iq_pull_t *p, void *buf, uint32_t cap, uint32_t *len);
void iq_pull_free(iq_pull_t *p);

#endif /* OFDM_IQ_CAPTURE_H */
