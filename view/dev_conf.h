// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * dev_conf.h — the development switches that are not in the goggles' menu any more.
 *
 * They stay in the code and are read from data/open_ofdm/dev.conf, key=value with the keys and values the menu had
 * (weights=Faster, rx_log=1, engine=DSP 4 antennas (upstream), testmode=1, ...). No file: the defaults, as released.
 * A key of dev.conf also wins over the same key of the menu's file. Pure C, no I/O beyond what the caller hands in.
 */
#ifndef OFDM_DEV_CONF_H
#define OFDM_DEV_CONF_H

#include <stdio.h>
#include <string.h>

/* TG_PATH_DATA comes from tg_contract.h: included here, because look.h includes this header before settings.c includes the
 * contract, and without it the path was "open_ofdm/dev.conf", relative: dev.conf was never read on the goggles */
#if defined(__has_include)
#if __has_include("tg_contract.h")
#include "tg_contract.h"
#endif
#endif

#define OFDM_DEV_FILE "dev.conf"
#if defined(TG_PATH_DATA)
#define OFDM_DEV_PATH TG_PATH_DATA "/open_ofdm/" OFDM_DEV_FILE
#else                                   /* the host's tests */
#define OFDM_DEV_PATH "open_ofdm/" OFDM_DEV_FILE
#endif

/* Keys that only dev.conf sets: a value of them left in the menu's file from an older version counts for nothing */
static const char *const OFDM_DEV_KEYS[] = {
    "rx_log", "pair", "ant_fast", "look_short", "c2d", "panel_rows", "panel_90", "direct", "pll_lock", "inline_row", "gain", "weights",
    "follow", "follow_fast", "steady", "follow_fix", "hide", "conceal", "rec_switch", "lost", "testmode", "watch_storm", "fly_keep", "soft_reacq", "carrier_marks", "agc_max", "pll_ahead", "pll_pct", "lo_offset", "side_ant", "hide_odd", "iq_rec", "iq_ant", "iq_gain", "iq_net", "iq_port", "iq_format", "iq_fast_gain",
    "iq_ram_mb", "iq_bits", "convert", NULL
};

static inline int ofdm_dev_key(const char *key) {
    for (int i = 0; OFDM_DEV_KEYS[i]; i++)
        if (!strcmp(key, OFDM_DEV_KEYS[i])) return 1;
    return 0;
}

/* The value of key in key=value text (lines, CRLF fine) into out; 1 found */
static inline int ofdm_conf_value(const char *text, const char *key, char *out, size_t n) {
    const size_t kl = strlen(key);
    for (const char *l = text; l && *l;) {
        if (!strncmp(l, key, kl) && l[kl] == '=') {
            const char *v = l + kl + 1;
            size_t len = strcspn(v, "\r\n");
            if (len >= n) len = n - 1;
            memcpy(out, v, len);
            out[len] = 0;
            return 1;
        }
        l = strchr(l, '\n');
        if (l) l++;
    }
    return 0;
}

/* text with key=val set (replaced, or added at the end) into out; 0, or -1 when it does not fit */
static inline int ofdm_conf_set(const char *text, const char *key, const char *val, char *out, size_t n) {
    const size_t kl = strlen(key);
    size_t used = 0;
    int done = 0;
    if (!n) return -1;
    out[0] = 0;
    for (const char *l = text ? text : ""; *l;) {
        const char *e = strchr(l, '\n');
        const size_t len = e ? (size_t)(e - l) : strlen(l);
        int w;
        if (!strncmp(l, key, kl) && l[kl] == '=') {
            w = done ? 0 : snprintf(out + used, n - used, "%s=%s\n", key, val);
            done = 1;
        } else if (len) {
            w = snprintf(out + used, n - used, "%.*s\n", (int)len, l);
        } else {
            w = 0;
        }
        if (w < 0 || (size_t)w >= n - used) return -1;
        used += (size_t)w;
        l = e ? e + 1 : l + len;
    }
    if (!done) {
        const int w = snprintf(out + used, n - used, "%s=%s\n", key, val);
        if (w < 0 || (size_t)w >= n - used) return -1;
    }
    return 0;
}

#endif /* OFDM_DEV_CONF_H */
