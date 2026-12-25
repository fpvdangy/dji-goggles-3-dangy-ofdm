/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* What s2_radio_tune() asks of the standalone L1C: unchanged for our firmware, and as earlynerd's view of 1d34efe for
 * "DSP 4 antennas (upstream)" (s2_radio_set_upstream_cal). A fake radio answers every command. That the numbers of the
 * new commands are his: upstream_cal_test.c.
 * cc -std=gnu11 -Wall -Wextra -I<tinkerglass>/device/sdk -Itest/host -Iview -o t test/upstream_tune_test.c -lpthread -lm && ./t */
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <sys/ioctl.h>
#include <linux/usbdevice_fs.h>
static int fake_ioctl(int fd, unsigned long what, void *arg);
#define ioctl(fd, what, arg) fake_ioctl(fd, what, arg)
#include "tg_contract.h"
#include "../view/s2_radio.c"
#undef ioctl

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

uint64_t now_us(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u; }
static int lo_khz;
int radio_s2_lo_khz(void) { return lo_khz; }

static struct s2_usb_cmd seen[32];
static int n_seen, have_answer, rc_fails, calibrated;
static struct s2_usb_rsp answer;

static int fake_ioctl(int fd, unsigned long what, void *arg) {
    (void)fd;
    if (what != USBDEVFS_BULK) return 0;
    const struct usbdevfs_bulktransfer *b = arg;
    if (b->ep == S2_USB_EP_OUT) {
        const struct s2_usb_cmd *c = b->data;
        if (n_seen < 32) seen[n_seen++] = *c;
        memset(&answer, 0, sizeof answer);
        answer.magic = S2_USB_PROTO_MAGIC; answer.op = c->op;
        answer.v3 = calibrated ? 16u : 0xffffffffu;
        if (c->op == S2_USB_OP_AMT_LITE && c->a0 == S2_AMT_LITE_MEASURE_RC && rc_fails) answer.status = 7u;
        have_answer = 1;
        return (int)b->len;
    }
    if (have_answer) { have_answer = 0; memcpy(b->data, &answer, sizeof answer); return (int)sizeof answer; }
    errno = ETIMEDOUT;
    return -1;
}

/* The sub-commands of S2_USB_OP_AMT_LITE (in a0), in order; 0 ends. Their own arguments are a1, a2, a3 */
static const struct s2_usb_cmd *amt_cmd(int i) {
    for (int k = 0, j = 0; k < n_seen; k++) {
        if (seen[k].op != S2_USB_OP_AMT_LITE) continue;
        if (j++ == i) return &seen[k];
    }
    return NULL;
}
static int amt(int i) { const struct s2_usb_cmd *c = amt_cmd(i); return c ? (int)c->a0 : 0; }
static uint32_t amt_a1(int i) { const struct s2_usb_cmd *c = amt_cmd(i); return c ? c->a1 : 0xdeadu; }
static uint32_t amt_a2(int i) { const struct s2_usb_cmd *c = amt_cmd(i); return c ? c->a2 : 0xdeadu; }

static int tune(void) {
    n_seen = 0;
    g_s2.fd = 3; g_s2.amt_lite = 1; g_s2.streaming = 0; g_s2_silent = 0;
    return s2_radio_tune(5658, 0, 4, 12, 1, 1);
}

int main(void) {
    /* a file of factory trims: [-2, 0, +1, 0] at 5658 MHz (index 1) */
    static uint8_t f[AMT_TRIM_FILE_MIN];
    memcpy(f, "SDRH", 4);
    f[0x50 + 0x608 + 0 * 30 + 2] = (uint8_t)(int8_t)-2;
    f[0x50 + 0x608 + 2 * 30 + 2] = 1;
    FILE *o = fopen("upstream_tune_test.amt", "wb");
    if (o) { fwrite(f, 1, sizeof f, o); fclose(o); }
    setenv("OFDM_AMT_BIN", "upstream_tune_test.amt", 1);

    /* ours, as before: no calibration of its own */
    CHECK(tune() == 0);
    CHECK(amt(0) == S2_AMT_LITE_QUERY && amt(1) == S2_AMT_LITE_SET_CALIBRATION && amt_a2(1) == 16u);
    CHECK(amt(2) == S2_AMT_LITE_CONFIGURE && amt_a1(2) == 5658000u && amt_a2(2) == 0x0fu && amt(3) == S2_AMT_LITE_START && amt(4) == 0);
    const uint32_t cfg_ours = amt_a2(2);

    /* upstream's: RC of both RFICs, trims, then after the start the DC offset */
    s2_radio_set_upstream_cal(1);
    CHECK(tune() == 0);
    CHECK(amt(0) == S2_AMT_LITE_QUERY);
    CHECK(amt(1) == S2_AMT_LITE_MEASURE_RC && amt_a1(1) == 2u);
    CHECK(amt(2) == S2_U_AMT_SET_RX_TRIM && amt_a1(2) == 0x000100feu);
    CHECK(amt(3) == S2_AMT_LITE_CONFIGURE && amt_a2(3) == cfg_ours && amt_a1(3) == 5658000u);
    CHECK(amt(4) == S2_AMT_LITE_START);
    CHECK(amt(5) == S2_U_AMT_CAL_DCOC && amt_a1(5) == 0x0fu && amt(6) == 0);

    /* RC measurement refused: 16 for both, as upstream */
    rc_fails = 1;
    CHECK(tune() == 0);
    CHECK(amt(1) == S2_AMT_LITE_MEASURE_RC && amt(2) == S2_AMT_LITE_SET_CALIBRATION && amt_a2(2) == 16u);
    CHECK(amt(3) == S2_U_AMT_SET_RX_TRIM);
    rc_fails = 0;

    /* calibrated already: no new measurement; no file: no trims */
    calibrated = 1;
    setenv("OFDM_AMT_BIN", "there/is/no/such.amt", 1);
    CHECK(tune() == 0);
    CHECK(amt(1) == S2_AMT_LITE_CONFIGURE && amt(2) == S2_AMT_LITE_START && amt(3) == S2_U_AMT_CAL_DCOC);

    /* switches of upstream's to leave steps out */
    calibrated = 0;
    setenv("OFDM_NO_RC_CAL", "1", 1); setenv("OFDM_NO_DCOC", "1", 1);
    CHECK(tune() == 0);
    CHECK(amt(1) == S2_AMT_LITE_SET_CALIBRATION && amt(2) == S2_AMT_LITE_CONFIGURE && amt(4) == 0);

    /* and back to ours */
    unsetenv("OFDM_NO_RC_CAL"); unsetenv("OFDM_NO_DCOC");
    s2_radio_set_upstream_cal(0);
    CHECK(tune() == 0);
    CHECK(amt(1) == S2_AMT_LITE_SET_CALIBRATION && amt(2) == S2_AMT_LITE_CONFIGURE && amt(4) == 0);

    /* DSP 4 antennas' LO offset below zero (view/load.h): signed in the upper half of the mask's argument */
    lo_khz = -105;
    CHECK(tune() == 0);
    CHECK(amt(2) == S2_AMT_LITE_CONFIGURE && amt_a2(2) == 0xff97000fu && s2_amt_lite_cfg_lo_off(amt_a2(2)) == -105);
    lo_khz = 0;

    /* the side antennas (view.c asks our images only): right before START, and nothing without the choice */
    {
        int plain = 0, k, at = -1, st = -1;
        (void)tune();
        for (k = 0; amt(k); k++) plain += amt(k) == (int)S2_AMT_LITE_ANT_SIDES_OP;
        s2_radio_set_ant_sides(3);
        (void)tune();
        for (k = 0; amt(k); k++) { if (amt(k) == (int)S2_AMT_LITE_ANT_SIDES_OP) at = k; if (amt(k) == S2_AMT_LITE_START) st = k; }
        CHECK(plain == 0 && at >= 0 && st == at + 1 && amt_a1(at) == 3u);
        s2_radio_set_ant_sides(-1);
    }
    remove("upstream_tune_test.amt");
    g_s2.fd = -1;
    printf(fails ? "%d FAILED\n" : "upstream_tune: ok\n", fails);
    return fails != 0;
}
