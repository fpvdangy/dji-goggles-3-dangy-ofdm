/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Which engine starts: the command line before the settings; the menu's "DSP (recommended)" (DSP 4 antennas, weights
 * that follow, faster) unless it says E3T; the other engines and weights only by dev.conf (view/dev_conf.h).
 * cc -Wall -Wextra -Iview -Igen -o t test/engine_select_test.c view/settings.c && ./t */
#include <stdio.h>
#include <string.h>
#include "tg_open_ofdm_contract.h"
#include "../view/settings.h"
#include "../view/rec_mode.h"
#include "../view/iq_rec.h"
static int fails;
/* The weights without dev.conf: Faster; on the Goggles N3 (-DTG_TUNE_LAYOUT=2 in the generated header) Steadier (short) */
#if defined(TG_TUNE_LAYOUT) && TG_TUNE_LAYOUT == 2
#define DEFAULT_AP "ap_ofdm4s8.bin"
#define DEFAULT_CP "cp_ofdm4s8.bin"
#define DEFAULT_WEIGHTS(s) ((s).steady == 2 && !(s).follow && !(s).follow_fix)
#else
#define DEFAULT_AP "ap_ofdm4f2.bin"
#define DEFAULT_CP "cp_ofdm4g2.bin"
#define DEFAULT_WEIGHTS(s) (!(s).steady && (s).follow && (s).follow_fast && !(s).follow_fix)
#endif
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

/* the menu's file and dev.conf (NULL: none) */
static ofdm_settings_t both(const char *text, const char *dev) {
    const char *p = "engine_select_test.conf", *d = "engine_select_test.dev";
    ofdm_settings_t s;
    FILE *f = fopen(p, "w");
    if (f) { fputs(text, f); fclose(f); }
    if (dev && (f = fopen(d, "w"))) { fputs(dev, f); fclose(f); }
    ofdm_settings_dev_path = dev ? d : NULL;
    ofdm_settings_read(p, &s);
    remove(p);
    remove(d);
    return s;
}
static ofdm_settings_t with(const char *text) { return both(text, NULL); }
/* the development switches as they were in the menu: now in dev.conf */
static ofdm_settings_t dev(const char *text) { return both("", text); }

int main(void) {
    enum { E3T = OFDM_ENGINE_E3T, DSP = OFDM_ENGINE_DSP, DSP4 = OFDM_ENGINE_DSP4, DSP4U = OFDM_ENGINE_DSP4U };
    ofdm_settings_t s;
    ofdm_settings_dev_path = NULL;
    ofdm_settings_read("there/is/no/such.conf", &s);
    /* the release's defaults, as mod.json has them */
    CHECK(!s.read && !s.dev && ofdm_engine_pick(-1, 0, &s) == DSP4 && DEFAULT_WEIGHTS(s));
    CHECK(!s.hide && s.conceal == 1 && s.recording == OFDM_REC_LOSSLESS && s.cells == 2 && s.rec_start == OFDM_REC_START_SWITCH);
    CHECK(s.osd && s.hud_side == 3 && s.early && s.match && s.warnings == 1 && s.lost && s.aspect == 0 && s.rec_switch);
    CHECK(!s.testmode && !s.rx_log && !s.pair && !s.c2d && !s.direct && !s.pll_lock && !s.inline_row && !s.panel_rows && !s.panel_90 && !s.race);
    CHECK(s.hold == 8);                                 /* On signal loss: Last picture 8 s */
    CHECK(!s.manual_sync && !s.sync_offset);
    s = with("manual_sync=1\nsync_offset=1\n");
    CHECK(s.manual_sync && s.sync_offset);
    s = with("manual_sync=0\nsync_offset=1\n");
    CHECK(!s.manual_sync && s.sync_offset);
    CHECK(with("aspect=16:9 Fullscreen\n").aspect == 0);
    CHECK(with("aspect=Native (1:1)\n").aspect == 1);
    CHECK(with("aspect=Camera aspect ratio\n").aspect == 2);
    CHECK(with("aspect=Camera shape\n").aspect == 2);    /* saved before the rename */
    s = with("hold=Last picture 8 s\n");     CHECK(s.hold == 8);
    s = with("hold=Last picture 15 s\n");    CHECK(s.hold == 15);
    s = with("hold=Search page at once\n");  CHECK(s.hold == 0);
    s = with("hold=Last picture 5 s\n");     CHECK(s.hold == 5);
    s = with("hold=Last picture 30 s\n");    CHECK(s.hold == 30);
    s = with("hold=Last picture always\n");  CHECK(s.hold == -1);
    s = with("hold=something else\n");       CHECK(s.hold == 8);
    s = with("hold=Last picture 10 s\n");    CHECK(s.hold == 8);      /* (a value of the first draft) */
    s = with("osd=1\n");                    CHECK(s.read && s.engine == DSP4);      /* saved by an older version */
    s = with("engine=E3T\n");               CHECK(s.engine == E3T && !s.follow);
    s = with("engine=DSP (recommended)\n"); CHECK(s.engine == DSP4 && DEFAULT_WEIGHTS(s));
    CHECK(!s.bits16 && !ofdm_dsp4_bits16(&s));
    /* the 16-bit engine: the same but for the firmware, and only with the settings it has images for */
    s = with("engine=DSP 16-bit (test)\n"); CHECK(s.engine == DSP4 && s.bits16 && DEFAULT_WEIGHTS(s));
#if !defined(TG_TUNE_LAYOUT) || TG_TUNE_LAYOUT != 2
    CHECK(ofdm_dsp4_bits16(&s));
    s = with("engine=DSP 16-bit (test)\nbroken=Hide (cells)\n"); CHECK(ofdm_dsp4_bits16(&s) && ofdm_dsp4_doubts(&s));
    s = both("", "engine=DSP 16-bit (test)\n"); CHECK(ofdm_dsp4_bits16(&s));
    s = both("engine=DSP 16-bit (test)\n", "weights=Steadier\n"); CHECK(s.bits16 && !ofdm_dsp4_bits16(&s));
    s = both("engine=DSP 16-bit (test)\n", "rx_log=1\n"); CHECK(s.bits16 && !ofdm_dsp4_bits16(&s));
    s = both("engine=DSP 16-bit (test)\n", "engine=DSP (recommended)\n"); CHECK(!s.bits16);
#else
    CHECK(!ofdm_dsp4_bits16(&s));       /* the N3 has no such images */
#endif
    s = with("engine=E3T\n"); CHECK(!s.bits16);
    /* the menu's values of before: every DSP is the recommended one now */
    s = with("engine=DSP 4 antennas\n");    CHECK(s.engine == DSP4 && DEFAULT_WEIGHTS(s));
    s = with("rx=v4\nengine=DSP\nosd=0\n"); CHECK(s.engine == DSP4 && s.rx == 2 && s.osd == 0);
    s = with("engine=DSP 4 antennas (upstream)\n"); CHECK(s.engine == DSP4);
    s = with("engine=\n");                  CHECK(s.engine == DSP4);
    s = with("engine=E3T\nweights=Off\nrx_log=1\npair=1\nc2d=4 strips\ngain=20\n");     /* left in the file: nothing */
    CHECK(s.engine == E3T && !s.rx_log && !s.pair && !s.c2d);
    s = with("weights=Off\n");              CHECK(s.engine == DSP4 && DEFAULT_WEIGHTS(s));
    /* dev.conf picks the others, and wins over the menu */
    s = dev("engine=DSP\n");                CHECK(s.dev && s.engine == DSP && !s.follow);
    s = both("engine=E3T\n", "engine=DSP\n"); CHECK(s.engine == DSP);
    CHECK(ofdm_engine_pick(-1, 0, &s) == DSP);
    CHECK(ofdm_engine_pick(E3T, 0, &s) == E3T);         /* --engine hook */
    CHECK(ofdm_engine_pick(-1, 1, &s) == E3T);          /* --bw 27 */
    CHECK(ofdm_engine_pick(DSP, 1, &s) == DSP);         /* --engine s2 --bw 27 */
    s = dev("engine=DSP 4 antennas\n");     CHECK(s.engine == DSP4 && DEFAULT_WEIGHTS(s));
    CHECK(ofdm_engine_pick(-1, 0, &s) == DSP4 && ofdm_engine_pick(DSP, 0, &s) == DSP && ofdm_engine_pick(-1, 1, &s) == E3T);
    s = dev("engine=DSP 4 antennas (upstream)\n"); CHECK(s.engine == DSP4U && !s.follow);
    CHECK(ofdm_engine_pick(-1, 0, &s) == DSP4U && ofdm_engine_pick(-1, 1, &s) == E3T && ofdm_engine_pick(DSP4, 0, &s) == DSP4);
    s = dev("engine=DSP 3 antennas\n");     CHECK(s.engine == DSP4);
    s = dev("engine=E3T\n");                CHECK(s.engine == E3T);
    s = dev("testmode=1\n");                CHECK(s.testmode && s.engine == DSP4);
    /* race: off as released; the engine "DSP race" / "DSP ultra" turns its switches on, a dev.conf key of each still wins */
    CHECK(!with("").race && !with("").panel_90 && !with("").panel_rows && !with("").direct && !with("").pll_lock && !with("").inline_row);
    CHECK(!with("panel_90=1\n").panel_90 && dev("panel_90=1\n").panel_90 && !dev("panel_90=0\n").panel_90);
    CHECK(with("video_mode=540p90\n").panel_90 && !with("video_mode=540p90\n").race);   /* 540p90 alone: 90 Hz panel, as released (v0.2.3) */
    CHECK(!both("video_mode=540p90\n", "panel_90=0\n").panel_90);
    s = with("engine=DSP race\n");
    CHECK(s.race == 1 && s.engine == DSP4 && !s.bits16 && s.panel_90 && s.panel_rows && !s.direct && !s.pll_lock && !s.inline_row);
    s = with("engine=DSP ultra\n");
    CHECK(s.race == 2 && s.engine == DSP4 && s.panel_90 && s.panel_rows && s.direct && s.pll_lock && s.inline_row);
    s = both("engine=DSP ultra\n", "pll_lock=0\ninline_row=0\n");
    CHECK(s.race == 2 && s.direct && !s.pll_lock && !s.inline_row);    /* dev.conf turns one off */
    CHECK(with("engine=DSP ultra\nvideo_mode=540p90\n").panel_90 && !both("engine=DSP race\nvideo_mode=540p90\n", "panel_90=0\n").panel_90);
    CHECK(dev("engine=DSP race\n").race == 1 && dev("engine=DSP race\n").engine == DSP4);
    /* the panel's clock follows the camera (menu): off by default, the menu's alone */
    CHECK(!with("").panel_follow && with("panel_follow=1\n").panel_follow && !with("panel_follow=0\n").panel_follow);
    CHECK(!both("panel_follow=0\n", "panel_follow=1\n").panel_follow && both("panel_follow=1\n", "panel_follow=0\n").panel_follow);   /* the menu's alone */
    s = both("testmode=1\n", "");           CHECK(!s.testmode);
    /* the raw switches of before, in dev.conf: they replace the default Faster */
    s = dev("follow=1\n");                  CHECK(s.follow == 1 && s.follow_fast == 0 && s.rx_log == 0);
    s = dev("follow=0\n");                  CHECK(s.follow == 0 && s.engine == DSP4);
    s = dev("follow=1\nfollow_fast=1\n");   CHECK(s.follow == 1 && s.follow_fast == 1);
    s = dev("follow=1\nrx_log=1\n");        CHECK(s.follow == 1 && s.rx_log == 1);
    s = dev("steady=1\n");                  CHECK(s.steady == 1 && s.follow == 0 && s.follow_fast == 0);
    s = dev("steady=2\n");                  CHECK(s.steady == 2 && s.follow == 0 && s.follow_fix == 0);
    s = dev("weights=Steadier (short)\n"); CHECK(s.steady == 2 && !s.follow && !s.follow_fix);
    s = dev("weights=Steadier (short) + corrected\n"); CHECK(s.steady == 2 && s.follow_fix && !s.follow);
    s = dev("weights=Steadier + corrected\n"); CHECK(s.steady == 1 && s.follow_fix);
    s = dev("");                            CHECK(DEFAULT_WEIGHTS(s));
    s = dev("follow=1\nfollow_fix=1\n");    CHECK(s.follow == 1 && s.follow_fast == 0 && s.follow_fix == 1);
    /* every combination gets an AP and a CP image that belong together */
    static const struct { const char *in, *ap, *cp; } k_img[] = {
        { "weights=Off\n", 0, 0 },                      { "weights=Off\nfollow_fast=1\nsteady=0\n", 0, 0 },
        { "weights=Off\nfollow_fix=1\nrx_log=1\n", 0, 0 },     /* nothing without following */
        { "", DEFAULT_AP, DEFAULT_CP },
        { "follow=1\n", "ap_ofdm4f2.bin", "cp_ofdm4f2.bin" },
        { "follow=1\nfollow_fast=1\n", "ap_ofdm4f2.bin", "cp_ofdm4g2.bin" },
        { "follow=1\nrx_log=1\n", "ap_ofdm4fl2.bin", "cp_ofdm4f2.bin" },
        { "follow=1\nfollow_fix=1\n", "ap_ofdm4h2.bin", "cp_ofdm4f2.bin" },
        { "follow=1\nfollow_fix=1\nfollow_fast=1\nrx_log=1\n", "ap_ofdm4hl2.bin", "cp_ofdm4g2.bin" },
        { "steady=1\n", "ap_ofdm4s2.bin", "cp_ofdm4s2.bin" },
        { "steady=1\nfollow=1\nfollow_fast=1\n", "ap_ofdm4s2.bin", "cp_ofdm4s2.bin" },
        { "steady=1\nrx_log=1\n", "ap_ofdm4sl2.bin", "cp_ofdm4s2.bin" },
        { "steady=1\nfollow_fix=1\n", "ap_ofdm4sh2.bin", "cp_ofdm4s2.bin" },
        { "steady=1\nfollow_fix=1\nrx_log=1\n", "ap_ofdm4shl2.bin", "cp_ofdm4s2.bin" },
        /* the menu's choice, which wins over the switches of before */
        { "weights=Off\nfollow=1\n", NULL, NULL },
        { "weights=On\n", "ap_ofdm4f2.bin", "cp_ofdm4f2.bin" },
        { "weights=Faster\n", "ap_ofdm4f2.bin", "cp_ofdm4g2.bin" },
        { "weights=On + corrected\n", "ap_ofdm4h2.bin", "cp_ofdm4f2.bin" },
        { "weights=Faster + corrected\nrx_log=1\n", "ap_ofdm4hl2.bin", "cp_ofdm4g2.bin" },
        { "follow=1\nweights=Steadier\n", "ap_ofdm4s2.bin", "cp_ofdm4s2.bin" },
        { "weights=Steadier + corrected\n", "ap_ofdm4sh2.bin", "cp_ofdm4s2.bin" },
        { "weights=Steadier (short)\n", "ap_ofdm4s8.bin", "cp_ofdm4s8.bin" },
        { "weights=Steadier (short)\nrx_log=1\n", "ap_ofdm4s8l.bin", "cp_ofdm4s8.bin" },
        { "weights=Steadier (short) + corrected\n", "ap_ofdm4s8h.bin", "cp_ofdm4s8.bin" },
        { "weights=Steadier (short) + corrected\nrx_log=1\n", "ap_ofdm4s8hl.bin", "cp_ofdm4s8.bin" },
        { "steady=2\nfollow_fix=1\n", "ap_ofdm4s8h.bin", "cp_ofdm4s8.bin" },
        { "weights=nonsense\n", NULL, NULL },
        { "engine=E3T\n", NULL, NULL },
    };
    for (unsigned i = 0; i < sizeof k_img / sizeof k_img[0]; i++) {
        const char *ap = "x", *cp = "x";
        s = dev(k_img[i].in);
        const int fol = ofdm_dsp4_images(&s, &ap, &cp);
        if (!k_img[i].ap) { CHECK(!fol && !ap && !cp); continue; }
        CHECK(fol && ap && cp && !strcmp(ap, k_img[i].ap) && !strcmp(cp, k_img[i].cp));
    }
    /* Glitch cleanup */
    s = with("broken=Show\n");            CHECK(!s.hide && !s.conceal);
    s = both("broken=Show\nhide=1\nconceal=1\n", NULL); CHECK(!s.hide && !s.conceal);    /* those two are dev.conf's */
    s = with("broken=Soften\n");          CHECK(s.hide && !s.conceal);
    s = with("broken=Hide\n");            CHECK(!s.hide && s.conceal == 1);
    s = with("broken=Soften + hide\n");   CHECK(s.hide && s.conceal == 1);
    s = with("broken=Hide rows\n");       CHECK(!s.hide && s.conceal == 2);
    s = dev("hide=1\nconceal=0\n");       CHECK(s.hide && !s.conceal);   /* a file of before, now dev.conf */
    /* E3T: Hide and Hide rows soften, as E3T could not be flown with them */
    s = with("engine=E3T\n");                        CHECK(s.hide && !s.conceal);
    s = with("engine=E3T\nbroken=Hide\n");          CHECK(s.hide && !s.conceal);
    s = with("engine=E3T\nbroken=Hide rows\n");     CHECK(s.hide && !s.conceal);
    s = with("engine=E3T\nbroken=Soften + hide\n"); CHECK(s.hide && !s.conceal);
    s = with("engine=E3T\nbroken=Show\n");          CHECK(!s.hide && !s.conceal);
    s = with("engine=E3T\nbroken=Soften\n");        CHECK(s.hide && !s.conceal);
    s = both("broken=Hide\n", "engine=E3T\n");      CHECK(s.engine == E3T && s.hide && !s.conceal);
    /* Warnings bring Signal lost */
    s = with("warnings=Off\n");                CHECK(!s.warnings && !s.lost);
    s = with("warnings=Recording too\n");      CHECK(s.warnings == 2 && s.lost);
    s = with("lost=0\n");                      CHECK(s.lost);              /* the old setting: gone */
    s = both("", "lost=0\n");                  CHECK(!s.lost && s.warnings == 1);
    /* Recording, and Lossless recording of before */
    s = with("recording=Off\n");               CHECK(s.recording == OFDM_REC_OFF && s.cells == 0);
    s = with("recording=DJI (30 fps)\n");      CHECK(s.recording == OFDM_REC_DJI && s.cells == 0);
    s = with("recording=Lossless (60 fps)\n"); CHECK(s.recording == OFDM_REC_LOSSLESS && s.cells == 2);
    s = with("recording=Both\n");              CHECK(s.recording == OFDM_REC_BOTH && s.cells == 1);
    s = with("cells=Off\n");                   CHECK(s.recording == OFDM_REC_DJI && s.cells == 0);
    s = with("cells=Both\n");                  CHECK(s.recording == OFDM_REC_BOTH && s.cells == 1);
    s = with("cells=Lossless only\n");         CHECK(s.recording == OFDM_REC_LOSSLESS && s.cells == 2);
    s = with("cells=Off\nrecording=Both\n");   CHECK(s.recording == OFDM_REC_BOTH);
    s = with("recording=nonsense\ncells=Lossless only\n"); CHECK(s.recording == OFDM_REC_LOSSLESS);
    s = with("rec_start=As soon as the picture is there\n"); CHECK(s.rec_start == OFDM_REC_START_PICTURE);
    s = with("rec_start=Switch or button\n");                CHECK(s.rec_start == OFDM_REC_START_SWITCH);
    s = with("rec_start=Automatic\n");                       CHECK(s.rec_start == OFDM_REC_START_PICTURE);
    s = with("rec_switch=0\n");                CHECK(s.rec_switch);        /* always: the setting is gone */
    s = both("", "rec_switch=0\n");            CHECK(!s.rec_switch);
    /* the LO offset of DSP 4 antennas (view/load.h): -92 kHz unless dev.conf replaces it; not from the menu */
    ofdm_settings_read("there/is/no/such.conf", &s); CHECK(s.lo_offset == OFDM_LO_OFFSET_4ANT && s.lo_offset == -92);
    CHECK(s.side_ant == 0 && dev("side_ant=Headband\n").side_ant == 3 && dev("side_ant=As before\n").side_ant == 4);
    CHECK(dev("side_ant=Left headband\n").side_ant == 1 && dev("side_ant=Right headband\n").side_ant == 2);
    CHECK(dev("side_ant=?\n").side_ant == 0 && with("side_ant=Headband\n").side_ant == 3 && both("side_ant=Headband\n", "side_ant=As before\n").side_ant == 4);     /* the menu; dev.conf over it */
    s = both("", "lo_offset=-105\n");         CHECK(s.lo_offset == -105);
    s = both("", "lo_offset=-210\n");         CHECK(s.lo_offset == -210);
    s = both("", "lo_offset=-600\n");         CHECK(s.lo_offset == -92);  /* beyond what the L1C takes: the default */
    s = with("lo_offset=-105\n");             CHECK(s.lo_offset == -92);  /* a development switch */
    /* the IQ recorder: dev.conf only (engine=IQ recorder or iq_rec=1); one a 0.2.3-dev menu saved is DSP now */
    ofdm_settings_read("there/is/no/such.conf", &s);
    CHECK(!s.iq_rec && s.iq_ant == -1 && s.iq_gain == OFDM_IQ_GAIN_AUTO && s.iq_ram_mb == 0 && s.iq_bits == 8);
    s = with("engine=IQ recorder\n");         CHECK(!s.iq_rec && s.engine == DSP4);
    s = with("engine=E3T\n");                 CHECK(!s.iq_rec && s.engine == E3T);
    s = both("engine=DSP (recommended)\n", "iq_rec=1\n"); CHECK(s.iq_rec && s.engine == E3T);
    s = both("engine=IQ recorder\n", "iq_rec=0\n");       CHECK(!s.iq_rec);
    s = both("", "engine=IQ recorder\n");     CHECK(s.iq_rec && s.engine == E3T);
    s = with("iq_rec=1\n");                   CHECK(!s.iq_rec);        /* a development switch */
    s = dev("iq_ant=2\niq_gain=-6\niq_ram_mb=256\niq_bits=6\n");
    CHECK(s.iq_ant == 2 && s.iq_gain == -6 && s.iq_ram_mb == 256 && s.iq_bits == 6);
    s = dev("iq_ant=7\niq_gain=auto\niq_ram_mb=4096\niq_bits=12\n");
    CHECK(s.iq_ant == -1 && s.iq_gain == OFDM_IQ_GAIN_AUTO && s.iq_ram_mb == 0 && s.iq_bits == 8);
    /* the queue: 32..256 MB (at least 4 writes of 8 MB; the goggles have some 90 MB free), the default 48 */
    s = dev("iq_ram_mb=32\n");                CHECK(s.iq_ram_mb == 32);
    s = dev("iq_ram_mb=16\n");                CHECK(s.iq_ram_mb == 0);
    s = dev("iq_ram_mb=257\n");               CHECK(s.iq_ram_mb == 0);
    s = dev("iq_ram_mb=512\n");               CHECK(s.iq_ram_mb == 0);
    CHECK(IQ_REC_RAM_MB == 48u && IQ_REC_RAM_MB >= 4u * (IQ_REC_CHUNK >> 20));
    s = dev("iq_gain=99\n");                  CHECK(s.iq_gain == OFDM_IQ_GAIN_AUTO);
    s = dev("iq_gain=0\n");                   CHECK(s.iq_gain == 0);
    printf(fails ? "%d FAILED\n" : "engine_select: ok\n", fails);
    return fails != 0;
}
