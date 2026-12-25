/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The health log's parsing of DJI's log lines (src/batlog.c). From the repository root:
 *   cc -O2 -Wall -Wextra -std=gnu11 -I../../device/sdk -Isrc -Igen -DBAT_LOG_SRC='"/tmp/batlog_test.log"' -o t test/batlog_test.c -lpthread && ./t
 * (from mods-external/open_ofdm of a tinkerglass checkout: its device/sdk has tg.h and tg_contract.h) */
#include "../src/batlog.c"
#include <assert.h>

int main(void) {
    FILE *f = fopen(BAT_LOG_SRC, "w");
    assert(f);
    /* older reports first: the parser must take the last of each */
    fputs("09-26 23:46:25.304  1192  1192 I DUSS7F  : 1,10,real_soc:61,bat_on_charge:0,full_capacity:2,batery_circle_time:0,current:5,temperature:390,bat_in_pos:0,authen_state:1,len:43\n", f);
    fputs("09-26 23:46:26.421   972  1705 I DUSS5A  : fan capture cnt[0:8]: period[3795260], cycle[1903280], duty[40], target[60], rps[120], rpm[7200]\n", f);
    fputs("09-26 23:46:31.416  8443  8488 I DUSS70  : [app_utils] handleGetBatteryInfoCb() line 71: IntegratedBatteryManager: get battery dynamic info: voltage[7544mv], percent[59], temp[400]\n", f);
    fputs("09-26 23:46:31.421   972  1705 I DUSS5A  : fan capture cnt[0:13]: period[3795440], cycle[1903420], duty[50], target[60], rps[131], rpm[7860]\n", f);
    fputs("09-26 23:46:31.421   972  1705 E DUSS5A  :            e3t_temperature_group, 0<-> 612,  60, 0, 0, 0\n", f);
    fputs("09-26 23:46:31.421   972  1705 E DUSS5A  :             s2_temperature_group, 2<-> 580,  60, 0, 0, 0\n", f);
    fputs("09-26 23:46:31.421   972  1705 E DUSS5A  :             rf_temperature_group, 0<-> 530,  60, 0, 0, 0\n", f);
    fputs("09-26 23:46:31.421   972  1705 E DUSS5A  :          panel_temperature_group, 1<-> 356,  60, 0, 0, 0\n", f);
    fputs("09-26 23:46:32.304  1192  1192 I DUSS7F  : 1,10,real_soc:59,bat_on_charge:1,full_capacity:2,batery_circle_time:0,current:0,temperature:400,bat_in_pos:0,authen_state:1,len:43\n", f);
    fclose(f);

    bat_dji d;
    bat_read_dji(&d);
    assert(d.soc == 59 && d.chg == 1 && d.cur == 0 && d.bt10 == 400);
    assert(d.mv == 7544);
    assert(d.rpm == 7860 && d.duty == 50 && d.target == 60);
    assert(d.t_e3t == 612 && d.t_s2 == 580 && d.t_rf == 530 && d.t_panel == 356);

    /* missing lines stay unknown (-1) and print as empty fields */
    f = fopen(BAT_LOG_SRC, "w");
    fputs("nothing of interest\n", f);
    fclose(f);
    bat_read_dji(&d);
    assert(d.soc == -1 && d.mv == -1 && d.rpm == -1 && d.t_e3t == -1);
    char b[12];
    assert(!strcmp(bat_i(b, -1), "") && !strcmp(bat_d(b, 612), "61.2"));

    /* a row and the header, into a file of its own */
    snprintf(bat_csv, sizeof bat_csv, "/tmp/batlog_test.csv");
    snprintf(bat_old, sizeof bat_old, "/tmp/batlog_test.csv.1");
    unlink(bat_csv);
    bat_cpu();
    bat_row("start");
    bat_row("tick");
    f = fopen(bat_csv, "r");
    char line[800];
    assert(fgets(line, sizeof line, f) && !strncmp(line, "time_unix,uptime_s,event,soc_pct", 32));
    int fields = 1;
    for (char *c = line; *c; c++) fields += *c == ',';
    assert(fgets(line, sizeof line, f) && strstr(line, ",start,"));
    int got = 1;
    for (char *c = line; *c; c++) got += *c == ',';
    assert(got == fields);
    assert(fgets(line, sizeof line, f) && strstr(line, ",tick,"));
    fclose(f);
    unlink(bat_csv);
    unlink(BAT_LOG_SRC);
    puts("batlog_test: ok");
    return 0;
}
