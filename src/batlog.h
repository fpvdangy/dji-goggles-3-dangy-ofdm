/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef OFDM_BATLOG_H
#define OFDM_BATLOG_H
#include "tg.h"
/* data/open_ofdm/health.csv (and health.csv.1): battery, temperatures, fan, CPU and memory every 30 s, see batlog.c */
#define OFDM_BATLOG_FILE "health.csv"
void ofdm_batlog_start(const tg_host *h, const char *data_dir, const char *run_dir);
#endif
