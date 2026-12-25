// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * log_rec.h — Record Logs: the goggles' live log (open_ofdm, kernel, SDR control, DSP, control-link radio, Tinkerglass:
 * everything the IQ stream's live log carries) written to a file as it comes, so a later log pull has the whole
 * session even when no phone or PC was connected.
 *
 * Where: the SD card's OpenOFDM/logs when a card is there, else data/open_ofdm/logs (kept under 32 MB, oldest first).
 * Switched from the IQ stream (TGIQ_CMD_LOGREC) by the openOFDM tester app or the tester web page:
 *  - LOGREC_ON     record now (until switched off or the view closes)
 *  - LOGREC_AUTO   record at every start of the view (dev.conf log_rec=1): the choice stays over power cycles
 *  - LOGREC_RXLOG  radio detail: the radio chip's gain, levels and weights in the log (dev.conf rx_log=1). It loads the
 *                  radio firmware image with the extra log, so it takes effect the next time the view starts.
 */
#ifndef OFDM_LOG_REC_H
#define OFDM_LOG_REC_H

#include <stddef.h>
#include <stdint.h>

#define LOGREC_ON        0x0001u /* recording now */
#define LOGREC_RXLOG     0x0002u /* radio detail chosen (dev.conf rx_log=1) */
#define LOGREC_AUTO      0x0004u /* record at every start (dev.conf log_rec=1) */
#define LOGREC_RXLOG_NOW 0x0008u /* state only: radio detail in effect in this run */
#define LOGREC_SD        0x0010u /* state only: the file is on the SD card */
#define LOGREC_SETTABLE  (LOGREC_ON | LOGREC_RXLOG | LOGREC_AUTO)

/* Once, after stderr went to open_ofdm.log: reads dev.conf, starts recording when log_rec=1 */
void log_rec_boot(void);
/* Changes the bits of mask to value (LOGREC_SETTABLE); AUTO and RXLOG are written to dev.conf. 0, -1 on a write error */
int  log_rec_set(uint32_t mask, uint32_t value);
/* LOGREC_* now; bytes written and the file's path (empty when none) */
uint32_t log_rec_state(uint64_t *bytes, char *path, size_t cap);
int  log_rec_active(void);
/* Where the recordings go when there is no SD card (for the log pull) */
#define LOGREC_DATA_DIR_NAME "logs"

#endif
