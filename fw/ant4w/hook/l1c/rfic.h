/* SPDX-License-Identifier: MIT */
#ifndef S2_AMT_LITE_RFIC_H
#define S2_AMT_LITE_RFIC_H

#include <stdint.h>
#include "../s2/s2_l1c_amt_lite.h"

int s2_amt_lite_init_afe(void);
enum s2_amt_lite_status s2_amt_lite_measure_rc(uint32_t port, uint32_t *rc_code);
uint32_t s2_amt_lite_rf_fem_b1(void);
enum s2_amt_lite_status s2_amt_lite_rf_start(const volatile struct s2_amt_lite_tune *tune,
                                             uint32_t *rf_reg_check);
void s2_amt_lite_rf_set_sides(uint32_t sides, int running); /* S2_AMT_LITE_ANT_SIDES */
uint32_t s2_amt_lite_rf_sides(void);
enum s2_amt_lite_status s2_amt_lite_rf_set_gain(uint32_t ant_mask, int32_t gain_ant2_db,
                                                int32_t gain_ant3_db);
void s2_amt_lite_rf_stop(uint32_t ant_mask);

#endif
