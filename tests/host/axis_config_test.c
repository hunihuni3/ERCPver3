/* Axis table for the PC tests: same values as slave/cfg/axis_config.c, but every axis
 * enabled and the fourth knob assigned, so the whole logic is exercised. */
#include "axis_config.h"
#include "app_config.h"

const AxisCfg axis_cfg[N_AXES] = {
    [AX_M1] = { .enabled = 1, .dir_invert = 0, .dir_sign = -1,
                .in_enc = IN_ENC6, .in_sign = +1, .fb_enc = FB_ENC4, .fb_esign = +1,
                .run_ma = M1_RUN_CURRENT_MA,
                .scale_num = M1_MANUAL_SCALE_NUM, .scale_den = M1_MANUAL_SCALE_DEN },
    [AX_M2] = { .enabled = 1, .dir_invert = 0, .dir_sign = +1,
                .in_enc = IN_ENC7, .in_sign = +1, .fb_enc = FB_ENC3, .fb_esign = -1,
                .run_ma = M2_RUN_CURRENT_MA,
                .scale_num = M2_MANUAL_SCALE_NUM, .scale_den = M2_MANUAL_SCALE_DEN },
    [AX_M3] = { .enabled = 1, .dir_invert = 0, .dir_sign = +1,
                .in_enc = IN_ENC8, .in_sign = +1, .fb_enc = -1, .fb_esign = +1,
                .run_ma = M3_RUN_CURRENT_MA,
                .scale_num = M3_MANUAL_SCALE_NUM, .scale_den = M3_MANUAL_SCALE_DEN },
    [AX_M4] = { .enabled = 1, .dir_invert = 0, .dir_sign = +1,
                .in_enc = IN_ENC9, .in_sign = +1, .fb_enc = -1, .fb_esign = +1,
                .run_ma = M4_RUN_CURRENT_MA, .scale_num = 1, .scale_den = 1 },
    [AX_M5] = { .enabled = 1, .dir_invert = 0, .dir_sign = +1,
                .in_enc = IN_ENC9, .in_sign = +1, .fb_enc = -1, .fb_esign = +1,
                .run_ma = M5_RUN_CURRENT_MA, .scale_num = 1, .scale_den = 1 },
    [AX_M6] = { .enabled = 1, .dir_invert = 0, .dir_sign = M2_FEEDER_DIRECTION,
                .in_enc = -1, .in_sign = +1, .fb_enc = -1, .fb_esign = +1,
                .run_ma = M6_RUN_CURRENT_MA, .scale_num = 1, .scale_den = 1 },
    [AX_M7] = { .enabled = 1, .dir_invert = 0, .dir_sign = M3_FEEDER_DIRECTION,
                .in_enc = -1, .in_sign = +1, .fb_enc = -1, .fb_esign = +1,
                .run_ma = M7_RUN_CURRENT_MA, .scale_num = 1, .scale_den = 1 },
};
