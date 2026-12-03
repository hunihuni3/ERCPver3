/* Axis table: which connector does what, directions, ratios, currents.
 *
 * Connector assignment agreed on 2026-12-01:
 *   slave  M1 J8, M2 J11, M3 J13, M4 J15, M5 J17, M6 J9, M7 J10
 *          M1 feedback encoder -> J25 (ENC4, PA0/PA1, TIM5)
 *          M2 feedback encoder -> J24 (ENC3, PC6/PC7, TIM8)
 *          feeder optical sensors -> J18 (left, M6) and J19 (right, M7)
 *          M3 endstop -> SW4
 *   master knob 1 -> J11 (ENC6), knob 2 -> J18 (ENC7), elevator -> J19 (ENC8),
 *          catheter/guidewire input -> J20 (ENC9)
 *
 * UNVERIFIED ON HARDWARE: every direction and sign below is the prototype's value.
 * The new wiring may differ.
 *
 * 2026-12-03: M1, M2, M3, M6 and M7 are enabled for the slave-only homing test (these
 * are the motors connected now). Their directions were NOT checked with "jog" first.
 * M4/M5 are not connected and stay off.
 */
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
    /* M3: endstop switch on SW4, pressed = high (M3_ENDSTOP_ACTIVE_LEVEL). */
    [AX_M3] = { .enabled = 1, .dir_invert = 0, .dir_sign = +1,
                .in_enc = IN_ENC8, .in_sign = +1, .fb_enc = -1, .fb_esign = +1,
                .run_ma = M3_RUN_CURRENT_MA,
                .scale_num = M3_MANUAL_SCALE_NUM, .scale_den = M3_MANUAL_SCALE_DEN },
    /* M4/M5 share the fourth knob. Keep in_enc at -1 until an encoder is really plugged
     * into master J20: an empty port floats and would move these motors. */
    [AX_M4] = { .enabled = 0, .dir_invert = 0, .dir_sign = +1,
                .in_enc = -1 /* IN_ENC9 */, .in_sign = +1, .fb_enc = -1, .fb_esign = +1,
                .run_ma = M4_RUN_CURRENT_MA, .scale_num = 1, .scale_den = 1 },
    [AX_M5] = { .enabled = 0, .dir_invert = 0, .dir_sign = +1,
                .in_enc = -1 /* IN_ENC9 */, .in_sign = +1, .fb_enc = -1, .fb_esign = +1,
                .run_ma = M5_RUN_CURRENT_MA, .scale_num = 1, .scale_den = 1 },
    /* Feeder: dir_sign holds the prototype's M2_FEEDER_DIRECTION / M3_FEEDER_DIRECTION.
     * dir_invert = 1 on both rails: on the new wiring both ran backwards during homing
     * (seen on the machine, 2026-12-03). This turns homing and pedal feed around together. */
    [AX_M6] = { .enabled = 1, .dir_invert = 1, .dir_sign = M2_FEEDER_DIRECTION,
                .in_enc = -1, .in_sign = +1, .fb_enc = -1, .fb_esign = +1,
                .run_ma = M6_RUN_CURRENT_MA, .scale_num = 1, .scale_den = 1 },
    [AX_M7] = { .enabled = 1, .dir_invert = 1, .dir_sign = M3_FEEDER_DIRECTION,
                .in_enc = -1, .in_sign = +1, .fb_enc = -1, .fb_esign = +1,
                .run_ma = M7_RUN_CURRENT_MA, .scale_num = 1, .scale_den = 1 },
};
