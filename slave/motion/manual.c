/* Manual control of M1..M5 after homing: the body of the prototype's main loop and its
 * helpers apply_m12_limit(), m12_manual_tick(), m3_manual_tick(), m45_manual_tick(),
 * the potentiometer mapping and the two buttons.
 *
 * What changed with the two-board split:
 *  - encoder deltas, buttons and the potentiometer value arrive from the master in
 *    INPUT frames (every 2 ms) instead of being read from local timers and pins;
 *  - the buttons were edge interrupts with a 200 ms lock-out; the same lock-out is
 *    applied to press edges seen in consecutive frames;
 *  - one call = one control tick with a fixed dt instead of one main-loop pass.
 */
#include <math.h>
#include "motion.h"
#include "hw_if.h"
#include "step_engine.h"

static Mode current_mode = MODE_PRECISION;
static Enc4Sel enc4_sel = SEL_M4;
static Enc4Sel motion_enc4_sel = SEL_M4;
static uint32_t pot_filter_q3 = POT_ADC_CENTER_COUNTS << POT_FILTER_SHIFT;
static int32_t coupled_m5_ratio_x1000 = POT_RATIO_CENTER_X1000;
static uint32_t pot_latest = POT_ADC_CENTER_COUNTS;
static uint32_t pot_last_sample_ms;

static uint8_t m3_manual_endstop_latched = 0u;
static int32_t m3_manual_endstop_position = 0;
static uint32_t m3_last_report_ms;

static uint16_t btn_prev;
static uint32_t btn_last_ms[2];
static uint8_t btn_seen[2];
static uint16_t out_bits;

/* ---- potentiometer (M5 speed ratio in coupled mode) ---- */
static int32_t pot_adc_to_ratio_x1000(uint32_t adc)
{
#if POT_ADC_REVERSED
    adc = POT_ADC_MAX_COUNTS - adc;
#endif

    const uint32_t low = POT_ADC_CENTER_COUNTS - POT_ADC_DEADBAND_COUNTS;
    const uint32_t high = POT_ADC_CENTER_COUNTS + POT_ADC_DEADBAND_COUNTS;

    if (adc >= low && adc <= high)
        return POT_RATIO_CENTER_X1000;

    if (adc < low) {
        return POT_RATIO_MIN_X1000 +
               (int32_t)(((uint64_t)adc *
                          (POT_RATIO_CENTER_X1000 - POT_RATIO_MIN_X1000) +
                          low / 2u) / low);
    }

    return POT_RATIO_CENTER_X1000 +
           (int32_t)(((uint64_t)(adc - high) *
                      (POT_RATIO_MAX_X1000 - POT_RATIO_CENTER_X1000) +
                      (POT_ADC_MAX_COUNTS - high) / 2u) /
                     (POT_ADC_MAX_COUNTS - high));
}

static void pot_seed(uint32_t initial_pot)
{
    pot_latest = initial_pot;
    pot_filter_q3 = initial_pot << POT_FILTER_SHIFT;
    coupled_m5_ratio_x1000 = pot_adc_to_ratio_x1000(initial_pot);
}

static void pot_ratio_update(void)
{
    uint32_t now = motion_ms();

    if ((uint32_t)(now - pot_last_sample_ms) < POT_SAMPLE_PERIOD_MS)
        return;
    pot_last_sample_ms = now;

    uint32_t raw = pot_latest;      /* prototype: one ADC conversion */
    int32_t error_q3 = (int32_t)(raw << POT_FILTER_SHIFT) -
                       (int32_t)pot_filter_q3;
    pot_filter_q3 = (uint32_t)((int32_t)pot_filter_q3 +
                               error_q3 / (int32_t)(1u << POT_FILTER_SHIFT));

    uint32_t filtered =
        (pot_filter_q3 + (1u << (POT_FILTER_SHIFT - 1u))) >> POT_FILTER_SHIFT;
    coupled_m5_ratio_x1000 = pot_adc_to_ratio_x1000(filtered);
}

/* ---- buttons (prototype HAL_GPIO_EXTI_Callback) ---- */
static bool button_accept(int which)
{
    uint32_t now = motion_ms();
    if (btn_seen[which] && (uint32_t)(now - btn_last_ms[which]) < BUTTON_DEBOUNCE_MS)
        return false;
    btn_seen[which] = 1u;
    btn_last_ms[which] = now;
    return true;
}

static void buttons_update(const LinkIn *in)
{
    if (!in->fresh)
        return;
    if (in->resynced) {             /* link (re)started: a held button is not a press */
        btn_prev = in->buttons;
        return;
    }
    uint16_t pressed = (uint16_t)(in->buttons & (uint16_t)~btn_prev);
    btn_prev = in->buttons;

    if ((pressed & (1u << IN_BTN_GAIN)) && button_accept(0)) {
        current_mode = (current_mode == MODE_PRECISION)
            ? MODE_FAST : MODE_PRECISION;
        ev_post(EV_GAIN, current_mode == MODE_FAST ? 300 : 100, 0, 0);
    }

    if ((pressed & (1u << IN_BTN_ENC4_MODE)) && button_accept(1)) {
        if (enc4_sel == SEL_M4)
            enc4_sel = SEL_M5;
        else if (enc4_sel == SEL_M5)
            enc4_sel = SEL_M4_M5_COUPLED;
        else
            enc4_sel = SEL_M4;
        ev_post(EV_ENC4_MODE, enc4_sel, 0, 0);
    }
}

static void reset_m4_m5_motion_state(void)
{
    for (uint8_t m = AX_M4; m <= AX_M5; m++)
        stop_motor_motion(m);
}

/* ---- M1/M2: soft limits from the feedback encoders ---- */
static void apply_m12_limit(uint8_t axis, int32_t *input)
{
    ManualLimit *limit = &m12_limit[axis];
    Motor *m = &mot[axis];

    if (!limit->ready)
        return;

    uint8_t old_min = limit->min_active;
    uint8_t old_max = limit->max_active;
    limit->position = home_position(axis);

    if (limit->min_active)
        limit->min_active =
            limit->position < limit->min_count + M12_LIMIT_RELEASE_COUNTS;
    else
        limit->min_active = limit->position <= limit->min_count;

    if (limit->max_active)
        limit->max_active =
            limit->position > limit->max_count - M12_LIMIT_RELEASE_COUNTS;
    else
        limit->max_active = limit->position >= limit->max_count;

    uint8_t min_activated = !old_min && limit->min_active;
    uint8_t max_activated = !old_max && limit->max_active;

    uint8_t block_input =
        (limit->min_active && *input < 0) ||
        (limit->max_active && *input > 0);
    if (block_input) {
        *input = 0;
        m->accum_num = 0;
    }

    int32_t logical_error =
        (m->target_pos - m->current_pos) * m->dir_sign;
    float logical_vel = m->vel * (float)m->dir_sign;
    uint8_t moving_outward =
        (limit->min_active &&
         (logical_error < 0 || logical_vel < 0.0f)) ||
        (limit->max_active &&
         (logical_error > 0 || logical_vel > 0.0f));

    if (moving_outward)
        stop_motor_motion(axis);

    /* Report only a newly reached manual limit, after motion is stopped. */
    if (min_activated)
        ev_post(EV_M12_LIMIT, axis, 0, limit->position);
    if (max_activated)
        ev_post(EV_M12_LIMIT, axis, 1, limit->position);
}

static void manual_position_tick(uint8_t mi, int32_t input,
                                 int32_t gain_pct, float dt,
                                 float max_speed_sps, float accel_sps2)
{
    Motor *m = &mot[mi];

    if (!motor_ready[mi])
        return;

    manual_target_update(m, input, gain_pct);
    control_tick(mi, dt, max_speed_sps, accel_sps2);
}

static void m12_manual_tick(uint8_t axis, int32_t input, float dt)
{
    if (axis > AX_M2)
        return;

    apply_m12_limit(axis, &input);
    manual_position_tick(axis, input, MANUAL_FIXED_GAIN_PCT,
                         dt, M12_MANUAL_MAX_SPEED_SPS,
                         M12_MANUAL_ACCEL_SPS2);
}

static void m3_manual_tick(int32_t input, float dt)
{
    Motor *m = &mot[AX_M3];

    if (!motor_ready[AX_M3])
        return;

    int32_t raw_input = input;
    uint8_t endstop_active = m3_endstop_active();
    uint8_t endstop_activated = 0u;

    if (!m3_manual_endstop_latched && endstop_active) {
        m3_manual_endstop_latched = 1u;
        m3_manual_endstop_position = m->current_pos;
        endstop_activated = 1u;
    } else if (m3_manual_endstop_latched && !endstop_active) {
        uint8_t released_by_position =
            (M3_HOME_SEEK_DIRECTION < 0) ?
            (m->current_pos >= m3_manual_endstop_position +
                               M3_MANUAL_LIMIT_RELEASE_STEPS) :
            (m->current_pos <= m3_manual_endstop_position -
                               M3_MANUAL_LIMIT_RELEASE_STEPS);
        if (released_by_position)
            m3_manual_endstop_latched = 0u;
    }

    int32_t input_direction = input * m->dir_sign;
    uint8_t input_toward_endstop =
        (M3_HOME_SEEK_DIRECTION < 0) ?
        (input_direction < 0) : (input_direction > 0);
    if (m3_manual_endstop_latched && input_toward_endstop) {
        input = 0;
        m->accum_num = 0;
    }

    int32_t position_error = m->target_pos - m->current_pos;
    uint8_t target_toward_endstop =
        (M3_HOME_SEEK_DIRECTION < 0) ?
        (position_error < 0 || m->vel < 0.0f) :
        (position_error > 0 || m->vel > 0.0f);
    if (m3_manual_endstop_latched && target_toward_endstop)
        stop_motor_motion(AX_M3);

    /*
     * When the operator reverses M3, discard motion queued in the old
     * direction. Keep the current velocity so control_tick() decelerates and
     * reverses it using M3_MANUAL_ACCEL_SPS2 instead of changing it abruptly.
     */
    position_error = m->target_pos - m->current_pos;
    uint8_t input_reverses_queued_motion =
        (input_direction > 0 && position_error < 0) ||
        (input_direction < 0 && position_error > 0);
    if (input_reverses_queued_motion) {
        m->current_pos = step_target_here(AX_M3);   /* target = position, fraction cleared */
        m->target_pos = m->current_pos;
        m->accum_num = 0;
    }

    /* Report a newly reached limit only after outward motion stops. */
    if (endstop_activated)
        ev_post(EV_M3_MIN_ENDSTOP, m3_manual_endstop_position, 0, 0);

    manual_target_update(m, input, MANUAL_FIXED_GAIN_PCT);
    control_tick(AX_M3, dt, M3_MANUAL_MAX_SPEED_SPS,
                 M3_MANUAL_ACCEL_SPS2);

    uint32_t now_ms = motion_ms();
    uint8_t motion_active =
        raw_input != 0 ||
        m->target_pos != m->current_pos ||
        fabsf(m->vel) >= MANUAL_STOP_SPEED_EPSILON_SPS;
    if (!endstop_activated && motion_active &&
        (uint32_t)(now_ms - m3_last_report_ms) >=
        M3_POSITION_REPORT_PERIOD_MS) {
        m3_last_report_ms = now_ms;
        ev_post(EV_M3_POS, m->current_pos, m->target_pos,
                m->target_pos - m->current_pos);
    }
}

static void m45_manual_tick(Enc4Sel selected, int32_t input,
                            int32_t gain_pct, float dt)
{
    if (selected == SEL_M4_M5_COUPLED) {
        float m4_speed = COUPLED_M4_BASE_SPEED_SPS;

        if (motor_ready[AX_M4]) {
            coupled_velocity_tick(
                AX_M4, COUPLED_M4_RETRACT_SIGN * m4_speed,
                dt, M45_MANUAL_ACCEL_SPS2);
        }
        if (motor_ready[AX_M5]) {
            coupled_velocity_tick(
                AX_M5, COUPLED_M5_RETRACT_SIGN * m4_speed *
                ((float)coupled_m5_ratio_x1000 /
                 (float)POT_RATIO_SCALE),
                dt, M45_MANUAL_ACCEL_SPS2);
        }
        return;
    }

    int32_t m4_input = (selected == SEL_M4) ? input : 0;
    int32_t m5_input = (selected == SEL_M5) ? input : 0;

    manual_position_tick(AX_M4, m4_input, gain_pct, dt,
                         M45_MANUAL_MAX_SPEED_SPS,
                         M45_MANUAL_ACCEL_SPS2);
    manual_position_tick(AX_M5, m5_input, gain_pct, dt,
                         M45_MANUAL_MAX_SPEED_SPS,
                         M45_MANUAL_ACCEL_SPS2);
}

/* Counts of the master encoder assigned to an axis in this tick. */
static int32_t in_delta(const LinkIn *in, uint8_t ax)
{
    int8_t e = axis_cfg[ax].in_enc;
    if (e < 0 || !in->fresh)
        return 0;
    return in->delta[e] * axis_cfg[ax].in_sign;
}

/* ---- public ---- */
void manual_begin(const LinkIn *in)
{
    current_mode = MODE_PRECISION;
    enc4_sel = SEL_M4;
    motion_enc4_sel = enc4_sel;
    m3_manual_endstop_latched = 0u;
    m3_last_report_ms = motion_ms();
    pot_last_sample_ms = motion_ms();
    btn_prev = in->up ? in->buttons : 0u;
    btn_seen[0] = btn_seen[1] = 0u;
    out_bits = 0u;
    pot_seed(in->up ? in->adc[IN_ADC_RATIO_POT] : POT_ADC_CENTER_COUNTS);
    for (uint8_t ax = AX_M1; ax <= AX_M5; ax++) {
        motor_sync(ax);
        mot[ax].target_pos = mot[ax].current_pos;
        mot[ax].accum_num = 0;
        mot[ax].vel = 0.0f;
    }
    ev_post(EV_CONTROL_START, enc4_sel, 0, 0);
}

/* One pass of the prototype's main loop. */
void manual_tick(const LinkIn *in, float dt)
{
    for (uint8_t ax = AX_M1; ax <= AX_M5; ax++)
        motor_sync(ax);

    if (in->fresh) {
        pot_latest = in->adc[IN_ADC_RATIO_POT];
        if (in->resynced)
            pot_seed(pot_latest);
    }
    buttons_update(in);

    int32_t gain_pct = (current_mode == MODE_FAST) ? 300 : 100;
    uint16_t leds = 0u;
    if (current_mode == MODE_FAST)
        leds |= (uint16_t)(1u << OUT_BIT_GAIN_LED);

    pot_ratio_update();

    Enc4Sel selected = enc4_sel;
    if (selected == SEL_M4) {
        leds |= (uint16_t)(1u << OUT_BIT_ENC4_LED);
    } else if (selected == SEL_M4_M5_COUPLED) {
        if ((motion_ms() / 250u) & 1u)
            leds |= (uint16_t)(1u << OUT_BIT_ENC4_LED);
    }
    out_bits = leds;

    int32_t delta_m1 = in_delta(in, AX_M1);
    int32_t delta_m2 = in_delta(in, AX_M2);
    int32_t delta_m3 = in_delta(in, AX_M3);
    int32_t delta_m45 = in_delta(in, AX_M4);    /* M4 and M5 share one master encoder */

    if (selected != motion_enc4_sel) {
        reset_m4_m5_motion_state();
        motion_enc4_sel = selected;
        delta_m45 = 0;
    }

    m12_manual_tick(AX_M1, delta_m1, dt);
    m12_manual_tick(AX_M2, delta_m2, dt);
    m3_manual_tick(delta_m3, dt);
    m45_manual_tick(selected, delta_m45, gain_pct, dt);
}

/* Master link lost: every axis decelerates to a stop with its own acceleration and
 * holds position. Coupled mode (which runs without operator input) is left; the
 * operator has to select it again after the link returns. */
void manual_link_lost(void)
{
    static const float accel[5] = {
        M12_MANUAL_ACCEL_SPS2, M12_MANUAL_ACCEL_SPS2, M3_MANUAL_ACCEL_SPS2,
        M45_MANUAL_ACCEL_SPS2, M45_MANUAL_ACCEL_SPS2
    };
    if (enc4_sel == SEL_M4_M5_COUPLED) {
        enc4_sel = SEL_M4;          /* manual_tick() then stops M4/M5 as on any mode change */
        ev_post(EV_ENC4_MODE, enc4_sel, 1, 0);
    }
    for (uint8_t ax = AX_M1; ax <= AX_M5; ax++)
        if (motor_ready[ax])
            brake_to_stop(ax, accel[ax]);
}

uint16_t manual_out_bits(void)
{
    return out_bits;
}

uint8_t manual_ui_bits(void)
{
    return (uint8_t)((uint8_t)enc4_sel | (current_mode == MODE_FAST ? 0x04u : 0u));
}

uint16_t manual_limit_mask(void)
{
    uint16_t mask = 0u;
    if (m12_limit[0].ready && (m12_limit[0].min_active || m12_limit[0].max_active)) mask |= 1u << AX_M1;
    if (m12_limit[1].ready && (m12_limit[1].min_active || m12_limit[1].max_active)) mask |= 1u << AX_M2;
    if (m3_manual_endstop_latched) mask |= 1u << AX_M3;
    return mask;
}
