/* Shared motion state and the prototype's ramp functions.
 *
 * control_tick(), coupled_velocity_tick() and manual_target_update() keep the
 * prototype's arithmetic line for line. The only difference is how steps leave the
 * MCU: the prototype emitted "n" pulses itself in a busy-wait loop; here the function
 * hands the velocity and the target to the step interrupt.
 */
#include <math.h>
#include "motion.h"
#include "hw_if.h"
#include "step_engine.h"

Motor mot[N_AXES];
uint8_t motor_ready[N_AXES];
ManualLimit m12_limit[2];

static uint32_t s_ms;
static uint32_t s_sub;

void motion_core_init(void)
{
    for (uint8_t i = 0; i < N_AXES; i++) {
        mot[i].manual_scale_num = axis_cfg[i].scale_num;
        mot[i].manual_scale_den = axis_cfg[i].scale_den;
        mot[i].dir_sign = axis_cfg[i].dir_sign;
        mot[i].accum_num = 0;
        mot[i].target_pos = 0;
        mot[i].current_pos = 0;
        mot[i].vel = 0.0f;
        motor_ready[i] = 0;
    }
    m12_limit[0].ready = 0;
    m12_limit[1].ready = 0;
    s_ms = 0;
    s_sub = 0;
}

/* Called once per control tick by the supervisor. */
void motion_time_tick(void)
{
    if (++s_sub >= CONTROL_TICK_HZ / 1000u) {
        s_sub = 0;
        s_ms++;
    }
}

uint32_t motion_ms(void)
{
    return s_ms;
}

const char *home_status_name(HomeStatus status)
{
    switch (status) {
    case HOME_OK:                  return "OK";
    case HOME_NO_HARDSTOP:         return "NO_HARDSTOP";
    case HOME_ENCODER_FAULT:       return "ENCODER_FAULT";
    case HOME_SPAN_FAULT:          return "SPAN_FAULT";
    case HOME_RETURN_FAULT:        return "RETURN_FAULT";
    case HOME_DRIVER_FAULT:        return "DRIVER_FAULT";
    case HOME_SWITCH_NOT_RELEASED: return "SWITCH_NOT_RELEASED";
    case HOME_BUSY:                return "BUSY";
    default:                       return "UNKNOWN";
    }
}

/* Steps per second -> phase increment per step-interrupt tick (Q30). */
int32_t sps_to_inc(float sps)
{
    const float limit = 0.95f * (float)STEP_TICK_HZ;
    if (sps > limit) sps = limit;
    if (sps < -limit) sps = -limit;
    return (int32_t)(sps * ((float)STEP_ONE / (float)STEP_TICK_HZ));
}

void motor_sync(uint8_t ax)
{
    mot[ax].current_pos = step_pos(ax);
}

/* current_pos counts emitted STEP pulses; it is not encoder feedback. */
void control_tick(uint8_t ax, float dt, float max_speed_sps, float accel_sps2)
{
    Motor *m = &mot[ax];
    int32_t error   = m->target_pos - m->current_pos;
    int32_t abs_err = (error < 0) ? -error : error;

    float v_stop = sqrtf(2.0f * accel_sps2 * (float)abs_err);
    float v_cmd  = (v_stop < max_speed_sps) ? v_stop : max_speed_sps;
    if (error < 0) v_cmd = -v_cmd;

    float dv_max = accel_sps2 * dt;
    float dv = v_cmd - m->vel;
    if (dv >  dv_max) dv =  dv_max;
    if (dv < -dv_max) dv = -dv_max;
    m->vel += dv;

    step_set_target(ax, m->target_pos);
    step_set_mode(ax, STEP_POS);

    if (abs_err == 0 &&
        fabsf(m->vel) < MANUAL_STOP_SPEED_EPSILON_SPS) {
        m->vel = 0.0f;
        step_set_inc(ax, 0);        /* also clears the phase accumulator (emit_accum = 0) */
        return;
    }

    /* The step interrupt sets DIR from the sign of the rate and never steps while
     * pos == target, which replaces the prototype's "n" clamp and its pulse loop. */
    step_set_inc(ax, sps_to_inc(m->vel));
}

void coupled_velocity_tick(uint8_t ax, float command_vel, float dt, float accel_sps2)
{
    Motor *m = &mot[ax];
    float dv_max = accel_sps2 * dt;
    float dv = command_vel - m->vel;
    if (dv >  dv_max) dv =  dv_max;
    if (dv < -dv_max) dv = -dv_max;
    m->vel += dv;

    if (fabsf(command_vel) < MANUAL_STOP_SPEED_EPSILON_SPS &&
        fabsf(m->vel) < MANUAL_STOP_SPEED_EPSILON_SPS) {
        m->vel = 0.0f;
        m->current_pos = step_halt(ax);
        m->target_pos = m->current_pos;
        m->accum_num = 0;
        return;
    }

    step_set_mode(ax, STEP_VEL);
    step_set_inc(ax, sps_to_inc(m->vel));
    m->current_pos = step_pos(ax);
    m->target_pos = m->current_pos;
    m->accum_num = 0;
}

void manual_target_update(Motor *m, int32_t input, int32_t gain_pct)
{
    int64_t one_step =
        (int64_t)100 * INPUT_COUNT_TO_MICROSTEP_DEN *
        m->manual_scale_den;

    m->accum_num +=
        (int64_t)input * gain_pct * INPUT_COUNT_TO_MICROSTEP_NUM *
        m->manual_scale_num * m->dir_sign;

    while (m->accum_num >= one_step) {
        m->accum_num -= one_step;
        m->target_pos++;
    }
    while (m->accum_num <= -one_step) {
        m->accum_num += one_step;
        m->target_pos--;
    }
}

void stop_motor_motion(uint8_t ax)
{
    Motor *m = &mot[ax];
    m->current_pos = step_halt(ax);
    m->target_pos = m->current_pos;
    m->accum_num = 0;
    m->vel = 0.0f;
}

void reset_motor_motion_state(uint8_t ax)
{
    Motor *m = &mot[ax];
    (void)step_halt(ax);
    step_set_pos(ax, 0);
    m->current_pos = 0;
    m->target_pos = 0;
    m->accum_num = 0;
    m->vel = 0.0f;
}

/* ---- helpers for the fixed-rate moves of homing and the feeder ---- */
void axis_run(uint8_t ax, int32_t sps)
{
    step_set_mode(ax, STEP_VEL);
    step_set_inc(ax, sps_to_inc((float)sps));
}

void axis_goto(uint8_t ax, int32_t target, uint32_t sps)
{
    int32_t pos = step_pos(ax);
    step_set_target(ax, target);
    step_set_mode(ax, STEP_POS);
    step_set_inc(ax, sps_to_inc(target >= pos ? (float)sps : -(float)sps));
}

int32_t axis_steps_since(uint8_t ax, int32_t *last_pos)
{
    int32_t p = step_pos(ax);
    int32_t d = p - *last_pos;
    *last_pos = p;
    return d < 0 ? -d : d;
}

/* Link lost: keep only as much queued motion as is needed to decelerate. */
void brake_to_stop(uint8_t ax, float accel_sps2)
{
    Motor *m = &mot[ax];
    m->current_pos = step_pos(ax);
    m->accum_num = 0;

    float v = m->vel;
    int32_t dist = (int32_t)ceilf((v * v) / (2.0f * accel_sps2));
    int32_t brake_target = m->current_pos + ((v >= 0.0f) ? dist : -dist);
    int32_t err = m->target_pos - m->current_pos;

    /* Keep the existing target when it is closer than the braking distance. */
    if (v >= 0.0f) {
        if (err < 0 || err > dist) m->target_pos = brake_target;
    } else {
        if (err > 0 || -err > dist) m->target_pos = brake_target;
    }
}
