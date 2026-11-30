/* Insertion-tube feeder: M6 (left rail) and M7 (right rail).
 *
 * Port of the prototype's feeder mode, where the two feeder motors were on the "M2" and
 * "M3" outputs: m23_feeder_home() and m23_feeder_manual_run() with the foot pedal code.
 * Names of the prototype functions and structs are kept.
 *
 * Homing: both rails run at 1200 steps/s. Each rail counts BLOCKED -> CLEAR passes of
 * its optical sensor through a 2 ms filter; a sensor that starts blocked does not count
 * its first release. After the fifth pass a rail runs 3200 more steps and stops; the
 * other rail continues on its own. There is no travel limit and no timeout (by request,
 * as in the prototype): without sensor passes the rails keep running.
 *
 * Manual: hold-to-run with the foot pedals (right = forward, left = reverse), ramp
 * speed += accel / speed per step from 200 to 1700 steps/s, immediate stop on release.
 * In manual mode the right rail is slaved to the left one in the step interrupt, so
 * both rails always make exactly the same number of steps, as in the prototype where
 * one pulse drove both.
 */
#include <math.h>
#include "motion.h"
#include "hw_if.h"
#include "step_engine.h"

static const uint8_t feed_ax[2] = { AX_M6, AX_M7 };
static const uint8_t feed_din[2] = { DIN_FEEDER_SENSOR_M6, DIN_FEEDER_SENSOR_M7 };
static const uint32_t feed_extra[2] = { M2_HOME_EXTRA_STEPS, M3_HOME_EXTRA_STEPS };

static uint8_t f_act[2];        /* rail takes part (enabled and driver ready) */
static int8_t f_leader = -1;    /* index (0/1) of the rail whose steps are counted in manual mode */

/* Step direction of rail i for feeder direction "sign" (+1 = forward). */
static int32_t rail_dir(int i, int32_t sign)
{
    return (sign * axis_cfg[feed_ax[i]].dir_sign > 0) ? 1 : -1;
}

static uint8_t rail_blocked(int i)
{
    return hw_din(feed_din[i]) == M23_SENSOR_BLOCKED_LEVEL;
}

/* ======================= optical homing ======================= */
typedef struct {
    uint8_t stable_blocked;
    uint8_t candidate_blocked;
    uint8_t seen_block;
    uint32_t candidate_since_ms;
    uint32_t passes;
} M23HomeSensor;

static void m23_home_sensor_reset(M23HomeSensor *sensor,
                                  uint8_t blocked, uint32_t now_ms)
{
    sensor->stable_blocked = blocked;
    sensor->candidate_blocked = blocked;
    sensor->candidate_since_ms = now_ms;
    sensor->seen_block = 0u;
    sensor->passes = 0u;
}

/* Count one stable BLOCKED -> CLEAR pair, not repeated samples.
 * An initial blocked state is partial: its first release is not counted.
 */
static uint8_t m23_home_sensor_update(M23HomeSensor *sensor,
                                     uint8_t blocked, uint32_t now_ms)
{
    if (blocked != sensor->candidate_blocked) {
        sensor->candidate_blocked = blocked;
        sensor->candidate_since_ms = now_ms;
    }
    if (sensor->candidate_blocked == sensor->stable_blocked ||
        (uint32_t)(now_ms - sensor->candidate_since_ms) <
            M23_HOME_SENSOR_FILTER_MS)
        return 0u;

    sensor->stable_blocked = sensor->candidate_blocked;
    if (sensor->stable_blocked) {
        sensor->seen_block = 1u;
        return 0u;
    }
    if (sensor->seen_block) {
        sensor->seen_block = 0u;
        sensor->passes++;
        return 1u;
    }
    return 0u;
}

typedef struct {
    M23HomeSensor sensor;
    uint32_t extra_steps_remaining;
    uint8_t finishing;
    uint8_t done;
    int32_t last_pos;
} M23HomeAxis;

static M23HomeAxis home_axis[2];
static uint8_t home_running;

static void m23_home_axis_reset(M23HomeAxis *axis,
                                uint8_t blocked, uint32_t now_ms)
{
    m23_home_sensor_reset(&axis->sensor, blocked, now_ms);
    axis->extra_steps_remaining = 0u;
    axis->finishing = 0u;
    axis->done = 0u;
}

static uint8_t m23_home_axis_update(M23HomeAxis *axis, uint8_t blocked,
                                    uint32_t now_ms, uint32_t extra_steps)
{
    if (axis->finishing || axis->done)
        return 0u;
    uint8_t pass = m23_home_sensor_update(&axis->sensor, blocked, now_ms);
    if (pass && axis->sensor.passes >= M23_HOME_PASS_COUNT) {
        axis->finishing = 1u;
        axis->extra_steps_remaining = extra_steps;
        axis->done = extra_steps == 0u;
    }
    return pass;
}

/* Called only after this axis actually emitted a STEP pulse. */
static void m23_home_axis_step_completed(M23HomeAxis *axis)
{
    if (axis->finishing && !axis->done) {
        axis->extra_steps_remaining--;
        if (axis->extra_steps_remaining == 0u)
            axis->done = 1u;
    }
}

void feeder_home_begin(void)
{
    uint32_t start_ms = motion_ms();

    home_running = 0;
    f_leader = -1;
    for (int i = 0; i < 2; i++) {
        f_act[i] = (uint8_t)(axis_cfg[feed_ax[i]].enabled && motor_ready[feed_ax[i]]);
        step_link(feed_ax[i], -1, false);
        m23_home_axis_reset(&home_axis[i], f_act[i] ? rail_blocked(i) : 0u, start_ms);
        if (!f_act[i]) {
            home_axis[i].done = 1u;
            continue;
        }
        home_running = 1;
        home_axis[i].last_pos = step_pos(feed_ax[i]);
        /* Prototype m23_feeder_set_direction(+1): feeder forward. */
        axis_run(feed_ax[i], rail_dir(i, +1) * (int32_t)M23_HOME_RATE_SPS);
    }
    if (home_running)
        ev_post(EV_FEED_HOME_START, home_axis[0].sensor.stable_blocked,
                home_axis[1].sensor.stable_blocked, 0);
}

/* No seek travel limit: each axis seeks five passes, then its extra steps. */
HomeStatus feeder_home_tick(void)
{
    if (!home_running)
        return HOME_OK;

    uint32_t now_ms = motion_ms();
    for (int i = 0; i < 2; i++) {
        M23HomeAxis *axis = &home_axis[i];
        if (!f_act[i] || axis->done)
            continue;

        /* Steps emitted since the previous tick count toward the extra distance. */
        int32_t n = axis_steps_since(feed_ax[i], &axis->last_pos);
        while (n-- > 0 && !axis->done)
            m23_home_axis_step_completed(axis);
        if (axis->done) {
            (void)step_halt(feed_ax[i]);
            ev_post(EV_FEED_EXTRA_DONE, i, 0, 0);
            continue;
        }

        uint8_t pass = m23_home_axis_update(axis, rail_blocked(i), now_ms, feed_extra[i]);
        if (pass) {
            ev_post(EV_FEED_PASS, i, (int32_t)axis->sensor.passes, M23_HOME_PASS_COUNT);
            if (axis->finishing) {
                /* Exactly extra_steps more from here: let the step interrupt enforce it. */
                axis->last_pos = step_pos(feed_ax[i]);
                axis_goto(feed_ax[i],
                          axis->last_pos + rail_dir(i, +1) * (int32_t)feed_extra[i],
                          M23_HOME_RATE_SPS);
                ev_post(EV_FEED_EXTRA_START, i, (int32_t)feed_extra[i], axis->done);
                if (axis->done)
                    (void)step_halt(feed_ax[i]);
            }
        }
    }

    if (!home_axis[0].done || !home_axis[1].done)
        return HOME_BUSY;

    for (int i = 0; i < 2; i++)
        if (f_act[i])
            reset_motor_motion_state(feed_ax[i]);
    home_running = 0;
    ev_post(EV_FEED_HOME_DONE, 0, 0, 0);
    return HOME_OK;
}

uint8_t feeder_home_status(uint8_t i)
{
    const M23HomeAxis *axis = &home_axis[i];
    uint32_t passes = axis->sensor.passes > 15u ? 15u : axis->sensor.passes;
    return (uint8_t)(passes | (uint32_t)(axis->finishing << 4) | (uint32_t)(axis->done << 5));
}

/* ======================= foot pedals ======================= */
#if FOOT_PEDAL_ENABLE
typedef struct {
    uint8_t bit;               /* button bit in the INPUT frame */
    uint8_t stable_pressed;    /* debounced state used by the controller */
    uint8_t candidate_pressed; /* raw state waiting to be confirmed */
    uint32_t candidate_since_ms;
} FootPedal;

static FootPedal foot_left  = { IN_BTN_PEDAL_LEFT,  0u, 0u, 0u };
static FootPedal foot_right = { IN_BTN_PEDAL_RIGHT, 0u, 0u, 0u };
static uint16_t pedal_buttons;  /* latest button bits from the master (0 while the link is down) */

static uint8_t foot_pedal_raw_pressed(const FootPedal *p)
{
    return (uint8_t)((pedal_buttons >> p->bit) & 1u);
}

/* Take the current pedal levels as the debounced state. Called when manual
 * control starts, so a pedal held during homing is seen as held. */
static void foot_pedal_resync(void)
{
    uint32_t now = motion_ms();
    FootPedal *pedals[2] = { &foot_left, &foot_right };
    for (int i = 0; i < 2; i++) {
        uint8_t raw = foot_pedal_raw_pressed(pedals[i]);
        pedals[i]->stable_pressed = raw;
        pedals[i]->candidate_pressed = raw;
        pedals[i]->candidate_since_ms = now;
    }
}

/* A new level must hold for FOOT_DEBOUNCE_MS. Returns 1 when stable changes. */
static uint8_t foot_pedal_update(FootPedal *p, uint32_t now_ms)
{
    uint8_t raw = foot_pedal_raw_pressed(p);
    if (raw != p->candidate_pressed) {
        p->candidate_pressed = raw;
        p->candidate_since_ms = now_ms;
        return 0u;
    }
    if (raw != p->stable_pressed &&
        (uint32_t)(now_ms - p->candidate_since_ms) >= FOOT_DEBOUNCE_MS) {
        p->stable_pressed = raw;
        return 1u;
    }
    return 0u;
}

/* +1 = forward (right only), -1 = reverse (left only), 0 = none or both. */
static int32_t foot_pedal_command(void)
{
    if (foot_left.stable_pressed == foot_right.stable_pressed)
        return 0;
    return foot_right.stable_pressed ? +1 : -1;
}

/* Arming rule: motion is accepted only after both pedals have been seen
 * released. Pressing both disarms, so lifting one foot never starts motion. */
static void foot_pedal_update_arming(uint8_t *armed)
{
    uint8_t both = foot_left.stable_pressed && foot_right.stable_pressed;
    uint8_t none = !foot_left.stable_pressed && !foot_right.stable_pressed;
    if (*armed && both) {
        *armed = 0u;
        ev_post(EV_PEDAL, 2, 0, 0);     /* both: stop, release both to re-arm */
    } else if (!*armed && none) {
        *armed = 1u;
        ev_post(EV_PEDAL, 3, 0, 0);     /* armed */
    }
}

/* One 1 ms sample: debounce both pedals, update arming, return the command
 * (-1 reverse, 0 stop, +1 forward). Logs only when the command changes. */
static int32_t foot_pedal_poll(uint32_t now_ms, uint8_t *armed, int32_t prev_cmd)
{
    uint8_t changed = foot_pedal_update(&foot_left, now_ms);
    changed |= foot_pedal_update(&foot_right, now_ms);
    if (!changed)
        return prev_cmd;

    foot_pedal_update_arming(armed);
    int32_t cmd = *armed ? foot_pedal_command() : 0;
    if (cmd != prev_cmd) {
        if (cmd != 0)
            ev_post(EV_PEDAL, cmd, 0, 0);
        else if (*armed)
            ev_post(EV_PEDAL, 0, 0, 0); /* released: stop */
    }
    return cmd;
}
#endif /* FOOT_PEDAL_ENABLE */

/* ======================= manual feeding ======================= */
typedef struct {
    int64_t pending_steps;
    int64_t remainder;
    int32_t input_direction;
} M23ManualCommand;

/* Any encoder input reversal discards the old queue and fraction first. */
static uint8_t m23_manual_input_update(M23ManualCommand *command, int32_t delta)
{
    if (delta == 0)
        return 0u;
    int32_t direction = delta > 0 ? +1 : -1;
    uint8_t reversed = command->input_direction != 0 &&
                       direction != command->input_direction;
    if (reversed) {
        command->pending_steps = 0;
        command->remainder = 0;
    }
    command->input_direction = direction;
    command->remainder += (int64_t)delta * INPUT_COUNT_TO_MICROSTEP_NUM;
    int64_t steps = command->remainder / INPUT_COUNT_TO_MICROSTEP_DEN;
    command->remainder -= steps * INPUT_COUNT_TO_MICROSTEP_DEN;
    command->pending_steps += steps;
    return reversed;
}

static struct {
    M23ManualCommand command;
    uint32_t speed;
    int32_t last_dir;
    int32_t last_pos;       /* leader step position at the previous tick */
    int32_t pedal_cmd;      /* debounced pedal command: -1, 0, +1 */
    int32_t pedal_dir;      /* feeder sign the pedal is driving, 0 = idle */
    uint8_t pedal_armed;
    uint32_t last_poll_ms;
    uint8_t running;
} fm;

/* Stop both rails now (prototype: no more pulses; "last_cyc = now" restarts the period). */
static void feed_halt(void)
{
    if (f_leader < 0)
        return;
    (void)step_halt(feed_ax[f_leader]);
    fm.last_pos = step_pos(feed_ax[f_leader]);
}

/* Prototype m23_feeder_set_direction() + first period: start running in "dir". */
static void feed_set_direction(int32_t dir)
{
    feed_halt();
    fm.speed = M23_MANUAL_START_RATE_SPS;
    fm.last_dir = dir;
}

static void feed_set_rate(int32_t dir, uint32_t sps)
{
    step_set_inc(feed_ax[f_leader],
                 sps_to_inc((float)(rail_dir(f_leader, dir) * (int32_t)sps)));
}

void feeder_manual_begin(void)
{
    fm.command = (M23ManualCommand){0};
    fm.speed = M23_MANUAL_START_RATE_SPS;
    fm.last_dir = 0;
    fm.pedal_cmd = 0;
    fm.pedal_dir = 0;
    fm.running = 0;

    f_leader = -1;
    for (int i = 0; i < 2; i++) {
        f_act[i] = (uint8_t)(axis_cfg[feed_ax[i]].enabled && motor_ready[feed_ax[i]]);
        step_link(feed_ax[i], -1, false);
        if (f_act[i] && f_leader < 0)
            f_leader = (int8_t)i;
    }
    if (f_leader < 0)
        return;
    if (f_act[0] && f_act[1]) {
        /* Slave the right rail to the left one: same step ticks, DIR as configured. */
        bool opposite = axis_cfg[AX_M6].dir_sign != axis_cfg[AX_M7].dir_sign;
        step_link(AX_M7, AX_M6, opposite);
        step_set_mode(AX_M7, STEP_VEL);
    }
    step_set_inc(feed_ax[f_leader], 0);
    step_set_mode(feed_ax[f_leader], STEP_VEL);
    fm.last_pos = step_pos(feed_ax[f_leader]);
    fm.running = 1;

#if FOOT_PEDAL_ENABLE
    /* Sample the pedals now, after homing: one held at this moment must be
     * released before it can move the feeder. */
    foot_pedal_resync();
    fm.pedal_armed = !foot_left.stable_pressed && !foot_right.stable_pressed;
    fm.last_poll_ms = motion_ms();
    if (!fm.pedal_armed)
        ev_post(EV_PEDAL, 4, 0, 0);     /* held at start: release both pedals to arm */
#endif
}

void feeder_manual_tick(const LinkIn *in)
{
    if (!fm.running)
        return;

    const uint8_t lead = feed_ax[f_leader];
    int32_t enc_delta = 0;
#if FEEDER_IN_ENC >= 0
    if (in->fresh)
        enc_delta = in->delta[FEEDER_IN_ENC];
#endif
    /* Steps the leader emitted since the previous tick (0 or 1 at these rates). */
    int32_t new_steps = axis_steps_since(lead, &fm.last_pos);

#if FOOT_PEDAL_ENABLE
    pedal_buttons = in->up ? in->buttons : 0u;
    /* Sample the pedals once per millisecond tick. */
    uint32_t now_ms = motion_ms();
    if (now_ms != fm.last_poll_ms) {
        fm.last_poll_ms = now_ms;
        fm.pedal_cmd = foot_pedal_poll(now_ms, &fm.pedal_armed, fm.pedal_cmd);
    }

    if (fm.pedal_cmd != 0) {
        int32_t dir = fm.pedal_cmd * FOOT_FORWARD_FEEDER_SIGN;
        /* The pedal owns the feeder: discard encoder input and its queue. */
        fm.command.pending_steps = 0;
        fm.command.remainder = 0;
        fm.command.input_direction = 0;
        if (dir != fm.last_dir) {
            feed_set_direction(dir);
            new_steps = 0;
        }
        fm.pedal_dir = dir;

        while (new_steps-- > 0) {
            uint32_t ramp = fm.speed + M23_MANUAL_ACCEL_SPS2 / fm.speed;
            fm.speed = ramp > M23_MANUAL_MAX_RATE_SPS ? M23_MANUAL_MAX_RATE_SPS : ramp;
        }
        step_set_mode(lead, STEP_VEL);
        feed_set_rate(dir, fm.speed);
        return;
    }

    if (fm.pedal_dir != 0) {
        /* Pedal released (or both pressed): stop before encoder input resumes. */
#if !FOOT_RELEASE_STOP_IMMEDIATE
        if (fm.speed > M23_MANUAL_START_RATE_SPS) {
            while (new_steps-- > 0) {
                uint32_t dec = M23_MANUAL_ACCEL_SPS2 / fm.speed;
                fm.speed = fm.speed > M23_MANUAL_START_RATE_SPS + dec ?
                           fm.speed - dec : M23_MANUAL_START_RATE_SPS;
            }
            feed_set_rate(fm.pedal_dir, fm.speed);
            return;
        }
#endif
        fm.pedal_dir = 0;
        feed_halt();
        fm.speed = M23_MANUAL_START_RATE_SPS;
        fm.last_dir = 0;
        return;
    }
#endif /* FOOT_PEDAL_ENABLE */

    /* Encoder feeding (only when FEEDER_IN_ENC names a master encoder). */
    if (m23_manual_input_update(&fm.command, enc_delta)) {
        /* Cancel old motion before another pulse, including sub-step input. */
        feed_set_direction(fm.command.input_direction);
        new_steps = 0;
    }
    if (fm.command.pending_steps == 0) {
        if (fm.last_dir != 0)
            feed_halt();
        fm.speed = M23_MANUAL_START_RATE_SPS;
        fm.last_dir = 0;
        return;
    }

    int32_t dir = fm.command.pending_steps > 0 ? +1 : -1;
    if (dir != fm.last_dir) {
        feed_set_direction(dir);
        new_steps = 0;
    }
    while (new_steps-- > 0 && fm.command.pending_steps != 0) {
        fm.command.pending_steps -= dir;

        int64_t remaining = fm.command.pending_steps > 0 ?
                            fm.command.pending_steps : -fm.command.pending_steps;
        float braking = sqrtf(2.0f * (float)M23_MANUAL_ACCEL_SPS2 * (float)remaining);
        uint32_t ramp = fm.speed + M23_MANUAL_ACCEL_SPS2 / fm.speed;
        if (ramp > M23_MANUAL_MAX_RATE_SPS) ramp = M23_MANUAL_MAX_RATE_SPS;
        if (braking < (float)ramp) ramp = (uint32_t)braking;
        if (ramp < M23_MANUAL_START_RATE_SPS)
            ramp = M23_MANUAL_START_RATE_SPS;
        fm.speed = ramp;
    }
    if (fm.command.pending_steps == 0) {
        feed_halt();
        return;
    }
    /* The step interrupt cannot run past the queue: target = position + queue. */
    int64_t q = fm.command.pending_steps;
    if (q > 1000000) q = 1000000;
    if (q < -1000000) q = -1000000;
    step_set_target(lead, fm.last_pos + rail_dir(f_leader, 1) * (int32_t)q);
    step_set_mode(lead, STEP_POS);
    feed_set_rate(dir, fm.speed);
}

/* Master link lost: stop at once, forget the queue, and require both pedals to be
 * seen released again before the feeder may move. */
void feeder_link_lost(void)
{
    if (!fm.running)
        return;
    feed_halt();
    fm.command = (M23ManualCommand){0};
    fm.speed = M23_MANUAL_START_RATE_SPS;
    fm.last_dir = 0;
    fm.pedal_cmd = 0;
    fm.pedal_dir = 0;
#if FOOT_PEDAL_ENABLE
    pedal_buttons = 0u;
    foot_pedal_resync();
    fm.pedal_armed = 0u;
#endif
}

void feeder_stop(void)
{
    for (int i = 0; i < 2; i++) {
        step_link(feed_ax[i], -1, false);
        (void)step_halt(feed_ax[i]);
        step_set_mode(feed_ax[i], STEP_OFF);
    }
    fm.running = 0;
    home_running = 0;
}

bool feeder_pedal_armed(void)
{
    return fm.running && fm.pedal_armed;
}
