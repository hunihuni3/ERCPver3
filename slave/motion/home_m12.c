/* M1/M2 homing by encoder touch-off: find both hard stops with the feedback encoders,
 * measure the span, return to the engagement position, set the manual limits.
 *
 * Port of home_seek_pair(), home_move_pair() and the M1/M2 part of home_m1_m2_m3() from
 * the prototype. The decision logic and every constant are unchanged. The prototype
 * functions blocked and stepped the motors themselves; here the same logic runs as a
 * state machine, one call per control tick, and reacts to each step the interrupt has
 * emitted (at 800 steps/s there is at most one new step per tick).
 */
#include "motion.h"
#include "hw_if.h"
#include "step_engine.h"

typedef struct {
    uint8_t  mi;
    int8_t   first_dir;
    uint16_t span_deg10;
    uint16_t return2_deg10;
    uint32_t limit_steps;
    uint16_t touch_current_ma;
    uint16_t seat_steps;
} HomeAxis;

static const HomeAxis home_ax[2] = {
    { AX_M1, HOME_M1_FIRST_DIR, HOME_M1_SPAN_DEG10, HOME_M1_RETURN2_DEG10,
      HOME_M1_LIMIT_STEPS, HOME_M1_TOUCH_CURRENT_MA, HOME_M1_SEAT_STEPS },
    { AX_M2, HOME_M2_FIRST_DIR, HOME_M2_SPAN_DEG10, HOME_M2_RETURN2_DEG10,
      HOME_M2_LIMIT_STEPS, HOME_M2_TOUCH_CURRENT_MA, HOME_M2_SEAT_STEPS },
};

typedef struct {
    uint32_t stop_pos;
    uint32_t moved_steps;
} HomeStop;

typedef struct {
    uint32_t prev;
    uint32_t moved;
    uint32_t in_window;
    uint32_t window_n;
    int64_t  advanced_counts;
    int64_t  lag0;
    int64_t  lag_delta;
    uint8_t  tripped;
    uint8_t  detection_armed;
    uint8_t  confirm;
    int32_t  last_pos;          /* new: step position at the previous tick */
} HomeSeekState;

enum {
    PH_IDLE = 0, PH_CUR_TOUCH, PH_SEEK1, PH_SEAT1, PH_SEEK2, PH_SEAT2,
    PH_CUR_RUN, PH_RETURN, PH_DONE, PH_FAILED
};

static struct {
    uint8_t phase;
    HomeStatus error;
    uint8_t act[2];             /* axis takes part (enabled and its driver is ready) */
    int8_t seek_dir[2];
    uint8_t allow_already[2];
    int32_t min_arm_counts[2];
    HomeSeekState st[2];
    HomeStop first[2], second[2];
    HomeStop *res;
    uint8_t seat_i;
    uint8_t seat_running;
    int32_t seat_target;
    int32_t home_counts[2];
    int32_t span_counts[2];
    uint32_t return_limit[2];
    int32_t ret_start[2];
    uint8_t ret_done[2];
    uint8_t cur_i;
    uint8_t cur_touch;
    uint8_t cur_waiting;
    uint32_t fb_zero[2];
} h;

static uint32_t fb(int i)
{
    return (uint32_t)hw_fb_count((uint8_t)axis_cfg[home_ax[i].mi].fb_enc);
}

static int32_t esign(int i)
{
    return axis_cfg[home_ax[i].mi].fb_esign;
}

/* Prototype home_set_direction(): DIR follows logical_dir * dir_sign. */
static int32_t step_dir(int i, int8_t logical_dir)
{
    return (logical_dir * mot[home_ax[i].mi].dir_sign > 0) ? 1 : -1;
}

int32_t home_position(uint8_t i)
{
    return (int32_t)(fb(i) - h.fb_zero[i]) * esign(i);
}

static HomeStatus fail(HomeStatus status)
{
    home_m12_stop();
    h.phase = PH_FAILED;
    h.error = status;
    return status;
}

/* ---- driver current switching (touch current <-> run current) ---- */
static void cur_begin(uint8_t touch)
{
    h.cur_i = 0;
    h.cur_touch = touch;
    h.cur_waiting = 0;
}

static HomeStatus cur_tick(void)
{
    if (h.cur_waiting) {
        if (hw_current_busy())
            return HOME_BUSY;
        h.cur_waiting = 0;
        if (!hw_current_ok())
            return HOME_DRIVER_FAULT;
    }
    while (h.cur_i < 2) {
        int i = h.cur_i++;
        const HomeAxis *a = &home_ax[i];
        uint16_t run = axis_cfg[a->mi].run_ma;
        if (!h.act[i] || a->touch_current_ma == run)
            continue;           /* same value: nothing to write */
        hw_current_request(a->mi, h.cur_touch ? a->touch_current_ma : run);
        h.cur_waiting = 1;
        return HOME_BUSY;
    }
    return HOME_OK;
}

/* ---- hard-stop search (prototype home_seek_pair) ---- */
static void seek_begin(const int8_t seek_dir[2], uint8_t allow, int32_t min_arm, HomeStop *result)
{
    h.res = result;
    for (int i = 0; i < 2; i++) {
        HomeSeekState *s = &h.st[i];
        const HomeAxis *a = &home_ax[i];
        *s = (HomeSeekState){0};
        h.seek_dir[i] = seek_dir[i];
        h.allow_already[i] = allow;
        h.min_arm_counts[i] = min_arm;
        result[i].stop_pos = 0;
        result[i].moved_steps = 0;
        if (!h.act[i]) {
            s->tripped = 1u;
            continue;
        }
        s->prev = fb(i);
        s->last_pos = step_pos(a->mi);
        axis_goto(a->mi,
                  s->last_pos + step_dir(i, seek_dir[i]) * (int32_t)a->limit_steps,
                  HOME_APPROACH_V);
    }
}

static void trip(int i)
{
    HomeSeekState *s = &h.st[i];
    (void)step_halt(home_ax[i].mi);
    s->tripped = 1u;
    h.res[i].stop_pos = fb(i);
    h.res[i].moved_steps = s->moved;
}

/* Runs once for every emitted step of axis i; same body as the prototype's inner loop. */
static HomeStatus seek_on_step(int i)
{
    HomeSeekState *s = &h.st[i];

    s->moved++;
    if (++s->in_window < HOME_WIN)
        return HOME_OK;
    s->in_window = 0u;

    uint32_t now = fb(i);
    int32_t delta = (int32_t)(now - s->prev);
    s->prev = now;
    int32_t advance = delta * esign(i) * h.seek_dir[i];
    s->advanced_counts += advance;
    s->window_n++;

    int64_t expected_counts =
        ((int64_t)s->moved * HOME_RDEN) / HOME_RNUM;
    int64_t lag = expected_counts - s->advanced_counts;

    if (s->window_n == HOME_ARM_WINDOWS) {
        if (h.allow_already[i] &&
            s->advanced_counts >= -HOME_START_EPS_CNT &&
            s->advanced_counts <=  HOME_START_EPS_CNT) {
            trip(i);
            return HOME_OK;
        }
        if (s->advanced_counts < -HOME_START_EPS_CNT)
            return HOME_ENCODER_FAULT;
#if HOME_DEAD_ENCODER_GUARD
        /* Added 2026-12-01: in the second search the axis has the whole span ahead of
         * it, so an encoder that has not moved after these windows is dead or unplugged. */
        if (!h.allow_already[i] && s->advanced_counts <= HOME_START_EPS_CNT)
            return HOME_ENCODER_FAULT;
#endif
        if (h.min_arm_counts[i] == 0) {
            s->lag0 = lag;
            s->detection_armed = 1u;
        }
        return HOME_OK;
    }
    if (s->window_n < HOME_ARM_WINDOWS)
        return HOME_OK;

    if (s->advanced_counts < 0)
        return HOME_ENCODER_FAULT;

    if (!s->detection_armed) {
        if (s->advanced_counts < h.min_arm_counts[i])
            return HOME_OK;
        s->lag0 = lag;
        s->lag_delta = 0;
        s->detection_armed = 1u;
        return HOME_OK;
    }

    s->lag_delta = lag - s->lag0;

    if (s->lag_delta >= HOME_TRIP_LAG) {
        if (++s->confirm >= HOME_CONFIRM_WINDOWS)
            trip(i);
    } else {
        s->confirm = 0u;
    }
    return HOME_OK;
}

static HomeStatus seek_tick(void)
{
    uint8_t completed = 0u;

    for (int i = 0; i < 2; i++) {
        HomeSeekState *s = &h.st[i];
        const HomeAxis *a = &home_ax[i];

        if (s->tripped) {
            completed++;
            continue;
        }
        int32_t n = axis_steps_since(a->mi, &s->last_pos);
        while (n-- > 0 && !s->tripped) {
            HomeStatus status = seek_on_step(i);
            if (status != HOME_OK)
                return status;
        }
        if (s->tripped)
            completed++;
        else if (s->moved >= a->limit_steps)
            return HOME_NO_HARDSTOP;
    }
    return (completed >= 2u) ? HOME_OK : HOME_BUSY;
}

/* ---- seat steps after both axes have stopped (one axis after the other) ---- */
static void seat_begin(void)
{
    h.seat_i = 0;
    h.seat_running = 0;
}

static HomeStatus seat_tick(void)
{
    for (;;) {
        if (h.seat_running) {
            const HomeAxis *a = &home_ax[h.seat_i];
            if (step_pos(a->mi) != h.seat_target)
                return HOME_BUSY;
            (void)step_halt(a->mi);
            h.res[h.seat_i].stop_pos = fb(h.seat_i);
            h.res[h.seat_i].moved_steps += a->seat_steps;
            h.seat_running = 0;
            h.seat_i++;
        }
        if (h.seat_i >= 2)
            return HOME_OK;
        const HomeAxis *a = &home_ax[h.seat_i];
        if (!h.act[h.seat_i] || a->seat_steps == 0u) {
            h.seat_i++;
            continue;
        }
        h.seat_target = step_pos(a->mi) +
                        step_dir(h.seat_i, h.seek_dir[h.seat_i]) * (int32_t)a->seat_steps;
        axis_goto(a->mi, h.seat_target, HOME_APPROACH_V);
        h.seat_running = 1;
        return HOME_BUSY;
    }
}

/* ---- return to the engagement position (prototype home_move_pair) ---- */
static void return_begin(void)
{
    for (int i = 0; i < 2; i++) {
        const HomeAxis *a = &home_ax[i];
        h.ret_done[i] = h.act[i] ? 0u : 1u;
        if (!h.act[i])
            continue;
        h.ret_start[i] = step_pos(a->mi);
        axis_goto(a->mi,
                  h.ret_start[i] + step_dir(i, a->first_dir) * (int32_t)h.return_limit[i],
                  HOME_RETURN_V);
    }
}

static HomeStatus return_tick(void)
{
    uint8_t completed = 0u;

    for (int i = 0; i < 2; i++) {
        const HomeAxis *a = &home_ax[i];
        if (h.ret_done[i]) {
            completed++;
            continue;
        }
        int32_t position =
            (int32_t)(fb(i) - h.second[i].stop_pos) * esign(i) * a->first_dir;
        if (position >= h.home_counts[i] - HOME_RETURN_TOL_CNT) {
            (void)step_halt(a->mi);
            h.ret_done[i] = 1u;
            completed++;
            continue;
        }
        int32_t moved = step_pos(a->mi) - h.ret_start[i];
        if (moved < 0) moved = -moved;
        if ((uint32_t)moved >= h.return_limit[i])
            return HOME_RETURN_FAULT;
    }
    return (completed >= 2u) ? HOME_OK : HOME_BUSY;
}

/* ---- span check and return target (middle part of prototype home_m1_m2_m3) ---- */
static HomeStatus compute_span(void)
{
    for (int i = 0; i < 2; i++) {
        const HomeAxis *a = &home_ax[i];
        int8_t second_dir = (int8_t)-a->first_dir;
        if (!h.act[i])
            continue;

        h.span_counts[i] =
            (int32_t)(h.second[i].stop_pos - h.first[i].stop_pos) *
            esign(i) * second_dir;

        if (h.span_counts[i] < HOME_MIN_SPAN_CNT ||
            h.span_counts[i] > HOME_MAX_SPAN_CNT)
            return HOME_SPAN_FAULT;

        h.home_counts[i] =
            (int32_t)(((int64_t)h.span_counts[i] * a->return2_deg10 +
                       a->span_deg10 / 2u) / a->span_deg10);
        h.return_limit[i] =
            (uint32_t)(((uint64_t)h.second[i].moved_steps *
                        a->return2_deg10 + a->span_deg10 - 1u) /
                       a->span_deg10) + HOME_RETURN_MARGIN;
        ev_post(EV_M12_SECOND, i, h.span_counts[i], (int32_t)h.second[i].moved_steps);
    }
    return HOME_OK;
}

static HomeStatus finish(void)
{
    for (int i = 0; i < 2; i++) {
        const HomeAxis *a = &home_ax[i];
        int32_t margin = (i == 0) ?
                         M1_LIMIT_MARGIN_COUNTS :
                         M2_LIMIT_MARGIN_COUNTS;
        if (!h.act[i])
            continue;

        if (h.span_counts[i] <= margin * 2)
            return HOME_SPAN_FAULT;

        m12_limit[i].hard_min_count = h.home_counts[i] - h.span_counts[i];
        m12_limit[i].hard_max_count = h.home_counts[i];
        m12_limit[i].min_count =
            m12_limit[i].hard_min_count + margin;
        m12_limit[i].max_count =
            m12_limit[i].hard_max_count - margin;
        m12_limit[i].position = 0;
        m12_limit[i].min_active = 0u;
        m12_limit[i].max_active = 0u;
        m12_limit[i].ready = 1u;

        reset_motor_motion_state(a->mi);
        h.fb_zero[i] = fb(i);           /* prototype: feedback timer counter set to 0 */
        ev_post(EV_M12_HOME, i, m12_limit[i].hard_min_count, m12_limit[i].hard_max_count);
    }
    return HOME_OK;
}

/* ---- public ---- */
void home_m12_begin(void)
{
    h.error = HOME_OK;
    h.phase = PH_DONE;
    for (int i = 0; i < 2; i++) {
        const HomeAxis *a = &home_ax[i];
        m12_limit[i].ready = 0u;
        h.act[i] = 0u;
        if (!axis_cfg[a->mi].enabled)
            continue;
        if (!motor_ready[a->mi]) {          /* prototype: HOME_DRIVER_FAULT */
            h.phase = PH_FAILED;
            h.error = HOME_DRIVER_FAULT;
            return;
        }
        if (axis_cfg[a->mi].fb_enc < 0) {
            h.phase = PH_FAILED;
            h.error = HOME_ENCODER_FAULT;
            return;
        }
        h.act[i] = 1u;
    }
    if (!h.act[0] && !h.act[1])
        return;                             /* nothing to home */
    cur_begin(1u);
    h.phase = PH_CUR_TOUCH;
}

HomeStatus home_m12_tick(void)
{
    HomeStatus status;
    int8_t dir[2];

    switch (h.phase) {
    case PH_CUR_TOUCH:
        status = cur_tick();
        if (status == HOME_BUSY) return HOME_BUSY;
        if (status != HOME_OK) return fail(status);
        dir[0] = home_ax[0].first_dir;
        dir[1] = home_ax[1].first_dir;
        seek_begin(dir, 1u, 0, h.first);
        h.phase = PH_SEEK1;
        return HOME_BUSY;

    case PH_SEEK1:
    case PH_SEEK2:
        status = seek_tick();
        if (status == HOME_BUSY) return HOME_BUSY;
        if (status != HOME_OK) return fail(status);
        seat_begin();
        h.phase = (h.phase == PH_SEEK1) ? PH_SEAT1 : PH_SEAT2;
        return HOME_BUSY;

    case PH_SEAT1:
        status = seat_tick();
        if (status == HOME_BUSY) return HOME_BUSY;
        for (int i = 0; i < 2; i++)
            if (h.act[i])
                ev_post(EV_M12_FIRST, i, (int32_t)h.first[i].moved_steps, 0);
        dir[0] = (int8_t)-home_ax[0].first_dir;
        dir[1] = (int8_t)-home_ax[1].first_dir;
        seek_begin(dir, 0u, HOME_SECOND_ARM_COUNTS, h.second);
        h.phase = PH_SEEK2;
        return HOME_BUSY;

    case PH_SEAT2:
        status = seat_tick();
        if (status == HOME_BUSY) return HOME_BUSY;
        status = compute_span();
        if (status != HOME_OK) return fail(status);
        cur_begin(0u);
        h.phase = PH_CUR_RUN;
        return HOME_BUSY;

    case PH_CUR_RUN:
        status = cur_tick();
        if (status == HOME_BUSY) return HOME_BUSY;
        if (status != HOME_OK) return fail(status);
        return_begin();
        h.phase = PH_RETURN;
        return HOME_BUSY;

    case PH_RETURN:
        status = return_tick();
        if (status == HOME_BUSY) return HOME_BUSY;
        if (status != HOME_OK) return fail(status);
        status = finish();
        if (status != HOME_OK) return fail(status);
        h.phase = PH_DONE;
        return HOME_OK;

    case PH_FAILED:
        return h.error;

    case PH_IDLE:
    case PH_DONE:
    default:
        return HOME_OK;
    }
}

void home_m12_stop(void)
{
    for (int i = 0; i < 2; i++)
        if (h.act[i])
            (void)step_halt(home_ax[i].mi);
}

uint8_t home_m12_phase(void)
{
    return h.phase;
}
