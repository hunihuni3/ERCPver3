/* M3 (elevator) homing against its endstop switch.
 *
 * Port of the prototype's cooperative state machine m3_home_begin/service/abort with
 * the same states and constants: seek the switch at 6000 steps/s, settle 100 ms, back
 * off 22000 steps with a 300 -> 6000 steps/s ramp over the first 1500 steps, require the
 * switch to read released for 8 steps in a row within 3000 steps, settle, set origin.
 *
 * Differences forced by the new step generation:
 *  - the prototype checked the switch before and after every step; here the step
 *    interrupt itself refuses any further step toward the switch while it is active
 *    (step_gate), so the motor cannot take a step into a pressed switch;
 *  - per-step bookkeeping runs once per control tick for the steps emitted since the
 *    previous tick (at most one at these rates).
 */
#include "motion.h"
#include "hw_if.h"
#include "step_engine.h"

typedef enum {
    M3_HOME_IDLE = 0,
    M3_HOME_SEEK,
    M3_HOME_SEEK_SETTLE,
    M3_HOME_BACKOFF,
    M3_HOME_RELEASE_SETTLE,
    M3_HOME_DONE,
    M3_HOME_FAILED
} M3HomeState;

typedef struct {
    M3HomeState state;
    HomeStatus error;
    uint32_t settle_ms;
    uint32_t seek_steps;
    uint32_t backoff_steps;
    uint32_t release_step;
    uint8_t release_confirm;
    uint8_t release_seen;
    int32_t last_pos;
} M3HomeContext;

static M3HomeContext m3_home = {0};

bool m3_endstop_active(void)
{
    return hw_din(DIN_M3_ENDSTOP) == M3_ENDSTOP_ACTIVE_LEVEL;
}

/* While M3 is in use the step interrupt blocks motion toward a pressed switch. */
static void m3_gate_on(void)
{
    step_gate(AX_M3, DIN_M3_ENDSTOP, M3_ENDSTOP_ACTIVE_LEVEL, M3_HOME_SEEK_DIRECTION);
}

static HomeStatus m3_home_fail(HomeStatus status)
{
    (void)step_halt(AX_M3);
    m3_home.state = M3_HOME_FAILED;
    m3_home.error = status;
    return status;
}

static uint32_t backoff_rate(uint32_t steps_done)
{
    uint32_t backoff_rate_sps = M3_HOME_BACKOFF_RATE_SPS;
    if (steps_done < M3_HOME_BACKOFF_RAMP_STEPS) {
        backoff_rate_sps =
            M3_HOME_BACKOFF_START_RATE_SPS +
            (uint32_t)(((uint64_t)(M3_HOME_BACKOFF_RATE_SPS -
                                   M3_HOME_BACKOFF_START_RATE_SPS) *
                        steps_done) /
                       M3_HOME_BACKOFF_RAMP_STEPS);
    }
    return backoff_rate_sps;
}

HomeStatus m3_home_begin(void)
{
    (void)step_halt(AX_M3);

    if (!motor_ready[AX_M3])
        return HOME_DRIVER_FAULT;

    m3_home.error = HOME_OK;
    m3_home.seek_steps = 0u;
    m3_home.backoff_steps = 0u;
    m3_home.release_step = 0u;
    m3_home.release_confirm = 0u;
    m3_home.release_seen = 0u;
    m3_gate_on();

    if (m3_endstop_active()) {
        ev_post(EV_M3_ENDSTOP, 0, M3_HOME_BACKOFF_STEPS, 0);
        m3_home.settle_ms = motion_ms();
        m3_home.state = M3_HOME_SEEK_SETTLE;
    } else {
        /* The prototype drove DIR directly here (no dir_sign): step direction = seek direction. */
        m3_home.last_pos = step_pos(AX_M3);
        axis_goto(AX_M3,
                  m3_home.last_pos + M3_HOME_SEEK_DIRECTION * (int32_t)M3_HOME_SEEK_MAX_STEPS,
                  M3_HOME_SEEK_RATE_SPS);
        m3_home.state = M3_HOME_SEEK;
    }
    return HOME_OK;
}

HomeStatus m3_home_service(void)
{
    int32_t n;

    switch (m3_home.state) {
    case M3_HOME_SEEK:
        m3_home.seek_steps += (uint32_t)axis_steps_since(AX_M3, &m3_home.last_pos);

        if (m3_endstop_active()) {
            (void)step_halt(AX_M3);
            m3_home.seek_steps += (uint32_t)axis_steps_since(AX_M3, &m3_home.last_pos);
            ev_post(EV_M3_ENDSTOP, (int32_t)m3_home.seek_steps, M3_HOME_BACKOFF_STEPS, 0);
            m3_home.settle_ms = motion_ms();
            m3_home.state = M3_HOME_SEEK_SETTLE;
            return HOME_OK;
        }
        if (m3_home.seek_steps >= M3_HOME_SEEK_MAX_STEPS) {
            ev_post(EV_M3_NO_ENDSTOP, (int32_t)m3_home.seek_steps, hw_din(DIN_M3_ENDSTOP), 0);
            return m3_home_fail(HOME_NO_HARDSTOP);
        }
        return HOME_OK;

    case M3_HOME_SEEK_SETTLE:
        if ((uint32_t)(motion_ms() - m3_home.settle_ms) <
            M3_HOME_SETTLE_MS)
            return HOME_OK;

        ev_post(EV_M3_BACKOFF_START, M3_HOME_BACKOFF_START_RATE_SPS, M3_HOME_BACKOFF_RATE_SPS, 0);
        m3_home.last_pos = step_pos(AX_M3);
        axis_goto(AX_M3,
                  m3_home.last_pos - M3_HOME_SEEK_DIRECTION * (int32_t)M3_HOME_BACKOFF_STEPS,
                  backoff_rate(0u));
        m3_home.state = M3_HOME_BACKOFF;
        return HOME_OK;

    case M3_HOME_BACKOFF:
        n = axis_steps_since(AX_M3, &m3_home.last_pos);
        while (n-- > 0) {
            m3_home.backoff_steps++;

            if (!m3_home.release_seen) {
                if (!m3_endstop_active()) {
                    if (m3_home.release_confirm <
                        M3_HOME_RELEASE_CONFIRM_STEPS)
                        m3_home.release_confirm++;
                } else {
                    m3_home.release_confirm = 0u;
                }

                if (m3_home.release_confirm >=
                    M3_HOME_RELEASE_CONFIRM_STEPS) {
                    m3_home.release_seen = 1u;
                    m3_home.release_step = m3_home.backoff_steps;
                    ev_post(EV_M3_RELEASED, (int32_t)m3_home.release_step, 0, 0);
                } else if (m3_home.backoff_steps >=
                           M3_HOME_RELEASE_MAX_STEPS) {
                    ev_post(EV_M3_BACKOFF_STALL, (int32_t)m3_home.backoff_steps,
                            hw_din(DIN_M3_ENDSTOP), 0);
                    return m3_home_fail(HOME_SWITCH_NOT_RELEASED);
                }
            }

            if (m3_home.backoff_steps >= M3_HOME_BACKOFF_STEPS) {
                (void)step_halt(AX_M3);
                ev_post(EV_M3_BACKOFF_DONE, (int32_t)m3_home.backoff_steps,
                        (int32_t)m3_home.release_step, hw_din(DIN_M3_ENDSTOP));
                m3_home.settle_ms = motion_ms();
                m3_home.state = M3_HOME_RELEASE_SETTLE;
                return HOME_OK;
            }
        }
        /* Rate for the next step follows the number of steps already made. */
        step_set_inc(AX_M3, sps_to_inc(-(float)M3_HOME_SEEK_DIRECTION *
                                       (float)backoff_rate(m3_home.backoff_steps)));
        return HOME_OK;

    case M3_HOME_RELEASE_SETTLE:
        if ((uint32_t)(motion_ms() - m3_home.settle_ms) <
            M3_HOME_SETTLE_MS)
            return HOME_OK;

        if (m3_endstop_active())
            return m3_home_fail(HOME_SWITCH_NOT_RELEASED);

        reset_motor_motion_state(AX_M3);
        m3_home.state = M3_HOME_DONE;
        ev_post(EV_M3_HOME_OK, 0, 0, 0);
        return HOME_OK;

    case M3_HOME_FAILED:
        return m3_home.error;

    case M3_HOME_IDLE:
    case M3_HOME_DONE:
    default:
        return HOME_OK;
    }
}

bool m3_home_finished(void)
{
    return m3_home.state == M3_HOME_DONE;
}

/* Prototype m3_home_abort(): when another axis fails while M3 is past the switch, M3
 * first completes its backoff so it is not left pressing the switch. The supervisor
 * keeps calling m3_home_service() while this returns true. In the seek state M3 is
 * simply stopped. */
bool m3_home_abort_pending(void)
{
    if (m3_home.state == M3_HOME_SEEK_SETTLE ||
        m3_home.state == M3_HOME_BACKOFF ||
        m3_home.state == M3_HOME_RELEASE_SETTLE)
        return true;
    if (m3_home.state == M3_HOME_SEEK) {
        (void)step_halt(AX_M3);
        m3_home.state = M3_HOME_IDLE;
    }
    return false;
}

uint8_t m3_home_state(void)
{
    return (uint8_t)m3_home.state;
}
