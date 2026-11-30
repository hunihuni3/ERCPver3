#include "step_engine.h"
#include "app_config.h"

#ifdef HOST_TEST
#include "step_port_host.h"
#else
#include "step_port_target.h"
#endif

typedef struct {
    volatile int32_t inc;        /* commanded rate, Q30 steps per tick, signed */
    volatile int32_t target;     /* position mode only */
    volatile int32_t pos;
    int32_t acc;                 /* phase accumulator, owned by the interrupt */
    volatile uint8_t mode;
    uint8_t dir;                 /* 1 = forward, as currently applied to the DIR pin */
    uint8_t hold;                /* ticks left before a step may follow a DIR change */
    uint8_t stepped;             /* 1 when this axis stepped in the current tick */
    uint8_t invert;              /* DIR pin inversion from the axis table */
    int8_t leader;               /* -1 or the axis this one mirrors */
    uint8_t opposite;
    int8_t gate_din;
    uint8_t gate_level;
    int8_t gate_dir;
    volatile uint8_t gate_tripped;
} StepAxis;

static StepAxis s_ax[N_AXES];
static volatile uint32_t s_ticks;

void step_init(void)
{
    for (uint8_t i = 0; i < N_AXES; i++) {
        StepAxis *a = &s_ax[i];
        a->inc = 0;
        a->target = 0;
        a->pos = 0;
        a->acc = 0;
        a->mode = STEP_OFF;
        a->dir = 0;
        a->hold = 0;
        a->stepped = 0;
        a->invert = axis_cfg[i].dir_invert ? 1u : 0u;
        a->leader = -1;
        a->opposite = 0;
        a->gate_din = -1;
        a->gate_tripped = 0;
        step_port_dir(i, (int)(a->dir ^ a->invert));
    }
}

void step_tick(void)
{
    StepPortMask mask;
    step_port_mask_clear(&mask);

    for (uint8_t i = 0; i < N_AXES; i++) {
        StepAxis *a = &s_ax[i];
        a->stepped = 0;
        if (a->mode == STEP_OFF)
            continue;

        if (a->leader >= 0) {
            /* Mirror the leader (processed earlier in this same tick). The leader's own
             * DIR hold time also covers this pin, because both change in the same tick. */
            const StepAxis *l = &s_ax[a->leader];
            uint8_t want = (uint8_t)(l->dir ^ a->opposite);
            if (want != a->dir) {
                a->dir = want;
                step_port_dir(i, (int)(want ^ a->invert));
            }
            if (l->stepped) {
                step_port_mask_add(&mask, i);
                a->pos += want ? 1 : -1;
                a->stepped = 1;
            }
            continue;
        }

        int32_t inc = a->inc;
        if (inc == 0) {
            a->acc = 0;
            continue;
        }
        if (a->mode == STEP_POS && a->pos == a->target) {
            a->acc = 0;
            continue;
        }

        uint8_t want = (inc > 0) ? 1u : 0u;
        if (want != a->dir) {
            a->dir = want;
            a->hold = STEP_DIR_SETUP_TICKS;
            step_port_dir(i, (int)(want ^ a->invert));
            continue;
        }
        if (a->hold) {
            a->hold--;
            continue;
        }

        a->acc += inc;
        if (want) {
            if (a->acc < STEP_ONE)
                continue;
            a->acc -= STEP_ONE;
        } else {
            if (a->acc > -STEP_ONE)
                continue;
            a->acc += STEP_ONE;
        }

        if (a->gate_din >= 0 && ((a->gate_dir > 0) == (want != 0u)) &&
            step_port_din((uint8_t)a->gate_din) == (int)a->gate_level) {
            a->gate_tripped = 1;
            a->acc = 0;
            continue;
        }

        step_port_mask_add(&mask, i);
        a->pos += want ? 1 : -1;
        a->stepped = 1;
    }

    step_port_pulse(&mask);
    s_ticks++;
}

int32_t step_pos(uint8_t ax)
{
    return s_ax[ax].pos;
}

void step_set_pos(uint8_t ax, int32_t pos)
{
    STEP_ATOMIC_BEGIN();
    s_ax[ax].pos = pos;
    s_ax[ax].target = pos;
    s_ax[ax].acc = 0;
    STEP_ATOMIC_END();
}

void step_set_mode(uint8_t ax, uint8_t mode)
{
    s_ax[ax].mode = mode;
}

void step_set_target(uint8_t ax, int32_t target)
{
    s_ax[ax].target = target;
}

void step_set_inc(uint8_t ax, int32_t inc_q30)
{
    s_ax[ax].inc = inc_q30;
}

int32_t step_halt(uint8_t ax)
{
    int32_t p;
    STEP_ATOMIC_BEGIN();
    s_ax[ax].inc = 0;
    p = s_ax[ax].pos;
    s_ax[ax].target = p;
    s_ax[ax].acc = 0;
    STEP_ATOMIC_END();
    return p;
}

int32_t step_target_here(uint8_t ax)
{
    int32_t p;
    STEP_ATOMIC_BEGIN();
    p = s_ax[ax].pos;
    s_ax[ax].target = p;
    s_ax[ax].acc = 0;
    STEP_ATOMIC_END();
    return p;
}

void step_link(uint8_t follower, int8_t leader, bool opposite)
{
    STEP_ATOMIC_BEGIN();
    s_ax[follower].opposite = opposite ? 1u : 0u;
    s_ax[follower].leader = (leader >= 0 && (uint8_t)leader < follower) ? leader : -1;
    STEP_ATOMIC_END();
}

void step_gate(uint8_t ax, int8_t din, uint8_t active_level, int8_t dir)
{
    STEP_ATOMIC_BEGIN();
    s_ax[ax].gate_level = active_level;
    s_ax[ax].gate_dir = dir;
    s_ax[ax].gate_tripped = 0;
    s_ax[ax].gate_din = din;
    STEP_ATOMIC_END();
}

bool step_gate_tripped(uint8_t ax)
{
    bool t = s_ax[ax].gate_tripped != 0u;
    s_ax[ax].gate_tripped = 0;
    return t;
}

uint32_t step_ticks(void)
{
    return s_ticks;
}
