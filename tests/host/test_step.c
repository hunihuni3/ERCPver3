/* PC test of the step engine (slave/drv/step_engine.c) alone. */
#include <stdio.h>
#include <stdlib.h>
#include "sim.h"
#include "step_engine.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void ticks(uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        sim.step_tick_no++;
        step_tick();
    }
}

static void fresh(void)
{
    sim_defaults();
    sim.stop_lo[0] = sim.stop_lo[1] = -100000000;
    sim.stop_hi[0] = sim.stop_hi[1] = 100000000;
    for (int i = 0; i < N_AXES; i++) sim.enabled[i] = 1;
    sim_start(ST_BOOT, 0);
}

int main(void)
{
    /* 1. constant rate: steps = rate x time */
    fresh();
    axis_run(AX_M4, 1000);
    ticks(STEP_TICK_HZ);
    CHECK(abs(step_pos(AX_M4) - 1000) <= 1, "1000 steps/s for 1 s gave %ld", (long)step_pos(AX_M4));
    CHECK(sim.mech[AX_M4] == step_pos(AX_M4), "machine and counter agree");
    axis_run(AX_M4, -120000);
    ticks(STEP_TICK_HZ / 10);
    CHECK(abs(step_pos(AX_M4) - (1000 - 12000)) <= 3, "120000 steps/s reverse for 0.1 s: %ld", (long)step_pos(AX_M4));
    CHECK(sim.min_pulse_gap[AX_M4] >= 1, "one step per tick at most");
    CHECK(sim.dir_setup_violations == 0, "DIR set-up time respected (%u violations)", sim.dir_setup_violations);

    /* 2. position mode never passes the target, at any rate */
    fresh();
    for (int32_t target = -5; target <= 5; target++) {
        static const uint32_t rates[] = { 1, 300, 6000, 51200, 120000 };
        for (unsigned r = 0; r < sizeof rates / sizeof rates[0]; r++) {
            int32_t goal = step_pos(AX_M1) + target * 37;
            axis_goto(AX_M1, goal, rates[r]);
            int32_t lo = step_pos(AX_M1) < goal ? step_pos(AX_M1) : goal;
            int32_t hi = step_pos(AX_M1) > goal ? step_pos(AX_M1) : goal;
            for (int k = 0; k < 400; k++) {
                ticks(STEP_TICK_HZ / 400 + 7);
                CHECK(step_pos(AX_M1) >= lo && step_pos(AX_M1) <= hi, "left the path: %ld", (long)step_pos(AX_M1));
                if (step_pos(AX_M1) == goal) break;
            }
            if (rates[r] >= 300)
                CHECK(step_pos(AX_M1) == goal, "target %ld at %u steps/s: stopped at %ld", (long)goal, rates[r], (long)step_pos(AX_M1));
            ticks(1000);
            if (rates[r] >= 300)
                CHECK(step_pos(AX_M1) == goal, "stays at the target");
        }
    }
    CHECK(sim.dir_setup_violations == 0, "DIR set-up time respected");

    /* 3. halt is immediate and exact */
    fresh();
    axis_run(AX_M5, 40000);
    ticks(12345);
    int32_t p = step_halt(AX_M5);
    ticks(5000);
    CHECK(step_pos(AX_M5) == p && sim.mech[AX_M5] == p, "no step after halt");

    /* 4. linked axes: identical step counts, opposite direction, through speed changes,
     *    reversals and halts (the feeder's two rails) */
    fresh();
    step_link(AX_M7, AX_M6, true);
    step_set_mode(AX_M7, STEP_VEL);
    uint32_t seed = 99;
    for (int k = 0; k < 400; k++) {
        seed = seed * 1103515245u + 12345u;
        int32_t sps = (int32_t)((seed >> 8) % 3401) - 1700;
        if (k % 17 == 0) (void)step_halt(AX_M6); else axis_run(AX_M6, sps);
        ticks(300 + (seed >> 20) % 2000);
        CHECK(step_pos(AX_M7) == -step_pos(AX_M6), "rails differ: %ld vs %ld", (long)step_pos(AX_M6), (long)step_pos(AX_M7));
        CHECK(sim.mech[AX_M7] == -sim.mech[AX_M6], "rail motors differ");
    }
    CHECK(sim.pulses[AX_M6] == sim.pulses[AX_M7] && sim.pulses[AX_M6] > 1000, "same pulse count (%u)", sim.pulses[AX_M6]);
    CHECK(sim.dir_setup_violations == 0, "DIR set-up time respected on both rails");
    step_link(AX_M7, -1, false);
    axis_run(AX_M6, 1000);
    int32_t p7 = step_pos(AX_M7);
    ticks(15000);
    CHECK(step_pos(AX_M7) == p7, "unlinked rail does not follow");

    /* 5. limit-switch gate: not one step toward a pressed switch, free the other way */
    fresh();
    sim.m3_switch_at = -50;
    step_gate(AX_M3, DIN_M3_ENDSTOP, M3_ENDSTOP_ACTIVE_LEVEL, -1);
    axis_run(AX_M3, -6000);
    ticks(STEP_TICK_HZ / 10);
    CHECK(sim.mech[AX_M3] == -50, "stopped exactly at the switch: %ld", (long)sim.mech[AX_M3]);
    CHECK(step_gate_tripped(AX_M3), "gate reports the block");
    axis_run(AX_M3, 6000);
    ticks(STEP_TICK_HZ / 100);
    CHECK(sim.mech[AX_M3] > -50, "moves away from the switch");

    /* 6. an axis that is off never steps */
    fresh();
    step_set_inc(AX_M2, STEP_ONE / 2);
    ticks(1000);
    CHECK(sim.pulses[AX_M2] == 0, "axis in OFF mode must not step");

    printf(fails ? "test_step: %d FAILURES\n" : "test_step: all checks passed\n", fails);
    return fails ? 1 : 0;
}
