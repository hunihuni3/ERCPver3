/* PC test of the whole slave motion logic on a simulated machine: power-on, homing of
 * every group, manual control from simulated master frames, link loss, and the fault
 * paths. The firmware sources are the real ones; only the board layer is simulated. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sim.h"
#include "step_engine.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static int all_off(void)
{
    for (int i = 0; i < N_AXES; i++)
        if (sim.enabled[i]) return 0;
    return 1;
}

/* Power on (homing starts by itself), wait until manual control starts. */
static int boot_and_home(void)
{
    sim_start(ST_START, FAULT_NONE);
    sim_run_until(ST_HOMING, 500);
    /* Two stages: the feeder drivers come on only after M1..M3 have finished, and
     * M1..M3 stand still from then on. */
    int feeder_on = 0;
    uint32_t p123 = 0;
    for (uint32_t t = 0; t < 120000 && supervisor_state() == ST_HOMING; t += 100) {
        sim_run_ms(100);
        uint32_t now123 = sim.pulses[AX_M1] + sim.pulses[AX_M2] + sim.pulses[AX_M3];
        if (!sim.enabled[AX_M6] && !sim.enabled[AX_M7]) {
            CHECK(!feeder_on, "feeder drivers went off again during homing");
            CHECK(sim.pulses[AX_M6] == 0 && sim.pulses[AX_M7] == 0, "feeder stepped during the M1..M3 stage");
        } else if (!feeder_on) {
            feeder_on = 1;
            p123 = now123;
        } else if (supervisor_state() == ST_HOMING) {
            CHECK(now123 == p123, "M1..M3 moved during the feeder stage (%u -> %u)", (unsigned)p123, (unsigned)now123);
        }
    }
    return supervisor_state() == ST_RUN || supervisor_state() == ST_LINK_HOLD;
}

static void master_connect(void)
{
    sim.master_on = 1;
    sim.m_first_frames = 50;
    sim_run_ms(300);
}

static void press(int bit, uint32_t ms)
{
    sim.m_buttons |= (uint16_t)(1u << bit);
    sim_run_ms(ms);
    sim.m_buttons &= (uint16_t)~(1u << bit);
    sim_run_ms(30);
}

/* ------------------------------------------------------------------ */
static void test_normal_run(void)
{
    printf("-- normal run: homing, manual control, link loss --\n");
    sim_defaults();

    CHECK(boot_and_home(), "homing did not finish: state %d", supervisor_state());
    printf("   homing took %u ms of machine time\n", (unsigned)motion_ms());

    /* M1/M2: stopped at the engagement position, limits set, encoder position zero. */
    CHECK(m12_limit[0].ready && m12_limit[1].ready, "M1/M2 limits ready");
    for (int i = 0; i < 2; i++) {
        uint8_t ax = (uint8_t)(i == 0 ? AX_M1 : AX_M2);
        int32_t span_steps = sim.stop_hi[i] - sim.stop_lo[i];
        int32_t span_counts = (int32_t)((int64_t)span_steps * 64 / 25);
        int32_t ret2 = i == 0 ? HOME_M1_RETURN2_DEG10 : HOME_M2_RETURN2_DEG10;
        int32_t spn = i == 0 ? HOME_M1_SPAN_DEG10 : HOME_M2_SPAN_DEG10;
        int32_t home_counts = (int32_t)((int64_t)span_counts * ret2 / spn);
        int32_t measured_span = m12_limit[i].hard_max_count - m12_limit[i].hard_min_count;
        /* Second stop: logical direction +1. For M1 (dir_sign -1) that is the low stop. */
        int32_t second_stop = (axis_cfg[ax].dir_sign < 0) ? sim.stop_lo[i] : sim.stop_hi[i];
        int32_t from_second = abs(sim.mech[ax] - second_stop);
        CHECK(abs(measured_span - span_counts) <= 8, "M%d span %ld counts, machine has %ld", i + 1, (long)measured_span, (long)span_counts);
        CHECK(abs(from_second - (int32_t)((int64_t)home_counts * 25 / 64)) <= 6,
              "M%d rests %ld steps from the second stop, expected %ld", i + 1, (long)from_second,
              (long)((int64_t)home_counts * 25 / 64));
        CHECK(abs(sim_fb_position(i)) <= 3, "M%d feedback position at home = %ld", i + 1, (long)sim_fb_position(i));
        CHECK(step_pos(ax) == 0, "M%d step counter zeroed", i + 1);
        CHECK(sim.lost_steps[ax] < 200, "M%d pushed %u steps against the stops (touch-off needs about 100)", i + 1, sim.lost_steps[ax]);
    }
    uint32_t lost_after_home[2] = { sim.lost_steps[AX_M1], sim.lost_steps[AX_M2] };

    /* M3: switch found, backed off exactly 22000 steps, origin there. */
    CHECK(sim.mech[AX_M3] == sim.m3_switch_at + (int32_t)M3_HOME_BACKOFF_STEPS, "M3 at %ld, expected %ld",
          (long)sim.mech[AX_M3], (long)(sim.m3_switch_at + (int32_t)M3_HOME_BACKOFF_STEPS));
    CHECK(step_pos(AX_M3) == 0, "M3 origin");
    CHECK(sim_count(EV_M3_RELEASED) == 1 && sim_last(EV_M3_RELEASED)->a == (int32_t)M3_HOME_RELEASE_CONFIRM_STEPS,
          "M3 switch release confirmed after 8 steps");

    /* Feeder: five tab passes, then 3200 more steps, each rail on its own sensor. */
    for (int i = 0; i < 2; i++) {
        uint8_t ax = (uint8_t)(i == 0 ? AX_M6 : AX_M7);
        int32_t fwd = sim.mech[ax] * axis_cfg[ax].dir_sign;
        int32_t fifth_clear = 900 + 4 * 1600;
        CHECK(fwd - fifth_clear - (int32_t)M2_HOME_EXTRA_STEPS >= 0 &&
              fwd - fifth_clear - (int32_t)M2_HOME_EXTRA_STEPS <= 8,
              "feeder rail %d ran %ld steps, expected %ld (+ filter delay)", i + 1, (long)fwd,
              (long)(fifth_clear + (int32_t)M2_HOME_EXTRA_STEPS));
        CHECK(step_pos(ax) == 0, "feeder rail %d origin reset", i + 1);
    }
    CHECK(sim_count(EV_FEED_PASS) == 10, "ten sensor passes logged (%u)", sim_count(EV_FEED_PASS));

    /* No master yet: manual control is held. */
    CHECK(supervisor_state() == ST_LINK_HOLD, "without a master the state is LINK_HOLD");
    master_connect();
    CHECK(supervisor_state() == ST_RUN, "RUN once the master link is up");
    CHECK(sim.status_count > 100, "slave answers every INPUT frame (%u replies)", sim.status_count);
    CHECK(sim.status.state == ST_RUN && (sim.status.homed & 0x67) == 0x67 && sim.status.enabled == 0x7F,
          "STATUS content: state %u homed 0x%x enabled 0x%x", sim.status.state, sim.status.homed, sim.status.enabled);

    /* Knob 1 -> M1: exact ratio 25/64 x 95/26, sign -1 (prototype values). */
    sim_knob(IN_ENC6, 1000, 400);
    sim_run_ms(400);
    int32_t expect_m1 = -(int32_t)((int64_t)1000 * 3200 * 95 / (8192 * 26));
    CHECK(step_pos(AX_M1) == expect_m1, "M1 followed knob 1: %ld steps, expected %ld", (long)step_pos(AX_M1), (long)expect_m1);
    sim_knob(IN_ENC6, -1000, 400);
    sim_run_ms(400);
    CHECK(step_pos(AX_M1) == 0, "M1 back at 0 after turning back: %ld", (long)step_pos(AX_M1));

    /* Knob 2 -> M2: 25/64 x 171/181. */
    sim_knob(IN_ENC7, 4000, 800);
    sim_run_ms(500);
    int32_t expect_m2 = (int32_t)((int64_t)4000 * 3200 * 171 / (8192 * 181));
    CHECK(step_pos(AX_M2) == expect_m2, "M2 followed knob 2: %ld, expected %ld", (long)step_pos(AX_M2), (long)expect_m2);

    /* Lever -> M3: 25/64 x 25961/1150, up to 120000 steps/s. */
    sim_knob(IN_ENC8, 3000, 300);
    sim_run_ms(1500);
    int32_t expect_m3 = (int32_t)((int64_t)3000 * 3200 * 25961 / ((int64_t)8192 * 1150));
    CHECK(step_pos(AX_M3) == expect_m3, "M3 followed the lever: %ld, expected %ld", (long)step_pos(AX_M3), (long)expect_m3);
    CHECK(sim.min_pulse_gap[AX_M3] >= 1, "M3 pulses");

    /* M1 soft limit: turning far past the range stops inside the margin, no hard-stop contact. */
    sim_knob(IN_ENC6, 9000, 1500);
    sim_run_ms(1000);
    CHECK(m12_limit[0].max_active, "M1 max limit active");
    CHECK(abs(sim_fb_position(0) - m12_limit[0].max_count) <= 40, "M1 stopped at the safe limit: %ld vs %ld",
          (long)sim_fb_position(0), (long)m12_limit[0].max_count);
    CHECK(sim.lost_steps[AX_M1] == lost_after_home[0], "M1 did not touch its hard stop in manual mode");
    CHECK(sim_count(EV_M12_LIMIT) >= 1, "limit reported");
    int32_t at_limit = step_pos(AX_M1);
    sim_knob(IN_ENC6, 500, 200);            /* further outward: ignored */
    sim_run_ms(300);
    CHECK(step_pos(AX_M1) == at_limit, "input beyond the limit is ignored");
    sim_knob(IN_ENC6, -2000, 400);          /* back inward: accepted */
    sim_run_ms(500);
    CHECK(step_pos(AX_M1) != at_limit && !m12_limit[0].max_active, "M1 leaves the limit when turned back");

    /* M3 endstop in manual mode: moving down stops at the switch, moving up is free. */
    sim_knob(IN_ENC8, -20000, 2000);
    sim_run_ms(3000);
    CHECK(sim.mech[AX_M3] >= sim.m3_switch_at, "M3 never passed its switch: %ld", (long)sim.mech[AX_M3]);
    CHECK(sim.mech[AX_M3] <= sim.m3_switch_at + 2, "M3 reached its switch: %ld", (long)sim.mech[AX_M3]);
    CHECK(sim_count(EV_M3_MIN_ENDSTOP) == 1, "M3 endstop reported once");
    sim_knob(IN_ENC8, 500, 200);
    sim_run_ms(800);
    CHECK(sim.mech[AX_M3] > sim.m3_switch_at + 1000, "M3 moves up from the switch");

    /* Fourth input -> M4 (1:1, 25/64), speed limit 51200 steps/s. */
    int32_t m4_0 = step_pos(AX_M4);
    sim_knob(IN_ENC9, 60000, 500);
    sim_run_ms(1500);
    CHECK(step_pos(AX_M4) - m4_0 == 60000 * 25 / 64, "M4 followed: %ld, expected %d", (long)(step_pos(AX_M4) - m4_0), 60000 * 25 / 64);
    CHECK(sim.min_pulse_gap[AX_M4] >= 2, "M4 stayed at or below 51200 steps/s (shortest gap %u ticks)", sim.min_pulse_gap[AX_M4]);
    CHECK(step_pos(AX_M5) == 0, "M5 not selected, did not move");

    /* Gain button: 300 % on the fourth input. The accumulator is exact, so the total over
     * both moves is floor((60000 x 100 % + 1000 x 300 %) x 25/64). */
    press(IN_BTN_GAIN, 50);
    CHECK(sim.status.ui & 0x04, "gain button selects 300 %%");
    CHECK(sim.status.out_bits & (1u << OUT_BIT_GAIN_LED), "gain LED bit set in STATUS");
    int32_t m4_before_gain = step_pos(AX_M4);
    sim_knob(IN_ENC9, 1000, 200);
    sim_run_ms(500);
    int32_t total_m4 = (int32_t)(((int64_t)60000 * 100 + (int64_t)1000 * 300) * 25 / (64 * 100));
    CHECK(step_pos(AX_M4) - m4_0 == total_m4, "gain 300 %%: M4 total %ld, expected %ld (this move %ld)",
          (long)(step_pos(AX_M4) - m4_0), (long)total_m4, (long)(step_pos(AX_M4) - m4_before_gain));
    press(IN_BTN_GAIN, 50);                 /* back to 100 % */
    CHECK(!(sim.status.ui & 0x04), "gain back to 100 %%");
    press(IN_BTN_GAIN, 50);                 /* 80 ms later: inside the 200 ms lock-out, ignored */
    CHECK(!(sim.status.ui & 0x04), "second press within 200 ms ignored (prototype debounce)");
    sim_run_ms(300);

    /* Mode button: M4 -> M5 -> coupled. Coupled: M4 +800 steps/s, M5 -800 x ratio. */
    press(IN_BTN_ENC4_MODE, 50);
    sim_run_ms(250);
    int32_t m5_0 = step_pos(AX_M5);
    m4_0 = step_pos(AX_M4);
    sim_knob(IN_ENC9, 640, 100);
    sim_run_ms(300);
    CHECK(step_pos(AX_M5) - m5_0 == 250 && step_pos(AX_M4) == m4_0, "M5 selected: %ld", (long)(step_pos(AX_M5) - m5_0));
    press(IN_BTN_ENC4_MODE, 50);
    m4_0 = step_pos(AX_M4);
    m5_0 = step_pos(AX_M5);
    sim_run_ms(2000);
    CHECK(abs(step_pos(AX_M4) - m4_0 - 1600) <= 12, "coupled: M4 ran %ld steps in 2 s (800 steps/s)", (long)(step_pos(AX_M4) - m4_0));
    CHECK(abs(step_pos(AX_M5) - m5_0 + 1600) <= 12, "coupled: M5 ran %ld steps (ratio 1.0)", (long)(step_pos(AX_M5) - m5_0));
    sim.m_adc[IN_ADC_RATIO_POT] = 4095;     /* potentiometer to the end: ratio 1.5 */
    sim_run_ms(500);
    m5_0 = step_pos(AX_M5);
    sim_run_ms(1000);
    CHECK(abs(step_pos(AX_M5) - m5_0 + 1200) <= 12, "coupled: M5 at ratio 1.5 ran %ld steps in 1 s", (long)(step_pos(AX_M5) - m5_0));

    /* Foot pedals: right = forward, both rails in step; release stops within the debounce. */
    int32_t f6 = step_pos(AX_M6), f7 = step_pos(AX_M7);
    sim.m_buttons |= 1u << IN_BTN_PEDAL_RIGHT;
    sim_run_ms(1500);
    CHECK(step_pos(AX_M6) - f6 > 1500, "right pedal feeds forward: %ld steps", (long)(step_pos(AX_M6) - f6));
    CHECK(step_pos(AX_M7) - f7 == -(step_pos(AX_M6) - f6), "both rails made the same number of steps");
    CHECK(sim.min_pulse_gap[AX_M6] >= STEP_TICK_HZ / M23_MANUAL_MAX_RATE_SPS - 1,
          "feeder at or below 1700 steps/s (shortest gap %u ticks)", sim.min_pulse_gap[AX_M6]);
    sim.m_buttons &= (uint16_t)~(1u << IN_BTN_PEDAL_RIGHT);
    sim_run_ms(FOOT_DEBOUNCE_MS + 10);
    f6 = step_pos(AX_M6);
    sim_run_ms(300);
    CHECK(step_pos(AX_M6) == f6, "feeder stopped after pedal release");
    sim.m_buttons |= 1u << IN_BTN_PEDAL_LEFT;
    sim_run_ms(500);
    CHECK(step_pos(AX_M6) < f6, "left pedal feeds in reverse");
    sim.m_buttons |= 1u << IN_BTN_PEDAL_RIGHT;      /* both pressed: stop and disarm */
    sim_run_ms(100);
    f6 = step_pos(AX_M6);
    sim_run_ms(300);
    CHECK(step_pos(AX_M6) == f6, "both pedals: stop");
    sim.m_buttons &= (uint16_t)~(1u << IN_BTN_PEDAL_LEFT);  /* lifting one foot must not start motion */
    sim_run_ms(300);
    CHECK(step_pos(AX_M6) == f6, "lifting one foot after both does not start the feeder");
    sim.m_buttons = 0;
    sim_run_ms(100);

    /* Link loss while coupled mode and a pedal are running, and M2 is moving. */
    sim.m_buttons |= 1u << IN_BTN_PEDAL_RIGHT;
    sim_run_ms(300);
    sim_knob(IN_ENC7, -3000, 60);
    sim.master_on = 0;                      /* cable pulled */
    sim_run_ms(LINK_TIMEOUT_MS + 20);
    CHECK(supervisor_state() == ST_LINK_HOLD, "link loss detected within %u ms", (unsigned)LINK_TIMEOUT_MS + 20);
    sim_run_ms(600);
    int32_t hold[N_AXES];
    for (int i = 0; i < N_AXES; i++) hold[i] = step_pos((uint8_t)i);
    sim_run_ms(1000);
    for (int i = 0; i < N_AXES; i++)
        CHECK(step_pos((uint8_t)i) == hold[i], "M%d still moving after link loss", i + 1);
    CHECK(!all_off() && sim.enabled[AX_M1] && sim.enabled[AX_M4], "drivers stay on: position is held");
    CHECK(sim_count(EV_LINK_DOWN) == 1, "link-down logged");

    /* Operator keeps turning and pressing while the link is down; then it comes back. */
    sim.m_enc[IN_ENC6] += 3000;
    sim.m_enc[IN_ENC9] += 5000;
    sim.master_on = 1;
    sim_run_ms(400);
    CHECK(supervisor_state() == ST_RUN, "RUN again after the link returns");
    for (int i = 0; i < 5; i++)
        CHECK(step_pos((uint8_t)i) == hold[i], "M%d moved on reconnect (input made during the outage must be dropped)", i + 1);
    CHECK(step_pos(AX_M6) == hold[AX_M6], "pedal held across the outage does not restart the feeder");
    CHECK((sim.status.ui & 0x03) == SEL_M4, "coupled mode was left; it must be selected again");
    sim.m_buttons = 0;
    sim_run_ms(100);
    sim.m_buttons |= 1u << IN_BTN_PEDAL_RIGHT;      /* after releasing, the pedal works again */
    sim_run_ms(400);
    CHECK(step_pos(AX_M6) > hold[AX_M6], "pedal works again after release");
    sim.m_buttons = 0;
    sim_run_ms(100);

    /* A jump no hand can make (controller unplugged, floating inputs) is ignored. */
    int32_t m2_0 = step_pos(AX_M2);
    sim.m_enc[IN_ENC7] += 100000;
    sim_run_ms(300);
    CHECK(step_pos(AX_M2) == m2_0 && sim_count(EV_IMPLAUSIBLE) >= 1, "implausible encoder jump ignored");

    /* Master restart (new boot id): no motion from the changed counters. */
    for (int i = 0; i < N_AXES; i++) hold[i] = step_pos((uint8_t)i);
    sim.m_boot_id++;
    for (int i = 0; i < PROTO_N_ENC; i++) sim.m_enc[i] = 0;
    sim.m_first_frames = 50;
    sim_run_ms(500);
    for (int i = 0; i < 5; i++)
        CHECK(step_pos((uint8_t)i) == hold[i], "M%d moved when the master restarted", i + 1);

    CHECK(sim.pulses_while_disabled == 0, "%u step pulses were sent to a disabled driver", sim.pulses_while_disabled);
    CHECK(sim.dir_setup_violations == 0, "%u steps came too soon after a DIR change", sim.dir_setup_violations);
}

/* ------------------------------------------------------------------ */
static void expect_fault(const char *what, uint8_t code, int32_t detail, uint32_t timeout_ms)
{
    sim_start(ST_START, FAULT_NONE);
    for (uint32_t t = 0; t < timeout_ms && supervisor_state() != ST_FAULT; t += 50)
        sim_run_ms(50);
    int32_t d, ax;
    uint8_t f = supervisor_fault(&d, &ax);
    CHECK(supervisor_state() == ST_FAULT, "%s: no fault, state %d after %u ms", what, supervisor_state(), (unsigned)motion_ms());
    CHECK(f == code && (code != FAULT_HOMING || d == detail), "%s: fault %u detail %ld, expected %u / %ld",
          what, f, (long)d, code, (long)detail);
    CHECK(all_off(), "%s: drivers must be off in FAULT", what);
    uint32_t before = 0, after = 0;
    for (int i = 0; i < N_AXES; i++) before += sim.pulses[i];
    sim.master_on = 1;
    sim_knob(IN_ENC6, 2000, 200);
    sim_run_ms(500);
    for (int i = 0; i < N_AXES; i++) after += sim.pulses[i];
    CHECK(after == before && supervisor_state() == ST_FAULT, "%s: FAULT must stay latched and still", what);
    printf("   %-46s -> %s after %u ms\n", what, home_status_name((HomeStatus)d), (unsigned)motion_ms());
}

static void test_faults(void)
{
    printf("-- fault paths --\n");

    sim_defaults(); sim.enc_dead[1] = 1;
    expect_fault("M2 feedback encoder dead/unplugged", FAULT_HOMING, HOME_ENCODER_FAULT, 30000);
    CHECK(sim.lost_steps[AX_M2] == 0, "dead encoder: M2 must stop long before reaching a stop (lost %u)", sim.lost_steps[AX_M2]);
    CHECK(sim.pulses[AX_M2] <= 2u * HOME_WIN * HOME_ARM_WINDOWS + 4u, "dead encoder: M2 moved only %u steps", sim.pulses[AX_M2]);

    sim_defaults(); sim.enc_reversed[0] = 1;
    expect_fault("M1 feedback encoder counts backwards", FAULT_HOMING, HOME_ENCODER_FAULT, 30000);
    CHECK(sim.pulses[AX_M1] <= HOME_WIN * HOME_ARM_WINDOWS + 2u, "reversed encoder caught after %u steps", sim.pulses[AX_M1]);

    sim_defaults(); sim.stop_lo[0] = -40000; sim.stop_hi[0] = 40000;
    expect_fault("M1 hard stop out of reach", FAULT_HOMING, HOME_NO_HARDSTOP, 60000);
    CHECK(sim.pulses[AX_M1] <= HOME_M1_LIMIT_STEPS + 2u, "search limited to %u steps (did %u)", (unsigned)HOME_M1_LIMIT_STEPS, sim.pulses[AX_M1]);

    sim_defaults(); sim.stop_hi[0] = sim.stop_lo[0] + 3000;
    expect_fault("M1 span too small (blocked mechanism)", FAULT_HOMING, HOME_SPAN_FAULT, 60000);

    sim_defaults(); sim.m3_switch_stuck = -1;
    expect_fault("M3 endstop never switches", FAULT_HOMING, HOME_NO_HARDSTOP, 60000);
    CHECK(sim.pulses[AX_M3] <= M3_HOME_SEEK_MAX_STEPS + 2u, "M3 search limited (did %u steps)", sim.pulses[AX_M3]);

    sim_defaults(); sim.m3_switch_stuck = 1;
    expect_fault("M3 endstop stuck pressed", FAULT_HOMING, HOME_SWITCH_NOT_RELEASED, 60000);
    CHECK(sim.mech[AX_M3] > 0 && sim.pulses[AX_M3] <= M3_HOME_RELEASE_MAX_STEPS + 2u,
          "M3 only backs away from a pressed switch, at most %u steps (did %u)", (unsigned)M3_HOME_RELEASE_MAX_STEPS, sim.pulses[AX_M3]);

    /* Another axis fails while M3 is backing off its switch: M3 first completes the backoff. */
    sim_defaults(); sim.enc_dead[0] = 1; sim.m3_switch_at = -30000;
    expect_fault("M1 fails while M3 is backing off", FAULT_HOMING, HOME_ENCODER_FAULT, 60000);
    CHECK(sim.mech[AX_M3] == -30000 + (int32_t)M3_HOME_BACKOFF_STEPS, "M3 completed its backoff before the stop: at %ld",
          (long)sim.mech[AX_M3]);

    sim_defaults(); sim.driver_ready[AX_M2] = 0;
    expect_fault("M2 driver not found at boot (no homing)", FAULT_DRIVER_MISSING, 0, 5000);
    uint32_t total = 0;
    for (int i = 0; i < N_AXES; i++) total += sim.pulses[i];
    CHECK(total == 0, "missing driver: nothing may move at all");

    /* Feeder sensor unplugged: by request there is no travel limit, so homing never ends,
     * but STATUS shows it and M1..M5 are not released for manual control. */
    sim_defaults(); sim.feeder_sensor_dead[1] = 1;
    sim_start(ST_START, FAULT_NONE);
    sim.master_on = 1;
    sim_run_ms(60000);
    CHECK(supervisor_state() == ST_HOMING, "feeder without sensor passes keeps homing (state %d)", supervisor_state());
    CHECK((sim.status.feeder[0] & 0x20) && !(sim.status.feeder[1] & 0x20) && (sim.status.feeder[1] & 0x0F) == 0,
          "STATUS shows which rail is still homing: %02x %02x", sim.status.feeder[0], sim.status.feeder[1]);
    CHECK(sim.status.homing_s >= 59, "STATUS carries the homing time (%u s)", sim.status.homing_s);
    printf("   %-46s -> stays in HOMING, visible in STATUS\n", "feeder sensor unplugged (no limit by request)");
}

/* ------------------------------------------------------------------ */
static void test_start_states(void)
{
    printf("-- start states --\n");
    uint32_t total;

    /* Started by a watchdog reset: latched fault, nothing reacts. */
    sim_defaults();
    sim_start(ST_FAULT, FAULT_WATCHDOG_RESET);
    sim.master_on = 1;
    sim_run_ms(2000);
    total = 0;
    for (int i = 0; i < N_AXES; i++) total += sim.pulses[i];
    CHECK(supervisor_state() == ST_FAULT && all_off() && total == 0, "watchdog-reset start stays in FAULT");
    CHECK(sim.status.state == ST_FAULT && sim.status.fault_code == FAULT_WATCHDOG_RESET, "master is told why");

    /* Started by a software reset (just programmed): standby. */
    sim_defaults();
    sim_start(ST_STANDBY, FAULT_NONE);
    sim.master_on = 1;
    sim_knob(IN_ENC6, 2000, 200);
    sim_run_ms(2000);
    total = 0;
    for (int i = 0; i < N_AXES; i++) total += sim.pulses[i];
    CHECK(supervisor_state() == ST_STANDBY && all_off() && total == 0, "after programming nothing starts");

    /* Power-on or reset button: homing starts by itself, with no input at all. The
     * drivers are switched on first and the first step waits for the settle pause. */
    sim_defaults();
    sim_start(ST_START, FAULT_NONE);
    sim_run_ms(1);
    CHECK(supervisor_state() == ST_HOMING, "power-on starts homing without any input (state %d)", supervisor_state());
    CHECK(sim.enabled[AX_M1] && sim.enabled[AX_M2] && sim.enabled[AX_M3], "M1..M3 switched on at the start");
    CHECK(!sim.enabled[AX_M6] && !sim.enabled[AX_M7], "feeder drivers stay off during the first homing stage");
    CHECK(!sim.enabled[AX_M4] && !sim.enabled[AX_M5], "M4/M5 stay off until homing has succeeded");
    sim_run_ms(HOME_ENABLE_SETTLE_MS - 10);
    total = 0;
    for (int i = 0; i < N_AXES; i++) total += sim.pulses[i];
    CHECK(total == 0, "no step during the %u ms pause after switching the drivers on (%u)", (unsigned)HOME_ENABLE_SETTLE_MS, total);
    sim_run_ms(500);
    total = 0;
    for (int i = 0; i < N_AXES; i++) total += sim.pulses[i];
    CHECK(total > 0, "homing motion under way");
    CHECK(!supervisor_request_jog(AX_M1, 64, 400), "jog refused once started normally");

    /* Homing does not need the master, and garbage on the bus changes nothing. */
    sim_defaults();
    sim.master_on = 1;
    sim.master_corrupt = 1;
    CHECK(boot_and_home(), "homing completes with a corrupt link");
    CHECK(supervisor_state() == ST_LINK_HOLD && sim.status_count == 0, "corrupt frames never bring the link up");
    CHECK(link_rx_errors() > 100, "CRC errors counted (%u)", link_rx_errors());

    /* Console jog, only in STANDBY (just programmed): one motor powered for the move only. */
    sim_defaults();
    sim_start(ST_STANDBY, FAULT_NONE);
    sim_run_ms(100);
    CHECK(supervisor_request_jog(AX_M1, 64, 400), "jog accepted in STANDBY");
    sim_run_ms(1000);
    CHECK(sim.mech[AX_M1] == 64 && supervisor_state() == ST_STANDBY && all_off(), "jog moved 64 steps and switched the driver off");
    total = 0;
    for (int i = 0; i < N_AXES; i++) total += sim.pulses[i];
    sim_run_ms(2000);
    for (int i = 0; i < N_AXES; i++) total -= sim.pulses[i];
    CHECK(total == 0 && supervisor_state() == ST_STANDBY && all_off(), "after the jog STANDBY stays still (no homing)");
    const SimEvent *e = sim_last(EV_JOG_DONE);
    CHECK(e && abs(e->c - 64 * mot[AX_M1].dir_sign * 64 / 25) <= 3, "jog reports the feedback counts: %ld", e ? (long)e->c : 0L);
    CHECK(!supervisor_request_jog(AX_M1, 999999, 400), "jog distance limited");
}

int main(void)
{
    test_normal_run();
    test_faults();
    test_start_states();
    printf(fails ? "test_system: %d FAILURES\n" : "test_system: all checks passed\n", fails);
    return fails ? 1 : 0;
}
