#include <stdio.h>
#include <string.h>
#include "sim.h"
#include "hw_if.h"
#include "step_engine.h"

Sim sim;

#define TICKS_PER_CONTROL (STEP_TICK_HZ / CONTROL_TICK_HZ)
#define TAB_PITCH_STEPS   1600      /* trolley spacing 40 mm at 0.025 mm per microstep */
#define TAB_WIDTH_STEPS   200
#define RXQ               4096u

static uint8_t s_rxq[RXQ];
static uint32_t s_rx_head, s_rx_tail;
static uint32_t s_control_no;
static uint8_t s_m_seq;
static uint32_t s_ms;

/* ---------------- step pins ---------------- */
void sim_dir(uint8_t ax, int level)
{
    if (sim.dir_level[ax] != level) {
        sim.dir_level[ax] = level;
        sim.dir_changed_at[ax] = sim.step_tick_no;
    }
}

void sim_step_pulse(uint8_t ax)
{
    int dir = (sim.dir_level[ax] ^ (axis_cfg[ax].dir_invert ? 1 : 0)) ? 1 : -1;

    sim.pulses[ax]++;
    if (sim.pulses[ax] > 1u) {
        uint32_t gap = sim.step_tick_no - sim.last_pulse_at[ax];
        if (gap < sim.min_pulse_gap[ax]) sim.min_pulse_gap[ax] = gap;
    }
    sim.last_pulse_at[ax] = sim.step_tick_no;

    if (sim.step_tick_no - sim.dir_changed_at[ax] < STEP_DIR_SETUP_TICKS && sim.dir_changed_at[ax] != 0u)
        sim.dir_setup_violations++;
    if (!sim.enabled[ax]) {             /* driver off: the pulse moves nothing */
        sim.pulses_while_disabled++;
        return;
    }
    if (ax <= AX_M2) {
        int32_t next = sim.mech[ax] + dir;
        if (next < sim.stop_lo[ax] || next > sim.stop_hi[ax]) {
            sim.lost_steps[ax]++;       /* stalled against the hard stop */
            return;
        }
    }
    sim.mech[ax] += dir;
}

/* ---------------- hw_if.h ---------------- */
static int rail_blocked(int i)
{
    if (sim.feeder_sensor_dead[i])
        return 0;
    uint8_t ax = (uint8_t)(i == 0 ? AX_M6 : AX_M7);
    int32_t p = sim.mech[ax] * axis_cfg[ax].dir_sign;   /* position in feeder-forward direction */
    int32_t phase = ((p % TAB_PITCH_STEPS) + TAB_PITCH_STEPS) % TAB_PITCH_STEPS;
    int32_t start = sim.feeder_start_blocked[i] ? 0 : 700;
    return phase >= start && phase < start + TAB_WIDTH_STEPS;
}

int hw_din(uint8_t din)
{
    switch (din) {
    case DIN_FEEDER_SENSOR_M6: return rail_blocked(0) ? M23_SENSOR_BLOCKED_LEVEL : !M23_SENSOR_BLOCKED_LEVEL;
    case DIN_FEEDER_SENSOR_M7: return rail_blocked(1) ? M23_SENSOR_BLOCKED_LEVEL : !M23_SENSOR_BLOCKED_LEVEL;
    case DIN_M3_ENDSTOP: {
        int pressed = sim.m3_switch_stuck > 0 ? 1 :
                      sim.m3_switch_stuck < 0 ? 0 : (sim.mech[AX_M3] <= sim.m3_switch_at);
        return pressed ? M3_ENDSTOP_ACTIVE_LEVEL : !M3_ENDSTOP_ACTIVE_LEVEL;
    }
    case DIN_HOME_BUTTON:
        return sim.home_button ? HOME_BUTTON_PRESSED_LEVEL : !HOME_BUTTON_PRESSED_LEVEL;
    default:
        return 1;
    }
}

int32_t hw_fb_count(uint8_t fb_enc)
{
    int i;
    if (fb_enc == (uint8_t)axis_cfg[AX_M1].fb_enc) i = 0;
    else if (fb_enc == (uint8_t)axis_cfg[AX_M2].fb_enc) i = 1;
    else return 0;
    if (sim.enc_dead[i])
        return 1234;                    /* stuck value */
    /* The encoder sits on the motor shaft: 8192 counts per 3200 steps. Its counting
     * direction is whatever makes the prototype's signs come out right. */
    uint8_t ax = (uint8_t)(i == 0 ? AX_M1 : AX_M2);
    int32_t sign = axis_cfg[ax].fb_esign * axis_cfg[ax].dir_sign;
    if (sim.enc_reversed[i]) sign = -sign;
    int64_t counts = ((int64_t)sim.mech[ax] * HOME_RDEN) / HOME_RNUM;
    return (int32_t)(sign * counts) + 100000 * (i + 1);     /* arbitrary counter offset */
}

void hw_driver_enable(uint8_t ax, bool on)
{
    if (on && !sim.driver_ready[ax])
        return;
    sim.enabled[ax] = on;
}

void hw_all_drivers_off(void)
{
    for (int i = 0; i < N_AXES; i++) sim.enabled[i] = 0;
}

bool hw_driver_ready(uint8_t ax)
{
    return sim.driver_ready[ax] != 0;
}

uint16_t hw_link_rx(uint8_t *dst, uint16_t max)
{
    uint16_t n = 0;
    while (s_rx_tail != s_rx_head && n < max) {
        dst[n++] = s_rxq[s_rx_tail];
        s_rx_tail = (s_rx_tail + 1u) % RXQ;
    }
    return n;
}

bool hw_link_tx(const uint8_t *frame, uint16_t len)
{
    ProtoParser p;
    ProtoFrame f;
    proto_parser_init(&p);
    for (uint16_t i = 0; i < len; i++) proto_parser_push(&p, frame[i]);
    if (proto_parser_pop(&p, &f) && f.type == PROTO_TYPE_STATUS &&
        proto_unpack_status(f.payload, f.len, &sim.status))
        sim.status_count++;
    return true;
}

void hw_current_request(uint8_t ax, uint16_t ma) { (void)ax; (void)ma; }
bool hw_current_busy(void) { return false; }
bool hw_current_ok(void) { return true; }

void ev_post(uint8_t code, int32_t a, int32_t b, int32_t c)
{
    if (sim.ev_n < SIM_EVENTS)
        sim.ev[sim.ev_n++] = (SimEvent){ code, a, b, c, s_ms };
    if (sim.verbose)
        printf("    [%7u ms] event %2u: %ld %ld %ld\n", (unsigned)s_ms, code, (long)a, (long)b, (long)c);
}

/* ---------------- master ---------------- */
static void master_send(void)
{
    ProtoInput in = {0};
    uint8_t pl[PROTO_INPUT_LEN], frame[PROTO_MAX_FRAME];

    in.version = PROTO_VERSION;
    if (sim.m_first_frames > 0) {
        in.flags |= PROTO_INF_FIRST;
        sim.m_first_frames--;
    }
    in.buttons = sim.m_buttons;
    in.enc_valid = sim.m_enc_valid;
    in.master_ms = (uint16_t)s_ms;
    memcpy(in.enc, sim.m_enc, sizeof in.enc);
    memcpy(in.adc, sim.m_adc, sizeof in.adc);
    in.boot_id = sim.m_boot_id;
    proto_pack_input(pl, &in);
    size_t n = proto_encode_frame(frame, PROTO_ADDR_SLAVE1, PROTO_TYPE_INPUT, s_m_seq++, pl, PROTO_INPUT_LEN);
    if (sim.master_corrupt)
        frame[20] ^= 0x04;
    for (size_t i = 0; i < n; i++) {
        s_rxq[s_rx_head] = frame[i];
        s_rx_head = (s_rx_head + 1u) % RXQ;
    }
}

/* ---------------- running ---------------- */
void sim_defaults(void)
{
    memset(&sim, 0, sizeof sim);
    /* Spans as measured on the prototype: about 20781 and 21493 counts. */
    sim.stop_lo[0] = -3000; sim.stop_hi[0] = -3000 + 8118;
    sim.stop_lo[1] = -5000; sim.stop_hi[1] = -5000 + 8396;
    sim.m3_switch_at = -9000;
    for (int i = 0; i < N_AXES; i++) {
        sim.driver_ready[i] = 1;
        sim.min_pulse_gap[i] = 0xFFFFFFFFu;
    }
    sim.m_enc_valid = (1u << IN_ENC6) | (1u << IN_ENC7) | (1u << IN_ENC8) | (1u << IN_ENC9);
    for (int i = 0; i < PROTO_N_ADC; i++) sim.m_adc[i] = 2048;
    sim.m_boot_id = 0x11;
    sim.m_first_frames = 50;
}

void sim_start(AppState initial, uint8_t fault)
{
    s_rx_head = s_rx_tail = 0;
    s_control_no = 0;
    s_ms = 0;
    sim.ev_n = 0;
    sim.status_count = 0;
    step_init();
    supervisor_init(initial, fault);
}

static void control_period(void)
{
    if (sim.master_on && (s_control_no % (PROTO_CYCLE_MS * (CONTROL_TICK_HZ / 1000u))) == 0u)
        master_send();
    motion_tick();
    for (unsigned k = 0; k < TICKS_PER_CONTROL; k++) {
        sim.step_tick_no++;
        step_tick();
    }
    s_control_no++;
    s_ms = motion_ms();
}

void sim_run_ms(uint32_t ms)
{
    uint32_t n = ms * (CONTROL_TICK_HZ / 1000u);
    for (uint32_t i = 0; i < n; i++)
        control_period();
}

bool sim_run_until(AppState st, uint32_t timeout_ms)
{
    uint32_t n = timeout_ms * (CONTROL_TICK_HZ / 1000u);
    for (uint32_t i = 0; i < n; i++) {
        if (supervisor_state() == st)
            return true;
        control_period();
    }
    return supervisor_state() == st;
}

uint32_t sim_count(uint8_t code)
{
    uint32_t n = 0;
    for (uint32_t i = 0; i < sim.ev_n; i++)
        if (sim.ev[i].code == code) n++;
    return n;
}

const SimEvent *sim_last(uint8_t code)
{
    for (uint32_t i = sim.ev_n; i > 0; i--)
        if (sim.ev[i - 1].code == code) return &sim.ev[i - 1];
    return 0;
}

void sim_press_home(void)
{
    sim.home_button = 0;
    sim_run_ms(60);
    sim.home_button = 1;
    sim_run_ms(60);
    sim.home_button = 0;
}

void sim_knob(int enc_slot, int32_t counts, uint32_t over_ms)
{
    /* Spread the rotation evenly over the time, a few counts per millisecond. */
    int32_t done = 0;
    for (uint32_t t = 1; t <= over_ms; t++) {
        int32_t want = (int32_t)(((int64_t)counts * t) / over_ms);
        sim.m_enc[enc_slot] += want - done;
        done = want;
        sim_run_ms(1);
    }
}

int32_t sim_fb_position(int i)
{
    return home_position((uint8_t)i);
}
