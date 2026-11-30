/* Top-level state machine of the slave and the entry point of the motion logic.
 *
 *   BOOT -> (drivers configured by main) -> WAIT_HOME --button--> HOMING -> RUN <-> LINK_HOLD
 *   any state -> FAULT   (all drivers off; leaves only by reset button or power cycle)
 *   STANDBY               (started by a software reset, i.e. right after programming)
 *
 * Prototype sequence kept: M1/M2 and M3 home together; any homing failure disables all
 * drivers; M4/M5 are enabled only after homing succeeded; then manual control.
 * Decided for the new system (2026-12-01): homing starts only on the slave's button;
 * the feeder homes together with M1..M3 and manual control starts when all are done;
 * on link loss motion stops and position is held.
 */
#include "motion.h"
#include "hw_if.h"
#include "step_engine.h"

static AppState s_state = ST_BOOT;
static uint8_t s_fault_code;
static int32_t s_fault_detail, s_fault_axis;
static volatile uint32_t s_heartbeat;

/* requests from thread context (console, driver monitor) */
static volatile uint8_t s_req_home;
static volatile uint8_t s_req_fault;
static volatile int32_t s_req_fault_axis;
static volatile uint8_t s_req_jog;
static volatile uint8_t s_jog_ax;
static volatile int32_t s_jog_steps;
static volatile uint32_t s_jog_sps;

/* homing */
enum { HP_SETTLE = 0, HP_RUNNING, HP_ABORTING };
static uint8_t s_home_phase;
static uint32_t s_home_start_ms;
static HomeStatus s_abort_status;
static uint8_t s_m3_in_use;
static uint8_t s_feeder_homed;

/* start-homing button */
static struct {
    uint8_t stable;         /* debounced: 1 = pressed */
    uint8_t candidate;
    uint8_t armed;          /* seen released since entering WAIT_HOME */
    uint32_t since_ms;
} s_btn;

/* jog */
static struct {
    uint8_t phase;          /* 0 settle, 1 moving, 2 settle before disabling */
    uint8_t ax;
    int32_t target;
    int32_t start_pos;
    int32_t start_fb;
    uint32_t t_ms;
} s_jog;

/* status */
static uint8_t s_tx[PROTO_MAX_FRAME];
static int32_t s_last_pos[N_AXES];

static void set_state(AppState st)
{
    s_state = st;
    ev_post(EV_STATE, st, 0, 0);
}

static void all_motion_off(void)
{
    feeder_stop();
    for (uint8_t ax = 0; ax < N_AXES; ax++) {
        (void)step_halt(ax);
        step_set_mode(ax, STEP_OFF);
        step_gate(ax, -1, 0, 0);
        motor_ready[ax] = 0;
        mot[ax].vel = 0.0f;
    }
    hw_all_drivers_off();
}

static void enter_fault(uint8_t code, int32_t detail, int32_t axis)
{
    all_motion_off();
    s_fault_code = code;
    s_fault_detail = detail;
    s_fault_axis = axis;
    s_state = ST_FAULT;
    ev_post(EV_FAULT, code, detail, axis);
}

/* ---- start-homing button: must be seen released, then pressed, 20 ms each ---- */
static void home_button_reset(void)
{
    s_btn.stable = 1;       /* assume pressed until a release has been observed */
    s_btn.candidate = 1;
    s_btn.armed = 0;
    s_btn.since_ms = motion_ms();
}

static bool home_button_event(void)
{
    uint8_t raw = (uint8_t)(hw_din(DIN_HOME_BUTTON) == HOME_BUTTON_PRESSED_LEVEL);
    uint32_t now = motion_ms();

    if (raw != s_btn.candidate) {
        s_btn.candidate = raw;
        s_btn.since_ms = now;
        return false;
    }
    if (raw == s_btn.stable || (uint32_t)(now - s_btn.since_ms) < HOME_BUTTON_DEBOUNCE_MS)
        return false;
    s_btn.stable = raw;
    if (!raw) {
        s_btn.armed = 1;
        return false;
    }
    if (!s_btn.armed)
        return false;
    s_btn.armed = 0;
    ev_post(EV_HOME_BUTTON, 0, 0, 0);
    return true;
}

/* ---- homing ---- */
static void homing_begin(void)
{
    static const uint8_t home_axes[] = { AX_M1, AX_M2, AX_M3, AX_M6, AX_M7 };

    for (unsigned i = 0; i < sizeof(home_axes); i++) {
        uint8_t ax = home_axes[i];
        if (!axis_cfg[ax].enabled)
            continue;
        if (!hw_driver_ready(ax)) {
            enter_fault(FAULT_DRIVER_MISSING, 0, ax);
            return;
        }
    }
    for (unsigned i = 0; i < sizeof(home_axes); i++) {
        uint8_t ax = home_axes[i];
        if (!axis_cfg[ax].enabled)
            continue;
        hw_driver_enable(ax, true);
        motor_ready[ax] = 1;
    }
    s_m3_in_use = axis_cfg[AX_M3].enabled;
    s_feeder_homed = 0;
    s_home_phase = HP_SETTLE;
    s_home_start_ms = motion_ms();
    ev_post(EV_HOME_START, 0, 0, 0);
    set_state(ST_HOMING);
}

static void homing_abort(HomeStatus status)
{
    home_m12_stop();
    feeder_stop();
    s_abort_status = status;
    s_home_phase = HP_ABORTING;
}

static void enter_run(const LinkIn *in)
{
    /* Prototype phase 4: M4/M5 are brought up only after homing has succeeded; a driver
     * problem there is reported but does not stop the other axes. */
    for (uint8_t ax = AX_M4; ax <= AX_M5; ax++) {
        if (axis_cfg[ax].enabled && hw_driver_ready(ax)) {
            hw_driver_enable(ax, true);
            motor_ready[ax] = 1;
        }
    }
    manual_begin(in);
    feeder_manual_begin();
    set_state(in->up ? ST_RUN : ST_LINK_HOLD);
}

static void homing_tick(const LinkIn *in)
{
    HomeStatus s12, s3 = HOME_OK, sf;

    switch (s_home_phase) {
    case HP_SETTLE:
        if ((uint32_t)(motion_ms() - s_home_start_ms) < HOME_ENABLE_SETTLE_MS)
            return;
        home_m12_begin();
        if (s_m3_in_use) {
            s3 = m3_home_begin();
            if (s3 != HOME_OK) {
                homing_abort(s3);
                return;
            }
        }
        feeder_home_begin();
        s_home_phase = HP_RUNNING;
        return;

    case HP_RUNNING:
        s12 = home_m12_tick();
        if (s12 != HOME_OK && s12 != HOME_BUSY) {
            homing_abort(s12);
            return;
        }
        if (s_m3_in_use) {
            s3 = m3_home_service();
            if (s3 != HOME_OK) {
                homing_abort(s3);
                return;
            }
        }
        sf = feeder_home_tick();
        if (sf == HOME_OK)
            s_feeder_homed = 1;
        if (s12 == HOME_OK && sf == HOME_OK && (!s_m3_in_use || m3_home_finished()))
            enter_run(in);
        return;

    case HP_ABORTING:
    default:
        /* M3 finishes its backoff first if it is past the switch (prototype m3_home_abort). */
        if (s_m3_in_use && m3_home_abort_pending() && m3_home_service() == HOME_OK)
            return;
        enter_fault(FAULT_HOMING, (int32_t)s_abort_status, -1);
        return;
    }
}

/* ---- bring-up jog (console) ---- */
static void jog_begin(void)
{
    uint8_t ax = s_jog_ax;
    if (ax >= N_AXES || !hw_driver_ready(ax))
        return;
    s_jog.ax = ax;
    s_jog.start_pos = step_pos(ax);
    s_jog.target = s_jog.start_pos + s_jog_steps;
    s_jog.start_fb = (axis_cfg[ax].fb_enc >= 0) ? hw_fb_count((uint8_t)axis_cfg[ax].fb_enc) : 0;
    s_jog.phase = 0;
    s_jog.t_ms = motion_ms();
    hw_driver_enable(ax, true);
    s_state = ST_JOG;
}

static void jog_tick(void)
{
    uint8_t ax = s_jog.ax;
    switch (s_jog.phase) {
    case 0:
        if ((uint32_t)(motion_ms() - s_jog.t_ms) < HOME_ENABLE_SETTLE_MS)
            return;
        axis_goto(ax, s_jog.target, s_jog_sps);
        s_jog.phase = 1;
        return;
    case 1:
        if (step_pos(ax) != s_jog.target)
            return;
        (void)step_halt(ax);
        s_jog.t_ms = motion_ms();
        s_jog.phase = 2;
        return;
    default:
        if ((uint32_t)(motion_ms() - s_jog.t_ms) < 200u)
            return;
        {
            int32_t fb_delta = 0;
            if (axis_cfg[ax].fb_enc >= 0)
                fb_delta = (hw_fb_count((uint8_t)axis_cfg[ax].fb_enc) - s_jog.start_fb) *
                           axis_cfg[ax].fb_esign;
            step_set_mode(ax, STEP_OFF);
            hw_driver_enable(ax, false);
            ev_post(EV_JOG_DONE, ax, s_jog.target - s_jog.start_pos, fb_delta);
        }
        home_button_reset();
        s_state = ST_WAIT_HOME;
        return;
    }
}

/* ---- STATUS reply ---- */
static void send_status(uint8_t ack_seq, const LinkIn *in)
{
    static uint8_t seq;
    ProtoStatus st = {0};
    uint8_t payload[PROTO_STATUS_LEN];

    st.version = PROTO_VERSION;
    st.state = (uint8_t)s_state;
    st.fault_code = s_fault_code;
    st.fault_axis = (uint8_t)(s_fault_axis < 0 ? 0xFF : s_fault_axis);
    for (uint8_t ax = 0; ax < N_AXES; ax++) {
        int32_t p = step_pos(ax);
        if (axis_cfg[ax].enabled && hw_driver_ready(ax)) st.enabled |= (uint16_t)(1u << ax);
        if (p != s_last_pos[ax]) st.moving |= (uint16_t)(1u << ax);
        s_last_pos[ax] = p;
        st.pos[ax] = p;
    }
    if (m12_limit[0].ready) st.homed |= 1u << AX_M1;
    if (m12_limit[1].ready) st.homed |= 1u << AX_M2;
    if (s_m3_in_use && m3_home_finished()) st.homed |= 1u << AX_M3;
    if (s_feeder_homed) st.homed |= (1u << AX_M6) | (1u << AX_M7);
    st.limits = manual_limit_mask();
    st.home_m12 = home_m12_phase();
    st.home_m3 = m3_home_state();
    st.feeder[0] = feeder_home_status(0);
    st.feeder[1] = feeder_home_status(1);
    if (s_state == ST_RUN || s_state == ST_LINK_HOLD) {
        st.out_bits = manual_out_bits();
        st.ui = (uint8_t)(manual_ui_bits() | (feeder_pedal_armed() ? 0x08u : 0u));
    }
    st.led_bits = in->up ? 1u : 0u;
    if (s_state == ST_HOMING)
        st.homing_s = (uint16_t)((motion_ms() - s_home_start_ms) / 1000u);
    st.rx_err = link_rx_errors();
    st.ack_seq = ack_seq;
    st.boot_id_seen = link_boot_id();
    st.uptime_ms = motion_ms();

    proto_pack_status(payload, &st);
    uint16_t n = (uint16_t)proto_encode_frame(s_tx, PROTO_ADDR_SLAVE1, PROTO_TYPE_STATUS,
                                              seq++, payload, PROTO_STATUS_LEN);
    (void)hw_link_tx(s_tx, n);
}

/* ---- public ---- */
void supervisor_init(AppState initial, uint8_t fault_code)
{
    motion_core_init();
    link_init();
    s_fault_code = fault_code;
    s_fault_detail = 0;
    s_fault_axis = -1;
    s_req_home = 0;
    s_req_fault = 0;
    s_req_jog = 0;
    s_m3_in_use = 0;
    s_feeder_homed = 0;
    home_button_reset();
    s_state = initial;
}

/* Everything that decides motion runs here, once per control tick. */
void motion_tick(void)
{
    motion_time_tick();
    s_heartbeat++;

    const LinkIn *in = link_poll();

    if (s_req_fault) {
        uint8_t code = s_req_fault;
        s_req_fault = 0;
        if (s_state != ST_FAULT)
            enter_fault(code, 0, s_req_fault_axis);
    }

    switch (s_state) {
    case ST_WAIT_HOME:
        if (s_req_jog) {
            s_req_jog = 0;
            jog_begin();
            break;
        }
        if (home_button_event() || s_req_home) {
            s_req_home = 0;
            homing_begin();
        }
        break;

    case ST_HOMING:
        homing_tick(in);            /* does not depend on the master link */
        break;

    case ST_RUN:
        if (!in->up) {
            manual_link_lost();
            feeder_link_lost();
            set_state(ST_LINK_HOLD);
        }
        manual_tick(in, CONTROL_DT);
        feeder_manual_tick(in);
        break;

    case ST_LINK_HOLD:
        if (in->up)
            set_state(ST_RUN);      /* the first frame is a resync: no input is carried over */
        manual_tick(in, CONTROL_DT);
        feeder_manual_tick(in);
        break;

    case ST_JOG:
        jog_tick();
        break;

    default:                        /* BOOT, STANDBY, FAULT: nothing moves */
        break;
    }

    /* Requests are only valid in WAIT_HOME; never let one linger into another state. */
    if (s_state != ST_WAIT_HOME) {
        s_req_home = 0;
        s_req_jog = 0;
    }

    uint8_t seq;
    if (link_reply_due(&seq))
        send_status(seq, in);
}

AppState supervisor_state(void)
{
    return s_state;
}

uint8_t supervisor_fault(int32_t *detail, int32_t *axis)
{
    if (detail) *detail = s_fault_detail;
    if (axis) *axis = s_fault_axis;
    return s_fault_code;
}

void supervisor_request_home(void)
{
    s_req_home = 1;
}

void supervisor_request_fault(uint8_t code, int32_t axis)
{
    s_req_fault_axis = axis;
    s_req_fault = code;
}

bool supervisor_request_jog(uint8_t ax, int32_t steps, uint32_t sps)
{
    if (s_state != ST_WAIT_HOME || ax >= N_AXES || !hw_driver_ready(ax) || s_req_jog)
        return false;
    if (steps > JOG_MAX_STEPS || steps < -JOG_MAX_STEPS || sps == 0u || sps > JOG_MAX_SPS)
        return false;
    s_jog_ax = ax;
    s_jog_steps = steps;
    s_jog_sps = sps;
    s_req_jog = 1;
    return true;
}

uint32_t supervisor_heartbeat(void)
{
    return s_heartbeat;
}
