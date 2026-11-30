/* Motion logic of the slave: shared state and the entry points of each module.
 * Ported from the prototype (legacy/Core/Src/main.c); function names are kept where the
 * function still exists, so the prototype's guides remain usable. */
#ifndef MOTION_H
#define MOTION_H

#include <stdbool.h>
#include <stdint.h>
#include "app_config.h"
#include "axis_config.h"
#include "proto.h"

/* ---- prototype "Motor" (pins moved to the board table, emit_accum to the step engine) ---- */
typedef struct {
    int32_t manual_scale_num;
    int32_t manual_scale_den;
    int32_t dir_sign;
    int64_t accum_num;
    int32_t target_pos, current_pos;
    float vel;
} Motor;

extern Motor mot[N_AXES];
extern uint8_t motor_ready[N_AXES];     /* driver verified AND enabled for motion */

typedef enum {
    HOME_OK = 0,
    HOME_NO_HARDSTOP,
    HOME_ENCODER_FAULT,
    HOME_SPAN_FAULT,
    HOME_RETURN_FAULT,
    HOME_DRIVER_FAULT,
    HOME_SWITCH_NOT_RELEASED,
    HOME_BUSY = 100                     /* still running (new: the routines no longer block) */
} HomeStatus;
const char *home_status_name(HomeStatus status);

typedef enum { SEL_M4 = 0, SEL_M5, SEL_M4_M5_COUPLED } Enc4Sel;
typedef enum { MODE_PRECISION = 2, MODE_FAST = 3 } Mode;

typedef struct {
    int32_t hard_min_count, hard_max_count;
    int32_t min_count, max_count;
    int32_t position;
    uint8_t ready, min_active, max_active;
} ManualLimit;
extern ManualLimit m12_limit[2];

/* ---- application state (also sent in STATUS) ---- */
typedef enum {
    ST_BOOT = 0,
    ST_STANDBY,        /* started by a software reset (just programmed): nothing moves */
    ST_WAIT_HOME,      /* drivers configured, motors off, waiting for the homing button */
    ST_HOMING,
    ST_RUN,            /* manual control from the master's inputs */
    ST_LINK_HOLD,      /* RUN, but the master link is down: motion stopped, position held */
    ST_FAULT,          /* all drivers off until reset button or power cycle */
    ST_JOG             /* console bring-up move */
} AppState;

enum {
    FAULT_NONE = 0,
    FAULT_HOMING,          /* detail = HomeStatus */
    FAULT_DRIVER_RESET,    /* a driver reported a reset while running */
    FAULT_DRIVER_MISSING,  /* an enabled axis has no working driver */
    FAULT_CLOCK,           /* crystal / PLL did not start */
    FAULT_WATCHDOG_RESET   /* the previous run ended in a watchdog or fault reset */
};

/* ---- event codes for ev_post() ---- */
enum {
    EV_STATE = 1, EV_FAULT, EV_LINK_UP, EV_LINK_DOWN, EV_IMPLAUSIBLE,
    EV_HOME_START, EV_M12_FIRST, EV_M12_SECOND, EV_M12_HOME, EV_M12_LIMIT,
    EV_M3_ENDSTOP, EV_M3_BACKOFF_START, EV_M3_RELEASED, EV_M3_BACKOFF_DONE,
    EV_M3_BACKOFF_STALL, EV_M3_NO_ENDSTOP, EV_M3_MIN_ENDSTOP, EV_M3_POS, EV_M3_HOME_OK,
    EV_FEED_HOME_START, EV_FEED_PASS, EV_FEED_EXTRA_START, EV_FEED_EXTRA_DONE,
    EV_FEED_HOME_DONE, EV_PEDAL, EV_CONTROL_START, EV_ENC4_MODE, EV_GAIN, EV_JOG_DONE,
    EV_HOME_BUTTON
};

/* ---- link input as seen by the control code in one tick ---- */
typedef struct {
    bool up;                        /* link established */
    bool fresh;                     /* a valid INPUT frame arrived in this tick */
    bool resynced;                  /* this frame restarted the encoder references */
    int32_t delta[PROTO_N_ENC];     /* counts since the previous frame (0 unless fresh) */
    uint16_t buttons;               /* pressed bits of the latest frame, 0 while down */
    uint16_t adc[PROTO_N_ADC];
} LinkIn;

/* ---- motion_core.c ---- */
void motion_core_init(void);
uint32_t motion_ms(void);                       /* milliseconds since motion start */
void motion_time_tick(void);                    /* advance the time base, once per control tick */
int32_t sps_to_inc(float sps);
void motor_sync(uint8_t ax);                    /* current_pos <- step engine */
void control_tick(uint8_t ax, float dt, float max_speed_sps, float accel_sps2);
void coupled_velocity_tick(uint8_t ax, float command_vel, float dt, float accel_sps2);
void manual_target_update(Motor *m, int32_t input, int32_t gain_pct);
void stop_motor_motion(uint8_t ax);
void reset_motor_motion_state(uint8_t ax);
void axis_run(uint8_t ax, int32_t sps);         /* constant signed rate, velocity mode */
void axis_goto(uint8_t ax, int32_t target, uint32_t sps);   /* constant rate to a target */
int32_t axis_steps_since(uint8_t ax, int32_t *last_pos);    /* |new steps|, updates last_pos */
void brake_to_stop(uint8_t ax, float accel_sps2);           /* cut the queue to the braking distance */

/* ---- home_m12.c ---- */
void home_m12_begin(void);
HomeStatus home_m12_tick(void);
void home_m12_stop(void);
uint8_t home_m12_phase(void);
int32_t home_position(uint8_t i);               /* feedback position of M1 (0) / M2 (1), home = 0 */

/* ---- home_m3.c ---- */
bool m3_endstop_active(void);
HomeStatus m3_home_begin(void);
HomeStatus m3_home_service(void);
bool m3_home_finished(void);
bool m3_home_abort_pending(void);               /* true while the safe backoff must still run */
uint8_t m3_home_state(void);

/* ---- feeder.c ---- */
void feeder_home_begin(void);
HomeStatus feeder_home_tick(void);
uint8_t feeder_home_status(uint8_t i);          /* passes | finishing << 4 | done << 5 */
void feeder_manual_begin(void);
void feeder_manual_tick(const LinkIn *in);
void feeder_link_lost(void);
void feeder_stop(void);
bool feeder_pedal_armed(void);

/* ---- manual.c ---- */
void manual_begin(const LinkIn *in);
void manual_tick(const LinkIn *in, float dt);
void manual_link_lost(void);
uint16_t manual_out_bits(void);
uint8_t manual_ui_bits(void);
uint16_t manual_limit_mask(void);

/* ---- linkmon.c ---- */
void link_init(void);
const LinkIn *link_poll(void);                  /* call once per control tick */
bool link_reply_due(uint8_t *seq_out);          /* true once per received INPUT frame */
uint16_t link_rx_errors(void);
uint8_t link_boot_id(void);

/* ---- supervisor.c ---- */
void supervisor_init(AppState initial, uint8_t fault_code);
void motion_tick(void);                         /* the whole motion logic, at CONTROL_TICK_HZ */
AppState supervisor_state(void);
uint8_t supervisor_fault(int32_t *detail, int32_t *axis);
void supervisor_request_home(void);             /* console "home": same as the button */
void supervisor_request_fault(uint8_t code, int32_t axis);
bool supervisor_request_jog(uint8_t ax, int32_t steps, uint32_t sps);
uint32_t supervisor_heartbeat(void);

#endif /* MOTION_H */
