/* Simulated machine for the PC tests.
 *
 * It replaces the board layer (hw_if.h and the step pins) with a model of what is
 * attached to the slave board:
 *   - seven motors that move one step per STEP pulse while their driver is enabled;
 *   - M1/M2 with mechanical hard stops (a motor pushed against a stop loses the step)
 *     and a feedback encoder on the motor shaft (8192 counts per 3200 steps);
 *   - M3 with an endstop switch at one end;
 *   - the feeder rails with trolley tabs passing an optical sensor every 1600 steps;
 *   - the start-homing button;
 *   - a master that sends INPUT frames every 2 ms and receives the STATUS replies.
 * The firmware sources under test are compiled unchanged.
 */
#ifndef SIM_H
#define SIM_H

#include <stdbool.h>
#include <stdint.h>
#include "motion.h"

#define SIM_EVENTS 4096

typedef struct { uint8_t code; int32_t a, b, c; uint32_t ms; } SimEvent;

typedef struct {
    /* ---- machine description (set before sim_reset or between runs) ---- */
    int32_t stop_lo[2], stop_hi[2];     /* M1/M2 hard stops, in steps */
    int enc_dead[2];                    /* feedback encoder gives no counts */
    int enc_reversed[2];                /* feedback encoder counts the wrong way */
    int32_t m3_switch_at;               /* M3 endstop is pressed while mech <= this */
    int m3_switch_stuck;                /* 1: reads pressed forever, -1: never pressed */
    int feeder_sensor_dead[2];          /* sensor unplugged: always reads clear */
    int feeder_start_blocked[2];        /* rail starts with a tab in the sensor */
    int driver_ready[N_AXES];

    /* ---- machine state ---- */
    int32_t mech[N_AXES];               /* real motor position, steps */
    uint32_t lost_steps[N_AXES];        /* steps taken against a hard stop */
    uint32_t pulses[N_AXES];
    int enabled[N_AXES];
    int dir_level[N_AXES];
    uint32_t dir_changed_at[N_AXES];
    uint32_t last_pulse_at[N_AXES];
    uint32_t min_pulse_gap[N_AXES];     /* shortest interval between two pulses, step ticks */
    uint32_t pulses_while_disabled;
    uint32_t dir_setup_violations;
    uint32_t step_tick_no;
    int home_button;                    /* 1 = pressed */

    /* ---- master ---- */
    int master_on;
    int master_corrupt;                 /* flip a bit in every frame */
    int32_t m_enc[PROTO_N_ENC];
    uint16_t m_enc_valid;
    uint16_t m_buttons;
    uint16_t m_adc[PROTO_N_ADC];
    uint8_t m_boot_id;
    int m_first_frames;                 /* frames still to be sent with the FIRST flag */
    ProtoStatus status;                 /* last STATUS received from the slave */
    uint32_t status_count;

    /* ---- log ---- */
    SimEvent ev[SIM_EVENTS];
    uint32_t ev_n;
    int verbose;
} Sim;

extern Sim sim;

void sim_defaults(void);                    /* a healthy machine, everything connected */
void sim_start(AppState initial, uint8_t fault);    /* firmware "power-on" on this machine */
void sim_run_ms(uint32_t ms);
bool sim_run_until(AppState st, uint32_t timeout_ms);
uint32_t sim_count(uint8_t code);           /* how many events of this code so far */
const SimEvent *sim_last(uint8_t code);
void sim_press_home(void);                  /* release, press, release with proper timing */
void sim_knob(int enc_slot, int32_t counts, uint32_t over_ms);  /* turn a master encoder */
int32_t sim_fb_position(int i);             /* home_position(i) */

#endif /* SIM_H */
