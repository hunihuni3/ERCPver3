/* Per-axis configuration table. Plain C, no hardware access (also built by the PC tests). */
#ifndef AXIS_CONFIG_H
#define AXIS_CONFIG_H

#include <stdint.h>

/* Team-wide motor names (handover document, section 4.2). */
enum {
    AX_M1 = 0,   /* knob 1 (small knob, left/right)   - module A */
    AX_M2,       /* knob 2 (large knob, up/down)      - module A */
    AX_M3,       /* elevator                          - module A */
    AX_M4,       /* catheter                          - module B */
    AX_M5,       /* guidewire                         - module B */
    AX_M6,       /* feeder left rail                  - module C */
    AX_M7,       /* feeder right rail                 - module C */
    N_AXES
};

/* Master encoder slots as sent in the INPUT frame (index = ENC number - 1). */
enum { IN_ENC6 = 5, IN_ENC7 = 6, IN_ENC8 = 7, IN_ENC9 = 8 };
/* Slave feedback encoder ports (index = ENC number - 1): J22, J23, J24, J25. */
enum { FB_ENC1 = 0, FB_ENC2 = 1, FB_ENC3 = 2, FB_ENC4 = 3, N_FB_ENC = 4 };

typedef struct {
    /* 0: the driver is never enabled; the axis takes no part in homing or control.
     * Every axis ships disabled. Enable one at a time after checking it on the bench
     * (docs/BRINGUP.md). */
    uint8_t enabled;
    /* 1: invert the DIR pin level relative to the prototype wiring (set during bring-up
     * if the motor turns the wrong way; swapping one coil pair does the same). */
    uint8_t dir_invert;
    /* Prototype Motor.dir_sign: sign between operator input and step direction. */
    int8_t dir_sign;
    /* Master encoder slot that drives this axis, -1 = none. */
    int8_t in_enc;
    /* +1 or -1: turns the master encoder's counting direction around. */
    int8_t in_sign;
    /* Slave feedback encoder port, -1 = none. */
    int8_t fb_enc;
    /* Prototype HomeAxis.esign: counting direction of the feedback encoder. */
    int8_t fb_esign;
    uint16_t run_ma;
    int32_t scale_num, scale_den;   /* prototype manual_scale_num / manual_scale_den */
} AxisCfg;

extern const AxisCfg axis_cfg[N_AXES];

/* Master inputs (INPUT frame). Button and LED numbers are those printed on the master
 * board manual: BUTTON1 = connector SW2 ... ; bit index = number - 1. */
#define IN_BTN_ENC4_MODE     0   /* BUTTON1 (SW2): M4 -> M5 -> M4+M5 coupled (prototype PA4) */
#define IN_BTN_GAIN          1   /* BUTTON2 (SW3): gain 100 % / 300 % (prototype PA5) */
#define IN_BTN_PEDAL_LEFT    2   /* BUTTON3 (SW4): left pedal = feeder reverse */
#define IN_BTN_PEDAL_RIGHT   3   /* BUTTON4 (SW5): right pedal = feeder forward */
#define IN_ADC_RATIO_POT     0   /* ADC1 (J5): M4/M5 coupled-mode speed ratio */
#define OUT_BIT_ENC4_LED     0   /* OUT1: prototype PA6 mode LED */
#define OUT_BIT_GAIN_LED     1   /* OUT2: prototype PB12 gain LED */

/* Digital inputs of the slave board as the motion logic sees them (raw pin levels). */
enum {
    DIN_OPTO1 = 0,   /* J18 */
    DIN_OPTO2,       /* J19 */
    DIN_OPTO3,       /* J20 */
    DIN_OPTO4,       /* J21 */
    DIN_BUTTON1,     /* connector SW4 */
    DIN_BUTTON2,     /* connector SW5 */
    DIN_BUTTON3,     /* connector SW6 */
    DIN_BUTTON4,     /* connector SW7 */
    DIN_BUTTON5,     /* connector SW2 */
    DIN_BUTTON6,     /* connector SW3 */
    DIN_COUNT
};
#define DIN_FEEDER_SENSOR_M6  DIN_OPTO1     /* feeder left rail  (prototype PB10 -> "M2") */
#define DIN_FEEDER_SENSOR_M7  DIN_OPTO2     /* feeder right rail (prototype PB13 -> "M3") */
#define DIN_M3_ENDSTOP        DIN_BUTTON1   /* elevator endstop switch on SW4 */
#define DIN_HOME_BUTTON       DIN_BUTTON2   /* start-homing button on SW5, pressed = low */
#define HOME_BUTTON_PRESSED_LEVEL 0

/* Master encoder slot for feeding with an encoder (prototype ENC4 in feeder mode).
 * -1: none; the feeder is moved with the foot pedals only. */
#define FEEDER_IN_ENC        (-1)

#endif /* AXIS_CONFIG_H */
