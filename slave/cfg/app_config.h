/* Tuning values for the slave firmware.
 *
 * Everything in the first part of this file is copied from the prototype firmware
 * (legacy/Core/Src/main.c) with the SAME names and the SAME values, so the prototype's
 * tuning guides still apply. Only what the new boards force has changed, and each such
 * place says so. Values added for the new two-board system are in the last section.
 *
 * Units in names: _SPS microsteps per second, _SPS2 microsteps per second squared,
 * _STEPS step pulses, _COUNTS/_CNT encoder or ADC counts, _MS milliseconds, _MA milliamps.
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* ===== Motor and input-encoder hardware conversion ======================= */
#define MICROSTEP                              16u
#define MOTOR_FULL_STEPS_PER_REV             200L
#define INPUT_ENCODER_PULSES_PER_REV        2048L
#define INPUT_ENCODER_QUADRATURE_FACTOR        4L

#define MOTOR_MICROSTEPS_PER_REV     (MOTOR_FULL_STEPS_PER_REV * MICROSTEP)
#define INPUT_ENCODER_COUNTS_PER_REV (INPUT_ENCODER_PULSES_PER_REV * INPUT_ENCODER_QUADRATURE_FACTOR)
#define INPUT_COUNT_TO_MICROSTEP_NUM MOTOR_MICROSTEPS_PER_REV
#define INPUT_COUNT_TO_MICROSTEP_DEN INPUT_ENCODER_COUNTS_PER_REV

/* ===== Driver initialization and user interface ========================== */
#define TMC_INIT_RETRIES                            3u
#define TMC_INIT_RETRY_DELAY_MS                   100u
#define BUTTON_DEBOUNCE_MS                         200u
#define UART_BAUD_RATE                          115200u

#define M1_RUN_CURRENT_MA                          700u
#define M2_RUN_CURRENT_MA                          700u
#define M3_RUN_CURRENT_MA                          700u
#define M4_RUN_CURRENT_MA                          700u
#define M5_RUN_CURRENT_MA                          700u
/* The feeder ran on the prototype's M2/M3 outputs at 700 mA. */
#define M6_RUN_CURRENT_MA                          700u
#define M7_RUN_CURRENT_MA                          700u

/* Sense resistor of the driver modules (prototype tmc2209_uart.c value). MKS TMC2209
 * V2.0 modules often carry 0.10 ohm: with 0.10 the real current is about 9 % higher
 * than requested. Check the marking on the module (R110 = 0.11, R100 = 0.10). */
#define TMC2209_RSENSE_OHMS                       0.11f
#define TMC2209_VFS_VOLTS                        0.325f

/* ===== Feeder drive (prototype "M2/M3 feeder", now M6 = left rail, M7 = right rail) ===== */
#define M2_FEEDER_DIRECTION                         (1)
#define M3_FEEDER_DIRECTION                         (-M2_FEEDER_DIRECTION)
/* Omron EE-SX954-W, white OUT2 wire: the pin reads LOW while the beam is blocked. */
#define M23_SENSOR_BLOCKED_LEVEL                      0
#define M23_HOME_PASS_COUNT                          5u
#define M23_HOME_SENSOR_FILTER_MS                    2u
#define M23_HOME_RATE_SPS                         1200u
#define M2_HOME_EXTRA_STEPS                       3200u
#define M3_HOME_EXTRA_STEPS                       3200u
#define M23_MANUAL_MAX_RATE_SPS                   1700u
#define M23_MANUAL_START_RATE_SPS                  200u
#define M23_MANUAL_ACCEL_SPS2                     3000u

/* ===== Feeder foot pedal (HERGA 6226-0003), read by the master board ===== */
#define FOOT_PEDAL_ENABLE                            1u
#define FOOT_DEBOUNCE_MS                            20u
#define FOOT_FORWARD_FEEDER_SIGN                     (1)
#define FOOT_RELEASE_STOP_IMMEDIATE                  1u

/* ===== Manual-control values shared by all axes ========================== */
#define MANUAL_FIXED_GAIN_PCT                       100
#define MANUAL_STOP_SPEED_EPSILON_SPS              0.5f

/* ===== M1/M2 manual control ============================================== */
#define M1_MANUAL_SCALE_NUM                          95L
#define M1_MANUAL_SCALE_DEN                          26L
#define M2_MANUAL_SCALE_NUM                         171L
#define M2_MANUAL_SCALE_DEN                         181L
#define M12_MANUAL_MAX_SPEED_SPS                51200.0f
#define M12_MANUAL_ACCEL_SPS2                  160000.0f

#define M1_LIMIT_MARGIN_COUNTS                      200
#define M2_LIMIT_MARGIN_COUNTS                      200
#define M12_LIMIT_RELEASE_COUNTS                     50

/* ===== M3 manual control ================================================= */
#define M3_MANUAL_SCALE_NUM                       25961L
#define M3_MANUAL_SCALE_DEN                        1150L
#define M3_MANUAL_MAX_SPEED_SPS                120000.0f
#define M3_MANUAL_ACCEL_SPS2                    80000.0f
#define M3_POSITION_REPORT_PERIOD_MS                1000u

/* ===== M3 homing ========================================================= */
/* Prototype: endstop on PB14, HIGH = active. New board: connector SW4 (BUTTON1, PB0)
 * switches to ground, so pressed = LOW. The contact type is not confirmed on the real
 * switch yet; M3 stays disabled in axis_config.c until it is. */
#define M3_ENDSTOP_ACTIVE_LEVEL                       0
#define M3_HOME_SEEK_DIRECTION                       (-1)
#define M3_HOME_SEEK_MAX_STEPS                    128000u
#define M3_HOME_SEEK_RATE_SPS                        6000u
#define M3_HOME_BACKOFF_STEPS                       22000u
#define M3_HOME_BACKOFF_START_RATE_SPS                300u
#define M3_HOME_BACKOFF_RATE_SPS                     6000u
#define M3_HOME_BACKOFF_RAMP_STEPS                   1500u
#define M3_HOME_RELEASE_MAX_STEPS                    3000u
#define M3_HOME_RELEASE_CONFIRM_STEPS                   8u
#define M3_HOME_SETTLE_MS                             100u
#define M3_MANUAL_LIMIT_RELEASE_STEPS                   50L

/* ===== M4/M5 manual and coupled control ================================== */
#define M45_MANUAL_MAX_SPEED_SPS                51200.0f
#define M45_MANUAL_ACCEL_SPS2                  160000.0f
#define COUPLED_M4_BASE_SPEED_SPS                 800.0f
#define COUPLED_M4_RETRACT_SIGN                     1.0f
#define COUPLED_M5_RETRACT_SIGN                    -1.0f

#define POT_ADC_MAX_COUNTS                         4095u
#define POT_ADC_CENTER_COUNTS                      2048u
#define POT_ADC_DEADBAND_COUNTS                     128u
#define POT_SAMPLE_PERIOD_MS                         10u
#define POT_FILTER_SHIFT                              3u
#define POT_RATIO_SCALE                            1000L
#define POT_RATIO_MIN_X1000                         200L
#define POT_RATIO_CENTER_X1000                     1000L
#define POT_RATIO_MAX_X1000                        1500L
#define POT_ADC_REVERSED                               0u

/* ===== Encoder homing for M1/M2 ========================================== */
#define HOME_M1_TOUCH_CURRENT_MA     700u
#define HOME_M2_TOUCH_CURRENT_MA     700u
#define HOME_APPROACH_V              800u
#define HOME_RETURN_V                800u
#define HOME_WIN                      16u
#define HOME_ARM_WINDOWS               3u
#define HOME_RNUM                     25
#define HOME_RDEN                     64
#define HOME_TRIP_LAG                 80
#define HOME_CONFIRM_WINDOWS           2u
#define HOME_SECOND_ARM_COUNTS      6000
#define HOME_M1_LIMIT_STEPS        12000u
#define HOME_M2_LIMIT_STEPS        12288u
#define HOME_M1_SEAT_STEPS            32u
#define HOME_M2_SEAT_STEPS             0u
#define HOME_START_EPS_CNT              4
#define HOME_RETURN_TOL_CNT             2
#define HOME_RETURN_MARGIN             64u
#define HOME_MIN_SPAN_CNT           12000
#define HOME_MAX_SPAN_CNT           30000
#define HOME_M1_SPAN_DEG10           2539u
#define HOME_M1_RETURN2_DEG10        1390u
#define HOME_M2_SPAN_DEG10           2452u
#define HOME_M2_RETURN2_DEG10        1383u
/* Prototype HomeAxis table: logical direction of the first hard-stop search. */
#define HOME_M1_FIRST_DIR             (-1)
#define HOME_M2_FIRST_DIR             (-1)

/* ============================================================================
 * New for the two-board system (not in the prototype)
 * ========================================================================== */

/* Step interrupt rate. One step at most per tick, so it must exceed the fastest
 * commanded rate (M3: 120000 SPS). */
#define STEP_TICK_HZ                             150000u
/* Motion logic rate: ramp, homing decisions, limits, link handling. The prototype's
 * "dt" was the measured main-loop time; here it is this fixed period. */
#define CONTROL_TICK_HZ                           10000u
#define CONTROL_DT                              (1.0f / (float)CONTROL_TICK_HZ)
/* DIR must be stable before STEP. The prototype waited 10 us; 2 ticks = 13.3 us. */
#define STEP_DIR_SETUP_TICKS                           2u

/* Added on request (2026-12-01): during the SECOND hard-stop search, if the feedback
 * encoder has not moved after HOME_ARM_WINDOWS windows (48 steps), stop at once with an
 * encoder fault instead of pushing 12000 steps against the stop. 0 = prototype behaviour. */
#define HOME_DEAD_ENCODER_GUARD                        1

/* Homing starts only when the button on slave connector SW5 is pressed (or the console
 * command "home" is given). The button must first be seen released, then pressed, each
 * for this long. */
#define HOME_BUTTON_DEBOUNCE_MS                       20u
/* Pause between enabling the drivers and the first homing step. */
#define HOME_ENABLE_SETTLE_MS                        100u

/* Link supervision. */
#define LINK_UP_FRAMES                                 5u   /* valid frames in a row before control starts */
#define LINK_TIMEOUT_MS                              100u   /* silence after which manual motion stops */
/* A jump larger than this in one frame cannot come from a hand: it is discarded
 * (unplugged controller with floating inputs, or a restarted master). */
#define LINK_ENC_MAX_DELTA_COUNTS                   4096

/* Runtime driver supervision: read GSTAT of one enabled driver every period and stop
 * everything when a driver reports that it was reset (it would then run on its
 * power-on defaults). Uses the interrupt-clocked UART engine, which is new code:
 * set to 0 to switch it off without affecting motor operation. */
#define TMC_RUNTIME_MONITOR                            1
#define TMC_MONITOR_PERIOD_MS                        250u

/* Bring-up aid: when not 0, every driver is configured with this current instead of
 * its run current (use e.g. 300 for the very first movements). */
#define BRINGUP_CURRENT_MA                             0u
/* Limits of the console "jog" command. */
#define JOG_MAX_STEPS                              20000
#define JOG_MAX_SPS                                 4000

/* Watchdog period. The main loop feeds it only while both timer interrupts are alive. */
#define WATCHDOG_TIMEOUT_MS                          250u

/* ---- compile-time checks ---- */
#if (HOME_M1_TOUCH_CURRENT_MA != M1_RUN_CURRENT_MA || HOME_M2_TOUCH_CURRENT_MA != M2_RUN_CURRENT_MA) \
    && !TMC_RUNTIME_MONITOR
#error "A homing touch current different from the run current needs the runtime UART engine (TMC_RUNTIME_MONITOR 1)."
#endif

#endif /* APP_CONFIG_H */
