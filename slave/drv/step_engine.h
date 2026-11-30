/* Step pulse generator: one fixed-rate interrupt for all axes.
 *
 * The prototype produced step pulses with busy-wait loops in the main loop. Here a
 * timer interrupt at STEP_TICK_HZ runs one signed phase accumulator per axis:
 * every tick  acc += inc ; when acc crosses +-STEP_ONE one step is emitted.
 * inc is the commanded rate (steps per tick in Q30), written by the motion logic.
 *
 * In position mode an axis never steps while pos == target, so it cannot run past
 * the target whatever the rate is. That is the same rule as the "n" clamp in the
 * prototype's control_tick().
 *
 * Integer-only code: no float, no library calls. Plain C; the PC tests build this
 * file too (HOST_TEST selects a fake port layer).
 */
#ifndef STEP_ENGINE_H
#define STEP_ENGINE_H

#include <stdbool.h>
#include <stdint.h>
#include "axis_config.h"

#define STEP_ONE (1 << 30)

enum { STEP_OFF = 0, STEP_POS = 1, STEP_VEL = 2 };

void step_init(void);                         /* all axes off, DIR pins at "reverse" */
void step_tick(void);                         /* interrupt body, call at STEP_TICK_HZ */

int32_t step_pos(uint8_t ax);                 /* emitted steps, signed */
void step_set_pos(uint8_t ax, int32_t pos);   /* redefine the position; also sets target */
void step_set_mode(uint8_t ax, uint8_t mode);
void step_set_target(uint8_t ax, int32_t target);
void step_set_inc(uint8_t ax, int32_t inc_q30);
/* Stop at once: rate 0 and target = position, atomically. Returns the final position. */
int32_t step_halt(uint8_t ax);
/* target = current position, atomically, without changing the rate. Returns the position. */
int32_t step_target_here(uint8_t ax);

/* Make "follower" emit a step in every tick in which "leader" does, with the same or
 * the opposite DIR. Both axes then always have identical step counts (the feeder's two
 * rails). leader = -1 removes the link. The follower index must be above the leader's. */
void step_link(uint8_t follower, int8_t leader, bool opposite);

/* Block steps in one direction while a digital input is at its active level
 * (limit switch). din = -1 removes the gate. dir: +1 blocks forward, -1 blocks reverse. */
void step_gate(uint8_t ax, int8_t din, uint8_t active_level, int8_t dir);
bool step_gate_tripped(uint8_t ax);           /* true once after a step was blocked */

uint32_t step_ticks(void);                    /* free-running tick counter */

#endif /* STEP_ENGINE_H */
