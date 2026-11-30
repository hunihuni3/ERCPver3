/* Step-interrupt pin layer for the PC tests: pulses go to the simulated machine. */
#ifndef STEP_PORT_HOST_H
#define STEP_PORT_HOST_H

#include <stdint.h>
#include "axis_config.h"

void sim_step_pulse(uint8_t ax);
void sim_dir(uint8_t ax, int level);
int hw_din(uint8_t din);

typedef uint32_t StepPortMask;

static inline void step_port_mask_clear(StepPortMask *m) { *m = 0u; }
static inline void step_port_mask_add(StepPortMask *m, uint8_t ax)
{
    *m |= 1u << ax;
    sim_step_pulse(ax);
}
static inline void step_port_pulse(const StepPortMask *m) { (void)m; }
static inline void step_port_dir(uint8_t ax, int level) { sim_dir(ax, level); }
static inline int step_port_din(uint8_t din) { return hw_din(din); }

#define STEP_ATOMIC_BEGIN() do { } while (0)
#define STEP_ATOMIC_END()   do { } while (0)

#endif /* STEP_PORT_HOST_H */
