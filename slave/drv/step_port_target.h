/* Pin access for the step interrupt on the real board.
 *
 * Deliberately free of HAL/CMSIS headers and of floating point: this header is used by
 * the files that are compiled with -mgeneral-regs-only. The register addresses and bit
 * masks come from tables that hw_target.c fills in from the board pin table at start-up,
 * so the pin assignment still has a single source (board_pins.def).
 */
#ifndef STEP_PORT_TARGET_H
#define STEP_PORT_TARGET_H

#include <stdint.h>
#include "axis_config.h"

typedef struct {
    volatile uint32_t *bsrr;    /* GPIOx->BSRR */
    uint32_t set;               /* value that drives the pin high */
    uint32_t clr;               /* value that drives the pin low */
} FastOut;

typedef struct {
    const volatile uint32_t *idr;   /* GPIOx->IDR */
    uint32_t mask;
} FastIn;

extern FastOut fast_step[N_AXES];
extern FastOut fast_dir[N_AXES];
extern FastIn fast_din[DIN_COUNT];

void tmc_phy_tick(void);        /* runtime driver-UART bit engine, clocked by the step tick */

typedef uint32_t StepPortMask;  /* bit n = axis n has its STEP pin high in this tick */

static inline void step_port_mask_clear(StepPortMask *m)
{
    *m = 0u;
}

/* Rising edge = one step. */
static inline void step_port_mask_add(StepPortMask *m, uint8_t ax)
{
    *fast_step[ax].bsrr = fast_step[ax].set;
    *m |= 1u << ax;
}

/* Ends the pulses started in this tick. The TMC2209 needs at least 100 ns of STEP high
 * time (18 CPU cycles at 180 MHz): the UART engine call plus the padding below give
 * more than that even for the pin that was raised last. */
static inline void step_port_pulse(const StepPortMask *m)
{
    uint32_t v = *m;
    tmc_phy_tick();
    if (v == 0u)
        return;
    __asm volatile ("nop\n nop\n nop\n nop\n nop\n nop\n nop\n nop\n"
                    "nop\n nop\n nop\n nop\n nop\n nop\n nop\n nop\n");
    for (uint8_t ax = 0; ax < N_AXES; ax++)
        if (v & (1u << ax))
            *fast_step[ax].bsrr = fast_step[ax].clr;
}

static inline void step_port_dir(uint8_t ax, int level)
{
    *fast_dir[ax].bsrr = level ? fast_dir[ax].set : fast_dir[ax].clr;
}

static inline int step_port_din(uint8_t din)
{
    return (*fast_din[din].idr & fast_din[din].mask) != 0u;
}

/* Short critical sections against the step interrupt (a few instructions each). */
static inline uint32_t step_irq_save(void)
{
    uint32_t primask;
    __asm volatile ("mrs %0, primask\n cpsid i" : "=r"(primask) : : "memory");
    return primask;
}
static inline void step_irq_restore(uint32_t primask)
{
    __asm volatile ("msr primask, %0" : : "r"(primask) : "memory");
}
#define STEP_ATOMIC_BEGIN() uint32_t step_primask_ = step_irq_save()
#define STEP_ATOMIC_END()   step_irq_restore(step_primask_)

#endif /* STEP_PORT_TARGET_H */
