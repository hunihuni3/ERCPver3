/* The 150 kHz step interrupt (TIM6). Integer code only; built with -mgeneral-regs-only
 * so the compiler cannot touch the FPU here. No HAL headers on purpose. */
#include <stdint.h>
#include "step_engine.h"
#include "step_port_target.h"

FastOut fast_step[N_AXES];
FastOut fast_dir[N_AXES];
FastIn fast_din[DIN_COUNT];

volatile uint32_t step_isr_max_cycles;  /* longest execution time seen, CPU cycles */
volatile uint32_t step_isr_overruns;    /* ticks that were still running when the next one fell due */

#define TIM6_SR     (*(volatile uint32_t *)0x40001010u)     /* TIM6 status register */
#define DWT_CYCCNT  (*(volatile uint32_t *)0xE0001004u)     /* CPU cycle counter */

void TIM6_DAC_IRQHandler(void);
void TIM6_DAC_IRQHandler(void)
{
    uint32_t t0 = DWT_CYCCNT;
    TIM6_SR = 0u;

    step_tick();

    uint32_t dt = DWT_CYCCNT - t0;
    if (dt > step_isr_max_cycles)
        step_isr_max_cycles = dt;
    if (TIM6_SR & 1u)
        step_isr_overruns++;
}
