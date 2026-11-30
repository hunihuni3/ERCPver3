/* Core exception handlers. Every fault first forces the board outputs to their safe
 * state with plain register writes, then waits. If the watchdog is running it resets
 * the MCU; the firmware then sees a watchdog reset and refuses to move until a human
 * presses the reset button or cycles the power. */
#include "bsp.h"

static void fault_stop(void)
{
    __disable_irq();
    board_safe_state();
    for (;;) { }
}

void NMI_Handler(void)
{
    /* Clock security system: the crystal stopped. */
    if (RCC->CIR & RCC_CIR_CSSF)
        RCC->CIR |= RCC_CIR_CSSC;
    fault_stop();
}

void HardFault_Handler(void)  { fault_stop(); }
void MemManage_Handler(void)  { fault_stop(); }
void BusFault_Handler(void)   { fault_stop(); }
void UsageFault_Handler(void) { fault_stop(); }

void SVC_Handler(void)      { }
void DebugMon_Handler(void) { }
void PendSV_Handler(void)   { }

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void Error_Handler(void)
{
    fault_stop();
}
