#include "bsp.h"

ResetCause reset_cause_read(void)
{
    uint32_t csr = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;   /* clear the flags so the next reset is reported correctly */

    /* Several flags are set together (every reset also sets the pin flag), so the
     * order of these tests matters: the most specific cause first. */
    if (csr & (RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF)) return RST_WATCHDOG;
    if (csr & RCC_CSR_SFTRSTF) return RST_SOFT;
    if (csr & RCC_CSR_LPWRRSTF) return RST_LOWPOWER;
    if (csr & (RCC_CSR_PORRSTF | RCC_CSR_BORRSTF)) return RST_POWER;
    return RST_PIN;
}

const char *reset_cause_name(ResetCause c)
{
    switch (c) {
    case RST_POWER:    return "power-on";
    case RST_PIN:      return "reset button";
    case RST_SOFT:     return "software reset (after programming)";
    case RST_WATCHDOG: return "watchdog";
    case RST_LOWPOWER: return "low-power reset";
    default:           return "unknown";
    }
}

/* Independent watchdog, driven by registers (the HAL IWDG module is not in Drivers/).
 * LSI is about 32 kHz; prescaler /16 gives 0.5 ms per count, 12-bit reload. */
void wdg_start(uint32_t timeout_ms)
{
    uint32_t reload = timeout_ms * 2u;
    if (reload < 2u) reload = 2u;
    if (reload > 0x1000u) reload = 0x1000u;

    IWDG->KR = 0xCCCCu;                 /* start (also starts the LSI oscillator) */
    IWDG->KR = 0x5555u;                 /* unlock PR and RLR */
    IWDG->PR = 2u;                      /* divide by 16 */
    IWDG->RLR = reload - 1u;
    for (uint32_t guard = 0; IWDG->SR != 0u && guard < 2000000u; guard++) { }
    IWDG->KR = 0xAAAAu;                 /* reload */
}

void wdg_kick(void)
{
    IWDG->KR = 0xAAAAu;
}

void debug_freeze_setup(void)
{
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP | DBGMCU_APB1_FZ_DBG_TIM6_STOP |
                      DBGMCU_APB1_FZ_DBG_TIM7_STOP;
}
