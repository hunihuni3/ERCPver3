#include "bsp.h"

/* 8 MHz crystal -> PLL: VCO input 2 MHz (M = 4), VCO 360 MHz (N = 180), SYSCLK 180 MHz (P = 2).
 * 180 MHz needs over-drive and 5 flash wait states at 3.3 V. Q and R are unused but must be valid. */
bool clock_init_180mhz(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = 4;
    osc.PLL.PLLN = 180;
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = 8;
    osc.PLL.PLLR = 2;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK)
        return false;
    if (HAL_PWREx_EnableOverDrive() != HAL_OK)
        return false;

    clk.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV4;   /* 45 MHz, timers 90 MHz */
    clk.APB2CLKDivider = RCC_HCLK_DIV2;   /* 90 MHz, timers 180 MHz */
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) != HAL_OK)
        return false;

    /* If the crystal stops later, the clock security system raises NMI (see fault.c). */
    HAL_RCC_EnableCSS();
    return SystemCoreClock == 180000000u;
}
