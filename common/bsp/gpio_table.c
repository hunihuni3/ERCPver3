#include "bsp.h"

void gpio_table_apply(const PinCfg *table, unsigned count)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();

    /* Pass 1: output latches. The pins are still inputs here, so nothing changes on
     * the board yet; external pull resistors keep the drivers disabled meanwhile. */
    for (unsigned i = 0; i < count; i++) {
        const PinCfg *p = &table[i];
        if ((p->mode == PM_OUT_PP || p->mode == PM_OUT_OD) && p->init != PI_NA)
            pin_set(p, p->init == PI_HIGH);
    }

    /* Pass 2: pin modes. HAL_GPIO_Init writes the output type before the mode, so an
     * open-drain pin never drives high and a push-pull pin starts at its latched level. */
    for (unsigned i = 0; i < count; i++) {
        const PinCfg *p = &table[i];
        GPIO_InitTypeDef g = {0};
        g.Pin = (uint32_t)1u << p->pin;
        g.Pull = GPIO_NOPULL;           /* every pull resistor needed is on the board */
        g.Speed = GPIO_SPEED_FREQ_MEDIUM;
        switch (p->mode) {
        case PM_IN:     g.Mode = GPIO_MODE_INPUT; break;
        case PM_OUT_PP: g.Mode = GPIO_MODE_OUTPUT_PP; break;
        case PM_OUT_OD: g.Mode = GPIO_MODE_OUTPUT_OD; break;
        case PM_AF:     g.Mode = GPIO_MODE_AF_PP; g.Alternate = p->af; break;
        case PM_ANALOG: g.Mode = GPIO_MODE_ANALOG; break;
        default:        continue;       /* PM_UNUSED: left in its reset state */
        }
        HAL_GPIO_Init(p->port, &g);
    }
}
