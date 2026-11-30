/* Board implementation of hw_if.h plus the two timer interrupts' set-up.
 *
 *   TIM6, 150 kHz, priority 0: step pulses (step_isr.c)
 *   TIM7,  10 kHz, priority 1: encoders, RS-485, all motion logic (below)
 */
#include "board.h"
#include "hw_if.h"
#include "hw_target.h"
#include "motion.h"
#include "step_engine.h"
#include "step_port_target.h"
#include "tmc2209.h"

volatile uint32_t motion_isr_max_cycles;
volatile uint32_t motion_isr_overruns;

static const PinId din_pin[DIN_COUNT] = {
    [DIN_OPTO1] = PIN_OPTO1, [DIN_OPTO2] = PIN_OPTO2, [DIN_OPTO3] = PIN_OPTO3, [DIN_OPTO4] = PIN_OPTO4,
    [DIN_BUTTON1] = PIN_BUTTON1, [DIN_BUTTON2] = PIN_BUTTON2, [DIN_BUTTON3] = PIN_BUTTON3,
    [DIN_BUTTON4] = PIN_BUTTON4, [DIN_BUTTON5] = PIN_BUTTON5, [DIN_BUTTON6] = PIN_BUTTON6,
};

static void fast_out(FastOut *f, PinId id)
{
    const PinCfg *p = &board_pins[id];
    f->bsrr = &p->port->BSRR;
    f->set = 1u << p->pin;
    f->clr = 1u << (p->pin + 16u);
}

void hw_fast_init(void)
{
    for (uint8_t ax = 0; ax < N_AXES; ax++) {
        fast_out(&fast_step[ax], board_socket[ax].step);
        fast_out(&fast_dir[ax], board_socket[ax].dir);
    }
    for (uint8_t i = 0; i < DIN_COUNT; i++) {
        const PinCfg *p = &board_pins[din_pin[i]];
        fast_din[i].idr = &p->port->IDR;
        fast_din[i].mask = 1u << p->pin;
    }
}

static void timer_setup(TIM_TypeDef *tim, uint32_t rate_hz, IRQn_Type irq, uint32_t prio)
{
    /* TIM6/TIM7 are on APB1; with an APB prescaler other than 1 the timer clock is twice PCLK1. */
    uint32_t timclk = HAL_RCC_GetPCLK1Freq() * 2u;
    tim->CR1 = 0;
    tim->PSC = 0;
    tim->ARR = timclk / rate_hz - 1u;
    tim->EGR = TIM_EGR_UG;
    tim->SR = 0;
    tim->DIER = TIM_DIER_UIE;
    HAL_NVIC_SetPriority(irq, prio, 0);
    HAL_NVIC_EnableIRQ(irq);
    tim->CR1 = TIM_CR1_CEN;
}

void hw_timers_start(void)
{
    __HAL_RCC_TIM6_CLK_ENABLE();
    __HAL_RCC_TIM7_CLK_ENABLE();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;     /* cycle counter for the timing statistics */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    timer_setup(TIM7, CONTROL_TICK_HZ, TIM7_IRQn, 1);
    timer_setup(TIM6, STEP_TICK_HZ, TIM6_DAC_IRQn, 0);
}

void TIM7_IRQHandler(void)
{
    uint32_t t0 = DWT->CYCCNT;
    TIM7->SR = 0;

    enc_poll();
    rs485_poll();
    motion_tick();

    uint32_t dt = DWT->CYCCNT - t0;
    if (dt > motion_isr_max_cycles)
        motion_isr_max_cycles = dt;
    if (TIM7->SR & TIM_SR_UIF)
        motion_isr_overruns++;
}

/* ---- hw_if.h ---- */
int hw_din(uint8_t din)
{
    return bpin_get(din_pin[din]);
}

int32_t hw_fb_count(uint8_t fb_enc)
{
    return enc_count(fb_enc);
}

void hw_driver_enable(uint8_t ax, bool on)
{
    /* ENABLE is active low. A driver that was not found and verified is never enabled. */
    if (on && !tmc_ready(ax))
        return;
    bpin_set(board_socket[ax].en, on ? 0 : 1);
}

void hw_all_drivers_off(void)
{
    board_all_drivers_off();
}

bool hw_driver_ready(uint8_t ax)
{
    return tmc_ready(ax);
}
