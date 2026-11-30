/* Slave feedback encoders in hardware quadrature mode (x4).
 *
 *   ENC1 J22  TIM4  PD12 = B (CH1), PD13 = A (CH2): A/B swapped on the board -> negated
 *   ENC2 J23  TIM1  PE9 / PE11
 *   ENC3 J24  TIM8  PC6 / PC7     (M2 motor rear shaft)
 *   ENC4 J25  TIM5  PA0 / PA1     (M1 motor rear shaft, 32-bit timer)
 *
 * All four ports are counted so the console can show them during bring-up. A port with
 * nothing plugged in floats (no pull resistors on the board) and its count wanders:
 * that is normal and only matters for a port an axis is configured to use.
 * Index (Z) interrupts are intentionally not enabled.
 */
#include "board.h"
#include "hw_target.h"
#include "axis_config.h"

static TIM_TypeDef *const enc_tim[N_FB_ENC] = { TIM4, TIM1, TIM8, TIM5 };
static const int8_t enc_sign[N_FB_ENC] = { -1, +1, +1, +1 };

static uint32_t s_last[N_FB_ENC];
static volatile int32_t s_count[N_FB_ENC];

void enc_init(void)
{
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();
    __HAL_RCC_TIM5_CLK_ENABLE();
    __HAL_RCC_TIM8_CLK_ENABLE();

    for (int i = 0; i < N_FB_ENC; i++) {
        TIM_HandleTypeDef h = {0};
        TIM_Encoder_InitTypeDef e = {0};

        h.Instance = enc_tim[i];
        h.Init.Prescaler = 0;
        h.Init.CounterMode = TIM_COUNTERMODE_UP;
        h.Init.Period = 0xFFFFFFFFu;            /* 16-bit timers keep the low 16 bits */
        h.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
        h.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
        e.EncoderMode = TIM_ENCODERMODE_TI12;
        e.IC1Polarity = TIM_ICPOLARITY_RISING;
        e.IC1Selection = TIM_ICSELECTION_DIRECTTI;
        e.IC1Prescaler = TIM_ICPSC_DIV1;
        e.IC1Filter = 10;                       /* the prototype used no filter; the handoff asks for one */
        e.IC2Polarity = TIM_ICPOLARITY_RISING;
        e.IC2Selection = TIM_ICSELECTION_DIRECTTI;
        e.IC2Prescaler = TIM_ICPSC_DIV1;
        e.IC2Filter = 10;
        if (HAL_TIM_Encoder_Init(&h, &e) != HAL_OK)
            continue;
        (void)HAL_TIM_Encoder_Start(&h, TIM_CHANNEL_ALL);
        s_last[i] = enc_tim[i]->CNT;
        s_count[i] = 0;
    }
}

/* Called at 10 kHz from the motion interrupt: the only place that reads the counters. */
void enc_poll(void)
{
    for (int i = 0; i < N_FB_ENC; i++) {
        uint32_t now = enc_tim[i]->CNT;
        int32_t d = (enc_tim[i] == TIM5)
            ? (int32_t)(now - s_last[i])
            : (int32_t)(int16_t)((uint16_t)now - (uint16_t)s_last[i]);
        s_last[i] = now;
        s_count[i] += d * enc_sign[i];
    }
}

int32_t enc_count(uint8_t fb_enc)
{
    return (fb_enc < N_FB_ENC) ? s_count[fb_enc] : 0;
}
