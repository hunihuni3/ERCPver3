/* Operator inputs of the master board.
 *
 *   knob 1 (E1)                   J11  ENC6  TIM2 in encoder mode (PB8/PB9, 32-bit)
 *   knob 2 (E2)                   J18  ENC7  software decoding (PF0/PF1), quad_soft.c
 *   elevator lever (E3)           J19  ENC8  software decoding (PF2/PF3)
 *   catheter/guidewire input (E4) J20  ENC9  software decoding (PF4/PF5)
 *   buttons and pedals            SW2..SW13  PG0..PG11, polled (their EXTI lines clash
 *                                            with port F, and polling is all they need)
 *   potentiometers                ADC1, 12 channels scanned continuously into a DMA buffer
 *
 * Counts are sent to the slave as accumulated values; the slave makes the deltas.
 */
#include "board.h"
#include "master_hw.h"
#include "quad_soft.h"

#define ADC_CH          12
#define ADC_AVG         16                  /* samples averaged per channel */
#define BTN_DEBOUNCE_MS 5u                  /* glitch filter only; the slave applies the real debounce rules */

static const uint32_t adc_channel[ADC_CH] = {
    ADC_CHANNEL_2, ADC_CHANNEL_3, ADC_CHANNEL_4, ADC_CHANNEL_5, ADC_CHANNEL_8, ADC_CHANNEL_9,
    ADC_CHANNEL_10, ADC_CHANNEL_11, ADC_CHANNEL_12, ADC_CHANNEL_13, ADC_CHANNEL_14, ADC_CHANNEL_15
};

static ADC_HandleTypeDef s_adc;
static DMA_HandleTypeDef s_adc_dma;
static uint16_t s_adc_buf[ADC_CH * ADC_AVG];
static uint8_t s_adc_ok;

static uint16_t s_btn_stable;
static uint8_t s_btn_count[12];

void inputs_init(void)
{
    /* ---- knob 1: TIM2 quadrature x4, input filter as on the slave ---- */
    __HAL_RCC_TIM2_CLK_ENABLE();
    TIM_HandleTypeDef h = {0};
    TIM_Encoder_InitTypeDef e = {0};
    h.Instance = TIM2;
    h.Init.Period = 0xFFFFFFFFu;
    h.Init.CounterMode = TIM_COUNTERMODE_UP;
    h.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    h.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    e.EncoderMode = TIM_ENCODERMODE_TI12;
    e.IC1Polarity = TIM_ICPOLARITY_RISING;
    e.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    e.IC1Prescaler = TIM_ICPSC_DIV1;
    e.IC1Filter = 10;
    e.IC2Polarity = TIM_ICPOLARITY_RISING;
    e.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    e.IC2Prescaler = TIM_ICPSC_DIV1;
    e.IC2Filter = 10;
    if (HAL_TIM_Encoder_Init(&h, &e) == HAL_OK)
        (void)HAL_TIM_Encoder_Start(&h, TIM_CHANNEL_ALL);
    TIM2->CNT = 0;

    /* ---- knobs 2..4: software decoder, sampled by TIM7 (see main.c) ---- */
    quad_soft_init(GPIOF->IDR);

    /* ---- potentiometers: ADC1 scan + circular DMA (DMA2 stream 0 channel 0) ---- */
    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();
    s_adc_dma.Instance = DMA2_Stream0;
    s_adc_dma.Init.Channel = DMA_CHANNEL_0;
    s_adc_dma.Init.Direction = DMA_PERIPH_TO_MEMORY;
    s_adc_dma.Init.PeriphInc = DMA_PINC_DISABLE;
    s_adc_dma.Init.MemInc = DMA_MINC_ENABLE;
    s_adc_dma.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    s_adc_dma.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    s_adc_dma.Init.Mode = DMA_CIRCULAR;
    s_adc_dma.Init.Priority = DMA_PRIORITY_LOW;
    s_adc_dma.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    s_adc_ok = HAL_DMA_Init(&s_adc_dma) == HAL_OK;
    __HAL_LINKDMA(&s_adc, DMA_Handle, s_adc_dma);

    s_adc.Instance = ADC1;
    s_adc.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;   /* 90 MHz / 4 = 22.5 MHz (limit 36 MHz) */
    s_adc.Init.Resolution = ADC_RESOLUTION_12B;
    s_adc.Init.ScanConvMode = ENABLE;
    s_adc.Init.ContinuousConvMode = ENABLE;
    s_adc.Init.DiscontinuousConvMode = DISABLE;
    s_adc.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    s_adc.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    s_adc.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    s_adc.Init.NbrOfConversion = ADC_CH;
    s_adc.Init.DMAContinuousRequests = ENABLE;
    s_adc.Init.EOCSelection = ADC_EOC_SEQ_CONV;
    if (HAL_ADC_Init(&s_adc) != HAL_OK)
        s_adc_ok = 0;
    for (uint32_t i = 0; i < ADC_CH; i++) {
        ADC_ChannelConfTypeDef c = {0};
        c.Channel = adc_channel[i];
        c.Rank = i + 1u;
        c.SamplingTime = ADC_SAMPLETIME_480CYCLES;          /* pots are high-impedance sources */
        if (HAL_ADC_ConfigChannel(&s_adc, &c) != HAL_OK)
            s_adc_ok = 0;
    }
    /* The DMA interrupt is not enabled in the NVIC: the circular buffer is simply read. */
    if (s_adc_ok && HAL_ADC_Start_DMA(&s_adc, (uint32_t *)s_adc_buf, ADC_CH * ADC_AVG) != HAL_OK)
        s_adc_ok = 0;
}

void inputs_sample_1khz(void)
{
    /* Pressed = low. A level must hold for BTN_DEBOUNCE_MS samples to be accepted. */
    uint16_t raw = (uint16_t)(~GPIOG->IDR & 0x0FFFu);
    for (int i = 0; i < 12; i++) {
        uint16_t bit = (uint16_t)(1u << i);
        if ((raw & bit) == (s_btn_stable & bit)) {
            s_btn_count[i] = 0;
        } else if (++s_btn_count[i] >= BTN_DEBOUNCE_MS) {
            s_btn_stable ^= bit;
            s_btn_count[i] = 0;
        }
    }
}

uint16_t inputs_buttons(void)
{
    return s_btn_stable;
}

void inputs_fill(ProtoInput *in)
{
    in->enc[5] = (int32_t)TIM2->CNT;        /* ENC6 */
    in->enc[6] = quad_soft_count(0);        /* ENC7 */
    in->enc[7] = quad_soft_count(1);        /* ENC8 */
    in->enc[8] = quad_soft_count(2);        /* ENC9 */
    in->enc_valid = MASTER_ENC_VALID;
    in->buttons = s_btn_stable;

    for (int ch = 0; ch < ADC_CH; ch++) {
        uint32_t sum = 0;
        for (int k = 0; k < ADC_AVG; k++)
            sum += s_adc_buf[k * ADC_CH + ch];
        in->adc[ch] = s_adc_ok ? (uint16_t)(sum / ADC_AVG) : 2048u;    /* mid-scale if the ADC failed */
    }
}
