/* RS-485 master port: USART1 (PA9 TX -> DI, PA10 RX <- RO), driver enable on PG12.
 *
 * The master is the only transmitter on its pair, and the slaves' receive pair has no
 * bias resistors, so the master keeps its driver enabled all the time once it runs:
 * the line then never floats in normal operation.
 *
 *   TX: DMA2 stream 7 channel 4       RX: DMA2 stream 2 channel 4, circular
 * As on the slave, the USART is used directly so that line errors never stop reception.
 */
#include <string.h>
#include "board.h"
#include "master_hw.h"

#define RX_SIZE 256u

static uint8_t s_rx[RX_SIZE];
static uint32_t s_rx_tail;
static uint8_t s_tx[PROTO_MAX_FRAME];

void rs485_master_init(void)
{
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    uint32_t pclk = HAL_RCC_GetPCLK2Freq();
    USART1->CR1 = 0;
    USART1->CR2 = 0;
    USART1->BRR = (pclk + PROTO_BAUD / 2u) / PROTO_BAUD;    /* 90 MHz / 500 kbps = 180, exact */
    USART1->CR3 = USART_CR3_DMAR | USART_CR3_DMAT;

    DMA2_Stream2->CR = 0;
    while (DMA2_Stream2->CR & DMA_SxCR_EN) { }
    DMA2->LIFCR = 0x3Du << 16;                              /* clear stream 2 flags */
    DMA2_Stream2->PAR = (uint32_t)&USART1->DR;
    DMA2_Stream2->M0AR = (uint32_t)s_rx;
    DMA2_Stream2->NDTR = RX_SIZE;
    DMA2_Stream2->FCR = 0;
    DMA2_Stream2->CR = (4u << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_PL_1;
    DMA2_Stream2->CR |= DMA_SxCR_EN;
    s_rx_tail = 0;

    DMA2_Stream7->CR = 0;
    USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
    bpin_set(PIN_RS485_DE, 1);                              /* drive the pair from now on */
}

bool rs485_master_send(const uint8_t *frame, uint16_t len)
{
    if (len == 0u || len > sizeof(s_tx))
        return false;
    if ((DMA2_Stream7->CR & DMA_SxCR_EN) && DMA2_Stream7->NDTR != 0u)
        return false;                                       /* previous frame still going out */
    memcpy(s_tx, frame, len);

    DMA2_Stream7->CR = 0;
    while (DMA2_Stream7->CR & DMA_SxCR_EN) { }
    DMA2->HIFCR = 0x3Du << 22;                              /* clear stream 7 flags */
    DMA2_Stream7->PAR = (uint32_t)&USART1->DR;
    DMA2_Stream7->M0AR = (uint32_t)s_tx;
    DMA2_Stream7->NDTR = len;
    DMA2_Stream7->FCR = 0;
    DMA2_Stream7->CR = (4u << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_MINC | DMA_SxCR_DIR_0 | DMA_SxCR_EN;
    return true;
}

uint16_t rs485_master_rx(uint8_t *dst, uint16_t max)
{
    uint32_t head = (RX_SIZE - DMA2_Stream2->NDTR) & (RX_SIZE - 1u);
    uint16_t n = 0;
    while (s_rx_tail != head && n < max) {
        dst[n++] = s_rx[s_rx_tail];
        s_rx_tail = (s_rx_tail + 1u) & (RX_SIZE - 1u);
    }
    return n;
}
