/* RS-485 slave port: USART3 (PD8 TX -> DI, PD9 RX <- RO), driver enable on PD10.
 *
 * The receiver is always on (/RE is tied low on the board). While the master is in
 * reset its pair floats and the slave receives garbage, so reception must never stop
 * on line errors: the USART is used directly with a circular DMA buffer and no error
 * interrupts (the HAL receive functions abort on such errors, hence not used).
 *
 *   RX: DMA1 stream 1 channel 4, circular, read from the 10 kHz motion interrupt
 *   TX: DMA1 stream 3 channel 4, one frame at a time
 *
 * Driver enable (DE) is raised only for a frame and lowered after the last stop bit
 * (TC flag), checked every 100 us from the motion interrupt. A slave that kept DE high
 * would block the reply pair for every slave; the watchdog covers a hung firmware.
 */
#include <string.h>
#include "board.h"
#include "hw_if.h"
#include "hw_target.h"
#include "proto.h"

#define RX_SIZE 256u    /* power of two */

static uint8_t s_rx[RX_SIZE];
static uint32_t s_rx_tail;
static uint8_t s_tx[PROTO_MAX_FRAME];
static volatile uint8_t s_tx_active;
static uint32_t s_tx_frames, s_tx_dropped;

void rs485_init(void)
{
    __HAL_RCC_USART3_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    uint32_t pclk = HAL_RCC_GetPCLK1Freq();
    USART3->CR1 = 0;
    USART3->CR2 = 0;
    USART3->BRR = (pclk + PROTO_BAUD / 2u) / PROTO_BAUD;    /* 45 MHz / 500 kbps = 90, exact */
    USART3->CR3 = USART_CR3_DMAR | USART_CR3_DMAT;

    DMA1_Stream1->CR = 0;
    while (DMA1_Stream1->CR & DMA_SxCR_EN) { }
    DMA1->LIFCR = 0x3Du << 6;                               /* clear stream 1 flags */
    DMA1_Stream1->PAR = (uint32_t)&USART3->DR;
    DMA1_Stream1->M0AR = (uint32_t)s_rx;
    DMA1_Stream1->NDTR = RX_SIZE;
    DMA1_Stream1->FCR = 0;
    DMA1_Stream1->CR = (4u << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_PL_1;
    DMA1_Stream1->CR |= DMA_SxCR_EN;
    s_rx_tail = 0;

    DMA1_Stream3->CR = 0;
    s_tx_active = 0;
    bpin_set(PIN_RS485_DE, 0);
    USART3->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

uint16_t hw_link_rx(uint8_t *dst, uint16_t max)
{
    uint32_t head = (RX_SIZE - DMA1_Stream1->NDTR) & (RX_SIZE - 1u);
    uint16_t n = 0;
    while (s_rx_tail != head && n < max) {
        dst[n++] = s_rx[s_rx_tail];
        s_rx_tail = (s_rx_tail + 1u) & (RX_SIZE - 1u);
    }
    return n;
}

bool hw_link_tx(const uint8_t *frame, uint16_t len)
{
    if (s_tx_active || len == 0u || len > sizeof(s_tx)) {
        s_tx_dropped++;
        return false;
    }
    memcpy(s_tx, frame, len);

    DMA1_Stream3->CR = 0;
    while (DMA1_Stream3->CR & DMA_SxCR_EN) { }
    DMA1->LIFCR = 0x3Du << 22;                              /* clear stream 3 flags */
    DMA1_Stream3->PAR = (uint32_t)&USART3->DR;
    DMA1_Stream3->M0AR = (uint32_t)s_tx;
    DMA1_Stream3->NDTR = len;
    DMA1_Stream3->FCR = 0;

    bpin_set(PIN_RS485_DE, 1);
    USART3->SR = ~USART_SR_TC;                              /* TC is cleared by writing 0 */
    s_tx_active = 1;
    DMA1_Stream3->CR = (4u << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_MINC | DMA_SxCR_DIR_0 | DMA_SxCR_EN;
    s_tx_frames++;
    return true;
}

void rs485_poll(void)
{
    if (s_tx_active && DMA1_Stream3->NDTR == 0u && (USART3->SR & USART_SR_TC)) {
        bpin_set(PIN_RS485_DE, 0);
        s_tx_active = 0;
    }
}

uint32_t rs485_tx_frames(void)  { return s_tx_frames; }
uint32_t rs485_tx_dropped(void) { return s_tx_dropped; }
