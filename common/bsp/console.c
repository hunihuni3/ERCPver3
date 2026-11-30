/* Interrupt-driven serial console.
 * The prototype used a blocking printf: one message stopped step generation for
 * several milliseconds. Here con_printf only copies into a ring buffer and returns;
 * the USART interrupt sends the bytes. When the buffer is full, text is dropped and
 * counted instead of waiting. Call con_printf from thread context only (never from an
 * interrupt handler). */
#include <stdarg.h>
#include <stdio.h>
#include "bsp.h"

#define TX_SIZE 4096u   /* power of two */
#define RX_SIZE 128u    /* power of two */

static USART_TypeDef *g_usart;
static uint8_t g_tx[TX_SIZE];
static volatile uint32_t g_tx_head, g_tx_tail;   /* head: writer (thread), tail: interrupt */
static uint8_t g_rx[RX_SIZE];
static volatile uint32_t g_rx_head, g_rx_tail;   /* head: interrupt, tail: reader (thread) */
static volatile uint32_t g_dropped;

void console_init(USART_TypeDef *usart, IRQn_Type irq, uint32_t baud)
{
    uint32_t pclk;

    if (usart == USART1) { __HAL_RCC_USART1_CLK_ENABLE(); pclk = HAL_RCC_GetPCLK2Freq(); }
    else if (usart == USART2) { __HAL_RCC_USART2_CLK_ENABLE(); pclk = HAL_RCC_GetPCLK1Freq(); }
    else if (usart == USART3) { __HAL_RCC_USART3_CLK_ENABLE(); pclk = HAL_RCC_GetPCLK1Freq(); }
    else { __HAL_RCC_UART5_CLK_ENABLE(); pclk = HAL_RCC_GetPCLK1Freq(); }

    g_usart = usart;
    usart->CR1 = 0;
    usart->CR2 = 0;
    usart->CR3 = 0;
    usart->BRR = (pclk + baud / 2u) / baud;     /* oversampling by 16 */
    usart->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;
    HAL_NVIC_SetPriority(irq, 5, 0);
    HAL_NVIC_EnableIRQ(irq);
}

void console_irq(void)
{
    USART_TypeDef *u = g_usart;
    uint32_t sr = u->SR;

    if (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
        uint8_t c = (uint8_t)u->DR;             /* reading DR clears the error flags too */
        if ((sr & USART_SR_RXNE) && !(sr & (USART_SR_FE | USART_SR_NE))) {
            uint32_t next = (g_rx_head + 1u) & (RX_SIZE - 1u);
            if (next != g_rx_tail) {
                g_rx[g_rx_head] = c;
                g_rx_head = next;
            }
        }
    }
    if ((sr & USART_SR_TXE) && (u->CR1 & USART_CR1_TXEIE)) {
        if (g_tx_tail != g_tx_head) {
            u->DR = g_tx[g_tx_tail];
            g_tx_tail = (g_tx_tail + 1u) & (TX_SIZE - 1u);
        } else {
            u->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

static void put_raw(uint8_t c)
{
    uint32_t next = (g_tx_head + 1u) & (TX_SIZE - 1u);
    if (next == g_tx_tail) {
        g_dropped++;
        return;
    }
    g_tx[g_tx_head] = c;
    g_tx_head = next;
}

void con_puts(const char *s)
{
    if (!g_usart)
        return;
    for (; *s; s++) {
        if (*s == '\n')
            put_raw('\r');
        put_raw((uint8_t)*s);
    }
    /* Set-only update of TXEIE; the interrupt handler is the only place that clears it. */
    __disable_irq();
    g_usart->CR1 |= USART_CR1_TXEIE;
    __enable_irq();
}

void con_printf(const char *fmt, ...)
{
    char buf[200];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0)
        con_puts(buf);
}

int con_getc(void)
{
    if (g_rx_tail == g_rx_head)
        return -1;
    uint8_t c = g_rx[g_rx_tail];
    g_rx_tail = (g_rx_tail + 1u) & (RX_SIZE - 1u);
    return c;
}

void con_flush(void)
{
    if (!g_usart)
        return;
    uint32_t t0 = HAL_GetTick();
    while (g_tx_tail != g_tx_head || !(g_usart->SR & USART_SR_TC)) {
        if ((uint32_t)(HAL_GetTick() - t0) > 1000u)
            break;
    }
}

uint32_t con_dropped(void)
{
    return g_dropped;
}
