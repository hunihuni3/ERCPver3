/* Board-support helpers shared by the slave and master firmware. */
#ifndef BSP_H
#define BSP_H

#include <stdbool.h>
#include <stdint.h>
#include "stm32f4xx_hal.h"

/* ---- clock ---------------------------------------------------------------- */
/* HSE 8 MHz -> PLL -> 180 MHz (APB1 45 MHz, APB2 90 MHz).
 * Returns false when the crystal or PLL does not start; the MCU then keeps running
 * on the internal 16 MHz oscillator so the console still works, and the caller must
 * not start any motion. */
bool clock_init_180mhz(void);

/* ---- pin tables ----------------------------------------------------------- */
enum { PM_UNUSED = 0, PM_IN, PM_OUT_PP, PM_OUT_OD, PM_AF, PM_ANALOG };
enum { PI_LOW = 0, PI_HIGH = 1, PI_NA = 2 };

typedef struct {
    GPIO_TypeDef *port;
    uint8_t pin;
    uint8_t mode;   /* PM_* */
    uint8_t af;     /* alternate function number, PM_AF only */
    uint8_t init;   /* PI_*: output level written BEFORE the pin becomes an output */
} PinCfg;

/* Writes every output's initial level first, then switches the pins to their mode.
 * A driver ENABLE pin listed as PI_HIGH therefore never sees a low level. */
void gpio_table_apply(const PinCfg *table, unsigned count);

static inline void pin_set(const PinCfg *p, int level)
{
    p->port->BSRR = level ? (1u << p->pin) : (1u << (p->pin + 16u));
}
static inline int pin_get(const PinCfg *p)
{
    return (int)((p->port->IDR >> p->pin) & 1u);
}

/* ---- reset cause and watchdog --------------------------------------------- */
typedef enum {
    RST_POWER = 0,   /* power-on or brown-out */
    RST_PIN,         /* reset button / NRST */
    RST_SOFT,        /* software reset: what the programmer issues after flashing */
    RST_WATCHDOG,    /* independent or window watchdog */
    RST_LOWPOWER
} ResetCause;

ResetCause reset_cause_read(void);          /* reads and clears the RCC reset flags */
const char *reset_cause_name(ResetCause c);
void wdg_start(uint32_t timeout_ms);        /* cannot be stopped again until reset */
void wdg_kick(void);
void debug_freeze_setup(void);              /* stop watchdog and timers while a debugger halts the core */

/* ---- faults --------------------------------------------------------------- */
/* Each board implements this: put every output in its safe state using only
 * register writes (it is called from fault handlers). */
void board_safe_state(void);

/* ---- serial console (interrupt driven, never blocks the caller) ----------- */
void console_init(USART_TypeDef *usart, IRQn_Type irq, uint32_t baud);
void console_irq(void);                     /* call from the USART interrupt handler */
void con_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void con_puts(const char *s);
int con_getc(void);                         /* -1 when nothing is waiting */
void con_flush(void);                       /* wait (bounded) until everything is sent */
uint32_t con_dropped(void);                 /* characters dropped because the buffer was full */

#endif /* BSP_H */
