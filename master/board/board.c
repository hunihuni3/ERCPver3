#include "board.h"

#define PIN(id, port, pin, mode, af, init, net) [PIN_##id] = { GPIO##port, pin, mode, af, init },
const PinCfg board_pins[PIN_COUNT] = {
#include "board_pins.def"
};
#undef PIN

void board_gpio_init(void)
{
    gpio_table_apply(board_pins, PIN_COUNT);
}

/* OUT1..OUT12 are PD0..PD11: one write sets and clears all twelve together. */
void board_outputs_write(uint16_t out_bits)
{
    uint32_t on = out_bits & 0x0FFFu;
    GPIOD->BSRR = on | ((~on & 0x0FFFu) << 16);
}

/* Called from fault handlers: all sink outputs off. The RS-485 driver is left as it is:
 * the master is the only transmitter on its pair, and a silent master makes the slave
 * stop its motors after 100 ms. */
void board_safe_state(void)
{
    GPIOD->BSRR = (0x0FFFu | (1u << 14) | (1u << 15)) << 16;
}
