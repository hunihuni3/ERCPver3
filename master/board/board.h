/* Master board: pin identifiers (target only, uses the HAL). */
#ifndef BOARD_H
#define BOARD_H

#include "bsp.h"

#define PIN(id, port, pin, mode, af, init, net) PIN_##id,
typedef enum {
#include "board_pins.def"
    PIN_COUNT
} PinId;
#undef PIN

extern const PinCfg board_pins[PIN_COUNT];

static inline void bpin_set(PinId id, int level) { pin_set(&board_pins[id], level); }
static inline int bpin_get(PinId id) { return pin_get(&board_pins[id]); }

void board_gpio_init(void);
void board_outputs_write(uint16_t out_bits);    /* OUT1..OUT12 = bits 0..11 */

#endif /* BOARD_H */
