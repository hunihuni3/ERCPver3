/* Slave board: pin identifiers and board-level helpers (target only, uses the HAL). */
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

/* The ten driver sockets in motor order: index 0 = M1 (socket A1) ... 9 = M10 (socket A9). */
#define N_SOCKETS 10
typedef struct {
    PinId en, step, dir;
    uint8_t bus;            /* 0 = PDN_UART1 (PC2), 1 = PDN_UART2 (PC1), 2 = PDN_UART3 (PC0) */
    const char *motor;      /* "M1".. */
    const char *socket;     /* "A1".. */
    const char *connector;  /* "J8".. */
} SocketPins;
extern const SocketPins board_socket[N_SOCKETS];
extern const PinId board_tmc_bus_pin[3];

void board_gpio_init(void);
void board_all_drivers_off(void);   /* every ENABLE pin high */

#endif /* BOARD_H */
