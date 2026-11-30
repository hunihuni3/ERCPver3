#include "board.h"

#define PIN(id, port, pin, mode, af, init, net) [PIN_##id] = { GPIO##port, pin, mode, af, init },
const PinCfg board_pins[PIN_COUNT] = {
#include "board_pins.def"
};
#undef PIN

/* Socket numbers (A..) and motor numbers (M..) are in a different order on this board;
 * this table follows the motor numbers. Verified against the board file. */
const SocketPins board_socket[N_SOCKETS] = {
    { PIN_M1_EN,  PIN_M1_STEP,  PIN_M1_DIR,  0, "M1",  "A1",  "J8"  },
    { PIN_M2_EN,  PIN_M2_STEP,  PIN_M2_DIR,  0, "M2",  "A3",  "J11" },
    { PIN_M3_EN,  PIN_M3_STEP,  PIN_M3_DIR,  0, "M3",  "A5",  "J13" },
    { PIN_M4_EN,  PIN_M4_STEP,  PIN_M4_DIR,  0, "M4",  "A7",  "J15" },
    { PIN_M5_EN,  PIN_M5_STEP,  PIN_M5_DIR,  1, "M5",  "A10", "J17" },
    { PIN_M6_EN,  PIN_M6_STEP,  PIN_M6_DIR,  1, "M6",  "A2",  "J9"  },
    { PIN_M7_EN,  PIN_M7_STEP,  PIN_M7_DIR,  1, "M7",  "A4",  "J10" },
    { PIN_M8_EN,  PIN_M8_STEP,  PIN_M8_DIR,  1, "M8",  "A6",  "J12" },
    { PIN_M9_EN,  PIN_M9_STEP,  PIN_M9_DIR,  2, "M9",  "A8",  "J14" },
    { PIN_M10_EN, PIN_M10_STEP, PIN_M10_DIR, 2, "M10", "A9",  "J16" },
};

const PinId board_tmc_bus_pin[3] = { PIN_TMC_BUS1, PIN_TMC_BUS2, PIN_TMC_BUS3 };

void board_gpio_init(void)
{
    gpio_table_apply(board_pins, PIN_COUNT);
}

void board_all_drivers_off(void)
{
    for (int i = 0; i < N_SOCKETS; i++)
        bpin_set(board_socket[i].en, 1);
}

/* Called from fault handlers: register writes only. Drivers off, RS-485 driver off so a
 * stopped slave cannot jam the shared reply pair, STEP lines low. */
void board_safe_state(void)
{
    for (int i = 0; i < N_SOCKETS; i++) {
        bpin_set(board_socket[i].en, 1);
        bpin_set(board_socket[i].step, 0);
    }
    bpin_set(PIN_RS485_DE, 0);
}
