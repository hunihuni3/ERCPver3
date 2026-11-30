/* TMC2209 drivers: discovery, configuration at boot, supervision while running. */
#ifndef TMC2209_H
#define TMC2209_H

#include <stdbool.h>
#include <stdint.h>
#include "board.h"

#define TMC_REG_GSTAT       0x01
#define TMC_REG_IHOLD_IRUN  0x10
#define TMC_REG_CHOPCONF    0x6C

typedef struct {
    int8_t addr;            /* UART address found for this socket; -1 none, -2 ambiguous */
    uint8_t dir_ok;         /* the driver saw this socket's DIR line move */
    uint8_t step_ok;        /* the driver saw this socket's STEP line move */
    uint8_t configured;     /* every register written and verified */
    uint8_t err;            /* last tmc_uart error code (TMC_OK = 0) */
    uint8_t stage;          /* configuration step that failed, 0 = none */
    uint8_t irun, ihold;
    uint32_t ioin, gconf, chopconf, gstat;
} TmcSocket;

extern TmcSocket tmc_sock[N_SOCKETS];

/* Boot-time set-up of all three buses. Must run before the step and motion timers are
 * started: it uses the blocking bit-banged driver taken from the board self-test, which
 * needs undisturbed timing. Keeps every ENABLE line high. */
void tmc_boot_init(void);
bool tmc_ready(uint8_t socket);
void tmc_print_table(void);

/* Runtime supervision (after the timers are running). Call from the main loop. */
void tmc_monitor_poll(void);
uint32_t tmc_monitor_errors(void);

#endif /* TMC2209_H */
