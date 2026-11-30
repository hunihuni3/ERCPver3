/* Runtime TMC2209 UART: the bit timing comes from the step interrupt.
 *
 * While motors run, the blocking bit-banged driver cannot be used: the 10 kHz motion
 * interrupt would stretch its bits. Here the step interrupt (150 kHz, highest priority,
 * jitter far below a bit) outputs or samples the line every tick: 8 ticks per bit gives
 * 18750 baud, and reception is 8x oversampled. The TMC2209 measures the baud rate from
 * the sync byte of each datagram, so any rate in its range works.
 *
 * tmc_phy_tick() is the interrupt part (integer only). The transfer functions block the
 * caller for about 10 ms and must be called from the main loop only.
 */
#ifndef TMC_PHY_H
#define TMC_PHY_H

#include <stdint.h>

#define TMC_PHY_TICKS_PER_BIT 8u

/* Tell the engine which register/bit drives and reads each bus line. */
void tmc_phy_bind(uint8_t bus, volatile uint32_t *bsrr, uint32_t set, uint32_t clr,
                  const volatile uint32_t *idr, uint32_t mask);
void tmc_phy_tick(void);

/* Return values are the TMC_* codes of tmc_uart.h. */
int tmc_rt_read(uint8_t bus, uint8_t addr, uint8_t reg, uint32_t *value);
int tmc_rt_write(uint8_t bus, uint8_t addr, uint8_t reg, uint32_t value);

#endif /* TMC_PHY_H */
