/* Everything the motion logic needs from the outside world.
 *
 * slave/motion/ contains no hardware access and no HAL header: it only calls the
 * functions below, the step engine (step_engine.h) and the protocol codec. The target
 * implements them in slave/drv and slave/app; the PC tests implement them with a
 * simulated machine. This is what lets the unchanged motion code run on a PC.
 */
#ifndef HW_IF_H
#define HW_IF_H

#include <stdbool.h>
#include <stdint.h>
#include "axis_config.h"

int hw_din(uint8_t din);                      /* raw level (0/1) of a DIN_* input */
int32_t hw_fb_count(uint8_t fb_enc);          /* extended count of a slave feedback encoder */

void hw_driver_enable(uint8_t ax, bool on);   /* ENABLE pin: on = driver powered */
void hw_all_drivers_off(void);                /* every socket, including unused ones */
bool hw_driver_ready(uint8_t ax);             /* driver found, configured and verified at boot */

/* RS-485 byte stream. rx copies what has arrived since the last call. tx starts sending
 * one frame and returns false (frame dropped) while the previous one is still going out. */
uint16_t hw_link_rx(uint8_t *dst, uint16_t max);
bool hw_link_tx(const uint8_t *frame, uint16_t len);

/* Driver current change while stationary (only used when a homing touch current differs
 * from the run current). Request, then poll busy; ok tells whether it was accepted. */
void hw_current_request(uint8_t ax, uint16_t ma);
bool hw_current_busy(void);
bool hw_current_ok(void);

/* Log an event for the console. Safe to call from the motion interrupt: it only stores
 * the numbers; the main loop turns them into text. */
void ev_post(uint8_t code, int32_t a, int32_t b, int32_t c);

#endif /* HW_IF_H */
