/* Software quadrature decoder for the three controller encoders on PF0..PF5.
 *
 * Those pins have no timer channels on this MCU, so the firmware decodes them itself.
 * It does so by sampling the port at a fixed 200 kHz rather than with edge interrupts:
 * the encoder inputs have no pull resistors, and an unplugged (floating) input could
 * otherwise flood the CPU with interrupts. With sampling the cost is constant.
 *
 * A 2048 PPR encoder gives 8192 edges per turn, so 200 kHz follows up to about 24 turns
 * per second. Faster than that, or electrical noise, shows up in the error counter
 * (both lines changed between two samples) instead of as a wrong count.
 *
 * Plain C, integer only; also built by the PC tests.
 */
#ifndef QUAD_SOFT_H
#define QUAD_SOFT_H

#include <stdint.h>

#define QUAD_SOFT_N         3       /* ENC7 (PF0/PF1), ENC8 (PF2/PF3), ENC9 (PF4/PF5) */
#define QUAD_SOFT_RATE_HZ   200000u

void quad_soft_init(uint32_t port_bits);    /* take the current pin levels as the start state */
void quad_soft_sample(uint32_t port_bits);  /* call at QUAD_SOFT_RATE_HZ with GPIOF->IDR */
int32_t quad_soft_count(int i);
uint32_t quad_soft_errors(int i);

#endif /* QUAD_SOFT_H */
