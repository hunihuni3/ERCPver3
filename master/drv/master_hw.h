/* Master board services: operator inputs and the RS-485 master port. */
#ifndef MASTER_HW_H
#define MASTER_HW_H

#include <stdbool.h>
#include <stdint.h>
#include "proto.h"

/* Encoder slots that have an encoder plugged in and are decoded: ENC6 (J11), ENC7 (J18),
 * ENC8 (J19), ENC9 (J20). The DE-15 sockets for ENC1..ENC5 are not fitted. Which motor a
 * slot drives is decided on the slave (slave/cfg/axis_config.c). */
#define MASTER_ENC_VALID    ((1u << 5) | (1u << 6) | (1u << 7) | (1u << 8))

/* ---- inputs.c ---- */
void inputs_init(void);
void inputs_sample_1khz(void);              /* debounce buttons, read counters; from the 1 kHz tick */
void inputs_fill(ProtoInput *in);           /* current encoder counts, buttons, ADC values */
uint16_t inputs_buttons(void);              /* debounced, bit n = BUTTON n+1 pressed */

/* ---- rs485_master.c ---- */
void rs485_master_init(void);
bool rs485_master_send(const uint8_t *frame, uint16_t len);
uint16_t rs485_master_rx(uint8_t *dst, uint16_t max);

#endif /* MASTER_HW_H */
