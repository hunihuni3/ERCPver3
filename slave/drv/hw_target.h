/* Target-side services of the slave board (timers, encoders, RS-485, statistics). */
#ifndef HW_TARGET_H
#define HW_TARGET_H

#include <stdbool.h>
#include <stdint.h>

void hw_fast_init(void);        /* fill the fast pin tables; call before step_init() */
void hw_timers_start(void);     /* start the step (TIM6) and motion (TIM7) interrupts */

void enc_init(void);
void enc_poll(void);            /* extend the counters; called from the motion interrupt only */
int32_t enc_count(uint8_t fb_enc);

void rs485_init(void);
void rs485_poll(void);          /* release the driver-enable line once a frame has left */
uint32_t rs485_tx_frames(void);
uint32_t rs485_tx_dropped(void);

extern volatile uint32_t step_isr_max_cycles;
extern volatile uint32_t step_isr_overruns;
extern volatile uint32_t motion_isr_max_cycles;
extern volatile uint32_t motion_isr_overruns;

#endif /* HW_TARGET_H */
