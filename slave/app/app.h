/* Application-level helpers of the slave firmware (thread context only). */
#ifndef APP_H
#define APP_H

#include "motion.h"

void events_print(void);
const char *app_state_name(AppState st);
const char *fault_name(uint8_t code);

void console_cmds_init(void);
void console_cmds_poll(void);

void tmc_current_service(void);     /* tmc2209.c: main-loop side of a current change */

#endif /* APP_H */
