/* PINTA-E slave firmware: motor controller v2 (green board, STM32F446VET6).
 *
 * Start-up order (the order is safety-relevant):
 *   1. pins: every driver ENABLE high, STEP low, driver UART lines released, RS-485 DE low
 *   2. clock 180 MHz from the 8 MHz crystal, console
 *   3. reset cause: watchdog/fault reset -> FAULT; software reset (just programmed) -> STANDBY
 *      (both stay still); power-on or reset button -> START
 *   4. find and configure the TMC2209 drivers over their UART lines (ENABLE still high)
 *   5. start the step and motion interrupts, start the watchdog
 *   6. START: homing begins by itself at the first motion tick (prototype behaviour)
 * After power-on or the reset button the motors move without any further action.
 */
#include "bsp.h"
#include "board.h"
#include "hw_if.h"
#include "hw_target.h"
#include "step_engine.h"
#include "tmc2209.h"
#include "app.h"

#define FW_VERSION "1.0-unverified"

int main(void)
{
    HAL_Init();
    ResetCause cause = reset_cause_read();

    board_gpio_init();
    bool clock_ok = clock_init_180mhz();
    debug_freeze_setup();

    console_init(USART2, USART2_IRQn, UART_BAUD_RATE);
    con_printf("\n\n==== PINTA-E SLAVE firmware " FW_VERSION " (built " __DATE__ " " __TIME__ ") ====\n");
    con_printf("reset cause: %s; clock %lu MHz%s\n", reset_cause_name(cause),
               (unsigned long)(SystemCoreClock / 1000000u),
               clock_ok ? "" : "  <-- 8 MHz crystal/PLL FAILED: running on the internal oscillator");

    hw_fast_init();
    enc_init();
    rs485_init();
    step_init();

    AppState initial = ST_START;
    uint8_t fault = FAULT_NONE;
    if (!clock_ok) {
        initial = ST_FAULT;
        fault = FAULT_CLOCK;
    } else if (cause == RST_WATCHDOG) {
        initial = ST_FAULT;
        fault = FAULT_WATCHDOG_RESET;
    } else if (cause == RST_SOFT) {
        initial = ST_STANDBY;
    }
    supervisor_init(initial, fault);

    if (clock_ok) {
        HAL_Delay(300);             /* let the drivers finish their own power-up */
        con_flush();                /* keep the console interrupt quiet during the bit-banged scan */
        tmc_boot_init();
        tmc_print_table();
        con_flush();                /* the watchdog is not running yet, waiting is fine here */
    }
    step_init();                    /* DIR lines back to their idle level after the driver scan */

    hw_timers_start();
#ifndef NO_WATCHDOG
    wdg_start(WATCHDOG_TIMEOUT_MS);
#endif

    con_printf("STATE: %s\n", app_state_name(initial));
    if (fault != FAULT_NONE)
        con_printf("FAULT: %s\n", fault_name(fault));
    con_puts("type 'help' for commands\n> ");
    console_cmds_init();

    uint32_t last_feed = HAL_GetTick(), last_blink = last_feed;
    uint32_t seen_step = step_ticks(), seen_motion = supervisor_heartbeat();
    int blink = 0;

    for (;;) {
        events_print();
        console_cmds_poll();
        tmc_current_service();
        tmc_monitor_poll();

        uint32_t now = HAL_GetTick();
        /* Feed the watchdog only while both timer interrupts are making progress. */
        if ((uint32_t)(now - last_feed) >= 20u) {
            uint32_t s = step_ticks(), m = supervisor_heartbeat();
            if (s != seen_step && m != seen_motion) {
                seen_step = s;
                seen_motion = m;
                wdg_kick();
            }
            last_feed = now;
        }
        /* RJ45 LEDs (low = on assumed): LED1 = running heartbeat, LED2 = fault. */
        if ((uint32_t)(now - last_blink) >= 500u) {
            last_blink = now;
            blink ^= 1;
            bpin_set(PIN_LED1, blink);
            bpin_set(PIN_LED2, supervisor_state() == ST_FAULT ? 0 : 1);
        }
    }
}

void USART2_IRQHandler(void)
{
    console_irq();
}
