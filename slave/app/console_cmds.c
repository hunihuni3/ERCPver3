/* Console commands (USB-B port of the slave, 115200 8N1). Used for bring-up and for
 * looking at the state; nothing here is needed for normal operation. */
#include <stdlib.h>
#include <string.h>
#include "bsp.h"
#include "board.h"
#include "hw_if.h"
#include "hw_target.h"
#include "step_engine.h"
#include "tmc2209.h"
#include "app.h"

static char s_line[64];
static unsigned s_len;

static void cmd_help(void)
{
    con_puts(
        "commands:\n"
        "  status            state, fault, link, positions\n"
        "  in                raw inputs: buttons, optical sensors, encoder index lines\n"
        "  enc               the four encoder ports J22..J25 (counts since start)\n"
        "  tmc               driver table found at boot\n"
        "  isr               timing of the two timer interrupts\n"
        "  home              start homing (same as the button on SW5; only in WAIT_HOME)\n"
        "  jog M<n> <steps> <steps/s>   move one motor (only in WAIT_HOME), e.g.  jog M1 64 400\n"
        "                    the motor is powered only for this move; with a feedback encoder\n"
        "                    the counts it moved are printed (64 steps = about 164 counts)\n");
}

static void cmd_status(void)
{
    int32_t detail, axis;
    AppState st = supervisor_state();
    uint8_t fault = supervisor_fault(&detail, &axis);

    con_printf("state : %s\n", app_state_name(st));
    if (fault != FAULT_NONE) {
        con_printf("fault : %s", fault_name(fault));
        if (fault == FAULT_HOMING) con_printf(" - %s", home_status_name((HomeStatus)detail));
        if (axis >= 0) con_printf(" - M%ld", (long)axis + 1);
        con_puts("\n");
    }
    con_printf("link  : rx errors %u, replies sent %lu, replies skipped %lu\n",
               link_rx_errors(), (unsigned long)rs485_tx_frames(), (unsigned long)rs485_tx_dropped());
    con_puts("axis   cfg  driver  ready  steps\n");
    for (uint8_t ax = 0; ax < N_AXES; ax++)
        con_printf("  M%u   %s  %s     %s    %ld\n", ax + 1u,
                   axis_cfg[ax].enabled ? "on " : "off",
                   tmc_ready(ax) ? "ok  " : "none",
                   motor_ready[ax] ? "yes" : "no ", (long)step_pos(ax));
    if (m12_limit[0].ready || m12_limit[1].ready)
        con_printf("M1 feedback %ld counts, M2 feedback %ld counts (home = 0)\n",
                   (long)(m12_limit[0].ready ? home_position(0) : 0),
                   (long)(m12_limit[1].ready ? home_position(1) : 0));
    con_printf("console text dropped: %lu characters; driver monitor read errors: %lu\n",
               (unsigned long)con_dropped(), (unsigned long)tmc_monitor_errors());
}

static void cmd_in(void)
{
    con_printf("buttons (0 = pressed/closed): SW4(endstop)=%d SW5(home)=%d SW6=%d SW7=%d SW2=%d SW3=%d\n",
               hw_din(DIN_BUTTON1), hw_din(DIN_BUTTON2), hw_din(DIN_BUTTON3),
               hw_din(DIN_BUTTON4), hw_din(DIN_BUTTON5), hw_din(DIN_BUTTON6));
    con_printf("optical inputs (raw level; EE-SX954-W white wire: 0 = blocked): J18=%d J19=%d J20=%d J21=%d\n",
               hw_din(DIN_OPTO1), hw_din(DIN_OPTO2), hw_din(DIN_OPTO3), hw_din(DIN_OPTO4));
    con_printf("encoder index lines J22..J25: %d %d %d %d (an empty port floats)\n",
               bpin_get(PIN_ENC1_Z), bpin_get(PIN_ENC2_Z), bpin_get(PIN_ENC3_Z), bpin_get(PIN_ENC4_Z));
    con_printf("driver ENABLE pins M1..M10 (1 = off):");
    for (int s = 0; s < N_SOCKETS; s++)
        con_printf(" %d", bpin_get(board_socket[s].en));
    con_puts("\n");
}

static void cmd_enc(void)
{
    con_printf("J22=%ld J23=%ld J24=%ld (M2 feedback) J25=%ld (M1 feedback)   counts since start\n",
               (long)enc_count(0), (long)enc_count(1), (long)enc_count(2), (long)enc_count(3));
}

static void cmd_isr(void)
{
    uint32_t mhz = SystemCoreClock / 1000000u;
    con_printf("step interrupt   %u Hz: longest %lu cycles (%lu.%02lu us), overruns %lu\n",
               (unsigned)STEP_TICK_HZ, (unsigned long)step_isr_max_cycles,
               (unsigned long)(step_isr_max_cycles / mhz),
               (unsigned long)(step_isr_max_cycles * 100u / mhz % 100u),
               (unsigned long)step_isr_overruns);
    con_printf("motion interrupt %u Hz: longest %lu cycles (%lu.%02lu us), overruns %lu\n",
               (unsigned)CONTROL_TICK_HZ, (unsigned long)motion_isr_max_cycles,
               (unsigned long)(motion_isr_max_cycles / mhz),
               (unsigned long)(motion_isr_max_cycles * 100u / mhz % 100u),
               (unsigned long)motion_isr_overruns);
    con_printf("budget: step tick %lu cycles, motion tick %lu cycles\n",
               (unsigned long)(SystemCoreClock / STEP_TICK_HZ),
               (unsigned long)(SystemCoreClock / CONTROL_TICK_HZ));
}

static void cmd_jog(char *args)
{
    char *tok = strtok(args, " ");
    if (!tok || (tok[0] != 'M' && tok[0] != 'm')) {
        con_puts("usage: jog M<n> <steps> <steps/s>\n");
        return;
    }
    long n = strtol(tok + 1, 0, 10);
    tok = strtok(0, " ");
    long steps = tok ? strtol(tok, 0, 10) : 0;
    tok = strtok(0, " ");
    long sps = tok ? strtol(tok, 0, 10) : 400;

    if (n < 1 || n > N_AXES || steps == 0) {
        con_puts("usage: jog M<n> <steps> <steps/s>   (n = 1..7, steps not 0)\n");
        return;
    }
    if (supervisor_request_jog((uint8_t)(n - 1), (int32_t)steps, (uint32_t)sps))
        con_printf("JOG M%ld: %ld steps at %ld steps/s (driver on for this move only)\n", n, steps, sps);
    else
        con_printf("jog refused: needs state WAIT_HOME, a READY driver (see 'tmc'), "
                   "|steps| <= %d and 1..%d steps/s\n", JOG_MAX_STEPS, JOG_MAX_SPS);
}

static void run_line(char *line)
{
    while (*line == ' ') line++;
    if (*line == 0) return;
    if (!strcmp(line, "help") || !strcmp(line, "?")) cmd_help();
    else if (!strcmp(line, "status")) cmd_status();
    else if (!strcmp(line, "in")) cmd_in();
    else if (!strcmp(line, "enc")) cmd_enc();
    else if (!strcmp(line, "tmc")) tmc_print_table();
    else if (!strcmp(line, "isr")) cmd_isr();
    else if (!strcmp(line, "home")) {
        if (supervisor_state() == ST_WAIT_HOME) supervisor_request_home();
        else con_puts("home refused: only possible in state WAIT_HOME\n");
    }
    else if (!strncmp(line, "jog", 3)) cmd_jog(line + 3);
    else con_puts("unknown command, type 'help'\n");
}

void console_cmds_init(void)
{
    s_len = 0;
}

void console_cmds_poll(void)
{
    int c;
    while ((c = con_getc()) >= 0) {
        if (c == '\r' || c == '\n') {
            con_puts("\n");
            s_line[s_len] = 0;
            run_line(s_line);
            s_len = 0;
            con_puts("> ");
        } else if (c == 8 || c == 127) {
            if (s_len) { s_len--; con_puts("\b \b"); }
        } else if (c >= 32 && c < 127 && s_len < sizeof(s_line) - 1u) {
            char echo[2] = { (char)c, 0 };
            s_line[s_len++] = (char)c;
            con_puts(echo);
        }
    }
}
