/* Event log: the motion interrupt stores numbers, the main loop prints the text.
 * Nothing in an interrupt ever waits for the serial port. Messages follow the
 * prototype's console texts where one existed. */
#include "bsp.h"
#include "hw_if.h"
#include "motion.h"
#include "app.h"

#define EV_SIZE 64u     /* power of two */

typedef struct { uint8_t code; int32_t a, b, c; } Event;

static Event s_ev[EV_SIZE];
static volatile uint32_t s_head, s_tail;
static volatile uint32_t s_lost;

void ev_post(uint8_t code, int32_t a, int32_t b, int32_t c)
{
    uint32_t next = (s_head + 1u) & (EV_SIZE - 1u);
    if (next == s_tail) {
        s_lost++;
        return;
    }
    s_ev[s_head] = (Event){ code, a, b, c };
    s_head = next;
}

const char *app_state_name(AppState st)
{
    switch (st) {
    case ST_BOOT:      return "BOOT";
    case ST_STANDBY:   return "STANDBY (just programmed: press reset or cycle power to start)";
    case ST_WAIT_HOME: return "WAIT_HOME (motors off: press the homing button on SW5 or type 'home')";
    case ST_HOMING:    return "HOMING";
    case ST_RUN:       return "RUN";
    case ST_LINK_HOLD: return "LINK_HOLD (master link down: stopped, holding position)";
    case ST_FAULT:     return "FAULT (all drivers off: reset button or power cycle to restart)";
    case ST_JOG:       return "JOG";
    default:           return "?";
    }
}

const char *fault_name(uint8_t code)
{
    switch (code) {
    case FAULT_NONE:           return "none";
    case FAULT_HOMING:         return "homing failed";
    case FAULT_DRIVER_RESET:   return "driver reported reset or error";
    case FAULT_DRIVER_MISSING: return "enabled axis has no working driver";
    case FAULT_CLOCK:          return "8 MHz crystal / PLL did not start";
    case FAULT_WATCHDOG_RESET: return "previous run ended in a watchdog or fault reset";
    default:                   return "?";
    }
}

static const char *enc4_mode_name(int32_t selected)
{
    switch (selected) {
    case SEL_M4:            return "M4";
    case SEL_M5:            return "M5";
    case SEL_M4_M5_COUPLED: return "M4_M5_COUPLED";
    default:                return "UNKNOWN";
    }
}

static void print_event(const Event *e)
{
    long a = e->a, b = e->b, c = e->c;
    switch (e->code) {
    case EV_STATE:   con_printf("STATE: %s\n", app_state_name((AppState)e->a)); break;
    case EV_FAULT:
        con_printf("FAULT: %s", fault_name((uint8_t)e->a));
        if (e->a == FAULT_HOMING) con_printf(" - %s (%ld)", home_status_name((HomeStatus)e->b), b);
        if (e->c >= 0) con_printf(" - M%ld", c + 1);
        con_printf("\nALL DRIVERS OFF\n");
        break;
    case EV_LINK_UP:   con_printf("LINK UP (master boot id %ld)\n", a); break;
    case EV_LINK_DOWN: con_printf("LINK DOWN: no valid frame for %u ms; motion stopped, position held\n",
                                  (unsigned)LINK_TIMEOUT_MS); break;
    case EV_IMPLAUSIBLE: con_printf("MASTER ENC%ld: jump of %ld counts in one frame ignored\n", a, b); break;
    case EV_HOME_BUTTON: con_printf("HOMING BUTTON PRESSED\n"); break;
    case EV_HOME_START:  con_printf("HOMING START\n"); break;
    case EV_M12_FIRST:   con_printf("M%ld HOME first stop after %ld steps\n", a + 1, b); break;
    case EV_M12_SECOND:  con_printf("M%ld HOME span=%ld counts, second search %ld steps\n", a + 1, b, c); break;
    case EV_M12_HOME:
        con_printf("M%ld HOME hard=[%ld,%ld] safe=[%ld,%ld]\n", a + 1, b, c,
                   (long)m12_limit[e->a].min_count, (long)m12_limit[e->a].max_count);
        break;
    case EV_M12_LIMIT: con_printf("M%ld %s LIMIT pos=%ld\n", a + 1, e->b ? "MAX" : "MIN", c); break;
    case EV_M3_ENDSTOP: con_printf("M3 HOME ENDSTOP seek_steps=%ld backoff=%ld\n", a, b); break;
    case EV_M3_BACKOFF_START: con_printf("M3 HOME BACKOFF START start=%ld max=%ld\n", a, b); break;
    case EV_M3_RELEASED: con_printf("M3 HOME ENDSTOP RELEASED step=%ld\n", a); break;
    case EV_M3_BACKOFF_DONE: con_printf("M3 HOME BACKOFF DONE steps=%ld release_step=%ld raw=%ld\n", a, b, c); break;
    case EV_M3_BACKOFF_STALL: con_printf("M3 HOME BACKOFF STALL steps=%ld raw=%ld\n", a, b); break;
    case EV_M3_NO_ENDSTOP: con_printf("M3 HOME NO ENDSTOP seek_steps=%ld raw=%ld\n", a, b); break;
    case EV_M3_HOME_OK: con_printf("M3 HOME OK lower=ENDSTOP upper=MECHANICAL origin=0\n"); break;
    case EV_M3_MIN_ENDSTOP: con_printf("M3 MIN ENDSTOP lower_steps=%ld\n", a); break;
    case EV_M3_POS: con_printf("M3 POS current_steps=%ld target_steps=%ld lag_steps=%ld\n", a, b, c); break;
    case EV_FEED_HOME_START:
        con_printf("FEEDER HOME START: target=%u rate=%u extra=%u; no travel limit\n",
                   (unsigned)M23_HOME_PASS_COUNT, (unsigned)M23_HOME_RATE_SPS, (unsigned)M2_HOME_EXTRA_STEPS);
        con_printf("FEEDER HOME INITIAL: M6=%s M7=%s; initial block not counted\n",
                   e->a ? "BLOCKED" : "CLEAR", e->b ? "BLOCKED" : "CLEAR");
        break;
    case EV_FEED_PASS: con_printf("M%ld HOME PASS %ld/%ld\n", a + 6, b, c); break;
    case EV_FEED_EXTRA_START: con_printf("M%ld EXTRA START: %ld steps%s\n", a + 6, b, e->c ? " STOP" : ""); break;
    case EV_FEED_EXTRA_DONE: con_printf("M%ld EXTRA COMPLETE: STOP\n", a + 6); break;
    case EV_FEED_HOME_DONE: con_printf("FEEDER HOME COMPLETE: five passes + extra steps; origins reset\n"); break;
    case EV_PEDAL:
        switch (e->a) {
        case 1:  con_printf("PEDAL R: FORWARD\n"); break;
        case -1: con_printf("PEDAL L: REVERSE\n"); break;
        case 0:  con_printf("PEDAL RELEASED: STOP\n"); break;
        case 2:  con_printf("PEDAL BOTH: STOP; release both to re-arm\n"); break;
        case 3:  con_printf("PEDAL ARMED\n"); break;
        default: con_printf("PEDAL HELD AT START: release both pedals to arm\n"); break;
        }
        break;
    case EV_CONTROL_START: con_printf("CONTROL START: KNOB1=M1 KNOB2=M2 LEVER=M3 INPUT4=%s\n", enc4_mode_name(e->a)); break;
    case EV_ENC4_MODE: con_printf("INPUT4 MODE: %s%s\n", enc4_mode_name(e->a), e->b ? " (coupled mode left on link loss)" : ""); break;
    case EV_GAIN: con_printf("GAIN: %ld %%\n", a); break;
    case EV_JOG_DONE:
        con_printf("JOG DONE M%ld: %ld steps", a + 1, b);
        if (axis_cfg[e->a].fb_enc >= 0)
            con_printf(", feedback encoder moved %ld counts (expect about %ld with correct sign)",
                       c, (long)(e->b * mot[e->a].dir_sign * HOME_RDEN / HOME_RNUM));
        con_printf("; driver off again\n");
        break;
    default: con_printf("EVENT %u: %ld %ld %ld\n", e->code, a, b, c); break;
    }
}

void events_print(void)
{
    static uint32_t reported_lost;
    while (s_tail != s_head) {
        Event e = s_ev[s_tail];
        s_tail = (s_tail + 1u) & (EV_SIZE - 1u);
        print_event(&e);
    }
    if (s_lost != reported_lost) {
        reported_lost = s_lost;
        con_printf("(%lu events lost: log buffer was full)\n", (unsigned long)reported_lost);
    }
}
