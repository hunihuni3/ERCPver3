/* TMC2209 set-up and supervision.
 *
 * Boot (before the timer interrupts start), with every ENABLE line high:
 *   1. SLAVECONF (SENDDELAY = 2) to addresses 0..3 of each bus. Mandatory when several
 *      drivers share one wire, and a write needs no reply, so it comes first.
 *   2. Read IOIN of every address: which drivers answer, version 0x21 expected.
 *   3. Find each socket's address by toggling that socket's DIR and STEP lines and
 *      watching which driver's IOIN follows. The address jumpers on the board do not
 *      match the manual on bus 2, so the address is measured, never assumed. A socket
 *      with no answer or more than one is not used.
 *   4. Configure M1..M7 sockets: GCONF, IHOLD_IRUN, CHOPCONF, clear GSTAT; verify by the
 *      write counter IFCNT and by reading GCONF back.
 * Only a socket that passed all of this can ever have its ENABLE line driven low.
 *
 * Register values are the prototype's (legacy/Core/Src/tmc2209_uart.c):
 *   GCONF: clear I_scale_analog, set en_SpreadCycle, pdn_disable, mstep_reg_select
 *          (0x1C4 from the reset value 0x101); IRUN from the current formula with
 *          0.11 ohm, IHOLD = IRUN / 2, IHOLDDELAY = 8; CHOPCONF read-modify-write with
 *          MRES = 1/16 and vsense = 0.
 */
#include "tmc2209.h"
#include "tmc_uart.h"
#include "tmc_phy.h"
#include "app_config.h"
#include "axis_config.h"
#include "hw_if.h"
#include "motion.h"

#define TMC_BOOT_BAUD 19200u    /* same as the board self-test */

TmcSocket tmc_sock[N_SOCKETS];

static tmc_io_t s_io[3];
static uint8_t s_found[3][4];
static uint8_t s_bus_dead[3];
static uint32_t s_mon_errors;

/* ---- line access for the blocking driver ---- */
static void line_set(void *c, int released) { pin_set((const PinCfg *)c, released); }
static int line_get(void *c) { return pin_get((const PinCfg *)c); }
static uint32_t line_now(void *c) { (void)c; return DWT->CYCCNT; }

static int read_retry(uint8_t bus, uint8_t addr, uint8_t reg, uint32_t *v)
{
    int e = TMC_NO_REPLY;
    for (int k = 0; k < 3; k++) {
        e = tmc_read(&s_io[bus], addr, reg, v);
        if (e == TMC_OK || e == TMC_STUCK_LOW)
            break;
    }
    return e;
}

/* ---- conversions (prototype) ---- */
static uint8_t microsteps_to_mres(uint16_t usteps)
{
    switch (usteps) {
        case 256: return 0;
        case 128: return 1;
        case 64:  return 2;
        case 32:  return 3;
        case 16:  return 4;
        case 8:   return 5;
        case 4:   return 6;
        case 2:   return 7;
        case 0:
        case 1:   return 8;
        default:  return 0xFFu;
    }
}

/*   I_rms = (CS+1)/32 * VFS / (Rsense + 0.02ohm) / sqrt(2)  */
static uint8_t current_ma_to_cs(uint16_t current_ma)
{
    float i_rms = (float)current_ma / 1000.0f;
    float denom = TMC2209_VFS_VOLTS /
                  ((TMC2209_RSENSE_OHMS + 0.02f) * 1.41421356f);
    float cs_f = (32.0f * i_rms / denom) - 1.0f;
    if (cs_f < 0.0f)  cs_f = 0.0f;
    if (cs_f > 31.0f) cs_f = 31.0f;
    return (uint8_t)(cs_f + 0.5f);
}

static uint32_t ihold_irun_value(uint16_t current_ma, uint8_t *irun_out, uint8_t *ihold_out)
{
    uint8_t irun  = current_ma_to_cs(current_ma);
    uint8_t ihold = (irun > 1) ? (uint8_t)(irun / 2) : irun; /* ~50% hold */
    uint8_t iholddelay = 8;
    if (irun_out) *irun_out = irun;
    if (ihold_out) *ihold_out = ihold;
    return ((uint32_t)(ihold & 0x1F)) |
           ((uint32_t)(irun  & 0x1F) << 8) |
           ((uint32_t)(iholddelay & 0x0F) << 16);
}

/* ---- step 3: which address follows this socket's DIR and STEP line? ---- */
static void map_socket(int s)
{
    const SocketPins *k = &board_socket[s];
    TmcSocket *t = &tmc_sock[s];
    uint8_t b = k->bus;
    int hit = -1, nhit = 0;

    t->dir_ok = 0;
    t->step_ok = 0;
    bpin_set(k->dir, 0);
    bpin_set(k->step, 0);
    for (uint8_t a = 0; a < 4; a++) {
        uint32_t lo = 0, hi = 0, lo2 = 0;
        if (!s_found[b][a])
            continue;
        if (read_retry(b, a, TMC_REG_IOIN, &lo) != TMC_OK)
            continue;
        bpin_set(k->dir, 1);
        HAL_Delay(1);
        int e = read_retry(b, a, TMC_REG_IOIN, &hi);
        bpin_set(k->dir, 0);
        HAL_Delay(1);
        if (e != TMC_OK || read_retry(b, a, TMC_REG_IOIN, &lo2) != TMC_OK)
            continue;
        if (!(lo & TMC_IOIN_DIR) && (hi & TMC_IOIN_DIR) && !(lo2 & TMC_IOIN_DIR)) {
            hit = a;
            nhit++;
            t->dir_ok = 1;
            t->ioin = lo;
            bpin_set(k->step, 1);
            HAL_Delay(1);
            e = read_retry(b, a, TMC_REG_IOIN, &hi);
            bpin_set(k->step, 0);
            HAL_Delay(1);
            if (e == TMC_OK && read_retry(b, a, TMC_REG_IOIN, &lo2) == TMC_OK &&
                (hi & TMC_IOIN_STEP) && !(lo2 & TMC_IOIN_STEP))
                t->step_ok = 1;
        }
    }
    t->addr = (int8_t)(nhit == 1 ? hit : (nhit == 0 ? -1 : -2));
}

/* ---- step 4: registers ---- */
static int configure_once(int s, uint16_t current_ma)
{
    TmcSocket *t = &tmc_sock[s];
    const tmc_io_t *io = &s_io[board_socket[s].bus];
    uint8_t a = (uint8_t)t->addr;
    uint32_t v = 0, ifcnt0 = 0, ifcnt1 = 0, gconf = 0, chopconf = 0;
    int e;

    uint8_t mres = microsteps_to_mres(MICROSTEP);
    if (mres == 0xFFu) { t->stage = 1; return TMC_HDR; }

    t->stage = 2;
    if (!(t->ioin & TMC_IOIN_ENN)) return TMC_HDR;      /* driver reports ENABLE low: refuse */
    if (TMC_IOIN_VERSION(t->ioin) != 0x21u) return TMC_HDR;

    t->stage = 3;
    if ((e = tmc_read(io, a, TMC_REG_GCONF, &gconf)) != TMC_OK) return e;
    if ((e = tmc_read(io, a, TMC_REG_IFCNT, &ifcnt0)) != TMC_OK) return e;

    /* GCONF fixups - must precede IHOLD_IRUN and CHOPCONF writes. */
    uint32_t gconf_new = gconf;
    gconf_new &= ~(1u << 0);     /* I_scale_analog   = 0: IRUN sets current, not VREF pot */
    gconf_new |=  (1u << 6);     /* pdn_disable      = 1: PDN_UART is the UART line */
    gconf_new |=  (1u << 7);     /* mstep_reg_select = 1: MRES from CHOPCONF, not MS1/MS2 */
    gconf_new |=  (1u << 2);     /* en_spreadcycle   = 1: as in the prototype */
    t->stage = 4;
    if ((e = tmc_write(io, a, TMC_REG_GCONF, gconf_new)) != TMC_OK) return e;

    t->stage = 5;
    if ((e = tmc_write(io, a, TMC_REG_IHOLD_IRUN,
                       ihold_irun_value(current_ma, &t->irun, &t->ihold))) != TMC_OK) return e;

    t->stage = 6;
    if ((e = tmc_read(io, a, TMC_REG_CHOPCONF, &chopconf)) != TMC_OK) return e;
    if (chopconf == 0)
        chopconf = (3u << 0) | (5u << 4) | (0u << 7) | (2u << 15);
    chopconf &= ~(0x0Fu << 24);                 /* clear MRES field [27:24] */
    chopconf |=  ((uint32_t)mres << 24);        /* set new MRES             */
    chopconf &= ~(1u << 17);                    /* VSENSE = 0, matches the current formula */
    if ((chopconf & 0x0Fu) == 0u)
        chopconf |= 3u;                         /* never write TOFF = 0: it switches the outputs off */
    if ((e = tmc_write(io, a, TMC_REG_CHOPCONF, chopconf)) != TMC_OK) return e;

    t->stage = 7;
    if ((e = tmc_write(io, a, TMC_REG_GSTAT, 0x07u)) != TMC_OK) return e;   /* clear reset/error flags */

    /* Verify: four writes must have been counted, and GCONF must read back as written. */
    t->stage = 8;
    if ((e = tmc_read(io, a, TMC_REG_IFCNT, &ifcnt1)) != TMC_OK) return e;
    if ((uint8_t)(ifcnt1 - ifcnt0) != 4u) return TMC_HDR;
    t->stage = 9;
    if ((e = tmc_read(io, a, TMC_REG_GCONF, &v)) != TMC_OK) return e;
    if ((v & 0xC5u) != 0xC4u) return TMC_HDR;
    t->gconf = v;
    t->stage = 10;
    if ((e = tmc_read(io, a, TMC_REG_CHOPCONF, &v)) != TMC_OK) return e;
    if (((v >> 24) & 0x0Fu) != mres || (v & 0x0Fu) == 0u) return TMC_HDR;
    t->chopconf = v;
    if (tmc_read(io, a, TMC_REG_GSTAT, &v) == TMC_OK)
        t->gstat = v;

    t->stage = 0;
    return TMC_OK;
}

void tmc_boot_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    board_all_drivers_off();
    for (int s = 0; s < N_SOCKETS; s++) {
        tmc_sock[s] = (TmcSocket){0};
        tmc_sock[s].addr = -1;
    }

    for (uint8_t b = 0; b < 3; b++) {
        const PinCfg *pin = &board_pins[board_tmc_bus_pin[b]];
        pin_set(pin, 1);
        s_io[b].set = line_set;
        s_io[b].get = line_get;
        s_io[b].now = line_now;
        s_io[b].ctx = (void *)(uintptr_t)pin;
        s_io[b].bit = SystemCoreClock / TMC_BOOT_BAUD;
        tmc_phy_bind(b, &pin->port->BSRR, 1u << pin->pin, 1u << (pin->pin + 16u),
                     &pin->port->IDR, 1u << pin->pin);

        s_bus_dead[b] = 0;
        if (!pin_get(pin)) {
            HAL_Delay(2);
            if (!pin_get(pin)) {            /* line low at rest: nothing can be read on this bus */
                s_bus_dead[b] = 1;
                for (int a = 0; a < 4; a++) s_found[b][a] = 0;
                continue;
            }
        }
        for (uint8_t a = 0; a < 4; a++)
            (void)tmc_write(&s_io[b], a, TMC_REG_SLAVECONF, 0x00000200u);   /* SENDDELAY = 2 */
        HAL_Delay(10);
        for (uint8_t a = 0; a < 4; a++) {
            uint32_t v = 0;
            s_found[b][a] = (uint8_t)(read_retry(b, a, TMC_REG_IOIN, &v) == TMC_OK);
        }
    }

    for (int s = 0; s < N_SOCKETS; s++)
        if (!s_bus_dead[board_socket[s].bus])
            map_socket(s);

    /* Configure the sockets that carry M1..M7 (M8..M10 are spare and never enabled). */
    for (int s = 0; s < N_AXES; s++) {
        TmcSocket *t = &tmc_sock[s];
        uint16_t ma = BRINGUP_CURRENT_MA ? (uint16_t)BRINGUP_CURRENT_MA : axis_cfg[s].run_ma;
        if (t->addr < 0 || !t->dir_ok || !t->step_ok)
            continue;
        for (uint32_t attempt = 1u; attempt <= TMC_INIT_RETRIES; attempt++) {
            t->err = (uint8_t)configure_once(s, ma);
            if (t->err == TMC_OK) {
                t->configured = 1;
                break;
            }
            HAL_Delay(TMC_INIT_RETRY_DELAY_MS);
        }
    }
}

bool tmc_ready(uint8_t socket)
{
    return socket < N_SOCKETS && tmc_sock[socket].configured;
}

void tmc_print_table(void)
{
    con_printf("TMC2209 drivers (address found by toggling each socket's DIR/STEP, ENABLE stays off)\n");
    for (int b = 0; b < 3; b++)
        con_printf("  bus %d: %s  answering addresses: %s%s%s%s\n", b + 1,
                   s_bus_dead[b] ? "LINE LOW AT REST" : "ok",
                   s_found[b][0] ? "0 " : "", s_found[b][1] ? "1 " : "",
                   s_found[b][2] ? "2 " : "", s_found[b][3] ? "3 " : "");
    for (int s = 0; s < N_SOCKETS; s++) {
        const SocketPins *k = &board_socket[s];
        const TmcSocket *t = &tmc_sock[s];
        con_printf("  %-3s socket %-3s plug %-3s bus %d: ", k->motor, k->socket, k->connector, k->bus + 1);
        if (t->addr == -1) {
            con_printf("no driver\n");
        } else if (t->addr == -2) {
            con_printf("AMBIGUOUS (several addresses follow this DIR line) - not used\n");
        } else if (s >= N_AXES) {
            con_printf("addr %d, spare socket, not configured\n", t->addr);
        } else if (t->configured) {
            con_printf("addr %d READY  IRUN %u IHOLD %u GCONF 0x%03lx CHOPCONF 0x%08lx GSTAT %lu%s\n",
                       t->addr, t->irun, t->ihold, (unsigned long)t->gconf,
                       (unsigned long)t->chopconf, (unsigned long)t->gstat,
                       axis_cfg[s].enabled ? "" : "  (axis disabled in axis_config.c)");
        } else {
            con_printf("addr %d NOT READY  DIR %s STEP %s  failed at step %u: %s\n", t->addr,
                       t->dir_ok ? "ok" : "FAIL", t->step_ok ? "ok" : "FAIL",
                       t->stage, tmc_errstr(t->err));
        }
    }
    /* No waiting here: this is also a console command, and the watchdog is running. */
}

/* ---- runtime supervision ---- */
#if TMC_RUNTIME_MONITOR
static uint32_t s_mon_last_ms;
static uint8_t s_mon_next;

/* One GSTAT read per period, round-robin over the drivers that are powered. A driver
 * that reports "reset" has lost its configuration and would run on its power-on
 * defaults (current from the module's potentiometer): everything is switched off. */
void tmc_monitor_poll(void)
{
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - s_mon_last_ms) < TMC_MONITOR_PERIOD_MS)
        return;
    s_mon_last_ms = now;

    AppState st = supervisor_state();
    if (st != ST_RUN && st != ST_LINK_HOLD)
        return;

    for (uint8_t n = 0; n < N_AXES; n++) {
        uint8_t ax = (uint8_t)((s_mon_next + n) % N_AXES);
        if (!motor_ready[ax] || !tmc_sock[ax].configured)
            continue;
        s_mon_next = (uint8_t)(ax + 1u);

        uint32_t v = 0;
        int e = tmc_rt_read(board_socket[ax].bus, (uint8_t)tmc_sock[ax].addr, TMC_REG_GSTAT, &v);
        if (e != TMC_OK) {
            s_mon_errors++;                     /* a failed read alone is not a fault */
            return;
        }
        tmc_sock[ax].gstat = v;
        if (v & 0x03u)                          /* reset or driver error (overtemperature, short) */
            supervisor_request_fault(FAULT_DRIVER_RESET, ax);
        return;
    }
}
#else
void tmc_monitor_poll(void) { }
#endif

uint32_t tmc_monitor_errors(void)
{
    return s_mon_errors;
}

/* ---- current change while stationary (homing touch current) ---- */
static volatile uint8_t s_cur_pending, s_cur_ax, s_cur_ok;
static volatile uint16_t s_cur_ma;

void hw_current_request(uint8_t ax, uint16_t ma)
{
    s_cur_ax = ax;
    s_cur_ma = ma;
    s_cur_ok = 0;
    s_cur_pending = 1;
}

bool hw_current_busy(void) { return s_cur_pending != 0u; }
bool hw_current_ok(void)   { return s_cur_ok != 0u; }

/* Main-loop side of hw_current_request(). */
void tmc_current_service(void);
void tmc_current_service(void)
{
    if (!s_cur_pending)
        return;
    uint8_t ax = s_cur_ax;
    uint8_t ok = 0;
#if TMC_RUNTIME_MONITOR
    if (ax < N_AXES && tmc_sock[ax].configured) {
        uint8_t bus = board_socket[ax].bus, a = (uint8_t)tmc_sock[ax].addr;
        uint32_t c0 = 0, c1 = 0;
        uint8_t irun = 0, ihold = 0;
        if (tmc_rt_read(bus, a, TMC_REG_IFCNT, &c0) == TMC_OK &&
            tmc_rt_write(bus, a, TMC_REG_IHOLD_IRUN, ihold_irun_value(s_cur_ma, &irun, &ihold)) == TMC_OK &&
            tmc_rt_read(bus, a, TMC_REG_IFCNT, &c1) == TMC_OK &&
            (uint8_t)(c1 - c0) == 1u) {
            tmc_sock[ax].irun = irun;
            tmc_sock[ax].ihold = ihold;
            ok = 1;
        }
    }
#endif
    s_cur_ok = ok;
    s_cur_pending = 0;
}
