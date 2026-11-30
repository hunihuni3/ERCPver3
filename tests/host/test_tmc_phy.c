/* PC test of the runtime TMC2209 UART engine (slave/drv/tmc_phy.c): the bit timing that
 * the step interrupt provides on the real board is driven here tick by tick against
 * simulated TMC2209 drivers on one shared wire.
 *
 * The driver model is the one from the board self-test (pinta_diag_src, host_test/
 * tmc_sim_test.c): it decodes the MCU waveform from its edge times, measures the baud
 * rate from the sync byte like the real chip, and answers with its own waveform.
 * Time unit: 1/16 of a step tick, so replies can arrive at any phase between samples.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tmc_phy.h"
#include "tmc_uart.h"

#define SUB     16u                     /* time units per step tick */
#define MAXTR   4096
#define SET_V   0x00000004u             /* fake BSRR values */
#define CLR_V   0x00040000u
#define IDR_BIT 0x00000004u

typedef struct { uint32_t t; int lvl; } tr_t;

static uint32_t g_t;
static int g_mcu = 1;
static tr_t g_log[MAXTR];
static int g_nlog;
static volatile uint32_t g_bsrr, g_idr;
static int g_stuck_low;

typedef struct {
    int addr, present;
    uint32_t reg[128];
    int senddelay_bits;
    int idx;
    double bit;
    uint8_t byte[8]; int nbyte;
    tr_t out[512]; int nout;
    int corrupt_crc, wrong_baud_pct;
    double phase;                       /* extra reply delay, time units */
    int rx_ok, rx_bad;
} tmc_t;

static tmc_t g_tmc[4];
static int g_ntmc;

static int mcu_level_at(double x)
{
    int lvl = 1;
    for (int i = 0; i < g_nlog && (double)g_log[i].t <= x; i++) lvl = g_log[i].lvl;
    return lvl;
}

static int out_level_at(const tmc_t *m, uint32_t t)
{
    int lvl = 1;
    for (int i = 0; i < m->nout && m->out[i].t <= t; i++) lvl = m->out[i].lvl;
    return lvl;
}

static void emit_reply(tmc_t *m, double t0, const uint8_t *d, int n)
{
    double bit = m->bit * (100 + m->wrong_baud_pct) / 100.0;
    m->nout = 0;
    double t = t0;
    int cur = 1;
    for (int i = 0; i < n; i++) {
        int bits[10];
        bits[0] = 0;
        for (int k = 0; k < 8; k++) bits[1 + k] = (d[i] >> k) & 1;
        bits[9] = 1;
        for (int k = 0; k < 10; k++) {
            if (bits[k] != cur) { m->out[m->nout].t = (uint32_t)(t + 0.5); m->out[m->nout].lvl = bits[k]; m->nout++; cur = bits[k]; }
            t += bit;
        }
    }
}

static void tmc_poll(tmc_t *m, uint32_t t)
{
    if (!m->present) return;
    for (;;) {
        int i = m->idx;
        while (i < g_nlog && g_log[i].lvl != 0) i++;
        if (i >= g_nlog) return;
        double start = g_log[i].t;
        if (m->nbyte == 0) {        /* sync byte: measure the baud rate over 4 bits */
            int f = 0; double f3 = 0;
            for (int j = i; j < g_nlog; j++) if (g_log[j].lvl == 0 && ++f == 3) { f3 = g_log[j].t; break; }
            if (f < 3) return;
            m->bit = (f3 - start) / 4.0;
        }
        if ((double)t < start + 9.6 * m->bit) return;
        uint8_t b = 0;
        for (int k = 0; k < 8; k++) if (mcu_level_at(start + (1.5 + k) * m->bit)) b |= (uint8_t)(1u << k);
        int stop = mcu_level_at(start + 9.5 * m->bit);
        while (m->idx < g_nlog && (double)g_log[m->idx].t < start + 9.4 * m->bit) m->idx++;
        if (!stop) { m->rx_bad++; m->nbyte = 0; continue; }
        m->byte[m->nbyte++] = b;
        int need = (m->nbyte >= 3 && (m->byte[2] & 0x80)) ? 8 : 4;
        if (m->nbyte < 3 || m->nbyte < need) continue;
        int n = m->nbyte;
        m->nbyte = 0;
        if (m->byte[0] != 0x05 || tmc_crc(m->byte, n - 1) != m->byte[n - 1]) { m->rx_bad++; continue; }
        m->rx_ok++;
        if (m->byte[1] != m->addr) continue;
        uint8_t reg = m->byte[2] & 0x7F;
        if (n == 8) {
            uint32_t v = ((uint32_t)m->byte[3] << 24) | ((uint32_t)m->byte[4] << 16) | ((uint32_t)m->byte[5] << 8) | m->byte[6];
            m->reg[reg] = v;
            m->reg[TMC_REG_IFCNT] = (m->reg[TMC_REG_IFCNT] + 1) & 0xFF;
            if (reg == TMC_REG_SLAVECONF) {
                int sd = (v >> 8) & 0xF;
                m->senddelay_bits = sd < 2 ? 8 : (sd < 4 ? 24 : (sd < 6 ? 40 : 56));
            }
        } else {
            uint32_t v = m->reg[reg];
            uint8_t rp[8] = { 0x05, 0xFF, reg, (uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v, 0 };
            rp[7] = tmc_crc(rp, 7);
            if (m->corrupt_crc) rp[7] ^= 0x10;
            emit_reply(m, start + 10.0 * m->bit + m->senddelay_bits * m->bit + m->phase, rp, 8);
        }
    }
}

/* ---- hooks called by tmc_phy.c in a HOST_TEST build ---- */
static uint32_t g_ticks;                /* step ticks since the test started (never reset) */

uint32_t tmc_phy_host_ms(void)
{
    return g_ticks / 150u;              /* 150 step ticks per millisecond */
}

/* Take over a write to the fake BSRR register as the new MCU line level. */
static void apply_bsrr(void)
{
    int next = g_bsrr == SET_V ? 1 : (g_bsrr == CLR_V ? 0 : g_mcu);
    g_bsrr = 0;
    if (next != g_mcu) {
        g_mcu = next;
        if (g_nlog >= MAXTR) { fprintf(stderr, "log overflow\n"); exit(2); }
        g_log[g_nlog].t = g_t; g_log[g_nlog].lvl = next; g_nlog++;
    }
}

/* One step-interrupt tick. */
void tmc_phy_host_wait(void)
{
    apply_bsrr();                       /* a write made outside the interrupt (line release) */
    g_t += SUB;
    g_ticks++;
    int lvl = g_stuck_low ? 0 : g_mcu;
    for (int i = 0; i < g_ntmc; i++) {
        tmc_poll(&g_tmc[i], g_t);
        if (g_tmc[i].present) lvl &= out_level_at(&g_tmc[i], g_t);
    }
    g_idr = lvl ? IDR_BIT : 0u;
    tmc_phy_tick();
    apply_bsrr();
}

static void bus_reset(uint32_t t0)
{
    g_t = t0; g_mcu = 1; g_bsrr = 0; g_nlog = 0; g_ntmc = 0; g_stuck_low = 0;
    memset(g_tmc, 0, sizeof g_tmc);
}

static tmc_t *add_tmc(int addr, uint32_t ioin)
{
    tmc_t *m = &g_tmc[g_ntmc++];
    m->present = 1; m->addr = addr; m->senddelay_bits = 8;
    m->reg[TMC_REG_IOIN] = ioin; m->reg[TMC_REG_GCONF] = 0x00000101;
    return m;
}

static void compact(void)
{
    g_t += 20000;
    for (int i = 0; i < g_ntmc; i++) tmc_poll(&g_tmc[i], g_t);
    g_nlog = 0;
    for (int i = 0; i < g_ntmc; i++) { g_tmc[i].idx = 0; g_tmc[i].nout = 0; g_tmc[i].nbyte = 0; }
}

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

int main(void)
{
    tmc_phy_bind(0, &g_bsrr, SET_V, CLR_V, &g_idr, IDR_BIT);

    /* 1. writes and reads on a bus with three drivers, at every reply phase between samples */
    int n = 0;
    for (unsigned phase = 0; phase < SUB * TMC_PHY_TICKS_PER_BIT; phase += 5) {
        bus_reset(1000u + phase * 977u);
        tmc_t *m0 = add_tmc(0, 0x21000041u), *m1 = add_tmc(1, 0x21000045u), *m2 = add_tmc(2, 0x21000049u);
        m0->phase = m1->phase = m2->phase = phase;
        uint32_t v = 0;
        for (int ad = 0; ad < 4; ad++) {
            int e = tmc_rt_write(0, (uint8_t)ad, TMC_REG_SLAVECONF, 0x200);
            CHECK(e == TMC_OK, "write addr %d: %s", ad, tmc_errstr(e));
            compact();
        }
        CHECK(m0->senddelay_bits == 24 && m1->senddelay_bits == 24 && m2->senddelay_bits == 24, "SLAVECONF not taken");
        CHECK(m0->reg[TMC_REG_IFCNT] == 1, "IFCNT after one write: %u", (unsigned)m0->reg[TMC_REG_IFCNT]);
        int e = tmc_rt_read(0, 0, TMC_REG_IOIN, &v); compact();
        CHECK(e == TMC_OK && v == 0x21000041u, "read addr 0 (phase %u): %s %08X", phase, tmc_errstr(e), (unsigned)v);
        e = tmc_rt_read(0, 1, TMC_REG_IOIN, &v); compact();
        CHECK(e == TMC_OK && v == 0x21000045u, "read addr 1 (phase %u): %s %08X", phase, tmc_errstr(e), (unsigned)v);
        e = tmc_rt_read(0, 2, TMC_REG_IOIN, &v); compact();
        CHECK(e == TMC_OK && v == 0x21000049u, "read addr 2 (phase %u): %s %08X", phase, tmc_errstr(e), (unsigned)v);
        e = tmc_rt_read(0, 3, TMC_REG_IOIN, &v); compact();
        CHECK(e == TMC_NO_REPLY, "empty address must give no reply, got %s", tmc_errstr(e));
        m1->reg[0x01] = 0x00000005u;                     /* GSTAT: reset + undervoltage */
        e = tmc_rt_read(0, 1, 0x01, &v); compact();
        CHECK(e == TMC_OK && v == 5u, "GSTAT read: %s %u", tmc_errstr(e), (unsigned)v);
        m2->reg[0x6F] = 0xA5C3F00Fu;                     /* awkward bit pattern */
        e = tmc_rt_read(0, 2, 0x6F, &v); compact();
        CHECK(e == TMC_OK && v == 0xA5C3F00Fu, "pattern read: %s %08X", tmc_errstr(e), (unsigned)v);
        CHECK(m0->rx_bad == 0 && m1->rx_bad == 0 && m2->rx_bad == 0, "a driver saw a malformed datagram");
        n++;
    }
    printf("%d reply phases exercised at %u ticks per bit\n", n, (unsigned)TMC_PHY_TICKS_PER_BIT);

    /* 2. error paths */
    {
        uint32_t v = 0;
        bus_reset(1000); tmc_t *m = add_tmc(0, 0x21000041u); m->corrupt_crc = 1;
        int e = tmc_rt_read(0, 0, TMC_REG_IOIN, &v);
        CHECK(e == TMC_CRC, "corrupted reply must give CRC error, got %s", tmc_errstr(e));

        bus_reset(1000); add_tmc(0, 0x21000041u); add_tmc(0, 0x2100004Du);  /* two drivers, one address */
        e = tmc_rt_read(0, 0, TMC_REG_IOIN, &v);
        CHECK(e != TMC_OK, "address collision must not read OK (got %08X)", (unsigned)v);
        printf("collision reads as: %s\n", tmc_errstr(e));

        bus_reset(1000); g_stuck_low = 1;
        e = tmc_rt_read(0, 0, TMC_REG_IOIN, &v);
        CHECK(e == TMC_STUCK_LOW, "line held low: %s", tmc_errstr(e));

        for (int pct = -3; pct <= 3; pct += 6) {        /* driver clock 3 % off */
            bus_reset(1000); m = add_tmc(0, 0x21000041u); m->wrong_baud_pct = pct;
            e = tmc_rt_read(0, 0, TMC_REG_IOIN, &v);
            CHECK(e == TMC_OK && v == 0x21000041u, "reply baud %+d %%: %s", pct, tmc_errstr(e));
        }

        e = tmc_rt_read(1, 0, TMC_REG_IOIN, &v);        /* bus never bound */
        CHECK(e != TMC_OK, "unbound bus must fail");
    }

    printf(fails ? "test_tmc_phy: %d FAILURES\n" : "test_tmc_phy: all checks passed\n", fails);
    return fails ? 1 : 0;
}
