#include "tmc_phy.h"
#include "tmc_uart.h"

#ifdef HOST_TEST
uint32_t tmc_phy_host_ms(void);
void tmc_phy_host_wait(void);
#define PHY_MS()    tmc_phy_host_ms()
#define PHY_WAIT()  tmc_phy_host_wait()
#else
uint32_t HAL_GetTick(void);
#define PHY_MS()    HAL_GetTick()
#define PHY_WAIT()  do { } while (0)
#endif

/* Make sure every field written before a state change really is in memory before the
 * interrupt can see the new state (the compiler does not know about the interrupt). */
#ifdef _MSC_VER
#define PHY_BARRIER() do { } while (0)
#else
#define PHY_BARRIER() __asm volatile ("" : : : "memory")
#endif

enum { PS_IDLE = 0, PS_WAIT_BUS, PS_TX, PS_RX_WAIT, PS_RX_BYTE, PS_DONE };

#define BIT             TMC_PHY_TICKS_PER_BIT
#define BUS_IDLE_TICKS  (16u * BIT)     /* line must rest high this long before a datagram */
#define BUS_STUCK_TICKS (400u * BIT)
#define FIRST_TIMEOUT   (120u * BIT)    /* reply start (the driver waits SENDDELAY first) */
#define NEXT_TIMEOUT    (20u * BIT)

typedef struct {
    volatile uint32_t *bsrr;
    uint32_t set, clr;
    const volatile uint32_t *idr;
    uint32_t mask;
} PhyLine;

static PhyLine s_line[3];

static struct {
    volatile uint8_t state;
    volatile uint8_t result;
    const PhyLine *line;
    uint8_t tx[8];
    uint8_t tx_len;
    uint8_t rx_want;
    uint8_t rx[8];
    uint8_t rx_n;
    uint8_t byte_i;
    uint8_t bit_i;
    uint8_t cur;
    uint16_t sub;
    uint32_t timer;
    uint32_t idle;
} p;

void tmc_phy_bind(uint8_t bus, volatile uint32_t *bsrr, uint32_t set, uint32_t clr,
                  const volatile uint32_t *idr, uint32_t mask)
{
    s_line[bus].bsrr = bsrr;
    s_line[bus].set = set;
    s_line[bus].clr = clr;
    s_line[bus].idr = idr;
    s_line[bus].mask = mask;
}

/* Called from the step interrupt every tick. Open-drain line: "set" releases it. */
void tmc_phy_tick(void)
{
    if (p.state == PS_IDLE || p.state == PS_DONE)
        return;

    const PhyLine *l = p.line;
    int level = (*l->idr & l->mask) != 0u;

    switch (p.state) {
    case PS_WAIT_BUS:
        if (!level) {
            p.idle = 0;
        } else if (++p.idle >= BUS_IDLE_TICKS) {
            p.byte_i = 0;
            p.bit_i = 0;
            p.sub = 0;
            p.state = PS_TX;
        }
        if (++p.timer >= BUS_STUCK_TICKS && p.state == PS_WAIT_BUS) {
            p.result = TMC_STUCK_LOW;
            p.state = PS_DONE;
        }
        break;

    case PS_TX:
        if (p.sub == 0u) {
            int out;
            if (p.bit_i == 0u) out = 0;                                         /* start bit */
            else if (p.bit_i <= 8u) out = (p.tx[p.byte_i] >> (p.bit_i - 1u)) & 1;  /* LSB first */
            else out = 1;                                                       /* stop bit */
            *l->bsrr = out ? l->set : l->clr;
        }
        if (++p.sub >= BIT) {
            p.sub = 0;
            if (++p.bit_i >= 10u) {
                p.bit_i = 0;
                if (++p.byte_i >= p.tx_len) {
                    if (p.rx_want) {
                        p.rx_n = 0;
                        p.timer = FIRST_TIMEOUT;
                        p.state = PS_RX_WAIT;
                    } else {
                        p.result = TMC_OK;
                        p.state = PS_DONE;
                    }
                }
            }
        }
        break;

    case PS_RX_WAIT:
        if (!level) {                       /* falling edge: start bit */
            p.sub = 0;
            p.cur = 0;
            p.state = PS_RX_BYTE;
        } else if (--p.timer == 0u) {
            p.result = (p.rx_n == 0u) ? TMC_NO_REPLY : TMC_SHORT;
            p.state = PS_DONE;
        }
        break;

    case PS_RX_BYTE:
        p.sub++;
        if (p.sub == BIT / 2u) {            /* middle of the start bit */
            if (level) {
                p.result = TMC_FRAME;
                p.state = PS_DONE;
            }
        } else if (p.sub >= BIT + BIT / 2u && ((p.sub - BIT / 2u) % BIT) == 0u) {
            uint16_t k = (uint16_t)((p.sub - BIT / 2u) / BIT - 1u);     /* 0..7 data, 8 stop */
            if (k < 8u) {
                if (level)
                    p.cur |= (uint8_t)(1u << k);
            } else if (!level) {
                p.result = TMC_FRAME;       /* stop bit must be high */
                p.state = PS_DONE;
            } else {
                p.rx[p.rx_n++] = p.cur;
                if (p.rx_n >= p.rx_want) {
                    p.result = TMC_OK;
                    p.state = PS_DONE;
                } else {
                    p.timer = NEXT_TIMEOUT;
                    p.state = PS_RX_WAIT;
                }
            }
        }
        break;

    default:
        break;
    }
}

static int transfer(uint8_t bus, const uint8_t *tx, uint8_t tx_len, uint8_t rx_want)
{
    if (bus > 2u || s_line[bus].bsrr == 0)
        return TMC_NO_REPLY;

    p.state = PS_IDLE;
    p.line = &s_line[bus];
    for (uint8_t i = 0; i < tx_len; i++)
        p.tx[i] = tx[i];
    p.tx_len = tx_len;
    p.rx_want = rx_want;
    p.rx_n = 0;
    p.idle = 0;
    p.timer = 0;
    p.result = TMC_NO_REPLY;
    *p.line->bsrr = p.line->set;            /* released */
    PHY_BARRIER();
    p.state = PS_WAIT_BUS;                  /* written last: the interrupt takes over */

    uint32_t t0 = PHY_MS();
    while (p.state != PS_DONE) {
        PHY_WAIT();
        if ((uint32_t)(PHY_MS() - t0) > 100u) {     /* step interrupt not running */
            p.state = PS_IDLE;
            *p.line->bsrr = p.line->set;
            return TMC_NO_REPLY;
        }
    }
    p.state = PS_IDLE;
    *p.line->bsrr = p.line->set;
    return p.result;
}

int tmc_rt_write(uint8_t bus, uint8_t addr, uint8_t reg, uint32_t value)
{
    uint8_t d[8] = { 0x05, addr, (uint8_t)(reg | 0x80u), (uint8_t)(value >> 24),
                     (uint8_t)(value >> 16), (uint8_t)(value >> 8), (uint8_t)value, 0 };
    d[7] = tmc_crc(d, 7);
    return transfer(bus, d, 8, 0);
}

int tmc_rt_read(uint8_t bus, uint8_t addr, uint8_t reg, uint32_t *value)
{
    uint8_t rq[4] = { 0x05, addr, (uint8_t)(reg & 0x7Fu), 0 };
    rq[3] = tmc_crc(rq, 3);
    int e = transfer(bus, rq, 4, 8);
    if (e != TMC_OK)
        return e;
    if (p.rx[0] != 0x05u || p.rx[1] != 0xFFu || p.rx[2] != (uint8_t)(reg & 0x7Fu))
        return TMC_HDR;
    if (tmc_crc(p.rx, 7) != p.rx[7])
        return TMC_CRC;
    *value = ((uint32_t)p.rx[3] << 24) | ((uint32_t)p.rx[4] << 16) |
             ((uint32_t)p.rx[5] << 8) | p.rx[6];
    return TMC_OK;
}
