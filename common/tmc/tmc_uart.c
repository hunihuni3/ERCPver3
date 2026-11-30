/* Taken unchanged from the PINTA-E board self-test v0.2 (pinta_diag_src_1130_1345.zip,
 * common/tmc_uart.c). Using the same code for driver setup at boot means the self-test
 * exercises exactly this path on the real board. Do not edit here without also
 * re-checking the self-test. */
#include "tmc_uart.h"

/* CRC8, polynomial x^8 + x^2 + x + 1, bytes processed LSB first (TMC2209 datasheet). */
uint8_t tmc_crc(const uint8_t *d, int n)
{
    uint8_t crc = 0;
    for (int i = 0; i < n; i++) {
        uint8_t b = d[i];
        for (int k = 0; k < 8; k++) {
            if ((crc >> 7) ^ (b & 1u)) crc = (uint8_t)((crc << 1) ^ 0x07u);
            else crc = (uint8_t)(crc << 1);
            b >>= 1;
        }
    }
    return crc;
}

static void wait_until(const tmc_io_t *io, uint32_t t)
{
    while ((int32_t)(io->now(io->ctx) - t) < 0) {}
}

/* The line must be idle (high) for 16 bit times before a datagram starts. */
static int wait_idle(const tmc_io_t *io)
{
    uint32_t start = io->now(io->ctx);
    uint32_t high_since = start;
    for (;;) {
        uint32_t t = io->now(io->ctx);
        if (!io->get(io->ctx)) high_since = t;
        if ((uint32_t)(t - high_since) >= 16u * io->bit) return TMC_OK;
        if ((uint32_t)(t - start) >= 400u * io->bit) return TMC_STUCK_LOW;
    }
}

static void tx_bytes(const tmc_io_t *io, const uint8_t *d, int n)
{
    uint32_t t = io->now(io->ctx);
    for (int i = 0; i < n; i++) {
        uint8_t b = d[i];
        io->set(io->ctx, 0); /* start bit */
        t += io->bit;
        wait_until(io, t);
        for (int k = 0; k < 8; k++) { /* data, LSB first */
            io->set(io->ctx, b & 1);
            b >>= 1;
            t += io->bit;
            wait_until(io, t);
        }
        io->set(io->ctx, 1); /* stop bit */
        t += io->bit;
        wait_until(io, t);
    }
}

static int rx_byte(const tmc_io_t *io, uint32_t timeout, uint8_t *out)
{
    uint32_t t0 = io->now(io->ctx);
    while (io->get(io->ctx)) {
        if ((uint32_t)(io->now(io->ctx) - t0) > timeout) return TMC_NO_REPLY;
    }
    uint32_t t = io->now(io->ctx) + io->bit / 2; /* middle of the start bit */
    wait_until(io, t);
    if (io->get(io->ctx)) return TMC_FRAME;
    uint8_t b = 0;
    for (int k = 0; k < 8; k++) {
        t += io->bit;
        wait_until(io, t);
        if (io->get(io->ctx)) b |= (uint8_t)(1u << k);
    }
    t += io->bit;
    wait_until(io, t);
    if (!io->get(io->ctx)) return TMC_FRAME; /* stop bit must be high */
    *out = b;
    return TMC_OK;
}

int tmc_write(const tmc_io_t *io, uint8_t addr, uint8_t reg, uint32_t val)
{
    uint8_t d[8] = { 0x05, addr, (uint8_t)(reg | 0x80u), (uint8_t)(val >> 24), (uint8_t)(val >> 16),
                     (uint8_t)(val >> 8), (uint8_t)val, 0 };
    d[7] = tmc_crc(d, 7);
    int e = wait_idle(io);
    if (e) return e;
    tx_bytes(io, d, 8);
    return TMC_OK;
}

int tmc_read(const tmc_io_t *io, uint8_t addr, uint8_t reg, uint32_t *val)
{
    uint8_t rq[4] = { 0x05, addr, (uint8_t)(reg & 0x7Fu), 0 };
    uint8_t rp[8];
    rq[3] = tmc_crc(rq, 3);
    int e = wait_idle(io);
    if (e) return e;
    tx_bytes(io, rq, 4);
    for (int i = 0; i < 8; i++) {
        e = rx_byte(io, (i == 0 ? 120u : 20u) * io->bit, &rp[i]);
        if (e == TMC_NO_REPLY && i > 0) return TMC_SHORT;
        if (e) return e;
    }
    if (rp[0] != 0x05 || rp[1] != 0xFF || rp[2] != (uint8_t)(reg & 0x7Fu)) return TMC_HDR;
    if (tmc_crc(rp, 7) != rp[7]) return TMC_CRC;
    *val = ((uint32_t)rp[3] << 24) | ((uint32_t)rp[4] << 16) | ((uint32_t)rp[5] << 8) | rp[6];
    return TMC_OK;
}

int tmc_send_read_request(const tmc_io_t *io, uint8_t addr, uint8_t reg)
{
    uint8_t rq[4] = { 0x05, addr, (uint8_t)(reg & 0x7Fu), 0 };
    rq[3] = tmc_crc(rq, 3);
    int e = wait_idle(io);
    if (e) return e;
    tx_bytes(io, rq, 4);
    return TMC_OK;
}

const char *tmc_errstr(int e)
{
    switch (e) {
    case TMC_OK: return "ok";
    case TMC_NO_REPLY: return "no reply";
    case TMC_SHORT: return "reply cut short";
    case TMC_FRAME: return "framing error";
    case TMC_HDR: return "bad reply header";
    case TMC_CRC: return "CRC error";
    case TMC_STUCK_LOW: return "line stuck low";
    default: return "?";
    }
}
