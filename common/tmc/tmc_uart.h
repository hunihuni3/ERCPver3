/* Taken unchanged from the PINTA-E board self-test v0.2 (pinta_diag_src_1130_1345.zip,
 * common/tmc_uart.h). Using the same code for driver setup at boot means the self-test
 * exercises exactly this path on the real board. Do not edit here without also
 * re-checking the self-test. */
#ifndef TMC_UART_H
#define TMC_UART_H
/* TMC2209 single-wire UART, bit-banged. Hardware access goes through tmc_io_t so the same
 * code runs on the board and in the PC test with a simulated driver. */
#include <stdint.h>

typedef struct {
    void (*set)(void *ctx, int released); /* 1 = release the line (pull-up makes it high), 0 = pull low */
    int (*get)(void *ctx);                /* line level, 0 or 1 */
    uint32_t (*now)(void *ctx);           /* free-running counter, wraps at 2^32 */
    void *ctx;
    uint32_t bit;                         /* counter ticks per UART bit */
} tmc_io_t;

enum { TMC_OK = 0, TMC_NO_REPLY, TMC_SHORT, TMC_FRAME, TMC_HDR, TMC_CRC, TMC_STUCK_LOW };

#define TMC_REG_GCONF     0x00
#define TMC_REG_IFCNT     0x02
#define TMC_REG_SLAVECONF 0x03
#define TMC_REG_IOIN      0x06

/* IOIN bits of the TMC2209 */
#define TMC_IOIN_ENN      (1u << 0)
#define TMC_IOIN_MS1      (1u << 2)
#define TMC_IOIN_MS2      (1u << 3)
#define TMC_IOIN_PDN_UART (1u << 6)
#define TMC_IOIN_STEP     (1u << 7)
#define TMC_IOIN_DIR      (1u << 9)
#define TMC_IOIN_VERSION(v) ((uint8_t)((v) >> 24))

uint8_t tmc_crc(const uint8_t *d, int n);
int tmc_write(const tmc_io_t *io, uint8_t addr, uint8_t reg, uint32_t val);
int tmc_read(const tmc_io_t *io, uint8_t addr, uint8_t reg, uint32_t *val);
int tmc_send_read_request(const tmc_io_t *io, uint8_t addr, uint8_t reg); /* request only; the caller watches the line */
const char *tmc_errstr(int e);
#endif
