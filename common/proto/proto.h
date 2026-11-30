/* RS-485 link between the master (control box, red) and the slave (motor controller, green).
 *
 * 500 kbps, 8N1, full duplex. The master sends one INPUT frame every 2 ms; the slave
 * answers each INPUT with one STATUS frame. A slave never transmits unless addressed.
 *
 * Frame:  A5 5A | ADDR | TYPE | LEN | SEQ | payload[LEN] | CRC16 (low byte first)
 *   CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over ADDR..payload.
 *   All multi-byte fields are little-endian and are packed byte by byte (no struct casts).
 *
 * Encoders are sent as ACCUMULATED counts, never as deltas: a lost frame loses nothing,
 * the receiver simply sees a larger step on the next frame.
 *
 * This file is plain C with no hardware access; both firmwares and the PC tests use it.
 */
#ifndef PROTO_H
#define PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PROTO_VERSION        1u
#define PROTO_BAUD           500000u
#define PROTO_CYCLE_MS       2u
#define PROTO_SYNC0          0xA5u
#define PROTO_SYNC1          0x5Au
#define PROTO_ADDR_SLAVE1    1u
#define PROTO_TYPE_INPUT     0x01u      /* master -> slave */
#define PROTO_TYPE_STATUS    0x81u      /* slave -> master */
#define PROTO_MAX_PAYLOAD    96u
#define PROTO_OVERHEAD       8u         /* sync 2 + addr + type + len + seq + crc 2 */
#define PROTO_MAX_FRAME      (PROTO_MAX_PAYLOAD + PROTO_OVERHEAD)

#define PROTO_N_ENC          9          /* slots ENC1..ENC9 of the master board */
#define PROTO_N_ADC          12         /* ADC1..ADC12 of the master board */
#define PROTO_N_POS          7          /* M1..M7 */
#define PROTO_INPUT_LEN      72u
#define PROTO_STATUS_LEN     64u

#define PROTO_INF_FIRST      0x01u      /* master just started: receiver must resynchronise */

/* ---- INPUT payload (72 bytes) ----
 *  0 version      1 flags        2 buttons (u16, bit n = BUTTON n+1, 1 = pressed)
 *  4 enc_valid (u16, bit n = enc[n] is a connected, decoded encoder)
 *  6 master_ms (u16)             8 enc[9] (i32 each, accumulated counts)
 * 44 adc[12] (u16 each, 0..4095) 68 boot_id   69 ack_seq (last STATUS seq seen)
 * 70 reserved (2) */
typedef struct {
    uint8_t version;
    uint8_t flags;
    uint16_t buttons;
    uint16_t enc_valid;
    uint16_t master_ms;
    int32_t enc[PROTO_N_ENC];
    uint16_t adc[PROTO_N_ADC];
    uint8_t boot_id;
    uint8_t ack_seq;
} ProtoInput;

/* ---- STATUS payload (64 bytes) ----
 *  0 version      1 state        2 fault_code   3 fault_axis
 *  4 enabled      6 homed        8 moving      10 limits       (u16 axis masks, bit 0 = M1)
 * 12 home_m12    13 home_m3     14 feeder[2] (passes | finishing<<4 | done<<5)
 * 16 out_bits (u16, bit n = OUT n+1 on)     18 led_bits       19 ui
 * 20 homing_s (u16)             22 rx_err (u16)
 * 24 ack_seq     25 boot_id_seen 26 warn (u16)
 * 28 pos[7] (i32 each, microsteps)          56 reserved (4)   60 uptime_ms (u32) */
typedef struct {
    uint8_t version;
    uint8_t state;
    uint8_t fault_code;
    uint8_t fault_axis;
    uint16_t enabled;
    uint16_t homed;
    uint16_t moving;
    uint16_t limits;
    uint8_t home_m12;
    uint8_t home_m3;
    uint8_t feeder[2];
    uint16_t out_bits;
    uint8_t led_bits;
    uint8_t ui;
    uint16_t homing_s;
    uint16_t rx_err;
    uint8_t ack_seq;
    uint8_t boot_id_seen;
    uint16_t warn;
    int32_t pos[PROTO_N_POS];
    uint32_t uptime_ms;
} ProtoStatus;

typedef struct {
    uint8_t addr;
    uint8_t type;
    uint8_t seq;
    uint8_t len;
    uint8_t payload[PROTO_MAX_PAYLOAD];
} ProtoFrame;

/* Byte-stream parser. Tolerates any garbage between frames (the bus floats while the
 * master is in reset): after a bad header or CRC it rescans from the next byte, so a
 * false sync inside noise cannot swallow a real frame. */
typedef struct {
    uint8_t buf[PROTO_MAX_FRAME];
    uint16_t n;
    uint32_t crc_errors;
    uint32_t dropped_bytes;
} ProtoParser;

uint16_t crc16_ccitt(const uint8_t *data, size_t len);

/* Builds a complete frame in out (at least len + PROTO_OVERHEAD bytes). Returns its size. */
size_t proto_encode_frame(uint8_t *out, uint8_t addr, uint8_t type, uint8_t seq,
                          const uint8_t *payload, uint8_t len);

void proto_parser_init(ProtoParser *p);
void proto_parser_push(ProtoParser *p, uint8_t byte);
/* Returns true and fills *out when a complete, CRC-correct frame is available.
 * Call it in a loop after pushing bytes until it returns false. */
bool proto_parser_pop(ProtoParser *p, ProtoFrame *out);

void proto_pack_input(uint8_t payload[PROTO_INPUT_LEN], const ProtoInput *in);
bool proto_unpack_input(const uint8_t *payload, uint8_t len, ProtoInput *in);
void proto_pack_status(uint8_t payload[PROTO_STATUS_LEN], const ProtoStatus *st);
bool proto_unpack_status(const uint8_t *payload, uint8_t len, ProtoStatus *st);

#endif /* PROTO_H */
