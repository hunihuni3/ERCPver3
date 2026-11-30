/* PC test of the link protocol codec (common/proto), the same source both boards run. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "proto.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static uint32_t rng_state = 12345u;
static uint32_t rng(void)
{
    rng_state = rng_state * 1664525u + 1013904223u;
    return rng_state >> 8;
}

static int feed(ProtoParser *p, const uint8_t *d, size_t n, ProtoFrame *out, int max)
{
    int got = 0;
    for (size_t i = 0; i < n; i++) {
        proto_parser_push(p, d[i]);
        ProtoFrame f;
        while (proto_parser_pop(p, &f)) {
            if (got < max) out[got] = f;
            got++;
        }
    }
    return got;
}

int main(void)
{
    /* 1. CRC check value */
    CHECK(crc16_ccitt((const uint8_t *)"123456789", 9) == 0x29B1, "CRC-16/CCITT-FALSE check value");

    /* 2. INPUT round trip, including negative counts */
    ProtoInput in = {0}, in2;
    uint8_t pl[PROTO_MAX_PAYLOAD], frame[PROTO_MAX_FRAME];
    in.version = PROTO_VERSION;
    in.flags = PROTO_INF_FIRST;
    in.buttons = 0x0A05;
    in.enc_valid = 0x01E0;
    in.master_ms = 54321;
    for (int i = 0; i < PROTO_N_ENC; i++) in.enc[i] = (i % 2 ? -1 : 1) * (1000000 + 12345 * i);
    for (int i = 0; i < PROTO_N_ADC; i++) in.adc[i] = (uint16_t)(4095 - 300 * i);
    in.boot_id = 0x5C;
    in.ack_seq = 200;
    proto_pack_input(pl, &in);
    size_t n = proto_encode_frame(frame, PROTO_ADDR_SLAVE1, PROTO_TYPE_INPUT, 77, pl, PROTO_INPUT_LEN);
    CHECK(n == PROTO_INPUT_LEN + PROTO_OVERHEAD, "INPUT frame size %u", (unsigned)n);
    printf("INPUT frame %u bytes = %.2f ms at 500 kbps; STATUS frame %u bytes = %.2f ms\n",
           (unsigned)n, n * 10.0 / 500.0, (unsigned)(PROTO_STATUS_LEN + PROTO_OVERHEAD),
           (PROTO_STATUS_LEN + PROTO_OVERHEAD) * 10.0 / 500.0);

    ProtoParser ps;
    ProtoFrame out[8];
    proto_parser_init(&ps);
    CHECK(feed(&ps, frame, n, out, 8) == 1, "one frame expected");
    CHECK(out[0].addr == PROTO_ADDR_SLAVE1 && out[0].type == PROTO_TYPE_INPUT && out[0].seq == 77 &&
          out[0].len == PROTO_INPUT_LEN, "frame header");
    CHECK(proto_unpack_input(out[0].payload, out[0].len, &in2), "unpack input");
    CHECK(in2.buttons == in.buttons && in2.enc_valid == in.enc_valid && in2.master_ms == in.master_ms &&
          in2.boot_id == in.boot_id && in2.ack_seq == in.ack_seq && in2.flags == in.flags, "input scalars");
    CHECK(memcmp(in2.enc, in.enc, sizeof in.enc) == 0, "input encoders");
    CHECK(memcmp(in2.adc, in.adc, sizeof in.adc) == 0, "input adc");

    /* 3. STATUS round trip */
    ProtoStatus st = {0}, st2;
    st.version = PROTO_VERSION; st.state = 4; st.fault_code = 2; st.fault_axis = 0xFF;
    st.enabled = 0x7F; st.homed = 0x63; st.moving = 0x11; st.limits = 0x02;
    st.home_m12 = 8; st.home_m3 = 5; st.feeder[0] = 0x25; st.feeder[1] = 0x13;
    st.out_bits = 0x0003; st.led_bits = 1; st.ui = 0x0E; st.homing_s = 37; st.rx_err = 9;
    st.ack_seq = 77; st.boot_id_seen = 0x5C; st.warn = 0x8001; st.uptime_ms = 0xDEADBEEFu;
    for (int i = 0; i < PROTO_N_POS; i++) st.pos[i] = -5000 * i + 3;
    proto_pack_status(pl, &st);
    n = proto_encode_frame(frame, PROTO_ADDR_SLAVE1, PROTO_TYPE_STATUS, 1, pl, PROTO_STATUS_LEN);
    proto_parser_init(&ps);
    CHECK(feed(&ps, frame, n, out, 8) == 1, "one status frame");
    CHECK(proto_unpack_status(out[0].payload, out[0].len, &st2), "unpack status");
    CHECK(memcmp(&st, &st2, sizeof st) == 0, "status round trip");

    /* 4. wrong version and wrong length are rejected */
    pl[0] = PROTO_VERSION + 1;
    CHECK(!proto_unpack_status(pl, PROTO_STATUS_LEN, &st2), "version check");
    pl[0] = PROTO_VERSION;
    CHECK(!proto_unpack_status(pl, PROTO_STATUS_LEN - 1, &st2), "length check");

    /* 5. garbage before, between and after frames; every single-bit corruption is rejected */
    proto_pack_input(pl, &in);
    n = proto_encode_frame(frame, PROTO_ADDR_SLAVE1, PROTO_TYPE_INPUT, 5, pl, PROTO_INPUT_LEN);
    proto_parser_init(&ps);
    int total = 0;
    for (int round = 0; round < 2000; round++) {
        uint8_t junk[40];
        unsigned jn = rng() % 40;
        for (unsigned i = 0; i < jn; i++) junk[i] = (uint8_t)rng();
        if (round % 7 == 0 && jn >= 2) { junk[0] = PROTO_SYNC0; junk[1] = PROTO_SYNC1; }   /* false sync */
        total += feed(&ps, junk, jn, out, 8);   /* a frame delayed by a false sync completes here */
        total += feed(&ps, frame, n, out, 8);
    }
    /* A false sync directly before a frame can delay that frame until more bytes arrive
     * (on the real link: until the next frame, 2 ms later), but must never lose it.
     * Flush with idle bytes and count again. */
    uint8_t idle[PROTO_MAX_FRAME];
    memset(idle, 0xFF, sizeof idle);
    total += feed(&ps, idle, sizeof idle, out, 8);
    CHECK(total == 2000, "frames recovered from noise: %d of 2000", total);
    printf("noise test: %d of 2000 frames recovered, %lu CRC rejects, %lu bytes skipped\n",
           total, (unsigned long)ps.crc_errors, (unsigned long)ps.dropped_bytes);

    int accepted_corrupt = 0;
    for (size_t byte = 2; byte < n; byte++) {
        for (int bit = 0; bit < 8; bit++) {
            uint8_t bad[PROTO_MAX_FRAME];
            memcpy(bad, frame, n);
            bad[byte] ^= (uint8_t)(1u << bit);
            proto_parser_init(&ps);
            int got = feed(&ps, bad, n, out, 8);
            if (got && memcmp(out[0].payload, pl, PROTO_INPUT_LEN) != 0) accepted_corrupt++;
            if (got && (out[0].seq != 5 || out[0].type != PROTO_TYPE_INPUT || out[0].addr != PROTO_ADDR_SLAVE1))
                accepted_corrupt++;
        }
    }
    CHECK(accepted_corrupt == 0, "%d corrupted frames were accepted", accepted_corrupt);

    /* 6. two frames back to back, fed in odd-sized pieces */
    uint8_t two[2 * PROTO_MAX_FRAME];
    memcpy(two, frame, n);
    memcpy(two + n, frame, n);
    proto_parser_init(&ps);
    int got = 0;
    for (size_t off = 0; off < 2 * n;) {
        size_t chunk = 1 + rng() % 13;
        if (off + chunk > 2 * n) chunk = 2 * n - off;
        got += feed(&ps, two + off, chunk, out, 8);
        off += chunk;
    }
    CHECK(got == 2, "two frames in pieces: %d", got);

    printf(fails ? "test_proto: %d FAILURES\n" : "test_proto: all checks passed\n", fails);
    return fails ? 1 : 0;
}
