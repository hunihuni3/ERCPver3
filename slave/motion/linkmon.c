/* Master link supervision and input conditioning.
 *
 * - The link counts as up after LINK_UP_FRAMES valid INPUT frames in a row, and as down
 *   after LINK_TIMEOUT_MS without one.
 * - Encoders arrive as accumulated counts; this module turns them into per-frame deltas.
 *   Whenever the reference is doubtful (link just came up, master restarted, master says
 *   FIRST) the deltas are dropped and the reference restarts, so input made while the
 *   link was down never moves a motor afterwards.
 * - A delta too large to come from a hand in one frame is dropped as well.
 */
#include <string.h>
#include "motion.h"
#include "hw_if.h"

static ProtoParser s_parser;
static LinkIn s_in;
static int32_t s_prev_enc[PROTO_N_ENC];
static uint32_t s_last_rx_ms;
static uint32_t s_seen_crc_errors;
static uint8_t s_good;
static uint8_t s_need_resync;
static uint8_t s_boot_id, s_have_boot;
static uint8_t s_reply_due, s_reply_seq;
static uint16_t s_bad_frames;

void link_init(void)
{
    proto_parser_init(&s_parser);
    memset(&s_in, 0, sizeof(s_in));
    memset(s_prev_enc, 0, sizeof(s_prev_enc));
    s_last_rx_ms = 0;
    s_seen_crc_errors = 0;
    s_good = 0;
    s_need_resync = 1;
    s_have_boot = 0;
    s_reply_due = 0;
    s_bad_frames = 0;
}

static void on_input(const ProtoInput *pi, uint8_t seq)
{
    bool restart = (pi->flags & PROTO_INF_FIRST) != 0u ||
                   (s_have_boot && pi->boot_id != s_boot_id);
    s_boot_id = pi->boot_id;
    s_have_boot = 1;
    s_last_rx_ms = motion_ms();
    s_reply_due = 1;
    s_reply_seq = seq;

    if (!s_in.up) {
        if (++s_good < LINK_UP_FRAMES)
            return;
        s_in.up = true;
        s_need_resync = 1;
        ev_post(EV_LINK_UP, pi->boot_id, 0, 0);
    }

    if (s_need_resync || restart) {
        for (int i = 0; i < PROTO_N_ENC; i++) {
            s_prev_enc[i] = pi->enc[i];
            s_in.delta[i] = 0;
        }
        s_need_resync = 0;
        s_in.resynced = true;
    } else {
        for (int i = 0; i < PROTO_N_ENC; i++) {
            int32_t d = (int32_t)((uint32_t)pi->enc[i] - (uint32_t)s_prev_enc[i]);
            s_prev_enc[i] = pi->enc[i];
            if (!((pi->enc_valid >> i) & 1u)) {
                d = 0;
            } else if (d > LINK_ENC_MAX_DELTA_COUNTS || d < -LINK_ENC_MAX_DELTA_COUNTS) {
                ev_post(EV_IMPLAUSIBLE, i + 1, d, 0);
                d = 0;
            }
            s_in.delta[i] += d;         /* two frames in one tick simply add up */
        }
    }
    s_in.buttons = pi->buttons;
    memcpy(s_in.adc, pi->adc, sizeof(s_in.adc));
    s_in.fresh = true;
}

const LinkIn *link_poll(void)
{
    uint8_t buf[64];
    ProtoFrame frame;
    ProtoInput pi;

    if (s_in.fresh) {                   /* deltas are valid for exactly one tick */
        memset(s_in.delta, 0, sizeof(s_in.delta));
        s_in.fresh = false;
    }
    s_in.resynced = false;

    for (int round = 0; round < 4; round++) {
        uint16_t n = hw_link_rx(buf, (uint16_t)sizeof(buf));
        if (n == 0u)
            break;
        for (uint16_t i = 0; i < n; i++) {
            proto_parser_push(&s_parser, buf[i]);
            while (proto_parser_pop(&s_parser, &frame)) {
                if (frame.addr != PROTO_ADDR_SLAVE1 || frame.type != PROTO_TYPE_INPUT)
                    continue;           /* not for this board */
                if (!proto_unpack_input(frame.payload, frame.len, &pi)) {
                    s_bad_frames++;
                    continue;
                }
                on_input(&pi, frame.seq);
            }
        }
    }

    /* A CRC error between frames breaks the "valid frames in a row" count. */
    if (s_parser.crc_errors != s_seen_crc_errors) {
        s_seen_crc_errors = s_parser.crc_errors;
        if (!s_in.up)
            s_good = 0;
    }

    if ((uint32_t)(motion_ms() - s_last_rx_ms) >= LINK_TIMEOUT_MS) {
        s_good = 0;
        if (s_in.up) {
            s_in.up = false;
            s_in.buttons = 0u;
            memset(s_in.delta, 0, sizeof(s_in.delta));
            s_in.fresh = false;
            ev_post(EV_LINK_DOWN, 0, 0, 0);
        }
    }
    return &s_in;
}

bool link_reply_due(uint8_t *seq_out)
{
    if (!s_reply_due)
        return false;
    s_reply_due = 0;
    *seq_out = s_reply_seq;
    return true;
}

uint16_t link_rx_errors(void)
{
    uint32_t e = s_parser.crc_errors + s_bad_frames;
    return e > 0xFFFFu ? 0xFFFFu : (uint16_t)e;
}

uint8_t link_boot_id(void)
{
    return s_boot_id;
}
