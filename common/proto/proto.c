#include <string.h>
#include "proto.h"

/* ---- little-endian field access ------------------------------------------- */
static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* ---- frames --------------------------------------------------------------- */
size_t proto_encode_frame(uint8_t *out, uint8_t addr, uint8_t type, uint8_t seq,
                          const uint8_t *payload, uint8_t len)
{
    out[0] = PROTO_SYNC0;
    out[1] = PROTO_SYNC1;
    out[2] = addr;
    out[3] = type;
    out[4] = len;
    out[5] = seq;
    if (len)
        memcpy(&out[6], payload, len);
    uint16_t crc = crc16_ccitt(&out[2], (size_t)len + 4u);
    put16(&out[6u + len], crc);
    return (size_t)len + PROTO_OVERHEAD;
}

void proto_parser_init(ProtoParser *p)
{
    memset(p, 0, sizeof(*p));
}

static void drop_front(ProtoParser *p, uint16_t count)
{
    p->n = (uint16_t)(p->n - count);
    if (p->n)
        memmove(p->buf, &p->buf[count], p->n);
}

void proto_parser_push(ProtoParser *p, uint8_t byte)
{
    if (p->n >= PROTO_MAX_FRAME) {      /* cannot happen with a correct pop loop; stay safe */
        drop_front(p, 1);
        p->dropped_bytes++;
    }
    p->buf[p->n++] = byte;
}

bool proto_parser_pop(ProtoParser *p, ProtoFrame *out)
{
    for (;;) {
        if (p->n == 0)
            return false;
        if (p->buf[0] != PROTO_SYNC0) {
            drop_front(p, 1);
            p->dropped_bytes++;
            continue;
        }
        if (p->n < 2)
            return false;
        if (p->buf[1] != PROTO_SYNC1) {
            drop_front(p, 1);
            p->dropped_bytes++;
            continue;
        }
        if (p->n < 6)
            return false;
        uint8_t len = p->buf[4];
        if (len > PROTO_MAX_PAYLOAD) {
            drop_front(p, 1);
            p->dropped_bytes++;
            continue;
        }
        uint16_t total = (uint16_t)(len + PROTO_OVERHEAD);
        if (p->n < total)
            return false;
        uint16_t crc = crc16_ccitt(&p->buf[2], (size_t)len + 4u);
        if (crc != get16(&p->buf[6u + len])) {
            p->crc_errors++;
            drop_front(p, 1);           /* rescan: the sync may have been noise */
            p->dropped_bytes++;
            continue;
        }
        out->addr = p->buf[2];
        out->type = p->buf[3];
        out->len = len;
        out->seq = p->buf[5];
        if (len)
            memcpy(out->payload, &p->buf[6], len);
        drop_front(p, total);
        return true;
    }
}

/* ---- payloads ------------------------------------------------------------- */
void proto_pack_input(uint8_t pl[PROTO_INPUT_LEN], const ProtoInput *in)
{
    memset(pl, 0, PROTO_INPUT_LEN);
    pl[0] = in->version;
    pl[1] = in->flags;
    put16(&pl[2], in->buttons);
    put16(&pl[4], in->enc_valid);
    put16(&pl[6], in->master_ms);
    for (int i = 0; i < PROTO_N_ENC; i++)
        put32(&pl[8 + 4 * i], (uint32_t)in->enc[i]);
    for (int i = 0; i < PROTO_N_ADC; i++)
        put16(&pl[44 + 2 * i], in->adc[i]);
    pl[68] = in->boot_id;
    pl[69] = in->ack_seq;
}

bool proto_unpack_input(const uint8_t *pl, uint8_t len, ProtoInput *in)
{
    if (len != PROTO_INPUT_LEN || pl[0] != PROTO_VERSION)
        return false;
    in->version = pl[0];
    in->flags = pl[1];
    in->buttons = get16(&pl[2]);
    in->enc_valid = get16(&pl[4]);
    in->master_ms = get16(&pl[6]);
    for (int i = 0; i < PROTO_N_ENC; i++)
        in->enc[i] = (int32_t)get32(&pl[8 + 4 * i]);
    for (int i = 0; i < PROTO_N_ADC; i++)
        in->adc[i] = get16(&pl[44 + 2 * i]);
    in->boot_id = pl[68];
    in->ack_seq = pl[69];
    return true;
}

void proto_pack_status(uint8_t pl[PROTO_STATUS_LEN], const ProtoStatus *st)
{
    memset(pl, 0, PROTO_STATUS_LEN);
    pl[0] = st->version;
    pl[1] = st->state;
    pl[2] = st->fault_code;
    pl[3] = st->fault_axis;
    put16(&pl[4], st->enabled);
    put16(&pl[6], st->homed);
    put16(&pl[8], st->moving);
    put16(&pl[10], st->limits);
    pl[12] = st->home_m12;
    pl[13] = st->home_m3;
    pl[14] = st->feeder[0];
    pl[15] = st->feeder[1];
    put16(&pl[16], st->out_bits);
    pl[18] = st->led_bits;
    pl[19] = st->ui;
    put16(&pl[20], st->homing_s);
    put16(&pl[22], st->rx_err);
    pl[24] = st->ack_seq;
    pl[25] = st->boot_id_seen;
    put16(&pl[26], st->warn);
    for (int i = 0; i < PROTO_N_POS; i++)
        put32(&pl[28 + 4 * i], (uint32_t)st->pos[i]);
    put32(&pl[60], st->uptime_ms);
}

bool proto_unpack_status(const uint8_t *pl, uint8_t len, ProtoStatus *st)
{
    if (len != PROTO_STATUS_LEN || pl[0] != PROTO_VERSION)
        return false;
    st->version = pl[0];
    st->state = pl[1];
    st->fault_code = pl[2];
    st->fault_axis = pl[3];
    st->enabled = get16(&pl[4]);
    st->homed = get16(&pl[6]);
    st->moving = get16(&pl[8]);
    st->limits = get16(&pl[10]);
    st->home_m12 = pl[12];
    st->home_m3 = pl[13];
    st->feeder[0] = pl[14];
    st->feeder[1] = pl[15];
    st->out_bits = get16(&pl[16]);
    st->led_bits = pl[18];
    st->ui = pl[19];
    st->homing_s = get16(&pl[20]);
    st->rx_err = get16(&pl[22]);
    st->ack_seq = pl[24];
    st->boot_id_seen = pl[25];
    st->warn = get16(&pl[26]);
    for (int i = 0; i < PROTO_N_POS; i++)
        st->pos[i] = (int32_t)get32(&pl[28 + 4 * i]);
    st->uptime_ms = get32(&pl[60]);
    return true;
}
