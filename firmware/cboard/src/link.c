#include "rescue/link.h"

#include <string.h>

uint16_t rl_get_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

uint32_t rl_get_u32(const uint8_t *p)
{
    return (uint32_t)rl_get_u16(p) | ((uint32_t)rl_get_u16(p + 2) << 16);
}

int16_t rl_get_i16(const uint8_t *p)
{
    uint16_t u = rl_get_u16(p);
    return u <= INT16_MAX ? (int16_t)u : (int16_t)(-1 - (int16_t)(UINT16_MAX - u));
}

int32_t rl_get_i32(const uint8_t *p)
{
    uint32_t u = rl_get_u32(p);
    return u <= INT32_MAX ? (int32_t)u : -1 - (int32_t)(UINT32_MAX - u);
}

void rl_put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

void rl_put_u32(uint8_t *p, uint32_t v)
{
    rl_put_u16(p, (uint16_t)v);
    rl_put_u16(p + 2, (uint16_t)(v >> 16));
}

void rl_put_i16(uint8_t *p, int16_t v)
{
    rl_put_u16(p, (uint16_t)v);
}
void rl_put_i32(uint8_t *p, int32_t v)
{
    rl_put_u32(p, (uint32_t)v);
}

bool rl_shape_valid(const rl_frame_t *f)
{
    if (!f)
        return false;
    switch (f->type) {
    case RL_HELLO:
    case RL_SYNC:
    case RL_WHEELS:
        return f->len == 4u;
    case RL_IDENTITY_QUERY:
    case RL_VISION_READY:
    case RL_STATE_QUERY:
    case RL_DIAG_QUERY:
    case RL_AUX_QUERY:
    case RL_DEVICE_QUERY:
    case RL_PROFILE_QUERY:
    case RL_FEEDBACK_QUERY:
    case RL_STATUS_QUERY:
    case RL_STOP:
        return f->len == 0u;
    case RL_PUSH:
        return f->len == 3u;
    case RL_GUIDE_PWM:
        return f->len == 2u;
    case RL_WELCOME:
        return f->len == 10u;
    case RL_SYNC_REPLY:
        return f->len == 12u;
    case RL_STATUS:
    case RL_STATUS_REPLY:
        return f->len == 53u;
    case RL_ACK:
        return f->len == 2u;
    case RL_DIAG:
        return f->len == 36u;
    case RL_AUX:
        return f->len == 22u;
    case RL_DEVICE:
        return f->len == 20u;
    case RL_IDENTITY:
        return f->len == RL_IDENTITY_BYTES;
    case RL_PROFILE:
        return f->len == RL_PROFILE_BYTES;
    case RL_FEEDBACK:
        return f->len == RL_FEEDBACK_BYTES;
    default:
        return false;
    }
}

bool rl_seq_newer(uint16_t candidate, uint16_t last)
{
    uint16_t delta = (uint16_t)(candidate - last);
    return delta > 0u && delta < 0x8000u;
}

bool rl_deadline_valid(uint32_t now, uint32_t end, uint32_t max_ahead)
{
    uint32_t delta = end - now;
    return delta > 0u && delta <= max_ahead && max_ahead < UINT32_C(0x80000000);
}

/* CRC-16/IBM-3740 (CCITT-FALSE). Coverage excludes both the CRC itself and COBS. */
static uint16_t crc16(const uint8_t *bytes, size_t length)
{
    uint16_t crc = UINT16_C(0xffff);
    for (size_t i = 0; i < length; ++i) {
        crc ^= (uint16_t)((uint16_t)bytes[i] << 8);
        for (unsigned bit = 0; bit < 8; ++bit) {
            uint16_t high = crc & UINT16_C(0x8000);
            crc = (uint16_t)((uint32_t)crc << 1);
            if (high != 0u)
                crc ^= UINT16_C(0x1021);
        }
    }
    return crc;
}

size_t rl_encode(const rl_frame_t *f, uint8_t *wire, size_t capacity)
{
    if (!rl_shape_valid(f) || !wire)
        return 0;
    uint8_t raw[RL_RAW_MAX];
    size_t end = RL_HEADER_BYTES + (size_t)f->len;
    size_t wire_len = end + 2u + 3u; /* All records fit in one sub-254-byte COBS span. */
    if (capacity < wire_len)
        return 0;

    raw[0] = RL_VERSION;
    raw[1] = f->type;
    rl_put_u32(raw + 2, f->session);
    rl_put_u16(raw + 6, f->seq);
    rl_put_u32(raw + 8, f->deadline_ms);
    raw[12] = f->len;
    memcpy(raw + RL_HEADER_BYTES, f->payload, f->len);
    rl_put_u16(raw + end, crc16(raw, end));

    wire[0] = 0;
    size_t mark = 1, cursor = 2;
    for (size_t i = 0; i < end + 2u; ++i) {
        if (raw[i] != 0u) {
            wire[cursor++] = raw[i];
        } else {
            wire[mark] = (uint8_t)(cursor - mark);
            mark = cursor++;
        }
    }
    wire[mark] = (uint8_t)(cursor - mark);
    wire[cursor++] = 0;
    return cursor;
}

static bool decode(const uint8_t *block, size_t n, rl_frame_t *f)
{
    uint8_t raw[RL_RAW_MAX];
    size_t src = 0, dst = 0;
    while (src < n) {
        uint8_t code = block[src++];
        size_t run = (size_t)code - 1u;
        if (code == 0u || run > n - src || run > sizeof(raw) - dst)
            return false;
        memcpy(raw + dst, block + src, run);
        src += run;
        dst += run;
        if (src < n) {
            if (dst == sizeof(raw))
                return false;
            raw[dst++] = 0;
        }
    }
    if (dst < RL_HEADER_BYTES + 2u || raw[0] != RL_VERSION || raw[12] > RL_MAX_PAYLOAD ||
        dst != RL_HEADER_BYTES + 2u + (size_t)raw[12] ||
        crc16(raw, dst - 2u) != rl_get_u16(raw + dst - 2u))
        return false;

    f->type = raw[1];
    f->len = raw[12];
    if (!rl_shape_valid(f))
        return false;
    f->session = rl_get_u32(raw + 2);
    f->seq = rl_get_u16(raw + 6);
    f->deadline_ms = rl_get_u32(raw + 8);
    memcpy(f->payload, raw + RL_HEADER_BYTES, f->len);
    return true;
}

rl_parse_result_t rl_feed(rl_parser_t *p, uint8_t byte, rl_frame_t *out)
{
    if (!p || !out)
        return RL_BAD;
    if (byte != 0u) {
        if (p->discard)
            return RL_MORE;
        if (p->used == RL_BLOCK_MAX) {
            p->used = 0;
            p->discard = true;
            return RL_BAD;
        }
        p->block[p->used++] = byte;
        return RL_MORE;
    }
    size_t length = p->used;
    p->used = 0;
    p->discard = false;
    if (length == 0u)
        return RL_MORE;
    return decode(p->block, length, out) ? RL_FRAME : RL_BAD;
}

void rl_pack_status(rl_frame_t *f, const rl_status_t *s)
{
    uint8_t *p = f->payload;
    f->type = RL_STATUS;
    f->len = 53;
    rl_put_u32(p, s->now_ms);
    rl_put_u32(p + 4, s->elapsed_ms);
    rl_put_u32(p + 8, s->faults);
    rl_put_u16(p + 12, s->valid);
    p[14] = s->match_state;
    p[15] = s->push_state;
    rl_put_i32(p + 16, s->left_counts);
    rl_put_i32(p + 20, s->right_counts);
    rl_put_i16(p + 24, s->left_mm_s);
    rl_put_i16(p + 26, s->right_mm_s);
    rl_put_i16(p + 28, s->gyro_z_mrad_s);
    rl_put_i16(p + 30, s->accel_x_mg);
    rl_put_i16(p + 32, s->accel_y_mg);
    rl_put_i16(p + 34, s->accel_z_mg);
    rl_put_u16(p + 36, s->battery_mv);
    rl_put_u16(p + 38, s->left_ma);
    rl_put_u16(p + 40, s->right_ma);
    rl_put_u16(p + 42, s->push_position);
    rl_put_i16(p + 44, s->push_ma);
    p[46] = s->inputs;
    p[47] = s->stop_reason;
    rl_put_i16(p + 48, s->left_permille);
    rl_put_i16(p + 50, s->right_permille);
    p[52] = s->push_error;
}
