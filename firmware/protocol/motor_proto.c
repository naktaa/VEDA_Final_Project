#include "motor_proto.h"

enum {
    MP_WAIT_SOF = 0,
    MP_WAIT_TYPE,
    MP_WAIT_SEQ,
    MP_WAIT_LEN,
    MP_WAIT_PAYLOAD,
    MP_WAIT_CRC,
};

uint8_t mp_crc8_update(uint8_t crc, uint8_t byte)
{
    crc ^= byte;
    for (int bit = 0; bit < 8; ++bit) {
        if (crc & 0x80u) {
            crc = (uint8_t)((crc << 1) ^ 0x07u);
        }
        else {
            crc = (uint8_t)(crc << 1);
        }
    }
    return crc;
}

uint8_t mp_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0;

    for (size_t i = 0; i < len; ++i) {
        crc = mp_crc8_update(crc, data[i]);
    }
    return crc;
}

static void put_i16(uint8_t *out, int16_t value)
{
    uint16_t raw = (uint16_t)value;

    out[0] = (uint8_t)(raw & 0xFFu);
    out[1] = (uint8_t)(raw >> 8);
}

static int16_t get_i16(const uint8_t *in)
{
    return (int16_t)(uint16_t)(in[0] | ((uint16_t)in[1] << 8));
}

static int16_t clamp_drive(int16_t value)
{
    if (value > MP_DRIVE_MAX) {
        return MP_DRIVE_MAX;
    }
    if (value < -MP_DRIVE_MAX) {
        return -MP_DRIVE_MAX;
    }
    return value;
}

size_t mp_encode(const struct mp_frame *frame, uint8_t *out, size_t out_size)
{
    size_t total = MP_HEADER_SIZE + frame->len + 1u;
    uint8_t crc = 0;

    if (frame->len > MP_MAX_PAYLOAD || out_size < total) {
        return 0;
    }

    out[0] = MP_SOF;
    out[1] = frame->type;
    out[2] = frame->seq;
    out[3] = frame->len;
    for (uint8_t i = 0; i < frame->len; ++i) {
        out[MP_HEADER_SIZE + i] = frame->payload[i];
    }

    crc = mp_crc8(&out[1], total - 2u);
    out[total - 1u] = crc;
    return total;
}

void mp_make_drive(struct mp_frame *frame, uint8_t seq, int16_t left, int16_t right)
{
    frame->type = MP_TYPE_DRIVE;
    frame->seq = seq;
    frame->len = MP_DRIVE_LEN;
    put_i16(&frame->payload[0], clamp_drive(left));
    put_i16(&frame->payload[2], clamp_drive(right));
}

void mp_make_empty(struct mp_frame *frame, uint8_t type, uint8_t seq)
{
    frame->type = type;
    frame->seq = seq;
    frame->len = 0;
}

void mp_make_status(struct mp_frame *frame, uint8_t seq, const struct mp_status *status)
{
    frame->type = MP_TYPE_STATUS;
    frame->seq = seq;
    frame->len = MP_STATUS_LEN;
    frame->payload[0] = status->flags;
    put_i16(&frame->payload[1], status->left);
    put_i16(&frame->payload[3], status->right);
    frame->payload[5] = status->rx_errors;
}

int mp_read_drive(const struct mp_frame *frame, int16_t *left, int16_t *right)
{
    if (frame->type != MP_TYPE_DRIVE || frame->len != MP_DRIVE_LEN) {
        return -1;
    }

    *left = clamp_drive(get_i16(&frame->payload[0]));
    *right = clamp_drive(get_i16(&frame->payload[2]));
    return 0;
}

int mp_read_status(const struct mp_frame *frame, struct mp_status *status)
{
    if (frame->type != MP_TYPE_STATUS || frame->len != MP_STATUS_LEN) {
        return -1;
    }

    status->flags = frame->payload[0];
    status->left = get_i16(&frame->payload[1]);
    status->right = get_i16(&frame->payload[3]);
    status->rx_errors = frame->payload[5];
    return 0;
}

void mp_parser_reset(struct mp_parser *parser)
{
    parser->state = MP_WAIT_SOF;
    parser->index = 0;
    parser->crc = 0;
}

/*
 * 오류가 나면 SOF 대기로 돌아간다. 깨진 프레임 안에 있던 0xA5부터 다시 보지는 않으므로
 * 그 프레임은 버려지고, 다음 주기(20ms)에 오는 프레임부터 다시 맞춘다.
 */
enum mp_feed_result mp_parser_feed(struct mp_parser *parser, uint8_t byte)
{
    switch (parser->state) {
    case MP_WAIT_SOF:
        if (byte == MP_SOF) {
            parser->crc = 0;
            parser->state = MP_WAIT_TYPE;
        }
        return MP_FEED_MORE;
    case MP_WAIT_TYPE:
        parser->frame.type = byte;
        parser->crc = mp_crc8_update(parser->crc, byte);
        parser->state = MP_WAIT_SEQ;
        return MP_FEED_MORE;
    case MP_WAIT_SEQ:
        parser->frame.seq = byte;
        parser->crc = mp_crc8_update(parser->crc, byte);
        parser->state = MP_WAIT_LEN;
        return MP_FEED_MORE;
    case MP_WAIT_LEN:
        if (byte > MP_MAX_PAYLOAD) {
            mp_parser_reset(parser);
            return MP_FEED_BAD_LEN;
        }
        parser->frame.len = byte;
        parser->crc = mp_crc8_update(parser->crc, byte);
        parser->index = 0;
        parser->state = (byte == 0) ? MP_WAIT_CRC : MP_WAIT_PAYLOAD;
        return MP_FEED_MORE;
    case MP_WAIT_PAYLOAD:
        parser->frame.payload[parser->index++] = byte;
        parser->crc = mp_crc8_update(parser->crc, byte);
        if (parser->index == parser->frame.len) {
            parser->state = MP_WAIT_CRC;
        }
        return MP_FEED_MORE;
    case MP_WAIT_CRC:
    default: {
        uint8_t expected = parser->crc;

        mp_parser_reset(parser);
        return (byte == expected) ? MP_FEED_FRAME : MP_FEED_BAD_CRC;
    }
    }
}
