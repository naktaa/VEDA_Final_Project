#include <stdio.h>
#include <string.h>

#include "motor_proto.h"

static int g_failed;

#define CHECK(cond)                                                     \
    do {                                                                \
        if (!(cond)) {                                                  \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            ++g_failed;                                                 \
        }                                                               \
    } while (0)

static int feed_all(struct mp_parser *parser, const uint8_t *data, size_t len, int *errors)
{
    int frames = 0;

    for (size_t i = 0; i < len; ++i) {
        enum mp_feed_result result = mp_parser_feed(parser, data[i]);

        if (result == MP_FEED_FRAME) {
            ++frames;
        }
        else if (result < 0) {
            ++*errors;
        }
    }
    return frames;
}

static void test_crc_check_value(void)
{
    const uint8_t text[] = "123456789";

    /* CRC-8 (poly 0x07, init 0)의 표준 검사값 */
    CHECK(mp_crc8(text, 9) == 0xF4);
}

static void test_drive_round_trip(void)
{
    struct mp_frame frame;
    struct mp_parser parser;
    uint8_t buf[MP_FRAME_MAX];
    int16_t left = 0;
    int16_t right = 0;
    int errors = 0;
    size_t len;

    mp_make_drive(&frame, 7, -200, 255);
    len = mp_encode(&frame, buf, sizeof(buf));
    CHECK(len == MP_HEADER_SIZE + MP_DRIVE_LEN + 1);
    CHECK(buf[0] == MP_SOF && buf[1] == MP_TYPE_DRIVE && buf[2] == 7 && buf[3] == MP_DRIVE_LEN);

    mp_parser_reset(&parser);
    CHECK(feed_all(&parser, buf, len, &errors) == 1);
    CHECK(errors == 0);
    CHECK(parser.frame.seq == 7);
    CHECK(mp_read_drive(&parser.frame, &left, &right) == 0);
    CHECK(left == -200 && right == 255);
}

static void test_drive_clamp(void)
{
    struct mp_frame frame;
    int16_t left = 0;
    int16_t right = 0;

    mp_make_drive(&frame, 0, 1000, -1000);
    CHECK(mp_read_drive(&frame, &left, &right) == 0);
    CHECK(left == 255 && right == -255);

    /* 송신 쪽이 자르지 않은 값이 와도 수신 쪽에서 자른다. */
    frame.payload[0] = 0x00;
    frame.payload[1] = 0x80;
    CHECK(mp_read_drive(&frame, &left, &right) == 0);
    CHECK(left == -255);
}

static void test_status_round_trip(void)
{
    struct mp_frame frame;
    struct mp_parser parser;
    struct mp_status in = { MP_STATUS_READY | MP_STATUS_IWDG_RESET, -12, 34, 9 };
    struct mp_status out;
    uint8_t buf[MP_FRAME_MAX];
    int errors = 0;
    size_t len;

    mp_make_status(&frame, 200, &in);
    len = mp_encode(&frame, buf, sizeof(buf));
    mp_parser_reset(&parser);
    CHECK(feed_all(&parser, buf, len, &errors) == 1);
    CHECK(mp_read_status(&parser.frame, &out) == 0);
    CHECK(out.flags == in.flags && out.left == -12 && out.right == 34 && out.rx_errors == 9);
    CHECK(parser.frame.seq == 200);
    CHECK(mp_read_drive(&parser.frame, &out.left, &out.right) == -1);
}

static void test_empty_frame(void)
{
    struct mp_frame frame;
    struct mp_parser parser;
    uint8_t buf[MP_FRAME_MAX];
    int errors = 0;
    size_t len;

    mp_make_empty(&frame, MP_TYPE_PING, 3);
    len = mp_encode(&frame, buf, sizeof(buf));
    CHECK(len == MP_HEADER_SIZE + 1);
    mp_parser_reset(&parser);
    CHECK(feed_all(&parser, buf, len, &errors) == 1);
    CHECK(parser.frame.type == MP_TYPE_PING && parser.frame.len == 0);
}

/* README의 디버그 정지 시험 printf 바이트(\245\176\000\000\113)와 같아야 한다. */
static void test_debug_hang_bytes(void)
{
    static const uint8_t expected[] = {0xA5, 0x7E, 0x00, 0x00, 0x4B};
    struct mp_frame frame;
    uint8_t buf[MP_FRAME_MAX];
    size_t len;
    size_t i;

    mp_make_empty(&frame, MP_TYPE_DEBUG_HANG, 0);
    len = mp_encode(&frame, buf, sizeof(buf));
    CHECK(len == sizeof(expected));
    for (i = 0; i < len && i < sizeof(expected); i++) {
        CHECK(buf[i] == expected[i]);
    }
}

static void test_resync_after_noise(void)
{
    struct mp_frame frame;
    struct mp_parser parser;
    uint8_t stream[64];
    size_t pos = 0;
    int errors = 0;

    /* 부팅 로그 같은 잡음과 잘린 프레임 뒤에도 정상 프레임을 다시 받아야 한다. */
    const char noise[] = "U-Boot 2024\r\n";
    memcpy(stream, noise, sizeof(noise) - 1);
    pos += sizeof(noise) - 1;
    stream[pos++] = MP_SOF;
    stream[pos++] = MP_TYPE_DRIVE;

    mp_make_drive(&frame, 1, 10, 20);
    pos += mp_encode(&frame, &stream[pos], sizeof(stream) - pos);
    mp_make_empty(&frame, MP_TYPE_STOP, 2);
    pos += mp_encode(&frame, &stream[pos], sizeof(stream) - pos);

    mp_parser_reset(&parser);
    /* 잘린 프레임이 뒤 DRIVE 프레임의 앞부분을 삼켜 CRC 오류 1번으로 버리고, STOP부터 다시 맞춘다. */
    CHECK(feed_all(&parser, stream, pos, &errors) == 1);
    CHECK(errors == 1);
    CHECK(parser.frame.type == MP_TYPE_STOP && parser.frame.seq == 2);
}

static void test_bad_crc_and_len(void)
{
    struct mp_frame frame;
    struct mp_parser parser;
    uint8_t buf[MP_FRAME_MAX];
    const uint8_t too_long[] = { MP_SOF, MP_TYPE_DRIVE, 0, MP_MAX_PAYLOAD + 1 };
    int errors = 0;
    size_t len;

    mp_make_drive(&frame, 5, 1, 1);
    len = mp_encode(&frame, buf, sizeof(buf));
    buf[len - 1] ^= 0xFF;
    mp_parser_reset(&parser);
    CHECK(feed_all(&parser, buf, len, &errors) == 0);
    CHECK(errors == 1);

    errors = 0;
    CHECK(feed_all(&parser, too_long, sizeof(too_long), &errors) == 0);
    CHECK(errors == 1);

    frame.len = MP_MAX_PAYLOAD + 1;
    CHECK(mp_encode(&frame, buf, sizeof(buf)) == 0);
    mp_make_drive(&frame, 5, 1, 1);
    CHECK(mp_encode(&frame, buf, 4) == 0);
}

int main(void)
{
    test_crc_check_value();
    test_drive_round_trip();
    test_drive_clamp();
    test_status_round_trip();
    test_empty_frame();
    test_debug_hang_bytes();
    test_resync_after_noise();
    test_bad_crc_and_len();

    if (g_failed) {
        fprintf(stderr, "%d check(s) failed\n", g_failed);
        return 1;
    }
    printf("motor_proto: all tests passed\n");
    return 0;
}
