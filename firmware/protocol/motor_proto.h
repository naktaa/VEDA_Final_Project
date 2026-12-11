#ifndef MOTOR_PROTO_H
#define MOTOR_PROTO_H

/*
 * Pi ↔ STM32 모터 프레임: SOF(0xA5), type, seq, len, payload[len], crc8
 * crc8은 poly 0x07, init 0x00이고 type부터 payload 끝까지 계산한다.
 * 다중 바이트 값은 little-endian이다.
 * libc 함수를 쓰지 않으므로 STM32·Linux 사용자 공간·커널 모듈(bsp/drivers/stm32_motor)에서 같이 빌드한다.
 */

#ifdef __KERNEL__
#include <linux/types.h>
#else
#include <stddef.h>
#include <stdint.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define MP_SOF 0xA5u
#define MP_MAX_PAYLOAD 8u
#define MP_HEADER_SIZE 4u
#define MP_FRAME_MAX (MP_HEADER_SIZE + MP_MAX_PAYLOAD + 1u)

#define MP_DRIVE_MAX 255

enum mp_type {
    MP_TYPE_DRIVE = 0x01,  /* Pi → STM32: int16 left, int16 right (−255~255) */
    MP_TYPE_STOP = 0x02,   /* Pi → STM32: payload 없음 */
    MP_TYPE_PING = 0x03,   /* Pi → STM32: payload 없음, 받은 뒤부터 DRIVE를 따른다 */
    MP_TYPE_DEBUG_HANG = 0x7E, /* Pi → STM32: payload 없음. Debug 빌드 펌웨어만 처리(모터 태스크 정지 → IWDG 리셋 시험) */
    MP_TYPE_STATUS = 0x81, /* STM32 → Pi: 받은 프레임마다 한 번, seq를 그대로 돌려준다 */
};

#define MP_DRIVE_LEN 4u
#define MP_STATUS_LEN 6u

/* STATUS flags */
#define MP_STATUS_READY 0x01u      /* PING을 받아 DRIVE를 따르는 중 */
#define MP_STATUS_IDLE_STOP 0x02u  /* 명령이 끊겨(또는 아직 없어) 정지 중 */
#define MP_STATUS_IWDG_RESET 0x04u /* 마지막 리셋 원인이 IWDG */

struct mp_frame {
    uint8_t type;
    uint8_t seq;
    uint8_t len;
    uint8_t payload[MP_MAX_PAYLOAD];
};

struct mp_status {
    uint8_t flags;
    int16_t left;
    int16_t right;
    uint8_t rx_errors; /* CRC·길이·UART 오류 누적, 255에서 멈춤 */
};

enum mp_feed_result {
    MP_FEED_MORE = 0,
    MP_FEED_FRAME = 1,
    MP_FEED_BAD_CRC = -1,
    MP_FEED_BAD_LEN = -2,
};

struct mp_parser {
    uint8_t state;
    uint8_t index;
    uint8_t crc;
    struct mp_frame frame;
};

uint8_t mp_crc8_update(uint8_t crc, uint8_t byte);
uint8_t mp_crc8(const uint8_t *data, size_t len);

/* out_size가 모자라거나 len이 너무 크면 0, 아니면 쓴 바이트 수 */
size_t mp_encode(const struct mp_frame *frame, uint8_t *out, size_t out_size);

void mp_make_drive(struct mp_frame *frame, uint8_t seq, int16_t left, int16_t right);
void mp_make_empty(struct mp_frame *frame, uint8_t type, uint8_t seq);
void mp_make_status(struct mp_frame *frame, uint8_t seq, const struct mp_status *status);

/* 길이가 맞지 않으면 -1. DRIVE 값은 ±MP_DRIVE_MAX로 자른다. */
int mp_read_drive(const struct mp_frame *frame, int16_t *left, int16_t *right);
int mp_read_status(const struct mp_frame *frame, struct mp_status *status);

void mp_parser_reset(struct mp_parser *parser);
/* MP_FEED_FRAME이면 parser->frame이 다음 feed 전까지 유효하다. */
enum mp_feed_result mp_parser_feed(struct mp_parser *parser, uint8_t byte);

#ifdef __cplusplus
}
#endif

#endif
