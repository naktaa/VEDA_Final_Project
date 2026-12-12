#include "app.h"
#include "cmsis_os2.h"
#include "motor_proto.h"
#include "usart.h"

#define RX_BUF_SIZE 128u
#define FLAG_RX_EVENT 0x01u
#define FLAG_RX_ERROR 0x02u

/* DMA가 순환으로 채우고, 통신 태스크가 s_rx_tail부터 DMA 쓰기 위치까지 읽는다. */
static uint8_t s_rx_buf[RX_BUF_SIZE];
static uint16_t s_rx_tail;
static struct mp_parser s_parser;
static osThreadId_t s_link_thread;
static volatile uint8_t s_ready; /* 통신 태스크가 올리고 모터 태스크가 내린다(1바이트 쓰기) */
static uint8_t s_rx_errors;

volatile uint32_t g_link_alive;

/* HT·TC·IDLE 모두 여기로 온다. 위치는 태스크가 DMA 카운터에서 직접 읽으므로 신호만 보낸다. */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t size) {
    (void)size;
    if (huart == &huart1 && s_link_thread != NULL) {
        osThreadFlagsSet(s_link_thread, FLAG_RX_EVENT);
    }
}

/* DMA 수신 중 오류(ORE·FE·NE)는 HAL이 수신을 멈춘 뒤 이 콜백을 부른다. 재시작은 태스크가 한다. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart) {
    if (huart == &huart1 && s_link_thread != NULL) {
        osThreadFlagsSet(s_link_thread, FLAG_RX_ERROR);
    }
}

void link_drop_ready(void) {
    s_ready = 0;
}

static void count_error(void) {
    if (s_rx_errors < 255u) {
        ++s_rx_errors;
    }
}

static void rx_start(void) {
    s_rx_tail = 0;
    mp_parser_reset(&s_parser);
    /* ORE 플래그는 HAL이 DMA 수신을 시작할 때 지운다(UART_Start_Receive_DMA). */
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_rx_buf, RX_BUF_SIZE) != HAL_OK) {
        count_error();
    }
}

static void send_status(uint8_t seq) {
    struct mp_frame frame;
    struct mp_status status;
    MotorState motor;
    uint8_t buf[MP_FRAME_MAX];
    size_t len;

    motor_get_state(&motor);
    status.flags = 0;
    if (s_ready) {
        status.flags |= MP_STATUS_READY;
    }
    if (motor.idle_stop) {
        status.flags |= MP_STATUS_IDLE_STOP;
    }
    if (g_iwdg_reset) {
        status.flags |= MP_STATUS_IWDG_RESET;
    }
    status.left = motor.left;
    status.right = motor.right;
    status.rx_errors = s_rx_errors;

    mp_make_status(&frame, seq, &status);
    len = mp_encode(&frame, buf, sizeof(buf));
    HAL_UART_Transmit(&huart1, buf, (uint16_t)len, 5);
}

/* STM32는 받은 프레임에만 응답한다. 먼저 보내면 Pi 부팅 중 U-Boot autoboot를 멈출 수 있다. */
static void handle_frame(const struct mp_frame* frame) {
    int16_t left;
    int16_t right;

    switch (frame->type) {
    case MP_TYPE_PING:
        s_ready = 1;
        break;
    case MP_TYPE_DRIVE:
        if (mp_read_drive(frame, &left, &right) != 0) {
            count_error();
            break;
        }
        /* 첫 PING 전(부팅·리셋 직후, 무명령 정지 뒤)에는 Pi 상태를 모르므로 DRIVE를 따르지 않는다. */
        if (s_ready) {
            motor_post_command(left, right);
        }
        break;
    case MP_TYPE_STOP:
        motor_post_command(0, 0);
        break;
#ifdef MOTOR_DEBUG_COMMANDS
    case MP_TYPE_DEBUG_HANG:
        motor_debug_hang();
        break;
#endif
    default:
        count_error();
        break;
    }
    send_status(frame->seq);
}

static void rx_drain(void) {
    uint16_t head = (uint16_t)(RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(huart1.hdmarx));

    if (head >= RX_BUF_SIZE) {
        head = 0;
    }

    while (s_rx_tail != head) {
        enum mp_feed_result result = mp_parser_feed(&s_parser, s_rx_buf[s_rx_tail]);

        s_rx_tail = (uint16_t)((s_rx_tail + 1u) % RX_BUF_SIZE);
        if (result == MP_FEED_FRAME) {
            handle_frame(&s_parser.frame);
        }
        else if (result != MP_FEED_MORE) {
            count_error();
        }
    }
}

void link_task(void* arg) {
    (void)arg;
    s_link_thread = osThreadGetId();
    rx_start();

    for (;;) {
        /* 수신이 없어도 LINK_WAKE_MS마다 깨어나 생존 카운터를 올린다. */
        uint32_t flags = osThreadFlagsWait(FLAG_RX_EVENT | FLAG_RX_ERROR, osFlagsWaitAny, LINK_WAKE_MS);

        if ((flags & osFlagsError) == 0u && (flags & FLAG_RX_ERROR) != 0u) {
            count_error();
        }

        /* 오류로 HAL이 수신을 멈췄거나 시작에 실패했으면 RxState가 READY다. 다시 시작한다. */
        if (huart1.RxState == HAL_UART_STATE_READY) {
            rx_start();
        }
        else {
            rx_drain();
        }
        ++g_link_alive;
    }
}
