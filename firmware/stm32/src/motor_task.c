#include "FreeRTOS.h"
#include "app.h"
#include "cmsis_os2.h"
#include "queue.h"
#include "task.h"

typedef struct {
    int16_t left;
    int16_t right;
} MotorCommand;

typedef struct {
    volatile uint32_t* ccr;
    uint16_t in1;
    uint16_t in2;
} MotorChannel;

/* 길이 1 큐: 통신 태스크가 xQueueOverwrite로 최신 명령만 남긴다(CMSIS-RTOS v2에는 overwrite가 없다). */
static QueueHandle_t s_command_queue;
static MotorState s_state = {0, 0, 1};

volatile uint32_t g_motor_alive;

static void motor_set(const MotorChannel* channel, int16_t value) {
    uint32_t magnitude = (uint32_t)(value < 0 ? -value : value);
    uint32_t duty = magnitude * (MOTOR_PWM_ARR + 1u) / 255u;

    /* 방향을 바꾸는 동안 EN이 켜져 있지 않게 먼저 끈다. 정방향은 IN1=LOW, IN2=HIGH(기존 tank 배선 규칙). */
    *channel->ccr = 0;
    if (value > 0) {
        MOTOR_DIR_PORT->BSRR = ((uint32_t)channel->in1 << 16) | channel->in2;
    }
    else if (value < 0) {
        MOTOR_DIR_PORT->BSRR = channel->in1 | ((uint32_t)channel->in2 << 16);
    }
    else {
        MOTOR_DIR_PORT->BSRR = ((uint32_t)channel->in1 | channel->in2) << 16;
    }
    *channel->ccr = duty;
}

static void motor_apply(int16_t left, int16_t right, uint8_t idle_stop) {
    const MotorChannel left_channel = {&MOTOR_TIM->CCR1, MOTOR_L_IN1, MOTOR_L_IN2};
    const MotorChannel right_channel = {&MOTOR_TIM->CCR2, MOTOR_R_IN1, MOTOR_R_IN2};

    if (left != s_state.left) {
        motor_set(&left_channel, left);
    }
    if (right != s_state.right) {
        motor_set(&right_channel, right);
    }

    taskENTER_CRITICAL();
    s_state.left = left;
    s_state.right = right;
    s_state.idle_stop = idle_stop;
    taskEXIT_CRITICAL();
}

void motor_init(void) {
    s_command_queue = xQueueCreate(1, sizeof(MotorCommand));
    if (s_command_queue == NULL) {
        __disable_irq();
        for (;;) {
        }
    }
}

void motor_post_command(int16_t left, int16_t right) {
    MotorCommand command = {left, right};

    xQueueOverwrite(s_command_queue, &command);
}

void motor_get_state(MotorState* out) {
    taskENTER_CRITICAL();
    *out = s_state;
    taskEXIT_CRITICAL();
}

void motor_task(void* arg) {
    uint32_t next_wake = osKernelGetTickCount();
    uint32_t last_command = next_wake;
    MotorCommand command;

    (void)arg;
    for (;;) {
        uint32_t now;

        next_wake += MOTOR_PERIOD_MS;
        /* 목표 시각이 이미 지났으면 대기 없이 돌아온다. 밀린 주기를 연달아 돌지 않게 지금부터 다시 센다. */
        if (osDelayUntil(next_wake) != osOK) {
            next_wake = osKernelGetTickCount();
        }
        now = osKernelGetTickCount();

        if (xQueueReceive(s_command_queue, &command, 0) == pdPASS) {
            last_command = now;
            motor_apply(command.left, command.right, 0);
        }
        else if (!s_state.idle_stop && now - last_command >= MOTOR_CMD_TIMEOUT_MS) {
            /* 링크가 끊긴 것으로 보고 다시 PING부터 받는다. Pi는 READY가 꺼진 STATUS를 보고 명령을 0으로 되돌린다. */
            motor_apply(0, 0, 1);
            link_drop_ready();
        }
        ++g_motor_alive;
    }
}
