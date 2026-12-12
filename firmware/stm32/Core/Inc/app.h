#ifndef APP_H
#define APP_H

#include <stdint.h>

#include "main.h"

/* 핀·주변장치 (NUCLEO-F103RB). 초기화는 CubeMX 생성 코드가 한다. 배선은 firmware/stm32/README.md */
/* USART1(huart1): PA9 TX → Pi GPIO15, PA10 RX ← Pi GPIO14 */
#define MOTOR_TIM TIM3                   /* PA6 CH1 = L_EN, PA7 CH2 = R_EN (외부 10k 풀다운) */
#define MOTOR_DIR_PORT GPIOB
#define MOTOR_L_IN1 GPIO_PIN_12
#define MOTOR_L_IN2 GPIO_PIN_13
#define MOTOR_R_IN1 GPIO_PIN_14
#define MOTOR_R_IN2 GPIO_PIN_15

/* 타이밍(ms). Pi keepalive는 20ms(50Hz). */
#define MOTOR_PERIOD_MS 10u
#define MOTOR_CMD_TIMEOUT_MS 200u
#define LINK_WAKE_MS 20u
#define WATCHDOG_PERIOD_MS 100u

/* CubeMX TIM3 Counter Period와 같아야 한다. 64MHz / (63+1) / (999+1) = PWM 1kHz */
#define MOTOR_PWM_ARR 999u

typedef struct {
    int16_t left;
    int16_t right;
    uint8_t idle_stop;
} MotorState;

/* 태스크 생존 카운터: 각 태스크가 한 바퀴마다 올리고 감시 태스크가 읽는다. */
extern volatile uint32_t g_link_alive;
extern volatile uint32_t g_motor_alive;
/* main.c USER CODE PV에서 정의, SysInit에서 리셋 원인을 읽어 채운다. */
extern uint8_t g_iwdg_reset;

void motor_init(void);
void motor_post_command(int16_t left, int16_t right);
void motor_get_state(MotorState* out);
#ifdef MOTOR_DEBUG_COMMANDS
/* Debug 빌드 전용: 모터를 세운 뒤 모터 태스크를 멈춰 IWDG 리셋을 일으킨다. */
void motor_debug_hang(void);
#endif

/* 무명령 정지 때 모터 태스크가 부른다. 다음 PING까지 DRIVE를 따르지 않는다. */
void link_drop_ready(void);

/* 태스크 생성은 CubeMX(freertos.c, As external)가 한다. */
void link_task(void* arg);
void motor_task(void* arg);
void watchdog_task(void* arg);

#endif
