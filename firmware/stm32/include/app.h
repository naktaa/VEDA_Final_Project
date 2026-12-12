#ifndef APP_H
#define APP_H

#include <stdint.h>

#include "stm32f1xx_hal.h"

/* 핀·주변장치 (NUCLEO-F103RB). 배선은 firmware/stm32/README.md */
#define PI_UART USART1                   /* PA9 TX → Pi GPIO15, PA10 RX ← Pi GPIO14 */
#define PI_UART_BAUD 115200u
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

/* TIM3 클럭 64MHz / (63+1) = 1MHz, ARR 999 → PWM 1kHz */
#define MOTOR_PWM_PRESCALER 63u
#define MOTOR_PWM_ARR 999u

typedef struct {
    int16_t left;
    int16_t right;
    uint8_t idle_stop;
} MotorState;

extern UART_HandleTypeDef g_pi_uart;
extern DMA_HandleTypeDef g_pi_uart_rx_dma;
extern TIM_HandleTypeDef g_motor_tim;
extern IWDG_HandleTypeDef g_iwdg;

/* 태스크 생존 카운터: 각 태스크가 한 바퀴마다 올리고 감시 태스크가 읽는다. */
extern volatile uint32_t g_link_alive;
extern volatile uint32_t g_motor_alive;
extern uint8_t g_iwdg_reset;

/* 초기화 실패·configASSERT 때 EN(PWM)부터 끄고 멈춘다. IWDG를 켠 뒤라면 IWDG 리셋으로 빠져나온다. */
void fatal_error(void);

void motor_init(void);
void motor_post_command(int16_t left, int16_t right);
void motor_get_state(MotorState* out);
#ifdef MOTOR_DEBUG_COMMANDS
/* Debug 빌드 전용: 모터를 세운 뒤 모터 태스크를 멈춰 IWDG 리셋을 일으킨다. */
void motor_debug_hang(void);
#endif

/* 무명령 정지 때 모터 태스크가 부른다. 다음 PING까지 DRIVE를 따르지 않는다. */
void link_drop_ready(void);

void link_task(void* arg);
void motor_task(void* arg);
void watchdog_task(void* arg);

#endif
