#include "FreeRTOS.h"
#include "app.h"
#include "task.h"

extern void xPortSysTickHandler(void);

void NMI_Handler(void) {
}

/* 고장 처리기는 EN(PWM)부터 끄고 멈춰 있다가 IWDG 리셋으로 빠져나온다. */
void HardFault_Handler(void) {
    MOTOR_TIM->CCR1 = 0;
    MOTOR_TIM->CCR2 = 0;
    for (;;) {
    }
}

/* HAL 틱(HAL_GetTick 타임아웃)과 FreeRTOS 틱을 같은 1ms SysTick에서 처리한다. */
void SysTick_Handler(void) {
    HAL_IncTick();
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        xPortSysTickHandler();
    }
}

void DMA1_Channel5_IRQHandler(void) {
    HAL_DMA_IRQHandler(&g_pi_uart_rx_dma);
}

void USART1_IRQHandler(void) {
    HAL_UART_IRQHandler(&g_pi_uart);
}
