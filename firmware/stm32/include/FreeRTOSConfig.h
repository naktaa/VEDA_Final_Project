#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#if defined(__GNUC__)
#include <stdint.h>
extern uint32_t SystemCoreClock;
#endif

/* cmsis_os2.c(freertos_os2.h)가 이 이름으로 장치 헤더를 include한다. */
#ifndef CMSIS_device_header
#define CMSIS_device_header "stm32f1xx.h"
#endif

#define configUSE_PREEMPTION 1
#define configCPU_CLOCK_HZ (SystemCoreClock)
#define configTICK_RATE_HZ ((TickType_t)1000)
/* CMSIS-RTOS v2 래퍼는 우선순위 56단계와 일반 태스크 선택을 요구한다(freertos_os2.h). */
#define configMAX_PRIORITIES 56
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 0
#define configMINIMAL_STACK_SIZE ((uint16_t)128)
#define configTOTAL_HEAP_SIZE ((size_t)8192)
#define configMAX_TASK_NAME_LEN 16
#define configUSE_16_BIT_TICKS 0
#define configUSE_MUTEXES 1
#define configUSE_RECURSIVE_MUTEXES 0
#define configUSE_COUNTING_SEMAPHORES 1
#define configUSE_TASK_NOTIFICATIONS 1
#define configQUEUE_REGISTRY_SIZE 0
#define configUSE_IDLE_HOOK 0
#define configUSE_TICK_HOOK 0
#define configUSE_MALLOC_FAILED_HOOK 0
#define configCHECK_FOR_STACK_OVERFLOW 0
#define configUSE_TRACE_FACILITY 0
#define configSUPPORT_STATIC_ALLOCATION 0
#define configSUPPORT_DYNAMIC_ALLOCATION 1
#define configUSE_CO_ROUTINES 0

/* 소프트웨어 타이머·ISR용 이벤트 플래그·스레드 열거·suspend는 쓰지 않는다. */
#define configUSE_TIMERS 0
#define configUSE_OS2_TIMER 0
#define configUSE_OS2_EVENTFLAGS_FROM_ISR 0
#define configUSE_OS2_THREAD_ENUMERATE 0
#define configUSE_OS2_THREAD_SUSPEND_RESUME 0

#define INCLUDE_vTaskPrioritySet 1
#define INCLUDE_uxTaskPriorityGet 1
#define INCLUDE_vTaskDelete 1
#define INCLUDE_vTaskSuspend 0
#define INCLUDE_vTaskDelayUntil 1
#define INCLUDE_vTaskDelay 1
#define INCLUDE_xTaskGetSchedulerState 1
#define INCLUDE_xTaskGetCurrentTaskHandle 1
#define INCLUDE_uxTaskGetStackHighWaterMark 1
#define INCLUDE_eTaskGetState 1
#define INCLUDE_xSemaphoreGetMutexHolder 1
#define INCLUDE_xTimerPendFunctionCall 0

/* Cortex-M3 NVIC 우선순위 4비트(0~15). */
#define configPRIO_BITS 4
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY 15
/* 이 값(5)보다 숫자가 작은(더 높은) 우선순위의 ISR에서는 FreeRTOS API를 부르면 안 된다. */
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5
#define configKERNEL_INTERRUPT_PRIORITY (configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))

#define configASSERT(x)           \
    if ((x) == 0) {               \
        taskDISABLE_INTERRUPTS(); \
        for (;;) {                \
        }                         \
    }

#define vPortSVCHandler SVC_Handler
#define xPortPendSVHandler PendSV_Handler
/* SysTick은 HAL 틱과 FreeRTOS 틱을 같이 처리하도록 stm32f1xx_it.c에서 직접 정의한다. */
#define USE_CUSTOM_SYSTICK_HANDLER_IMPLEMENTATION 1

#endif
