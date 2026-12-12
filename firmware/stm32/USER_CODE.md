# 생성 파일에 붙일 USER CODE

CubeMX가 만든 파일의 `/* USER CODE BEGIN xxx */`와 `/* USER CODE END xxx */` 사이에 아래 블록을 붙입니다. 칸 안의 코드는 Generate Code를 다시 눌러도 남습니다. 설정과 복사 순서는 [README](README.md#cubeide-프로젝트)를 봅니다.

| 파일 | 칸 |
| --- | --- |
| `Core/Src/main.c` | Includes, PV, SysInit, 2, Error_Handler_Debug |
| `Core/Src/usart.c` | USART1_MspInit 1 |
| `Core/Src/freertos.c` | Includes, RTOS_QUEUES, RTOS_THREADS |
| `Core/Src/stm32f1xx_it.c` | Includes, HardFault_IRQn 0 |
| `Core/Inc/FreeRTOSConfig.h` | 1 (이미 있는 `configASSERT` 줄을 바꿈) |

## Core/Src/main.c

`USER CODE BEGIN Includes`

```c
#include "app.h"
```

`USER CODE BEGIN PV`

```c
uint8_t g_iwdg_reset;
```

`USER CODE BEGIN SysInit`: `SystemClock_Config()` 다음, `MX_IWDG_Init()` 전입니다.

```c
  /* 리셋 원인은 지우기 전에 한 번만 읽어 STATUS의 IWDG_RESET으로 보낸다. */
  g_iwdg_reset = __HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) ? 1u : 0u;
  __HAL_RCC_CLEAR_RESET_FLAGS();
  /* 디버거로 멈춘 동안 IWDG도 멈춘다. IWDG를 켜기 전에 설정해야 한다. */
  __HAL_DBGMCU_FREEZE_IWDG();
```

`USER CODE BEGIN 2`: 주변장치 초기화 다음, `osKernelInitialize()` 전입니다.

```c
  /* CCR은 0으로 시작하므로 EN은 LOW 그대로다. 듀티는 motor_task가 CCR에 직접 쓴다. */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
```

`USER CODE BEGIN Error_Handler_Debug`: 칸 안에 원래 있던 `__disable_irq(); while (1) {}`를 지우고 아래로 바꿉니다.

```c
  /* 초기화 실패·configASSERT 때 EN(PWM)부터 끄고 멈춘다. IWDG가 켜진 뒤면 IWDG 리셋으로 빠져나온다. */
  __disable_irq();
  MOTOR_TIM->CCR1 = 0;
  MOTOR_TIM->CCR2 = 0;
  while (1)
  {
  }
```

## Core/Src/usart.c

`USER CODE BEGIN USART1_MspInit 1`: GUI에서 PA10 풀업이 설정되지 않아 여기서 다시 설정합니다.

```c
    /* Pi가 꺼져 있어 RX가 떠 있을 때 잡음이 들어오지 않게 풀업한다. */
    GPIO_InitStruct.Pin = GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
```

## Core/Src/freertos.c

`USER CODE BEGIN Includes`

```c
#include "app.h"
```

`USER CODE BEGIN RTOS_QUEUES`: 태스크 생성 전에 명령 큐를 만듭니다.

```c
  motor_init();
```

`USER CODE BEGIN RTOS_THREADS`: CubeMX가 태스크를 만든 바로 뒤입니다.

```c
  if (linkHandle == NULL || motorHandle == NULL || watchdogHandle == NULL)
  {
    Error_Handler();
  }
```

## Core/Src/stm32f1xx_it.c

`USER CODE BEGIN Includes`

```c
#include "app.h"
```

`USER CODE BEGIN HardFault_IRQn 0`

```c
  /* EN(PWM)부터 끄고 아래 무한 루프에서 IWDG 리셋을 기다린다. */
  MOTOR_TIM->CCR1 = 0;
  MOTOR_TIM->CCR2 = 0;
```

## Core/Inc/FreeRTOSConfig.h

`USER CODE BEGIN 1`: 칸 안의 `#define configASSERT( x ) ...` 한 줄을 지우고 아래로 바꿉니다.

```c
/* 실패하면 main.c의 Error_Handler가 EN(PWM)부터 끄고 멈춘다. */
void Error_Handler(void);
#define configASSERT( x ) if ((x) == 0) { Error_Handler(); }
```
