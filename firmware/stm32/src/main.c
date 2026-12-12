#include "app.h"
#include "cmsis_os2.h"

UART_HandleTypeDef g_pi_uart;
DMA_HandleTypeDef g_pi_uart_rx_dma;
TIM_HandleTypeDef g_motor_tim;
IWDG_HandleTypeDef g_iwdg;
uint8_t g_iwdg_reset;

void fatal_error(void) {
    __disable_irq();
    MOTOR_TIM->CCR1 = 0;
    MOTOR_TIM->CCR2 = 0;
    for (;;) {
    }
}

/* HSI 8MHz / 2 × 16 = 64MHz. NUCLEO의 HSE는 ST-LINK MCO·솔더 브리지 설정에 따라 달라 쓰지 않는다. */
static void clock_init(void) {
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
    osc.PLL.PLLMUL = RCC_PLL_MUL16;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        fatal_error();
    }

    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2; /* APB1 최대 36MHz. TIM3 클럭은 ×2 = 64MHz */
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) {
        fatal_error();
    }
}

static void motor_gpio_init(void) {
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* 방향 핀을 LOW로 먼저 정한 뒤 출력으로 바꾼다. */
    HAL_GPIO_WritePin(MOTOR_DIR_PORT, MOTOR_L_IN1 | MOTOR_L_IN2 | MOTOR_R_IN1 | MOTOR_R_IN2, GPIO_PIN_RESET);
    gpio.Pin = MOTOR_L_IN1 | MOTOR_L_IN2 | MOTOR_R_IN1 | MOTOR_R_IN2;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(MOTOR_DIR_PORT, &gpio);
}

/* 리셋부터 이 함수까지 PA6/PA7은 입력(플로팅)이라 EN은 외부 10k 풀다운이 LOW로 잡는다. */
static void motor_tim_init(void) {
    GPIO_InitTypeDef gpio = {0};
    TIM_OC_InitTypeDef oc = {0};

    __HAL_RCC_TIM3_CLK_ENABLE();

    g_motor_tim.Instance = MOTOR_TIM;
    g_motor_tim.Init.Prescaler = MOTOR_PWM_PRESCALER;
    g_motor_tim.Init.CounterMode = TIM_COUNTERMODE_UP;
    g_motor_tim.Init.Period = MOTOR_PWM_ARR;
    g_motor_tim.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    g_motor_tim.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&g_motor_tim) != HAL_OK) {
        fatal_error();
    }

    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = 0;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&g_motor_tim, &oc, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_ConfigChannel(&g_motor_tim, &oc, TIM_CHANNEL_2) != HAL_OK) {
        fatal_error();
    }
    /* ConfigChannel이 켠 CCR preload를 끈다. 켜져 있으면 motor_set의 "EN 먼저 끄기"가 다음 주기까지 반영되지 않는다. */
    MOTOR_TIM->CCMR1 &= ~(TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE);

    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &gpio);

    HAL_TIM_PWM_Start(&g_motor_tim, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&g_motor_tim, TIM_CHANNEL_2);
}

static void pi_uart_init(void) {
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    gpio.Pin = GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* Pi가 꺼져 있어 RX가 떠 있을 때 잡음이 들어오지 않게 풀업한다. */
    gpio.Pin = GPIO_PIN_10;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &gpio);

    g_pi_uart_rx_dma.Instance = DMA1_Channel5; /* F103: USART1_RX는 DMA1 채널 5 고정 */
    g_pi_uart_rx_dma.Init.Direction = DMA_PERIPH_TO_MEMORY;
    g_pi_uart_rx_dma.Init.PeriphInc = DMA_PINC_DISABLE;
    g_pi_uart_rx_dma.Init.MemInc = DMA_MINC_ENABLE;
    g_pi_uart_rx_dma.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    g_pi_uart_rx_dma.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    g_pi_uart_rx_dma.Init.Mode = DMA_CIRCULAR;
    g_pi_uart_rx_dma.Init.Priority = DMA_PRIORITY_HIGH;
    if (HAL_DMA_Init(&g_pi_uart_rx_dma) != HAL_OK) {
        fatal_error();
    }
    __HAL_LINKDMA(&g_pi_uart, hdmarx, g_pi_uart_rx_dma);

    g_pi_uart.Instance = PI_UART;
    g_pi_uart.Init.BaudRate = PI_UART_BAUD;
    g_pi_uart.Init.WordLength = UART_WORDLENGTH_8B;
    g_pi_uart.Init.StopBits = UART_STOPBITS_1;
    g_pi_uart.Init.Parity = UART_PARITY_NONE;
    g_pi_uart.Init.Mode = UART_MODE_TX_RX;
    g_pi_uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    g_pi_uart.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&g_pi_uart) != HAL_OK) {
        fatal_error();
    }

    /* 두 ISR 모두 osThreadFlagsSet을 부르므로 configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY(5)보다 낮게 둔다. */
    HAL_NVIC_SetPriority(DMA1_Channel5_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel5_IRQn);
    HAL_NVIC_SetPriority(USART1_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
}

/* LSI 공칭 40kHz / 32 = 1.25kHz, reload 312 → 약 250ms. LSI 오차(30~60kHz)로 실제 약 170~330ms. */
static void iwdg_start(void) {
    __HAL_DBGMCU_FREEZE_IWDG();

    g_iwdg.Instance = IWDG;
    g_iwdg.Init.Prescaler = IWDG_PRESCALER_32;
    g_iwdg.Init.Reload = 312;
    if (HAL_IWDG_Init(&g_iwdg) != HAL_OK) {
        fatal_error();
    }
}

int main(void) {
    const osThreadAttr_t link_attr = {.name = "link", .stack_size = 1024, .priority = osPriorityAboveNormal};
    const osThreadAttr_t motor_attr = {.name = "motor", .stack_size = 512, .priority = osPriorityHigh};
    /* 감시 태스크가 가장 낮아야 다른 태스크가 CPU를 붙잡을 때 갱신이 끊겨 리셋된다. */
    const osThreadAttr_t watchdog_attr = {.name = "watchdog", .stack_size = 512, .priority = osPriorityNormal};

    HAL_Init();
    clock_init();

    g_iwdg_reset = __HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) ? 1u : 0u;
    __HAL_RCC_CLEAR_RESET_FLAGS();

    motor_gpio_init();
    motor_tim_init();
    pi_uart_init();

    /* 태스크를 만든 뒤에는 스케줄러 시작 전까지 FreeRTOS가 SysTick을 막아 HAL 타임아웃이 멈추므로 먼저 켠다. */
    iwdg_start();

    osKernelInitialize();
    motor_init();
    if (osThreadNew(motor_task, NULL, &motor_attr) == NULL ||
        osThreadNew(link_task, NULL, &link_attr) == NULL ||
        osThreadNew(watchdog_task, NULL, &watchdog_attr) == NULL) {
        fatal_error();
    }

    osKernelStart();
    fatal_error();
}
