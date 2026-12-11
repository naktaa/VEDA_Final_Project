cmake_minimum_required(VERSION 3.16)

# cmake -S firmware/stm32 -B build/stm32 -DCMAKE_TOOLCHAIN_FILE=firmware/stm32/cmake/arm-none-eabi.cmake \
#       -DSTM32CUBE_F1_DIR=<STM32CubeF1 경로>
project(veda_motor_fw LANGUAGES C ASM)

set(STM32CUBE_F1_DIR "" CACHE PATH "STM32CubeF1 패키지 경로 (Drivers/, Middlewares/가 있는 폴더)")
if(NOT EXISTS "${STM32CUBE_F1_DIR}/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal.c" OR
   NOT EXISTS "${STM32CUBE_F1_DIR}/Middlewares/Third_Party/FreeRTOS/Source/tasks.c")
  message(FATAL_ERROR "STM32CUBE_F1_DIR에 HAL·FreeRTOS가 없습니다: '${STM32CUBE_F1_DIR}' (README 참고)")
endif()

set(CUBE ${STM32CUBE_F1_DIR})
set(HAL ${CUBE}/Drivers/STM32F1xx_HAL_Driver)
set(RTOS ${CUBE}/Middlewares/Third_Party/FreeRTOS/Source)
set(DEVICE ${CUBE}/Drivers/CMSIS/Device/ST/STM32F1xx)

set(APP_SOURCES
  src/main.c
  src/link_task.c
  src/motor_task.c
  src/watchdog_task.c
  src/stm32f1xx_it.c
  ${CMAKE_CURRENT_SOURCE_DIR}/../protocol/motor_proto.c
)

set(HAL_SOURCES
  ${HAL}/Src/stm32f1xx_hal.c
  ${HAL}/Src/stm32f1xx_hal_cortex.c
  ${HAL}/Src/stm32f1xx_hal_rcc.c
  ${HAL}/Src/stm32f1xx_hal_rcc_ex.c
  ${HAL}/Src/stm32f1xx_hal_gpio.c
  ${HAL}/Src/stm32f1xx_hal_gpio_ex.c
  ${HAL}/Src/stm32f1xx_hal_dma.c
  ${HAL}/Src/stm32f1xx_hal_uart.c
  ${HAL}/Src/stm32f1xx_hal_tim.c
  ${HAL}/Src/stm32f1xx_hal_tim_ex.c
  ${HAL}/Src/stm32f1xx_hal_iwdg.c
  ${HAL}/Src/stm32f1xx_hal_flash.c
  ${HAL}/Src/stm32f1xx_hal_flash_ex.c
  ${DEVICE}/Source/Templates/system_stm32f1xx.c
  ${DEVICE}/Source/Templates/gcc/startup_stm32f103xb.s
)

set(RTOS_SOURCES
  ${RTOS}/tasks.c
  ${RTOS}/queue.c
  ${RTOS}/list.c
  ${RTOS}/event_groups.c
  ${RTOS}/portable/GCC/ARM_CM3/port.c
  ${RTOS}/portable/MemMang/heap_4.c
  ${RTOS}/CMSIS_RTOS_V2/cmsis_os2.c
)

add_executable(veda_motor_fw ${APP_SOURCES} ${HAL_SOURCES} ${RTOS_SOURCES})
set_target_properties(veda_motor_fw PROPERTIES SUFFIX .elf)

target_include_directories(veda_motor_fw PRIVATE
  include
  ../protocol
  ${HAL}/Inc
  ${DEVICE}/Include
  ${CUBE}/Drivers/CMSIS/Include
  ${RTOS}/include
  ${RTOS}/portable/GCC/ARM_CM3
  ${RTOS}/CMSIS_RTOS_V2
)

target_compile_definitions(veda_motor_fw PRIVATE STM32F103xB USE_HAL_DRIVER)

# Debug 빌드에서만 시험용 명령(MP_TYPE_DEBUG_HANG)을 받는다. 릴리스 빌드는 알 수 없는 type으로 버린다.
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
  target_compile_definitions(veda_motor_fw PRIVATE MOTOR_DEBUG_COMMANDS)
endif()

set(MCU_FLAGS -mcpu=cortex-m3 -mthumb)
target_compile_options(veda_motor_fw PRIVATE
  ${MCU_FLAGS}
  $<$<COMPILE_LANGUAGE:C>:-std=gnu11 -Wall -Wextra -Os -g -ffunction-sections -fdata-sections>
)
target_link_options(veda_motor_fw PRIVATE
  ${MCU_FLAGS}
  -T${DEVICE}/Source/Templates/gcc/linker/STM32F103XB_FLASH.ld
  -specs=nano.specs
  -specs=nosys.specs
  -Wl,--gc-sections
  -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/veda_motor_fw.map
)

add_custom_command(TARGET veda_motor_fw POST_BUILD
  COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:veda_motor_fw> ${CMAKE_CURRENT_BINARY_DIR}/veda_motor_fw.bin
  COMMAND ${CMAKE_SIZE} $<TARGET_FILE:veda_motor_fw>
)
