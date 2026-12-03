set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)
set(CMAKE_OBJCOPY arm-none-eabi-objcopy)
set(CMAKE_SIZE arm-none-eabi-size)

# 링크 단계가 필요한 시험 빌드(호스트 실행 파일)를 건너뛴다.
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
