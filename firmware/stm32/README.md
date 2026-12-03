# STM32 모터 제어 (NUCLEO-F103RB)

tank의 좌·우 모터를 NUCLEO-F103RB가 구동합니다. Raspberry Pi 4는 UART로 명령만 보냅니다. **모터 실구동은 아직 확인하지 않았습니다.**

```text
tank (Pi)                                         NUCLEO-F103RB (FreeRTOS, CMSIS-RTOS v2)
 tank_drive ─▶ Stm32Link ── /dev/serial0 ──▶ USART1 RX: DMA 순환 + IDLE/HT/TC
              50Hz DRIVE      115200 8N1       └ 통신 태스크: 파서·CRC8 → 길이 1 큐(overwrite)
              (준비 전 PING)                        ▼
 [STM32] 로그 ◀── STATUS ◀──────────────────── 모터 태스크 10ms: TIM3 CCR·방향 GPIO, 200ms 무명령 정지
                                                감시 태스크 100ms: 두 태스크 생존 확인 → IWDG 갱신(약 250ms)
```

## 구조

| 경로 | 내용 |
| --- | --- |
| [../protocol/](../protocol/motor_proto.h) | 프레임 인코딩·파서·CRC8. libc 없는 순수 C라 STM32·tank·devcheck가 같이 쓰고, 커널에서도 빌드할 수 있게 했습니다(`__KERNEL__`) |
| `src/main.c` | 클럭(HSI→PLL 64MHz), GPIO·TIM3·USART1/DMA 초기화(HAL), 리셋 원인, IWDG 시작, 태스크 생성 |
| `src/link_task.c` | 통신 태스크: DMA 순환 버퍼 읽기, 파싱, STATUS 응답, 수신 오류(ORE 등) 뒤 재시작 |
| `src/motor_task.c` | 모터 태스크: 큐에서 최신 명령을 받아 CCR·BSRR을 직접 씀, 무명령 정지 |
| `src/watchdog_task.c` | 감시 태스크: 생존 카운터 확인 뒤에만 IWDG 갱신 |
| `include/app.h` | 핀·타이밍 상수, 태스크 사이 공유 선언 |
| `include/FreeRTOSConfig.h`, `include/stm32f1xx_hal_conf.h` | RTOS·HAL 설정(HAL은 쓰는 모듈만 켬) |

HAL·CMSIS·FreeRTOS 소스는 레포에 넣지 않고 STM32CubeF1 패키지를 가리킵니다.

## 프로토콜

`0xA5, type, seq, len, payload[len], crc8` (CRC-8 poly 0x07, init 0, type~payload, 값은 little-endian)

| type | 방향 | payload |
| --- | --- | --- |
| `0x01` DRIVE | Pi → STM32 | int16 left, int16 right (−255~255, 부호가 방향) |
| `0x02` STOP | Pi → STM32 | 없음 |
| `0x03` PING | Pi → STM32 | 없음. 받은 뒤부터 DRIVE를 따름(준비 상태) |
| `0x81` STATUS | STM32 → Pi | flags(READY·IDLE_STOP·IWDG_RESET), int16 적용 L/R, 수신 오류 수 |

- STM32는 받은 프레임마다 같은 seq로 STATUS를 한 번 보내고, 먼저 보내지 않습니다. Pi 부팅 중 U-Boot가 같은 UART로 "autoboot 중지" 키를 기다리기 때문입니다.
- 첫 PING 전에는 DRIVE를 무시합니다. STM32가 IWDG로 리셋되거나 200ms 무명령 정지가 일어나면 READY가 꺼집니다. Pi는 READY가 꺼진 STATUS를 받으면 보관한 명령을 0으로 되돌리고 PING부터 다시 보냅니다. 그래서 링크가 돌아와도 다음 주행 명령이 올 때까지 모터는 멈춰 있습니다.

## 타이밍

| 항목 | 값 |
| --- | --- |
| Pi keepalive | 20ms(50Hz)마다 DRIVE 또는 PING |
| 무명령 정지 | 마지막 유효 명령 뒤 200ms |
| 모터·감시 태스크 주기 | 10ms · 100ms |
| IWDG | 공칭 약 250ms (LSI 40kHz, /32, reload 312). LSI 오차 30~60kHz로 실제 약 170~330ms |
| 디버그 정지 | `DBGMCU_CR_DBG_IWDG_STOP`: 디버거로 멈춘 동안 IWDG도 멈춤 |
| PWM | TIM3 1kHz(64MHz / 64 / 1000), 0~255 → CCR 0~1000 |

## 배선

[bsp/docs/wiring.md](../../bsp/docs/wiring.md#tank-모터-배선-stm32-실구동-미검증)에 있습니다. 요점은 다음과 같습니다.

- Pi GPIO14 → PA10, Pi GPIO15 ← PA9, GND 공통
- EN은 PA6/PA7에 연결하고 **각각 10k로 GND에 풀다운**합니다. 리셋·플래시 중에 핀이 떠 있어도 모터가 돌지 않게 하기 위함입니다.
- 방향 핀은 PB12~PB15입니다. CN10 morpho 헤더 위치는 NUCLEO 사용자 매뉴얼(UM1724)의 핀 표로 확인합니다.

## 빌드 (WSL)

```bash
# 툴체인 (Ubuntu): arm-none-eabi-gcc, newlib(nano.specs)
sudo apt install gcc-arm-none-eabi libnewlib-arm-none-eabi

# STM32CubeF1: HAL·CMSIS·FreeRTOS는 서브모듈이라 세 개만 받는다
git clone --depth 1 https://github.com/STMicroelectronics/STM32CubeF1.git ~/STM32CubeF1
git -C ~/STM32CubeF1 submodule update --init --depth 1 \
    Drivers/STM32F1xx_HAL_Driver Drivers/CMSIS/Device/ST/STM32F1xx Middlewares/Third_Party/FreeRTOS

# [WSL] ~/bspworkspace/VEDA_Final_Project
cmake -S firmware/stm32 -B build/stm32 \
    -DCMAKE_TOOLCHAIN_FILE=firmware/stm32/cmake/arm-none-eabi.cmake \
    -DSTM32CUBE_F1_DIR=$HOME/STM32CubeF1
cmake --build build/stm32
```

결과물은 `build/stm32/veda_motor_fw.elf`와 `veda_motor_fw.bin`입니다. 빌드 끝에 `arm-none-eabi-size`가 출력됩니다. 설정은 STM32CubeF1 `c7656f1`(FreeRTOS V10.3.1)의 헤더로 확인했습니다.

프레임 모듈의 호스트 단위 테스트는 다음 명령으로 돌립니다.

```bash
make -C firmware/protocol/test
```

## 플래시

- 가장 간단한 방법: NUCLEO를 USB로 연결하면 `NODE_F103RB` 드라이브가 생깁니다. Windows 탐색기에서 `veda_motor_fw.bin`을 그 드라이브로 복사하면 됩니다.
- 또는 `st-flash write build/stm32/veda_motor_fw.bin 0x08000000`(stlink-tools)을 씁니다.

## 확인

1. Pi의 `config.txt`에 `enable_uart=1`과 `dtoverlay=disable-bt`를 넣고 시리얼 콘솔을 끈 뒤 재부팅합니다([config.txt.example](../../bsp/overlays/config.txt.example)).
2. tank를 끈 상태에서 `sudo devcheck uart`를 실행합니다. `uart: ... ready=1 ...`과 `PASS`가 나와야 합니다.
3. tank를 실행합니다. `[STM32] status ready=1 ...` 로그가 나오고, W를 누르면 STATUS의 L/R 값이 바뀌어야 합니다.
4. 무명령 정지: 주행 중 tank를 강제 종료(`kill -9`)하면 200ms 안에 EN(PA6/PA7)이 LOW가 되어야 합니다. 멀티미터나 LED로 확인합니다.

## 한계

- 모터 실구동, 모터 드라이버 칩 종류와 전원은 확인하지 않았습니다.
- 엔코더나 속도 피드백이 없습니다. 0~255는 듀티 비율일 뿐입니다.
- Pi 쪽은 사용자 공간 tty(termios)입니다. 프로토콜이 안정되면 커널 serdev 드라이버로 옮기는 것을 후속 후보로 둡니다.
