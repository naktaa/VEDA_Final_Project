# STM32 모터 제어 (NUCLEO-F103RB)

tank의 좌·우 모터를 NUCLEO-F103RB가 구동합니다. Raspberry Pi 4는 커널 serdev 드라이버(`stm32_motor`, [bsp/docs/motor.md](../../bsp/docs/motor.md))가 UART로 명령을 보내고, tank는 그 장치에 좌·우 값만 씁니다. **모터 실구동은 아직 확인하지 않았습니다.**

```text
Pi                                                    NUCLEO-F103RB (FreeRTOS, CMSIS-RTOS v2)
 tank_drive ─write L/R─▶ /dev/stm32_motor
                         stm32_motor.ko ── PL011 ──▶ USART1 RX: DMA 순환 + IDLE/HT/TC
                         20ms DRIVE·STOP 115200 8N1   └ 통신 태스크: 파서·CRC8 → 길이 1 큐(overwrite)
                         (준비 전 PING)                    ▼
 [STM32] 로그 ◀─read──── 상태 ◀── STATUS ◀────────── 모터 태스크 10ms: TIM3 CCR·방향 GPIO, 200ms 무명령 정지
                                                      감시 태스크 100ms: 두 태스크 생존 확인 → IWDG 갱신(약 250ms)
```

## 구조

| 경로 | 내용 |
| --- | --- |
| [../protocol/](../protocol/motor_proto.h) | 프레임 인코딩·파서·CRC8. libc 함수를 쓰지 않는 C 모듈이라 STM32와 커널 드라이버가 같은 파일을 씁니다(tank·devcheck는 상태 플래그 정의만) |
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
| `0x7E` DEBUG_HANG | Pi → STM32 | 없음. Debug 빌드 펌웨어만 처리: 모터를 세우고 모터 태스크를 멈춰 IWDG 리셋을 일으킴(시험용). 릴리스 빌드는 수신 오류로 셈 |
| `0x81` STATUS | STM32 → Pi | flags(READY·IDLE_STOP·IWDG_RESET), int16 적용 L/R, 수신 오류 수 |

- STM32는 받은 프레임마다 같은 seq로 STATUS를 한 번 보내고, 먼저 보내지 않습니다. Pi 부팅 중 U-Boot가 같은 UART로 "autoboot 중지" 키를 기다리기 때문입니다.
- 첫 PING 전에는 DRIVE를 무시합니다. STM32가 IWDG로 리셋되거나 200ms 무명령 정지가 일어나면 READY가 꺼집니다. 드라이버는 READY가 꺼진 STATUS를 받으면 PING부터 다시 보내고, READY가 돌아와도 tank가 `read`로 상실 사건(`ready_lost`)을 가져갈 때까지 STOP만 보냅니다. tank는 다음 tick(20ms)에 상실을 확인하고 모든 입력원(키·Qt·VR·자동)의 명령을 0으로 만듭니다. 그래서 링크가 돌아와도 다음 주행 명령이 올 때까지 모터는 멈춰 있습니다.
- tank의 tick 스레드가 20ms마다 현재 명령을 `/dev/stm32_motor`에 씁니다. 쓰던 명령이 200ms 넘게 끊기면(tick 스레드나 프로세스 멈춤) 드라이버가 DRIVE 대신 STOP을 보내고 같은 `ready_lost` 사건을 남깁니다. 재개하면 tank가 모든 입력원을 0으로 만들므로 옛 명령으로 다시 움직이지 않습니다. tank가 끝나면(`kill -9` 포함) 드라이버가 즉시 STOP을 보냅니다. Pi 커널 전체가 멈추거나 선이 빠지면 STM32의 200ms 무명령 정지가 막습니다.
- tank가 없어도 드라이버는 20ms마다 STOP을 보냅니다. STM32는 STOP도 명령으로 받으므로 READY가 유지되고 L/R은 0입니다.

## 타이밍

| 항목 | 값 |
| --- | --- |
| Pi keepalive | 커널 드라이버가 20ms(50Hz)마다 DRIVE·STOP·PING 중 하나 |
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

시험용 Debug 빌드(`DEBUG_HANG` 명령을 받음)는 디렉터리를 나눠 빌드합니다. 시험이 끝나면 릴리스 `.bin`을 다시 플래시합니다.

```bash
cmake -S firmware/stm32 -B build/stm32-debug -DCMAKE_BUILD_TYPE=Debug \
    -DCMAKE_TOOLCHAIN_FILE=firmware/stm32/cmake/arm-none-eabi.cmake \
    -DSTM32CUBE_F1_DIR=$HOME/STM32CubeF1
cmake --build build/stm32-debug
```

프레임 모듈의 호스트 단위 테스트는 다음 명령으로 돌립니다.

```bash
make -C firmware/protocol/test
```

## 플래시

- 가장 간단한 방법: NUCLEO를 USB로 연결하면 `NODE_F103RB` 드라이브가 생깁니다. Windows 탐색기에서 `veda_motor_fw.bin`을 그 드라이브로 복사하면 됩니다.
- 또는 `st-flash write build/stm32/veda_motor_fw.bin 0x08000000`(stlink-tools)을 씁니다.

## 확인

1. Pi의 `config.txt`에 `enable_uart=1`, `dtoverlay=disable-bt`, `dtoverlay=stm32-motor`(이 순서)를 넣고 시리얼 콘솔을 끈 뒤 재부팅합니다([config.txt.example](../../bsp/overlays/config.txt.example)). Yocto 이미지는 이미 들어 있습니다.
2. tank를 끈 상태에서 `ls /sys/bus/serial/devices/`(`serial0-0`), `ls -l /dev/stm32_motor`, `dmesg | grep -i stm32`(`link ready`)를 봅니다. 그다음 `sudo devcheck motor`에서 `motor: ... ready=1 ... L=0 R=0`과 `PASS`가 나와야 합니다. tank 없이 부팅해도 READY가 유지된다는 뜻입니다.
3. Pi 미연결 10초 리셋 반복 없음(릴리스 빌드, 7번보다 먼저): tank를 끄고 `sudo rmmod stm32_motor`로 keepalive를 멈춥니다. NUCLEO의 검은 RESET 버튼(B2)을 누른 뒤 Pi가 아무것도 보내지 않는 상태로 10초 둡니다. 그다음 `sudo modprobe stm32_motor`, `sudo devcheck motor`에서 `iwdg_reset=0`이어야 합니다. 링크가 없어도 감시 태스크가 IWDG를 계속 갱신한다는 뜻입니다.
4. tank를 실행합니다. `[STM32] status ready=1 ...` 로그가 나오고, W를 누르면 STATUS의 L/R 값이 바뀌어야 합니다.
5. 종료 즉시 정지: 주행 중 tank를 강제 종료(`kill -9 <pid>`)하면 곧바로 EN(PA6/PA7)이 LOW가 되어야 합니다(드라이버 release의 STOP). 멀티미터나 LED로 확인합니다. tank를 끈 상태에서 `sudo rmmod stm32_motor`도 같은 방식으로 정지해야 합니다(확인 뒤 `modprobe`).
6. 프로세스 멈춤: tank를 다시 실행해 주행 중 `kill -STOP <pid>`를 보냅니다. 200ms 안에 EN이 LOW가 되고 dmesg에 `no drive update for >200ms; sending STOP`이 나와야 합니다. 드라이버가 keepalive를 계속 보내므로 READY는 유지됩니다. `kill -CONT <pid>` 뒤에는 tank에 `[TANK] motor link lost (STM32 READY lost or drive updates stalled); all drive sources stopped`, dmesg에 `drive updates resumed`가 나오고, W를 다시 누르기 전까지 멈춰 있어야 합니다.
7. 디버그 정지(IWDG 리셋): 원시 프레임을 보내야 하므로 `config.txt`에서 `dtoverlay=stm32-motor`를 막고 재부팅합니다(`/dev/serial0` → `ttyAMA0`). Debug `.bin`을 플래시하고 아래를 실행한 뒤, 줄을 되살리고 재부팅합니다. `devcheck motor`에서 `iwdg_reset=1`이 나와야 합니다. Pi 재부팅은 STM32를 리셋하지 않으므로 플래그가 남아 있습니다. 끝나면 릴리스 `.bin`을 다시 플래시합니다.

   ```bash
   # [Pi] stm32-motor overlay를 뺀 부팅. 프레임 A5 7E 00 00 4B (DEBUG_HANG, seq 0)
   sudo stty -F /dev/serial0 115200 raw -echo
   sudo sh -c "printf '\245\176\000\000\113' > /dev/serial0"
   ```

8. 선택(직접 빌드 카드, gdb 필요) tick 스레드만 멈춤: tank를 정지 상태로 실행하고 `sudo gdb -q -ex 'set non-stop on' -p <pid>`로 붙습니다. `thread apply all bt`에서 main.cpp의 tick 스레드(`tank_drive::tick`을 부르는 람다) 번호 N을 찾고 `continue -a &`로 모두 풉니다. W로 주행한 뒤 `thread N`, `interrupt`를 입력하면 200ms 안에 dmesg에 `no drive update for >200ms; sending STOP`이 나오고 EN이 LOW가 되어야 합니다. `continue` 뒤에는 `[TANK] motor link lost ...`와 `drive updates resumed`가 나오고, 새 명령을 줄 때까지 멈춰 있어야 합니다. 끝나면 `detach`합니다.

## 한계

- 모터 실구동, 모터 드라이버 칩 종류와 전원은 확인하지 않았습니다.
- 엔코더나 속도 피드백이 없습니다. 0~255는 듀티 비율일 뿐입니다.
- 링크 신선도(200ms STOP)는 tank tick 스레드가 살아 있는지만 보장합니다. Qt MQTT 재연결 중에는 마지막 주행 명령이 유지됩니다(기존 tank 정책, 이번 범위 밖).
- Pi 쪽은 커널 serdev 드라이버입니다(TASK-003). tty 시절의 설계 이유와 옮긴 이유는 [bsp/docs/motor.md](../../bsp/docs/motor.md)에 있습니다. 원시 프레임 시험은 `stm32-motor` overlay를 빼고 부팅해야 합니다.
