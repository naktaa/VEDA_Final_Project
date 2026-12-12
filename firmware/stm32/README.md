# STM32 모터 제어 (NUCLEO-F103RB)

tank의 좌·우 모터를 NUCLEO-F103RB가 구동합니다. Raspberry Pi 4는 커널 serdev 드라이버(`stm32_motor`, [bsp/docs/motor.md](../../bsp/docs/motor.md))가 UART로 명령을 보내고, tank는 그 장치에 좌·우 값만 씁니다. **모터 실구동은 아직 확인하지 않았습니다.**

펌웨어는 STM32CubeIDE 프로젝트로 만듭니다. 레포에는 CubeMX가 생성한 파일에 붙일 코드와 새 앱 파일만 있고, `.ioc`와 생성 코드는 각자의 CubeIDE workspace에 둡니다. **이 구조(CubeIDE)로는 호스트 gcc 문법 검사만 했고, CubeIDE 빌드와 보드 확인은 아직입니다.**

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

| 경로 | 내용 | CubeIDE 프로젝트에서 |
| --- | --- | --- |
| [Core/Inc/app.h](Core/Inc/app.h) | 핀·타이밍 상수, 태스크 사이 공유 선언 | `Core/Inc/`에 복사 |
| [Core/Src/link_task.c](Core/Src/link_task.c) | 통신 태스크: DMA 순환 버퍼 읽기, 파싱, STATUS 응답, 수신 오류(ORE 등) 뒤 재시작 | `Core/Src/`에 복사 |
| [Core/Src/motor_task.c](Core/Src/motor_task.c) | 모터 태스크: 큐에서 최신 명령을 받아 CCR·BSRR을 직접 씀, 무명령 정지 | `Core/Src/`에 복사 |
| [Core/Src/watchdog_task.c](Core/Src/watchdog_task.c) | 감시 태스크: 생존 카운터 확인 뒤에만 IWDG 갱신 | `Core/Src/`에 복사 |
| [../protocol/](../protocol/motor_proto.h) | 프레임 인코딩·파서·CRC8. STM32와 커널 드라이버가 같은 파일을 씁니다 | `motor_proto.h` → `Core/Inc/`, `motor_proto.c` → `Core/Src/`에 복사 |
| [USER_CODE.md](USER_CODE.md) | 생성 파일(main.c, usart.c, freertos.c, stm32f1xx_it.c, FreeRTOSConfig.h)의 USER CODE 칸에 붙일 코드 | 칸마다 붙여 넣기 |

클럭, GPIO, TIM3, USART1·DMA, IWDG 초기화와 태스크 생성은 CubeMX 생성 코드가 합니다. 프로토콜을 바꾸면 `motor_proto.{h,c}`를 프로젝트에 다시 복사합니다.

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

## CubeIDE 프로젝트

### 1. 만들기와 설정

STM32CubeIDE에서 NUCLEO-F103RB(STM32F103RBTx) 프로젝트를 만들고 `.ioc`에서 아래만 바꿉니다. 나머지는 기본값이고, 보드 기본으로 켜지는 USART2·LD2·B1은 그대로 둬도 됩니다. 확인한 환경은 CubeIDE 1.18.1, STM32Cube FW_F1 V1.8.7입니다.

| CubeMX 위치 | 설정 | 이유 |
| --- | --- | --- |
| Clock Configuration | HSI/2 → PLL ×16 → SYSCLK 64MHz, APB1 /2 (보드 기본과 같음) | TIM3 클럭 64MHz |
| System Core → GPIO | PB12~PB15 `GPIO_Output`, 초기 Low | 방향 핀 |
| Timers → TIM3 | Clock Internal, CH1·CH2 `PWM Generation` (PA6·PA7). Prescaler 63, Counter Period 999, auto-reload preload Enable, CH1·CH2 Output compare preload **Disable** | PWM 1kHz. preload를 끄면 CCR=0(EN 끄기)이 바로 반영됨 |
| Connectivity → USART1 | Asynchronous 115200 8N1 (기본값). DMA Settings에 `USART1_RX` 추가: **Circular**, Priority High. NVIC Settings에서 USART1 global interrupt 켬 | Pi 링크 (PA9 TX, PA10 RX) |
| System Core → IWDG | Activated, prescaler 32, reload 312 | 약 250ms |
| Middleware → FREERTOS | Interface `CMSIS_V2`, TOTAL_HEAP_SIZE **8192** | 기본 3072로는 태스크 스택이 모자람 |
| FREERTOS → Tasks and Queues | 추가(모두 As external, Dynamic): `link`/AboveNormal/256/`link_task`, `motor`/High/128/`motor_task`, `watchdog`/Normal/128/`watchdog_task` | defaultTask는 남아 있어도 됨 |
| Project → Properties → C/C++ Build → Settings → MCU GCC Compiler → Preprocessor | **Debug 구성에만** `MOTOR_DEBUG_COMMANDS` | 시험용 DEBUG_HANG 명령(확인 7) |

- FreeRTOS를 켜면 CubeMX가 DMA1 Ch5·USART1 우선순위를 5로 바꾸고, HAL 타임베이스를 TIM4로 옮깁니다. 둘 다 그대로 둡니다. 두 ISR이 `osThreadFlagsSet`을 부르므로 우선순위는 5 이상이어야 합니다.
- PA10 풀업은 GUI에서 설정되지 않아 `usart.c` USER CODE에서 합니다([USER_CODE.md](USER_CODE.md#coresrcusartc)).

### 2. 코드 넣기

1. Generate Code를 누릅니다.
2. [구조](#구조) 표의 파일 6개를 프로젝트 `Core/Inc`, `Core/Src`에 복사합니다.
3. [USER_CODE.md](USER_CODE.md)의 블록을 각 생성 파일의 USER CODE 칸에 붙입니다.
4. Debug와 Release를 각각 빌드합니다. Generate Code를 다시 눌러도 붙인 코드가 남아 있는지 한 번 확인합니다. `tim.c`에 `__HAL_TIM_DISABLE_OCxPRELOAD`가 CH1·CH2 두 줄 있어야 합니다(Output compare preload Disable 확인).

### 3. 플래시

- CubeIDE에서 Run(ST-LINK)으로 바로 올립니다.
- 또는 Properties → C/C++ Build → Settings → MCU Post build outputs에서 "Convert to binary file"을 켜고, 빌드된 `.bin`을 NUCLEO를 USB로 연결하면 생기는 `NODE_F103RB` 드라이브에 복사합니다.

프레임 모듈의 호스트 단위 테스트는 레포에서 `make -C firmware/protocol/test`로 돌립니다.

### 이전(CMake) 펌웨어와 달라진 점

이전 CMake 버전은 `git show 809ad1e:firmware/stm32/src/main.c` 등으로 볼 수 있습니다.

| 항목 | 이전 | 지금 |
| --- | --- | --- |
| HAL 틱 | SysTick을 FreeRTOS와 함께 씀 | TIM4 (CubeMX 기본) |
| 초기화 | `main.c`에서 직접, PWM 시작 후 USART·IWDG | 생성 순서: GPIO → DMA → USART2 → IWDG → TIM3 → USART1, 그다음 PWM 시작. IWDG가 커널보다 먼저 켜지는 것은 같음 |
| 치명 오류 | `fatal_error()` | `Error_Handler()` (EN을 0으로 쓰고 멈춤은 같음) |
| ISR 우선순위 | DMA1 Ch5·USART1 6 | 5 (FreeRTOS API 호출 허용 범위 안) |
| 핸들 | `g_pi_uart`, `g_iwdg` | `huart1`, `hiwdg` |
| 태스크 | `osThreadNew` 직접 | CubeMX 생성(As external). 이름·우선순위·스택은 같음 |

## 확인

1. Pi의 `config.txt`에 `enable_uart=1`, `dtoverlay=disable-bt`, `dtoverlay=stm32-motor`(이 순서)를 넣고 시리얼 콘솔을 끈 뒤 재부팅합니다([config.txt.example](../../bsp/overlays/config.txt.example)). Yocto 이미지는 이미 들어 있습니다.
2. tank를 끈 상태에서 `ls /sys/bus/serial/devices/`(`serial0-0`), `ls -l /dev/stm32_motor`, `dmesg | grep -i stm32`(`link ready`)를 봅니다. 그다음 `sudo devcheck motor`에서 `motor: ... ready=1 ... L=0 R=0`과 `PASS`가 나와야 합니다. tank 없이 부팅해도 READY가 유지된다는 뜻입니다.
3. Pi 미연결 10초 리셋 반복 없음(릴리스 빌드, 7번보다 먼저): tank를 끄고 `sudo rmmod stm32_motor`로 keepalive를 멈춥니다. NUCLEO의 검은 RESET 버튼(B2)을 누른 뒤 Pi가 아무것도 보내지 않는 상태로 10초 둡니다. 그다음 `sudo modprobe stm32_motor`, `sudo devcheck motor`에서 `iwdg_reset=0`이어야 합니다. 링크가 없어도 감시 태스크가 IWDG를 계속 갱신한다는 뜻입니다.
4. tank를 실행합니다. `[STM32] status ready=1 ...` 로그가 나오고, W를 누르면 STATUS의 L/R 값이 바뀌어야 합니다.
5. 종료 즉시 정지: 주행 중 tank를 강제 종료(`kill -9 <pid>`)하면 곧바로 EN(PA6/PA7)이 LOW가 되어야 합니다(드라이버 release의 STOP). 멀티미터나 LED로 확인합니다. tank를 끈 상태에서 `sudo rmmod stm32_motor`도 같은 방식으로 정지해야 합니다(확인 뒤 `modprobe`).
6. 프로세스 멈춤: tank를 다시 실행해 주행 중 `kill -STOP <pid>`를 보냅니다. 200ms 안에 EN이 LOW가 되고 dmesg에 `no drive update for >200ms; sending STOP`이 나와야 합니다. 드라이버가 keepalive를 계속 보내므로 READY는 유지됩니다. `kill -CONT <pid>` 뒤에는 tank에 `[TANK] motor link lost (STM32 READY lost or drive updates stalled); all drive sources stopped`, dmesg에 `drive updates resumed`가 나오고, W를 다시 누르기 전까지 멈춰 있어야 합니다.
7. 디버그 정지(IWDG 리셋): 원시 프레임을 보내야 하므로 `config.txt`에서 `dtoverlay=stm32-motor`를 막고 재부팅합니다(`/dev/serial0` → `ttyAMA0`). Debug 구성으로 빌드해 플래시하고 아래를 실행한 뒤, 줄을 되살리고 재부팅합니다. `devcheck motor`에서 `iwdg_reset=1`이 나와야 합니다. Pi 재부팅은 STM32를 리셋하지 않으므로 플래그가 남아 있습니다. 끝나면 Release 구성을 다시 플래시합니다.

   ```bash
   # [Pi] stm32-motor overlay를 뺀 부팅. 프레임 A5 7E 00 00 4B (DEBUG_HANG, seq 0)
   sudo stty -F /dev/serial0 115200 raw -echo
   sudo sh -c "printf '\245\176\000\000\113' > /dev/serial0"
   ```

8. 선택(직접 빌드 카드, gdb 필요) tick 스레드만 멈춤: tank를 정지 상태로 실행하고 `sudo gdb -q -ex 'set non-stop on' -p <pid>`로 붙습니다. `thread apply all bt`에서 main.cpp의 tick 스레드(`tank_drive::tick`을 부르는 람다) 번호 N을 찾고 `continue -a &`로 모두 풉니다. W로 주행한 뒤 `thread N`, `interrupt`를 입력하면 200ms 안에 dmesg에 `no drive update for >200ms; sending STOP`이 나오고 EN이 LOW가 되어야 합니다. `continue` 뒤에는 `[TANK] motor link lost ...`와 `drive updates resumed`가 나오고, 새 명령을 줄 때까지 멈춰 있어야 합니다. 끝나면 `detach`합니다.

## 한계

- CubeIDE 구조로는 빌드·보드 확인 전입니다. 확인 1~7을 다시 해야 합니다.
- 모터 실구동, 모터 드라이버 칩 종류와 전원은 확인하지 않았습니다.
- 엔코더나 속도 피드백이 없습니다. 0~255는 듀티 비율일 뿐입니다.
- 링크 신선도(200ms STOP)는 tank tick 스레드가 살아 있는지만 보장합니다. Qt MQTT 재연결 중에는 마지막 주행 명령이 유지됩니다(기존 tank 정책, 이번 범위 밖).
- Pi 쪽은 커널 serdev 드라이버입니다(TASK-003). tty 시절의 설계 이유와 옮긴 이유는 [bsp/docs/motor.md](../../bsp/docs/motor.md)에 있습니다. 원시 프레임 시험은 `stm32-motor` overlay를 빼고 부팅해야 합니다.
