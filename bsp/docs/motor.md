# 모터 링크: STM32 (직접 작성 serdev 드라이버 + overlay)

## 1. 요약

### 왜 커널 드라이버로 옮겼나
이전 단계(커밋 `f835778`·`9c254c4`)에서는 Pi 쪽을 사용자 공간 tty로 만들었다. tank의 `Stm32Link`가 `/dev/serial0`을 termios로 열고, 자체 스레드가 20ms마다 프레임을 보냈다. 이유는 다음과 같다.

- 프로토콜과 펌웨어를 먼저 굳히는 단계였다. 프레임을 바꿔도 커널 모듈 재빌드나 재부팅 없이 tank만 다시 빌드하면 됐다.
- 포트 설정은 termios만으로 충분했다. `printf`로 원시 프레임을 보내는 시험(`DEBUG_HANG`)도 바로 할 수 있었다.
- 커널로 옮기는 일은 프로토콜이 굳은 뒤로 미뤘다.

프로토콜과 펌웨어 로직이 굳었다고 보고 링크를 커널 serdev 드라이버로 옮겼다. 모터 실구동은 출력 기록이 없어 미검증이다. 옮긴 이유는 다음과 같다.

- **닫히면 즉시 STOP:** 프로세스가 죽거나 `kill -9`로 끝나도 커널이 장치의 `release`를 부른다. 드라이버가 그 자리에서 STOP을 보낸다. 전에는 STM32의 200ms 무명령 정지를 기다려야 했다.
- **keepalive가 사용자 공간 스케줄링과 무관:** 20ms 송신을 커널 work가 한다. 그래서 tank 스레드가 밀리거나 멈춰도 링크 자체는 끊기지 않는다. 드라이버는 두 경우를 구분해서 처리한다.
  - tank가 멈춤(write가 있던 명령이 200ms 동안 끊김) → STOP을 보내고, 끊김 사건(`ready_lost`)을 남긴다. 재개해도 tank가 모든 입력원을 0으로 만들어 옛 명령으로 다시 움직이지 않는다.
  - STM32가 READY를 내림(READY 없는 STATUS 수신) → ready=0이 되고 `ready_lost`를 남긴다.
  - STATUS가 500ms 동안 아예 없음(선 빠짐, STM32 정지) → read의 ready만 0이 된다. `ready_lost`는 남기지 않으므로 tank는 ready가 1→0으로 바뀌는 것으로 감지한다.
- **장치는 DT가 선언한다:** tank는 포트 번호, baud, 프레임, CRC를 모른다. 좌·우 값만 쓴다. 한 번에 한 프로세스만 열 수 있어서 devcheck와 tank가 같은 링크에 동시에 쓰는 일도 없다.

옮기면서 생긴 대가도 있다.

- 프로토콜을 바꾸면 모듈도 다시 빌드해야 한다.
- uart0에 자식 노드가 붙으면 `ttyAMA0`(`/dev/serial0`)이 만들어지지 않는다. 그래서 원시 프레임 시험은 overlay를 빼고 부팅해서 한다(6장).

### 한눈에
- **역할:** `/dev/stm32_motor`에 쓴 좌·우 값(−255~255)을 20ms마다 STM32에 보내고, STATUS 응답을 해석해 상태로 돌려준다.
- **상태:** 모듈·dtbo는 Yocto 커널 빌드 트리(6.6.63)로 컴파일만 직접 확인했다(경고 0). 보드 확인은 사용자 보고만 있고 출력은 없다. 모터 실구동은 **미검증**이다.
- **담당 파일:**
  - 드라이버 [stm32_motor.c](../drivers/stm32_motor/stm32_motor.c)
  - 인터페이스 [stm32_motor_uapi.h](../drivers/stm32_motor/stm32_motor_uapi.h)
  - overlay [stm32-motor-overlay.dts](../overlays/stm32-motor-overlay.dts)
  - 프레임 모듈 [motor_proto.c](../../firmware/protocol/motor_proto.c): STM32와 같은 파일
  - Yocto [stm32-motor.bb](../yocto/meta-veda/recipes-kernel/stm32-motor/stm32-motor.bb)
- **STM32 쪽:** [firmware/stm32](../../firmware/stm32/README.md)(프로토콜·타이밍·확인 순서), 배선은 [wiring](wiring.md#tank-모터-배선-stm32-실구동-미검증)

## 2. 구성
흐름: `config.txt dtoverlay=disable-bt → dtoverlay=stm32-motor → uart0(PL011) 아래 serdev 자식 → stm32_motor probe → /dev/stm32_motor(misc)`

| 항목 | 값 |
| --- | --- |
| HW 연결 | GPIO14 TXD → PA10, GPIO15 RXD ← PA9, GND 공통 ([wiring](wiring.md#tank-모터-배선-stm32-실구동-미검증)) |
| DT/overlay | `disable-bt`가 PL011을 GPIO14/15로 돌리고, `stm32-motor`가 `&uart0` 아래 `compatible = "veda,stm32-motor"`, `current-speed = <115200>`을 붙인다. 순서는 `disable-bt` 다음 |
| 커널 config | `CONFIG_SERIAL_DEV_BUS=y`, `CONFIG_SERIAL_DEV_CTRL_TTYPORT=y`, `CONFIG_SERIAL_AMBA_PL011=y`(Yocto 6.6.63 기본 config에 이미 있음) |
| 드라이버 | 외부 모듈 `stm32_motor.ko`. probe에서 `current-speed`를 읽어 baud로 쓴다(없으면 probe 실패). 흐름 제어 끔, 패리티 없음 |
| 자동 적재 | `veda,stm32-motor` modalias로 udev가 올린다 |
| 사용자 인터페이스 | `/dev/stm32_motor`, 한 번에 하나만 open(두 번째는 `EBUSY`) |

### 사용자 인터페이스
| 연산 | 형식 | 동작 |
| --- | --- | --- |
| `open` | 하나만(두 번째는 `EBUSY`) | 명령 0, ready_lost를 지우고 첫 write 전까지 STOP |
| `write` | `struct stm32_motor_cmd { __s16 left, right; }` 정확히 4바이트(아니면 `EINVAL`) | ±255로 자르고 시각을 기록한다. open 뒤 첫 write 전에는 STOP |
| `read` | `struct stm32_motor_state` 8바이트(count가 작으면 `EINVAL`), 막지 않음 | flags·rx_errors·ready·ready_lost·적용 L/R. **ready_lost는 STM32 READY 상실 또는 Pi 명령 끊김 사건이고, 1이면 이 read가 표시를 지우고 보관 명령을 0으로 만든다** |
| `close` | 프로세스 종료 포함 | 명령을 0으로 만들고 즉시 STOP |

### 20ms마다 보내는 프레임
| 조건(위부터) | 프레임 |
| --- | --- |
| 마지막 STATUS에 READY 없음(부팅·STM32 리셋·무명령 정지 뒤) | PING |
| 연 프로세스 없음 / open 뒤 첫 write 전 / 200ms 넘게 write 없음 / ready_lost가 남아 있음 | STOP |
| 그 밖 | DRIVE(보관한 L/R) |

- STM32는 STOP도 명령으로 받아 무명령 타이머를 갱신한다. 그래서 tank가 없어도 READY가 유지되고 L/R은 0이다.
- 송신은 상태 mutex 밖에서 `serdev_device_write_buf`로 한다. 이 함수는 블로킹하지 않는다.
- work·release·remove는 "프레임 결정 → 송신"을 송신 전용 `tx_lock`(상태 mutex보다 먼저 잡음) 안에서 한다. 그래서 `close` 직후에도 마지막 프레임은 항상 STOP이다. work가 먼저 정한 옛 DRIVE가 release의 STOP 뒤에 나가는 일이 없다.
- 반환값이 프레임 길이보다 작으면(링이 참, 음수 오류 포함) 그 프레임은 버리고 `tx_errors`를 하나 올린 뒤 dmesg에 `tx short ... (tx_errors=N)` 경고를 낸다(ratelimit). 다음 주기에 새 프레임을 보낸다.

### 정지 경로
| 상황 | 누가 멈추나 | 시간 |
| --- | --- | --- |
| tank 종료·`kill -9` | 드라이버 `release` → STOP | 즉시 |
| tank 멈춤(`kill -STOP`, tick 스레드 멈춤) | 드라이버: 200ms write 없음 → STOP + ready_lost. 재개 뒤 tank가 모든 입력원 0 | 200ms |
| 커널·Pi 멈춤, 선 빠짐 | STM32 무명령 정지 → READY 내림 | 200ms |
| STM32 태스크 멈춤 | IWDG 리셋 → READY 없음 → 드라이버가 ready_lost 표시 후 PING, tank가 모든 입력원 0 | 공칭 약 250ms, LSI 오차로 최악 약 330ms |
| STM32 HardFault·초기화 실패·`configASSERT` | 처리기가 EN(PWM)을 0으로 쓰고 멈춤 → IWDG 리셋 | 정지는 즉시, 리셋은 위와 같음 |
| `rmmod stm32_motor`(tank 끈 상태) | `remove` → STOP, 송신 완료까지 최대 50ms 대기 | 즉시 |

- tank가 열고 있는 동안 `rmmod`는 "in use"로 거부된다(fops `owner`). `suppress_bind_attrs`로 sysfs 수동 unbind도 막았다. 열린 파일이 해제된 드라이버 상태를 쓰지 않게 하기 위해서다.

## 3. 빌드·배포
- **Yocto:** `veda-image`에 `stm32-motor`가 들어 있다. `veda-devices.inc`가 dtbo와 `dtoverlay=stm32-motor` 줄을 넣는다.
- **직접 빌드 커널:**

```bash
# [WSL] ~/bspworkspace/VEDA_Final_Project
make -C bsp/drivers/stm32_motor deploy KDIR=...      # stm32_motor.ko → pi:~/bsp/modules
make -C bsp/overlays deploy KDIR=...                 # stm32-motor.dtbo 포함
```

`config.txt`에서 `dtoverlay=disable-bt` 다음 줄에 `dtoverlay=stm32-motor`를 넣는다([config.txt.example](../overlays/config.txt.example)).

## 4. 정상 동작 확인
tank를 끈 상태에서 본다.

```bash
# [Yocto] root
ls /sys/bus/serial/devices/        # serial0-0
ls -l /dev/stm32_motor
dmesg | grep -i stm32              # "115200 baud, /dev/stm32_motor", "link ready (flags 0x0?)"
devcheck motor                     # motor: ... ready=1 ... L=0 R=0, PASS
```

tank 연동, 정지 경로, IWDG 확인은 [firmware/stm32 확인](../../firmware/stm32/README.md#확인) 순서를 따른다.

## 5. 변경 가이드
| 하고 싶은 일 | 고칠 파일 | 같이 맞출 것 | 확인 |
| --- | --- | --- | --- |
| 프레임 변경 | `firmware/protocol/motor_proto.{h,c}` | CubeIDE 프로젝트에 다시 복사해 펌웨어 재빌드·플래시, 모듈 재빌드 | `make -C firmware/protocol/test` |
| baud 변경 | overlay `current-speed` | 펌웨어 USART1 설정 | dmesg의 baud |
| 주기·시간 초과 | `stm32_motor.c`의 `STM32_MOTOR_*_MS` | 펌웨어 `MOTOR_CMD_TIMEOUT_MS`(200ms)보다 keepalive가 충분히 짧게 | 4장 + tank 정지 경로 |
| 상태 필드 추가 | `stm32_motor_uapi.h` | 드라이버·tank의 `static_assert` 크기, devcheck 출력 | 세 곳 빌드 |

## 6. 트러블슈팅
먼저 볼 계층: 2 부팅(`config.txt` 순서) → 3 DT → 4 모듈 적재.

| 계층 | 증상 | 먼저 확인 | 원인 | 조치 |
| --- | --- | --- | --- | --- |
| 3 DT | `/sys/bus/serial/devices/`가 비어 있음 | `ls /proc/device-tree/soc/serial@7e201000/` | `stm32-motor` overlay가 없거나 `disable-bt`보다 앞에 있음 | `config.txt` 순서 수정 |
| 4 모듈 | `serial0-0`은 있는데 `/dev/stm32_motor` 없음 | `lsmod \| grep stm32`, `dmesg` | 모듈 미설치, 또는 probe 실패(`missing current-speed` 등) | `modprobe stm32_motor`, overlay 확인 |
| 8 사용자 | tank `open /dev/stm32_motor: Device or resource busy` | `fuser /dev/stm32_motor` | devcheck 등 다른 프로세스가 열고 있음 | 그 프로세스 종료 |
| 4 모듈 | (지원하지 않음) 장치가 열린 채 부모 UART가 제거됨 | 런타임 overlay 제거, PL011 unbind를 했는지 | `suppress_bind_attrs`는 이 드라이버의 unbind만 막는다. 부모가 사라지면 remove 뒤 release가 해제된 드라이버 상태를 쓸 수 있다 | overlay는 `config.txt`로만 적용하고, 런타임 overlay 제거·PL011 unbind는 하지 않는다. 바꿀 때는 tank를 끄고 재부팅 |
| 4 모듈 | dmesg에 `tx short ... frame dropped` 반복 | `tx_errors` 증가 속도 | PL011 송신이 막힘(포트 비활성 등) | 모듈 다시 적재, 배선·overlay 확인 |
| 8 사용자 | ready=0 유지, dmesg에 `link ready` 없음 | 배선 TX↔RX 교차, STM32 전원·플래시 | STATUS가 오지 않음 | wiring 확인, STM32 리셋 |
| 8 사용자 | `/dev/serial0`이 없어 원시 프레임 시험을 못 함 | `config.txt` | serdev 자식이 있으면 tty가 만들어지지 않음(rmmod로도 돌아오지 않음) | 아래 복구 절차 |

### 조치 절차: 원시 tty로 되돌리기
1. `config.txt`에서 `dtoverlay=stm32-motor` 줄을 지우거나 `#`으로 막고 재부팅한다.
2. `ls -l /dev/serial0`이 `ttyAMA0`을 가리키는지 본다. `/dev/stm32_motor`는 없어야 한다.
3. 시험이 끝나면 줄을 되살리고 재부팅한다. 이 상태에서 tank는 모터 링크를 열지 못한다. tty 방식(`9c254c4` 빌드)의 tank 바이너리가 있어야 tty로 구동할 수 있다.
