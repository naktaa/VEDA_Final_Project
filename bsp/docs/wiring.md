# 배선: Raspberry Pi 4 40핀·CSI

bsp-study `docs/bringup.md`의 핀 연결표를 옮겼다. ●·○ 표시와 "사용자 확인" 기록은 bsp-study 보드 기준이다.

## tank 모터 배선: STM32 (실구동 미검증)

모터 PWM·방향은 NUCLEO-F103RB가 구동하고, Pi는 UART로 명령만 보낸다([firmware/stm32](../../firmware/stm32/README.md)). 코드와 이 표만 바꿨고 모터를 실제로 돌려 확인하지 않았다. 배선을 바꿀 때는 전원을 분리한다.

| 연결 | Pi (BCM / 물리) | NUCLEO-F103RB | 비고 |
| --- | --- | --- | --- |
| UART | GPIO14 TXD / 8 | PA10 USART1_RX (Arduino D2) | 3.3V 신호끼리 직결, 115200 8N1 |
| UART | GPIO15 RXD / 10 | PA9 USART1_TX (Arduino D8) | |
| GND | GND / 25 | GND | 모터 드라이버 GND까지 공통 |

| 모터 드라이버 | NUCLEO-F103RB | 비고 |
| --- | --- | --- |
| L_EN | PA6 TIM3_CH1 (Arduino D12) | PWM 1kHz. **외부 10k 풀다운 → GND** |
| R_EN | PA7 TIM3_CH2 (Arduino D11) | 같음 |
| L_IN1 / L_IN2 | PB12 / PB13 (CN10 morpho) | 정방향 IN1=LOW, IN2=HIGH(기존 tank 규칙) |
| R_IN1 / R_IN2 | PB14 / PB15 (CN10 morpho) | 같음 |

- EN 풀다운은 STM32가 리셋·플래시 중이라 PA6/PA7이 입력(플로팅)일 때 모터가 돌지 않게 한다.
- `config.txt`에 `enable_uart=1`, `dtoverlay=disable-bt`, `dtoverlay=stm32-motor`(이 순서)가 있어야 하고 시리얼 콘솔은 꺼야 한다([config.txt.example](../overlays/config.txt.example), [motor](motor.md)).
- 이전 배치: VEDA 원래 배선(EN GPIO18/19, IN GPIO20/16/26/13)은 마이크 I2S와 겹쳤다. 그 뒤 Pi 직접 구동(EN GPIO12/13, IN GPIO5/6/16/26)으로 옮겼다가 STM32로 바꿨다. 지금 Pi 모터 핀은 쓰지 않는다.

## 모듈과 핀 연결표

배선은 이 절에서 한 번만 관리한다. **물리 핀 번호는 Pi 40핀 헤더 위치, BCM GPIO는 신호 번호**다. 두 번호를 섞지 않는다. 상태는 사용자 확인 완료·제안·확인 대기로 구분하며, 제안된 연결을 실제 연결로 기록하지 않는다. 배선 변경은 전원 분리 상태에서 수행한다.

### 보유 모듈

| 모듈 | 사용자 확인 | 현재 상태·남은 확인 |
| --- | --- | --- |
| GY-521 / MPU-6050 | 예전에 디바이스마트에서 구매한 저가형이며 VCC/GND/SCL/SDA/XDA/XCL/AD0/INT 표기가 앞선 예시와 같다고 확인 | 정확한 판매 상품·회로·레귤레이터·AD0 풀다운은 미확인. VCC/GND/SDA/SCL 배선 완료와 주소 0x68의 WHO_AM_I=0x68 응답 확인. AD0 외부 선 연결 상태는 별도 확인 필요 |

| 카메라 모듈 (IMX219) | VEDA Final에서 쓴 모듈을 그대로 사용 | `rpicam-hello --list-cameras`에서 `imx219 [3280x2464 10-bit RGGB]` 인식 확인. 판매 모델명(Camera Module v2 정품 여부)은 미확인 |

| INMP441 I2S 마이크 모듈 | VDD·GND·SCK·WS·SD·L/R 6핀 모듈 | 14단계 배선 연결, `inmp441` 카드 녹음 확인. 배선은 아래 40핀 표(●) |

### 카메라 연결

| 연결 | Pi 쪽 | 버스·주소 | 상태 |
| --- | --- | --- | --- |
| 15핀 리본 케이블 | CAMERA(CSI) 커넥터, Unicam 1(`fe801000.csi`) | 데이터 CSI-2 2레인, 제어 카메라 전용 I2C `i2c-10` 주소 0x10 | 사용자 연결, `10-0010` 바인딩 확인 |

40핀 헤더를 쓰지 않으므로 GY-521 배선·I2C1과 겹치지 않는다. 연결·분리는 전원을 뺀 상태에서 한다. 장착 방향과 overlay 기본 `rotation=180`의 관계는 미확인이다.

### GY-521 배선

사용자가 아래 전원·SDA/SCL 배선 완료를 보고했고, 주소 0x68에서 식별값을 읽었다. AD0 외부 선 상태는 응답값만으로 판단하지 않는다. 핀 순서가 아니라 기판의 신호 표기를 기준으로 연결한다.

| 모듈 핀 | Pi 물리 핀 | BCM GPIO / 기능 | 용도 | 상태 |
| --- | --- | --- | --- | --- |
| VCC | 1 | 3.3V 전원 | 우선 3.3V 공급 기준 | 사용자 연결 완료 확인 |
| GND | 6 | GND | 공통 접지 | 사용자 연결 완료 확인 |
| SDA | 3 | GPIO2 / SDA1 | I2C 데이터 | 사용자 연결 완료 확인 |
| SCL | 5 | GPIO3 / SCL1 | I2C 클럭 | 사용자 연결 완료 확인 |
| AD0 | 선택: 9 | GND | 외부 LOW 고정 시 주소 0x68 | 추가 연결 여부 미정. 보드 기본 상태 확인 필요 |
| INT | 11 | GPIO17 / IRQ 입력 | Data Ready, active HIGH·래치 | GPIO17 IRQ 실측 확인. 물리11 연결 설계이며 입력·풀다운 적용 |
| XDA / XCL | 연결하지 않음 | 미할당 | 보조 I2C | 현재 단계 미사용 계획 |

Pi GPIO는 3.3V 신호이고 5V tolerant가 아니다. 3.3V·GND 핀은 GPIO 데이터 핀이 아니다. 정확한 GY-521 변형의 전원 회로는 확인 전이므로 센서 응답이 없다고 임의로 5V로 올리지 않는다.

### Pi 핀 사용 현황

GY-521의 물리 핀 1·3·5·6 연결을 사용자 보고로 확인했다. 물리 핀 9의 AD0 연결 여부는 아직 확정하지 않았다.

| 물리 핀 | 기능 | 연결 대상 | 다른 모듈 추가 시 기준 |
| --- | --- | --- | --- |
| 1 | 3.3V | GY-521 VCC | 모듈 전압·소비 전류를 함께 확인 |
| 3 | GPIO2 / SDA1 | GY-521 SDA | 같은 I2C 버스 공유 가능, 주소·신호 전압 확인 |
| 5 | GPIO3 / SCL1 | GY-521 SCL | 같은 I2C 버스 공유 가능, 주소·신호 전압 확인 |
| 6 | GND | GY-521 GND | 공통 접지 |
| 9 | GND | AD0 LOW 고정 시 선택 | 현재 사용 확정 아님 |
| 11 | GPIO17 | MPU6050 INT 연결 후보 | Data Ready IRQ 동작 확인. 다른 모듈에 중복 할당하지 않음 |

### 40핀 한눈에 보기

● 연결됨(사용자 확인) · ○ 계획(해당 단계에서 실물 확인 후 확정) · 빈칸은 미사용. 카메라는 CSI 커넥터라 40핀을 쓰지 않는다.

| 용도 | 기능 | 핀 | 핀 | 기능 | 용도 |
| --- | --- | :-: | :-: | --- | --- |
| ● IMU VCC | 3.3V | 1 | 2 | 5V | ● 초음파 VCC |
| ● IMU SDA · ● PCA9685 SDA (공유, 브레드보드 분기) | GPIO2 SDA1 | 3 | 4 | 5V | (여유 5V) |
| ● IMU SCL · ● PCA9685 SCL (공유, 브레드보드 분기) | GPIO3 SCL1 | 5 | 6 | GND | ● IMU GND |
|  | GPIO4 | 7 | 8 | GPIO14 TXD | ○ STM32 PA10(RX) |
| (AD0 LOW 선택) | GND | 9 | 10 | GPIO15 RXD | ○ STM32 PA9(TX) |
| ● IMU INT | GPIO17 | 11 | 12 | GPIO18 PCM_CLK | ● 마이크 SCK |
|  | GPIO27 | 13 | 14 | GND | ● 초음파 GND |
|  | GPIO22 | 15 | 16 | GPIO23 | ● 초음파 Trig |
| ● 마이크 VDD · ● PCA9685 VCC (공유, 브레드보드 3.3V 레일) | 3.3V | 17 | 18 | GPIO24 | ● 초음파 Echo(분압) |
|  | GPIO10 MOSI | 19 | 20 | GND | ● PCA9685 GND |
|  | GPIO9 MISO | 21 | 22 | GPIO25 |  |
|  | GPIO11 SCLK | 23 | 24 | GPIO8 CE0 |  |
| ○ STM32·모터 GND(공통) | GND | 25 | 26 | GPIO7 CE1 |  |
| (HAT EEPROM, 사용 금지) | GPIO0 | 27 | 28 | GPIO1 | (HAT EEPROM, 사용 금지) |
|  | GPIO5 | 29 | 30 | GND |  |
|  | GPIO6 | 31 | 32 | GPIO12 PWM0 |  |
|  | GPIO13 PWM1 | 33 | 34 | GND | ● 마이크 L/R |
| ● 마이크 WS | GPIO19 PCM_FS | 35 | 36 | GPIO16 |  |
|  | GPIO26 | 37 | 38 | GPIO20 PCM_DIN | ● 마이크 SD |
| ● 마이크 GND | GND | 39 | 40 | GPIO21 PCM_DOUT | (I2S pinctrl이 점유, 다른 용도 금지) |

**공유 지점** (모듈을 동시에 쓸 때)

| 공유 대상 | Pi 핀 | 장치 | 방법 | 주의 |
| --- | --- | --- | --- | --- |
| 3.3V | 17 | 마이크 VDD, PCA9685 VCC | 브레드보드 3.3V 레일 | 레일에는 3.3V만 둔다(5V 물리 2·4와 구분). 물리 1은 IMU 전용. 합계 전류와 Pi 3.3V 허용 전류는 확인 필요 |
| I2C1 SDA·SCL | 3·5 | IMU `0x68`, PCA9685 `0x40`(All Call `0x70`) | 브레드보드 한 열씩 분기 | 주소로 구분. Pi 보드 1.8kΩ 풀업과 모듈 풀업이 병렬로 붙음(모듈 풀업 값 확인 필요). PCA9685 VCC는 반드시 3.3V(5V면 모듈 풀업 때문에 SDA·SCL이 5V가 됨) |
| GND | 6·14·20·39 등 | 장치마다 개별 핀 | Pi 안에서 모두 연결됨 | 외부 전원을 쓰면 그 GND를 Pi GND와 공통으로 둔다 |

**겹침·주의**
- 마이크 I2S(GPIO18~20)와 VEDA 모터 배선이 겹치므로 모터 구동은 STM32로 옮겼다(위 tank 모터 배선). Pi는 GPIO14/15 UART만 쓰고, PL011을 헤더로 돌리므로(`disable-bt`) 온보드 블루투스는 쓰지 않는다.
- 초음파 Echo는 5V 출력이라 분압 후 연결한다. 서보 V+·모터 전원은 Pi 5V가 아닌 외부 전원을 쓰고 GND만 공통으로 둔다.
- 3.3V는 물리 1·17 두 핀뿐이다. IMU·마이크·PCA9685 로직만 연결한다(분배는 위 공유 지점 표).

새 모듈은 위 형식으로 모듈별 연결표와 Pi 핀 현황에 반영한다. 임의 GPIO를 중복 할당하지 않고 전원·GND 공유와 I2C 버스 공유를 구분한다. 사용하지 않은 핀도 자동으로 여유 핀이라 가정하지 말고 overlay·다른 기능의 점유를 확인한다.

### AD0와 I2C 주소

MPU-6050의 AD0가 LOW면 7비트 주소 0x68, HIGH면 0x69다. **외부 선을 연결하지 않음과 칩의 입력이 떠 있음은 다르다.** 모듈에 풀다운이 있으면 외부 AD0 선 없이도 LOW를 유지할 수 있다. 현재 저가형 기판의 풀다운 유무는 확인하지 않았으므로 미연결 상태를 무조건 0x68이라고 단정하지 않는다.

사용자는 과거에 AD0 외부 선 없이 사용한 경험이 있다. 당시 기본 전압이 어떻게 결정됐는지는 회로·측정 기록이 없어 확인할 수 없다. 앞선 GND 연결 제안은 주소를 LOW로 명시하려는 선택이지 모든 GY-521에서 외부 선이 필수라는 뜻은 아니다. 미연결로 사용할 경우 실제 주소 응답을 확인한 뒤 표에 반영한다.

### 현재 버스·후속 계획

커스텀 커널에서 i2c-1과 컨트롤러 fe804000.i2c의 연결은 sysfs 출력으로 확인했다. 사용자가 `/dev/i2c-1`과 i2ctransfer 설치를 확인했다. `1-0068/driver`·`1-0069/driver` 링크가 없는 상태에서 `sudo i2ctransfer -y 1 w1@0x68 0x75 r1`을 실행해 `0x68`을 받았다. 주소 0x68에서 WHO_AM_I 응답을 확인했다. 이후 새 학습 드라이버에서도 식별값 0x68·바인딩·overlay 제거와 모듈 해제를 사용자 출력으로 확인했다. 이후 raw 한 샘플과 misc 문자 인터페이스를 통한 앱 20회 폴링·재실행·g/deg/s 단위 출력·정상 종료도 사용자 로그로 확인했다. INT는 GPIO17(물리11) 경로의 Data Ready IRQ 증가·해제를 사용자 출력으로 확인했으며 측정 정확도·실제 수집률 검증은 남아 있다. [실습·재현](https://github.com/naktaa/bsp-study/blob/main/docs/learning/06-mpu6050.md).

기존 프로젝트의 I2C bus 1·주소 0x68·GPIO line offset 17·FIFO·500Hz 목표는 비교 기준이다. GPIO17을 현재 INT 배선으로 확정하거나 500Hz가 실제 측정됐다고 기록하지 않는다. IRQ 핀·전원/I/O 전압·AD0 상태·센서 식별값은 해당 단계에서 실물과 함께 확인한다.

근거: [Pi 공식 GPIO 핀 배치·신호 전압](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#gpio-pinout-map), [MPU-6000/6050 제조사 사양서 9.2절](https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/mpu-6000-datasheet1.pdf). 다른 판매사의 모듈 회로를 현재 기판의 회로로 간주하지 않는다.

