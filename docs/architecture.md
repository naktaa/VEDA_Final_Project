# VEDA 아키텍처

## 개요

VEDA는 MQTT를 공통 제어/상태 버스로 사용하고, 영상 스트림은 RTSP 또는 HTTP로 따로 전달하는 구조입니다.

## 데이터 흐름

1. `server/`는 CCTV RTSP를 읽어 `wiserisk/p1/pose`, `wiserisk/map/H_img2world`, `wiserisk/map/graph`를 발행합니다.
2. `tank/`는 RC 탱크 영상과 제어를 담당하고 `wiserisk/rc/*` 토픽으로 상태/명령을 주고받습니다.
3. `ruview/`는 ESP32-S3에서 Wi-Fi CSI 또는 테스트 UDP 트래픽을 송신합니다.
4. `qt/`는 `wiserisk/#`를 구독하고, CCTV/탱크 스트림과 MQTT 이벤트를 하나의 관제 UI로 합칩니다.
5. 탱크 주행 명령은 `tank/` → `/dev/stm32_motor`(`bsp/` serdev 드라이버) → UART → STM32(`firmware/stm32/`) → 모터 드라이버 순서로 전달됩니다. 모터 실구동은 미검증입니다.

## 모듈별 책임

- `server/`
  - pose 추정
  - homography/map 배포
  - 카메라/바닥 캘리브레이션 도구 제공
- `tank/`
  - 주행 제어 우선순위 `Qt = controller > auto`
  - IMU/LK 기반 하이브리드 EIS
  - RTSP 송출, MJPEG/tiltVR, PTZ
  - 모터 좌우 값을 `/dev/stm32_motor`에 write, READY 상실은 read로 확인
- `ruview/`
  - ESP-IDF 기반 보드 설정
  - UDP target IP/port, node ID를 `menuconfig`로 관리
- `qt/`
  - 이벤트 리스트, 맵 오버레이, RC 제어, clip popup
  - 관제용 런타임 설정은 `config/runtime.ini` 또는 `config/runtime.ini.example`
- `bsp/`
  - tank 보드(Raspberry Pi 4) 커널 드라이버·Device Tree overlay·U-Boot·Yocto 레이어
  - STM32 모터 링크 드라이버: 20ms keepalive, 명령 끊김·close 때 STOP
- `firmware/`
  - `stm32/`: 모터 PWM, Pi 명령이 끊기면 정지, IWDG
  - `protocol/`: Pi↔STM32 프레임 인코더·파서(커널 드라이버와 STM32가 같이 씀)

## 설정 원칙

- 환경 의존 값은 각 모듈 설정 파일로 분리합니다.
- 루트 `CMake`는 Linux 네이티브 모듈인 `server/`, `tank/`만 묶습니다.
- `qt/`, `ruview/`, `bsp/`(커널 모듈·overlay·Yocto), `firmware/stm32/`(STM32CubeIDE, 생성 코드는 레포 밖)는 플랫폼별 독립 빌드를 유지합니다.
- `tank/`는 `bsp/drivers/stm32_motor/stm32_motor_uapi.h`와 `firmware/protocol/motor_proto.h` 헤더만 가져다 씁니다.
