# VEDA Final Project

통합 메인 브랜치 기준 저장소입니다. 모듈별로 나뉘어 있던 브랜치를 `server/`, `tank/`, `ruview/`, `qt/`로 정리했고, 루트 문서는 전체 빌드/실행 흐름과 모듈 간 계약만 다룹니다.

## 구조

```text
VEDA_Final_Project/
├─ README.md
├─ docs/
├─ cmake/
├─ server/
├─ tank/
├─ ruview/
├─ qt/
├─ bsp/
└─ firmware/
```

## 모듈

- `server/`: CCTV RTSP를 읽어 pose와 map/homography MQTT를 발행하는 중앙 서버
- `tank/`: 라즈베리파이 RC 탱크 런타임, 하이브리드 EIS, RTSP, tiltVR HTTP 서버. 모터 명령은 `/dev/stm32_motor`로 STM32에 보냄
- `ruview/`: ESP32-S3 기반 RuView 펌웨어 프로젝트
- `qt/`: Windows Qt 관제 클라이언트
- `bsp/`: 라즈베리파이 4 커널 드라이버(STM32 모터 serdev 포함)·Device Tree overlay·U-Boot·Yocto 레이어 (tank 보드)
- `firmware/`: tank 모터를 구동하는 STM32(NUCLEO-F103RB) 펌웨어와 Pi↔STM32 UART 프레임 모듈(`firmware/protocol`, Pi 쪽은 bsp `stm32_motor` 드라이버가 사용). 모터 실구동 미검증

## 빌드 진입점

### Linux 통합 빌드

```bash
cmake -S . -B build
cmake --build build -j
```

생성 실행 파일:

- `build/server/main`
- `build/server/calib_camera`
- `build/server/calib_aruco_homography`
- `build/tank/main`
- `build/tank/calib`
- `build/tank/main_raw` (`-DBUILD_LEGACY_VARIANTS=ON`)
- `build/tank/lkonly` (`-DBUILD_LEGACY_VARIANTS=ON`)

### Windows Qt

```bash
cmake -S qt -B build/qt -DOpenCV_DIR=... -DGSTREAMER_ROOT=... -DVCPKG_ROOT=...
cmake --build build/qt --config Release
```

### ESP-IDF RuView

```bash
idf.py -C ruview build
```

### BSP (커널 모듈·overlay)

```bash
make -C bsp KDIR=~/bspworkspace/bsp-study/out/kernel-rpi4
```

Yocto 이미지(`veda-image`)는 [bsp/docs/yocto.md](bsp/docs/yocto.md)를 봅니다.

### STM32 펌웨어

```bash
cmake -S firmware/stm32 -B build/stm32 \
    -DCMAKE_TOOLCHAIN_FILE=firmware/stm32/cmake/arm-none-eabi.cmake \
    -DSTM32CUBE_F1_DIR=$HOME/STM32CubeF1
cmake --build build/stm32
```

툴체인과 STM32CubeF1 준비는 [firmware/stm32/README.md](firmware/stm32/README.md)를 봅니다.

## 문서

- [전체 구조](docs/architecture.md)
- [빌드/실행](docs/build.md)
- [MQTT 토픽 계약](docs/mqtt-topics.md)
- [브랜치 import 내역](docs/import-map.md)

## 모듈별 추가 문서

- [server/README.md](server/README.md)
- [tank/README.md](tank/README.md)
- [qt/README.md](qt/README.md)
- [ruview/README.md](ruview/README.md)
- [bsp/README.md](bsp/README.md), 모터 링크 [bsp/docs/motor.md](bsp/docs/motor.md)
- [firmware/stm32/README.md](firmware/stm32/README.md)
