# Tank Module

라즈베리파이 RC 탱크 통합 런타임입니다. 주행 제어, 하이브리드 EIS, RTSP, tiltVR HTTP 서버를 포함합니다.

## 구조

- `src/`, `include/`
- `config/config_template.ini`
- `docs/`
- `web/tilt_vr`
- `scripts/gyro_axis_plot.py`

## 빌드

```bash
cmake -S . -B build
cmake --build build --target main calib -j
```

필요 시:

```bash
cmake -S . -B build -DBUILD_LEGACY_VARIANTS=ON
cmake --build build -j
```

출력:

- `build/tank/main`
- `build/tank/calib`
- `build/tank/main_raw`
- `build/tank/lkonly`

## 실행

`build/tank/` 아래로 템플릿 설정과 웹 자산이 복사됩니다.

```bash
./build/tank/calib
./build/tank/main
```

`config_local.ini`가 없으면 `build/tank/config_template.ini`를 기준으로 생성합니다.

## 설정

주요 파일:

- 소스 템플릿: `tank/config/config_template.ini`
- 런타임 템플릿 복사본: `build/tank/config_template.ini`
- 로컬 설정: `build/tank/config_local.ini`

기본 `web_root`, TLS 경로는 실행 파일 기준 상대 경로입니다.

- `web/tilt_vr`
- `certs/tiltvrsvr-cert.pem`
- `certs/tiltvrsvr-key.pem`

## 문서

- `docs/HYBRID_EIS_FRAMEWORK.md`
- `docs/TILTVR_HTTPS.md`
- `docs/TWOPIPELINE_TEST_GUIDE.md`

## 장치 인터페이스

IMU·PTZ·모터는 커널 드라이버를 거쳐 접근합니다. 필요한 overlay와 배선은 [bsp/README.md](../bsp/README.md#tank와의-연결)에 있습니다.

- IMU: `[imu] backend=i2cdev`(기본, `/dev/i2c-1` 500Hz) 또는 `backend=iio`(`mpu6050_iio` 드라이버, 100Hz)
- PTZ: PCA9685 pwmchip sysfs(`[ptz] pwm_chip`, `dtoverlay=i2c-pwm-pca9685a,addr=0x40` 필요)
- 모터: NUCLEO-F103RB가 PWM·방향을 구동합니다([firmware/stm32](../firmware/stm32/README.md)). tank는 커널 드라이버 장치 `/dev/stm32_motor`에 좌·우 값만 쓰고, 50Hz 프레임·keepalive는 드라이버가 보냅니다([bsp/docs/motor.md](../bsp/docs/motor.md)). 장치가 없거나 STM32가 응답하지 않으면 상태가 `motor_unavailable`입니다. 실구동 미검증입니다.
