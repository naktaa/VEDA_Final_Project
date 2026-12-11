# BSP (Raspberry Pi 4)

tank 보드의 장치를 커널 드라이버·Device Tree로 연결하고 U-Boot·Yocto 이미지로 묶는 폴더입니다. [bsp-study](https://github.com/naktaa/bsp-study)에서 작성·확인한 것을 옮겼습니다.

```text
장치      MPU6050   IMX219    INMP441   PCA9685   HC-SR04   STM32(모터)
DT        overlay*  overlay*  overlay*  overlay   overlay*  overlay*(disable-bt 다음)
커널      IIO*      V4L2*     ASoC*     PWM       IIO       serdev*(PL011)
사용자    iio:dev   video0    pcmC*c    pwmchip   sysfs     /dev/stm32_motor
```
`*` 직접 작성. 나머지는 업스트림 드라이버나 커널 트리 overlay를 씁니다.

## 구조

| 경로 | 내용 |
| --- | --- |
| `drivers/` | 외부 커널 모듈: `mpu6050_iio`(IIO trigger·buffer·timestamp), `imx219_study`(고정 모드 센서), `inmp441_codec`(ASoC 코덱), `pca9685_simple`(비교용 PWM provider), `stm32_motor`(STM32 모터 링크 serdev, [문서](docs/motor.md)) |
| `overlays/` | 직접 작성 overlay 5개와 [config.txt.example](overlays/config.txt.example) |
| `apps/` | `devcheck`(장치 6개 PASS/FAIL, motor는 `/dev/stm32_motor` READY), `mpu6050_iio_app`, `v4l2_capture`, `mic_capture` |
| `kernel/veda.config` | 직접 빌드 커널용 config fragment(`CONFIG_SRF04=m`) |
| `uboot/` | 직접 빌드 커널 카드용 `boot.cmd`와 U-Boot 빌드 Makefile |
| `yocto/meta-veda/` | Yocto scarthgap 레이어, 이미지 `veda-image` |
| `docs/` | 장치별 운영 문서와 [배선](docs/wiring.md) ([목록](docs/README.md)) |

## 빌드 (WSL 크로스 빌드)

외부 모듈과 overlay는 대상 커널의 빌드 트리(`KDIR`)가 필요합니다. 기본값은 이 레포의 `out/kernel-rpi4`이고, bsp-study에서 만든 트리를 쓸 때는 `KDIR`로 지정합니다. 공통 값은 [common.mk](common.mk)에 있습니다.

```bash
# [WSL] ~/bspworkspace/VEDA_Final_Project
make -C bsp KDIR=~/bspworkspace/bsp-study/out/kernel-rpi4        # 모듈·overlay·앱 전체
make -C bsp/drivers/mpu6050_iio deploy KDIR=...                  # 하나만 빌드해 pi:~/bsp/modules로 복사
make -C bsp/overlays deploy KDIR=...                             # dtbo → pi:~/bsp/overlays
make -C bsp/apps/devcheck deploy                                 # 앱 → pi:~/bsp/apps
```

- `devcheck`·`mic_capture`는 aarch64용 alsa-lib(`-lasound`)이 필요합니다.
- Yocto 이미지는 [docs/yocto.md](docs/yocto.md), U-Boot는 [docs/uboot.md](docs/uboot.md)를 봅니다.

## 보드 적용과 확인

1. dtbo를 부트 파티션 overlay 폴더에 복사하고 [config.txt.example](overlays/config.txt.example)의 줄을 `config.txt`에 더한 뒤 재부팅합니다.
2. 직접 빌드 커널 카드는 모듈을 올립니다(`insmod`, 의존 모듈은 장치 문서 3장).
3. `sudo ~/bsp/apps/devcheck all`로 장치 6개를 확인합니다. FAIL이 난 장치는 [docs/](docs/README.md)의 해당 문서 4장부터 봅니다.

## tank와의 연결

| 장치 | tank 코드 | 커널 인터페이스 | 필요 설정 |
| --- | --- | --- | --- |
| IMU | [imu_reader.cpp](../tank/src/imu_reader.cpp) | `[imu] backend=iio`이면 `mpu6050-iio-study` IIO 버퍼(100Hz, IRQ 타임스탬프 `monotonic_raw`) | `dtoverlay=mpu6050-iio` + `mpu6050_iio.ko` |
| PTZ 서보 | [ptz_control.cpp](../tank/src/ptz_control.cpp) | PCA9685 pwmchip sysfs(`[ptz] pwm_chip`) | `dtoverlay=i2c-pwm-pca9685a,addr=0x40` |
| 모터 | [tank_drive.cpp](../tank/src/tank_drive.cpp), [stm32_link.cpp](../tank/src/stm32_link.cpp) | `/dev/stm32_motor`에 좌·우 값 write, 50Hz 프레임은 드라이버가 → [STM32](../firmware/stm32/README.md) | `enable_uart=1` + `dtoverlay=disable-bt` + `dtoverlay=stm32-motor` + `stm32_motor.ko`, 시리얼 콘솔 끔 + [배선](docs/wiring.md#tank-모터-배선-stm32-실구동-미검증) ([motor](docs/motor.md)) |
| 카메라 | [libcamera_capture.cpp](../tank/src/libcamera_capture.cpp) | libcamera(코드 변경 없음) | `dtoverlay=imx219-study` + `camera_auto_detect=0` |

- IMU 기본값은 `backend=i2cdev`(500Hz, 기존 경로)입니다. `mpu6050-iio` overlay가 0x68을 잡고 있으면 i2cdev는 열리지 않으므로 둘 중 하나만 씁니다.
- 마이크·초음파는 BSP만 옮겼고 tank 앱에는 연결하지 않았습니다.

## 한계

- 모터(STM32 펌웨어·링크·배선)는 실구동으로 확인하지 않았습니다.
- GPIO14/15 UART를 STM32가 쓰므로 시리얼 콘솔과 온보드 블루투스는 쓰지 않습니다.
- `mpu6050_iio`는 100Hz·±2g·±250°/s 고정이고 센서 FIFO를 쓰지 않습니다. tank EIS의 500Hz 경로를 대신하지 못합니다.
- `imx219_study`는 3280×2464 모드 하나(최대 21.19fps)입니다.
- 이 레포 경로로 옮긴 뒤의 빌드·보드 확인 결과는 아직 없습니다. `docs/`의 상태 값은 bsp-study 기준입니다.
