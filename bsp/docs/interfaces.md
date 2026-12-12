# 장치 인터페이스: 앱에서 쓰는 법

tank 등 사용자 공간 앱이 BSP 장치를 쓸 때 필요한 것만 모은 문서다. 무엇을 열고, 무엇을 읽고 쓰고, 실패하면 무엇을 하는지를 장치마다 [_interface-template](_interface-template.md) 형식으로 적는다. 커널 구조·빌드·트러블슈팅은 각 운영 문서에 있다.

- 장치 번호(`iio:deviceN`, `pwmchipN`, `mediaN`)는 부팅마다 바뀔 수 있다. 아래 "찾는 법"처럼 이름으로 찾는다.
- Yocto 카드는 root로 접속하므로 권한 문제가 없다. 64GB 카드(Debian)는 sysfs 쓰기에 `sudo`가 필요하다.
- 상태의 "bsp-study"는 [bsp-study](https://github.com/naktaa/bsp-study) 경로에서 확인한 결과이고, "이 레포"는 VEDA `bsp/` 경로에서 확인한 결과다.

## 한눈에

| 장치 | 앱이 쓰는 곳 | tank 사용 | 상태 |
| --- | --- | --- | --- |
| [IMU](#imu-mpu6050) | IIO 버퍼 `/dev/iio:deviceN` 또는 `/dev/i2c-1` | 사용(기본 i2cdev) | bsp-study PASS, 이 레포 사용자 보고 |
| [카메라](#카메라-imx219) | libcamera(`imx219`) | 사용 | bsp-study PASS |
| [마이크](#마이크-inmp441) | ALSA `hw:CARD=inmp441study,DEV=0` | 미연결 | bsp-study PASS |
| [PCA9685](#pca9685-팬틸트-서보) | PWM sysfs `pwmchipN` | 사용(PTZ) | bsp-study PASS, 이 레포 사용자 보고 |
| [초음파](#초음파-hc-sr04) | IIO sysfs `in_distance_raw` | 미연결 | bsp-study PASS |
| [모터](#모터-stm32) | `/dev/stm32_motor` | 사용 | 컴파일만, 실구동 미검증 |

## IMU: MPU6050

| 항목 | 내용 |
| --- | --- |
| 경로·찾는 법 | `dev=$(grep -lx mpu6050-iio-study /sys/bus/iio/devices/iio:device*/name \| xargs dirname)`, 데이터는 `/dev/$(basename $dev)` |
| 읽기·쓰기 | 채널 `in_accel_{x,y,z}`, `in_anglvel_{x,y,z}`, `in_timestamp`. 물리값 = raw × `in_*_scale`. scale은 가속도 `0.000598550`(m/s²/LSB, ±2g), 자이로 `0.000133231`(rad/s/LSB, ±250°/s)([L39-41](/bsp/drivers/mpu6050_iio/mpu6050_iio.c#L39)) |
| 주기·형식 | 100Hz 고정, 센서 INT(GPIO17) 때마다 한 scan. scan 24바이트: 가속도 xyz·자이로 xyz 각 `s16` **big-endian**(12) + 패딩 4 + 타임스탬프 `s64` 리틀엔디언(ns, IRQ 시각)([L50-71](/bsp/drivers/mpu6050_iio/mpu6050_iio.c#L50)). 시계는 `current_timestamp_clock`(기본 `realtime`, tank는 `monotonic_raw`로 바꿈). `/dev/iio:deviceN` read는 데이터가 올 때까지 막는다(`poll` 가능) |
| 오류 | 버퍼가 켜진 동안 `in_*_raw` 읽기 → `EBUSY`([L102-103](/bsp/drivers/mpu6050_iio/mpu6050_iio.c#L102)): 버퍼를 끈 뒤 읽는다. 읽지 않고 버퍼만 켜 두면 kfifo가 차서 dmesg `[BUFFER] sample dropped: -16`: 계속 읽거나 버퍼를 끈다. 이 장치를 못 찾으면 overlay·모듈 미적재 |
| 필요 설정 | `dtoverlay=mpu6050-iio` + `mpu6050_iio.ko`(Yocto는 자동). 버퍼 사용 순서: `scan_elements/*_en`에 1 → `buffer/length` → `buffer/enable`에 1 → 읽기 → 끝나면 `buffer/enable`에 0(강제 종료하면 1로 남아 다음 사용자가 실패). 버퍼는 한 앱만 쓴다 |
| 같이 쓸 수 없는 것 | `/dev/i2c-1`로 0x68을 직접 읽는 방식(tank `backend=i2cdev`, 500Hz). overlay가 0x68을 잡으면 `ioctl(I2C_SLAVE)`가 `EBUSY`로 실패한다. **Yocto 이미지는 overlay가 기본으로 켜져 있으므로 tank를 `[imu] backend=iio`로 쓰거나 overlay를 뺀다** |
| 사용처 | tank [imu_reader.cpp](/tank/src/imu_reader.cpp): scan 형식 [L139-149](/tank/src/imu_reader.cpp#L139), 버퍼 켜기 [L445-495](/tank/src/imu_reader.cpp#L445), 읽기 [L509-558](/tank/src/imu_reader.cpp#L509). 예제 [mpu6050_iio_app.c](../apps/mpu6050_iio/mpu6050_iio_app.c) |
| 상태 | bsp-study 두 카드 `devcheck imu` PASS(평균 간격 10.016ms). 이 레포: TASK-001에서 tank iio 백엔드 사용자 보고(출력 미첨부). 회전 방향·보정은 미검증 |

자세한 구조와 트러블슈팅: [imu](imu.md)

## 카메라: IMX219

| 항목 | 내용 |
| --- | --- |
| 경로·찾는 법 | libcamera가 찾는다(카메라 이름 `imx219`). V4L2를 직접 쓸 때는 `media-ctl -d $m -e unicam-image`로 `/dev/videoN`을 찾는다([camera 4장](camera.md#4-정상-동작-확인)) |
| 읽기·쓰기 | libcamera `CameraManager` → `cameras()[0]` → `acquire()` → 스트림 설정. GStreamer는 `libcamerasrc` |
| 주기·형식 | 센서 모드는 3280×2464 RAW10 하나(최대 21.19fps). 작은 해상도는 ISP가 축소한다. tank 기본 640×480 20fps, RGB888 또는 XRGB8888 |
| 오류 | `acquire()` 실패: 다른 앱(`rpicam-*` 등)이 카메라를 쓰는 중. 카메라 목록이 비면 센서 드라이버·overlay 미적재 |
| 필요 설정 | 64GB 카드는 `camera_auto_detect=0` + `dtoverlay=imx219-study`. Yocto 이미지에는 `dtoverlay=imx219-study`가 들어 있다. 한 번에 한 앱만 |
| 사용처 | tank [libcamera_capture.cpp](/tank/src/libcamera_capture.cpp) [L109-124](/tank/src/libcamera_capture.cpp#L109), [gst_camera_capture.cpp](/tank/src/gst_camera_capture.cpp)(`[camera] capture_backend`) |
| 상태 | bsp-study Yocto 카드에서 libcamera 인식·미리보기·사진, `devcheck cam` PASS. 이 레포 경로의 개별 확인 기록은 없다. 640×480 20fps 연속 프레임 간격은 미검증 |

자세한 구조와 트러블슈팅: [camera](camera.md)

## 마이크: INMP441

| 항목 | 내용 |
| --- | --- |
| 경로·찾는 법 | ALSA 장치 `hw:CARD=inmp441study,DEV=0`(카드 번호 대신 이름). 확인은 `cat /proc/asound/cards` |
| 읽기·쓰기 | 캡처만. ch0에 소리, ch1은 거의 0(모듈 L/R 핀이 GND) |
| 주기·형식 | 형식 `S32_LE`·`S24_LE`, 2ch, 8000~50000Hz. `devcheck`는 48000Hz `S32_LE` 2ch로 연다([devcheck.c](../apps/devcheck/devcheck.c)) |
| 오류 | ALSA 표준: `-EPIPE`는 xrun(늦게 읽음) → `snd_pcm_prepare` 후 다시 읽기. 다른 앱이 같은 `hw:` 장치를 쓰는 중이면 열리지 않는다(`-EBUSY`인지 대기인지는 확인 필요) |
| 필요 설정 | `dtoverlay=inmp441-study` + `inmp441_codec.ko`(Yocto는 자동). GPIO18~21을 쓰므로 Pi 내장 PWM 모터 배선과 같이 쓸 수 없다(모터는 STM32로 옮겼음). Yocto 이미지에 `arecord`는 없다 |
| 사용처 | 앱 미연결. 예제 [mic_capture](../apps/mic_capture/) |
| 상태 | bsp-study 두 카드 `devcheck mic` PASS(rms 약 9만, xrun 0). 이 레포 경로는 미확인 |

자세한 구조와 트러블슈팅: [mic](mic.md)

## PCA9685: 팬·틸트 서보

| 항목 | 내용 |
| --- | --- |
| 경로·찾는 법 | `/sys/bus/i2c/drivers/pca9685-pwm/1-0040/pwm/pwmchip*`(하나여야 함). 채널은 `pwmchipN/pwmM` |
| 읽기·쓰기 | `export`에 채널 번호 → `pwmM/period`·`duty_cycle`(ns) → `enable`에 1. tank 서보는 50Hz(period 20000000), 펄스 0.5~2.5ms([ptz_control.cpp L119-130](/tank/src/ptz_control.cpp#L119)) |
| 주기·형식 | 쓰는 즉시 칩 레지스터에 반영. 주기(PRE_SCALE)는 16채널 공통 |
| 오류 | 이미 export된 채널을 다시 export → `EBUSY`: 디렉터리가 있으면 건너뛴다. 다른 채널이 켜진 채로 주기 변경 → `EINVAL`: 모든 채널을 끄고 바꾼다. 새 period가 지금 duty보다 짧으면 거부: duty를 먼저 0으로 |
| 필요 설정 | `dtoverlay=i2c-pwm-pca9685a,addr=0x40`(업스트림 드라이버, Yocto는 자동). 서보 전원은 외부 5V, GND 공통 |
| 정리 | `unexport`는 출력을 끄지 않는다. 끝낼 때 `enable`에 0을 먼저 쓴다 |
| 사용처 | tank [sysfs_pwm.cpp](/tank/src/sysfs_pwm.cpp) [L47-120](/tank/src/sysfs_pwm.cpp#L47), [ptz_control.cpp L286](/tank/src/ptz_control.cpp#L286), 설정 `[ptz] pwm_chip`·`pan_channel=0`·`tilt_channel=1` |
| 상태 | bsp-study 두 카드 `devcheck pca` PASS(레지스터·sysfs 값). 이 레포: TASK-001에서 tank PTZ 사용자 보고(출력 미첨부). 핀 파형은 미검증 |

자세한 구조와 트러블슈팅: [pwm](pwm.md)

## 초음파: HC-SR04

| 항목 | 내용 |
| --- | --- |
| 경로·찾는 법 | `D=$(dirname "$(grep -l '^srf04$' /sys/bus/iio/devices/iio:device*/name)")` |
| 읽기·쓰기 | `cat $D/in_distance_raw` → mm 정수. m 단위는 raw × `in_distance_scale`(0.001) |
| 주기·형식 | 읽을 때마다 한 번 측정(버퍼 없음). read가 측정 동안 막는다(최대 약 70ms). 센서 사양상 측정 간격은 60ms 이상 |
| 오류 | `-EIO`: 6.45m를 넘음(앞에 물체 없음). `-ETIMEDOUT`: Echo가 오지 않음(배선·전원). 둘 다 그 값만 버리고 다음 주기에 다시 읽는다 |
| 필요 설정 | `dtoverlay=srf04` + 커널 config `CONFIG_SRF04=m`(Yocto는 `veda.cfg`). Echo는 1:2 분압 필수 |
| 사용처 | 앱 미연결. `devcheck sonar` |
| 상태 | bsp-study 두 카드 `devcheck sonar` PASS, 거리 변화 확인. 이 레포 경로는 미확인. `-EIO`·`-ETIMEDOUT`은 보드에서 재현하지 않았다(값은 업스트림 `srf04.c` 기준) |

자세한 구조와 트러블슈팅: [ultrasonic](ultrasonic.md)

## 모터: STM32

| 항목 | 내용 |
| --- | --- |
| 경로·찾는 법 | `/dev/stm32_motor` 고정. 헤더 [stm32_motor_uapi.h](../drivers/stm32_motor/stm32_motor_uapi.h)(`STM32_MOTOR_DEVICE`, 구조체 2개) |
| 읽기·쓰기 | write `struct stm32_motor_cmd { __s16 left, right; }`: −255~255(밖은 잘림), 부호가 방향, 크기는 PWM 듀티(속도 피드백 없음). read `struct stm32_motor_state`: `flags`(`MP_STATUS_READY`·`IDLE_STOP`·`IWDG_RESET`, [motor_proto.h](/firmware/protocol/motor_proto.h)), `rx_errors`, `ready`, `ready_lost`, STM32가 적용 중인 `left`·`right` |
| 주기·형식 | write는 200ms 안에 다시 해야 한다(tank는 tick마다). 드라이버가 20ms마다 STM32로 보내므로 앱은 주기를 맞출 필요가 없다. read는 막지 않고 현재 값을 준다. 구조체는 4바이트·8바이트, 패딩 없음 |
| 오류 | open `EBUSY`: 다른 프로세스가 열고 있음(한 번에 하나). write 크기가 4가 아님 / read 크기가 8보다 작음 → `EINVAL`. 장치 없음 `ENOENT`: overlay·모듈 미적재 |
| 꼭 할 일 | read에서 `ready_lost`가 1이면 STM32 READY 상실 또는 200ms 넘는 write 끊김이 있었다는 뜻이다. 드라이버는 이미 명령을 0으로 만들었으므로 **앱도 자기 명령 상태를 0으로 바꾼다**(그대로 다시 쓰면 다시 움직인다). `ready`가 0이면 STATUS가 500ms 넘게 없거나 READY가 꺼진 상태로, 명령이 적용된다는 보장이 없다. 이때는 `ready_lost`가 0일 수 있으므로(STATUS 끊김) ready가 1→0으로 바뀌는 것도 끊김으로 보고 명령을 0으로 둔다(tank 방식). `poll`은 지원하지 않으니 write 주기마다 read로 확인한다 |
| 정지 보장 | close·프로세스 종료 → 즉시 STOP. 200ms write 없음 → STOP. 앱이 따로 정지 처리를 하지 않아도 된다 |
| 필요 설정 | `enable_uart=1` + `dtoverlay=disable-bt` + `dtoverlay=stm32-motor`(이 순서), 시리얼 콘솔 끔, `stm32_motor.ko`(Yocto는 자동). overlay가 있으면 `/dev/serial0`은 없다 |
| 사용처 | tank [stm32_link.cpp](/tank/src/stm32_link.cpp) [L29-83](/tank/src/stm32_link.cpp#L29), [tank_drive.cpp](/tank/src/tank_drive.cpp) [L253](/tank/src/tank_drive.cpp#L253)(open), [L458](/tank/src/tank_drive.cpp#L458)(ready_lost 처리). `devcheck motor` |
| 상태 | 모듈·dtbo 컴파일만 직접 확인(경고 0). 보드 확인은 사용자 보고만 있고 출력 미첨부. **모터 실구동 미검증** |

```c
int fd = open(STM32_MOTOR_DEVICE, O_RDWR | O_CLOEXEC);
if (fd < 0) {
    perror("open");                     /* EBUSY: 다른 프로세스, ENOENT: overlay·모듈 없음 */
    return 1;
}

struct stm32_motor_cmd cmd = { .left = 120, .right = 120 };
struct stm32_motor_state st;
int was_ready = 0;

for (int i = 0; i < 100; i++) {         /* 20ms × 100 = 2초 */
    if (read(fd, &st, sizeof(st)) != sizeof(st)) {
        break;
    }
    if (st.ready_lost || (was_ready && !st.ready)) {
        cmd.left = cmd.right = 0;       /* 끊김: 앱 명령도 0으로, 새 입력이 올 때까지 정지 */
    }
    was_ready = st.ready;

    if (write(fd, &cmd, sizeof(cmd)) != sizeof(cmd)) {
        break;                          /* 실패해도 200ms 뒤 드라이버가 STOP */
    }
    usleep(20000);                      /* 200ms 안에 다시 write */
}

close(fd);                              /* 즉시 STOP */
```

자세한 구조와 트러블슈팅: [motor](motor.md), STM32 쪽은 [firmware/stm32](../../firmware/stm32/README.md)
