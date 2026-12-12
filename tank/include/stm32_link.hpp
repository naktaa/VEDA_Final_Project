#pragma once

#include <string>

#include "stm32_motor_uapi.h"

// STM32 모터 링크 장치(/dev/stm32_motor, bsp/drivers/stm32_motor) 래퍼.
// 프레임·50Hz keepalive·PING·링크 끊김 처리는 커널 드라이버가 한다. 여기서는 좌·우 값을 쓰고 상태를 읽기만 한다.
// 장치가 닫히면(프로세스 종료 포함) 드라이버가 즉시 STOP을 보내고,
// set_drive가 200ms 넘게 불리지 않으면(tank tick 스레드 멈춤) DRIVE 대신 STOP을 보내고 끊김 사건을 남긴다.
// 호출자는 모든 함수를 같은 mutex 안에서 부른다(tank_drive의 g_state_mutex).
class Stm32Link {
public:
    Stm32Link() = default;
    ~Stm32Link();

    Stm32Link(const Stm32Link&) = delete;
    Stm32Link& operator=(const Stm32Link&) = delete;

    bool open(const std::string& device, std::string* error = nullptr);
    // 장치를 닫는다. 드라이버가 release에서 STOP을 보낸다.
    void close();

    // −255~255. 부호가 방향이다. 드라이버가 호출 시각을 보므로 tank는 20ms마다 현재 명령으로 다시 부른다.
    void set_drive(int left, int right);
    // 마지막 take_ready_loss()가 읽은 값. 최근 500ms 안에 READY 플래그가 있는 STATUS를 받았으면 true
    bool is_ready() const;
    // 장치 상태를 읽고 STM32 READY 상실 또는 Pi 명령 끊김이 있었으면 true를 한 번 돌려준다(드라이버 ready_lost).
    // 이 read가 드라이버의 표시를 지우고 보관 명령을 0으로 만들어 STOP 고정을 푼다.
    bool take_ready_loss();

private:
    void log_if_changed(const stm32_motor_state& state);

    int fd_ = -1;
    bool ready_ = false;
    bool logged_ = false;
    stm32_motor_state last_logged_{};
};
