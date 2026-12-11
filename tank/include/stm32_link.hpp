#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

#include "motor_proto.h"

// Pi ↔ STM32 모터 UART 링크(firmware/protocol/motor_proto.h).
// 자체 스레드가 20ms(50Hz)마다 최신 명령을 보내고 STATUS 응답을 읽는다.
// STM32가 준비 전(READY 없음)이면 DRIVE 대신 PING을 보낸다.
// READY를 잃으면(STM32 리셋·무명령 정지) take_ready_loss()로 가져갈 때까지 STOP만 보낸다.
// set_drive가 200ms 넘게 불리지 않으면(tank tick 스레드 멈춤) DRIVE 대신 STOP을 보낸다.
class Stm32Link {
public:
    Stm32Link() = default;
    ~Stm32Link();

    Stm32Link(const Stm32Link&) = delete;
    Stm32Link& operator=(const Stm32Link&) = delete;

    bool open(const std::string& device, std::string* error = nullptr);
    // STOP을 보내고 스레드를 멈춘 뒤 포트를 닫는다.
    void close();

    // −255~255. 부호가 방향이다. 호출 시각도 기록하므로 tank는 20ms마다 현재 명령으로 다시 부른다.
    void set_drive(int left, int right);
    // 최근 500ms 안에 READY 플래그가 있는 STATUS를 받았으면 true
    bool is_ready() const;
    // READY 상실이 한 번이라도 있었으면 true를 한 번 돌려준다. 이때 보관한 명령을 0으로 만들고 STOP 고정을 푼다.
    // READY가 꺼진 구간이 tick 주기보다 짧아도 놓치지 않도록 상태가 아니라 사건으로 넘긴다.
    bool take_ready_loss();

private:
    using Clock = std::chrono::steady_clock;

    void run();
    bool send(const mp_frame& frame);
    void read_responses();
    void handle_status(const mp_status& status);

    int fd_ = -1;
    std::thread thread_;
    std::atomic<bool> running_{false};
    std::atomic<int> left_{0};
    std::atomic<int> right_{0};
    // 마지막 set_drive 시각(steady_clock 틱). 0이면 아직 호출 없음.
    std::atomic<Clock::rep> last_set_drive_{0};
    std::atomic<bool> ready_lost_{false};

    // 아래는 링크 스레드만 쓴다. is_ready()가 읽는 값만 mutex로 보호한다.
    mutable std::mutex status_mutex_;
    bool stm32_ready_ = false;
    Clock::time_point last_status_{};

    uint8_t seq_ = 0;
    uint8_t last_flags_ = 0xFF;
    int16_t last_left_ = 0;
    int16_t last_right_ = 0;
    bool drive_stale_ = false;
    mp_parser parser_{};
};
