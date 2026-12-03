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
// READY를 잃으면(STM32 리셋·무명령 정지) 보관한 명령을 0으로 되돌려 정지 상태에서 다시 시작한다.
class Stm32Link {
public:
    Stm32Link() = default;
    ~Stm32Link();

    Stm32Link(const Stm32Link&) = delete;
    Stm32Link& operator=(const Stm32Link&) = delete;

    bool open(const std::string& device, std::string* error = nullptr);
    // STOP을 보내고 스레드를 멈춘 뒤 포트를 닫는다.
    void close();

    // −255~255. 부호가 방향이다.
    void set_drive(int left, int right);
    // 최근 500ms 안에 READY 플래그가 있는 STATUS를 받았으면 true
    bool is_ready() const;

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

    // 아래는 링크 스레드만 쓴다. is_ready()가 읽는 값만 mutex로 보호한다.
    mutable std::mutex status_mutex_;
    bool stm32_ready_ = false;
    Clock::time_point last_status_{};

    uint8_t seq_ = 0;
    uint8_t last_flags_ = 0xFF;
    int16_t last_left_ = 0;
    int16_t last_right_ = 0;
    mp_parser parser_{};
};
