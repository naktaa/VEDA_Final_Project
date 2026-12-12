#pragma once

#include <cstdint>
#include <string>

// 커널 PWM provider(pwm-pca9685, pwm-bcm2835)의 한 채널을 /sys/class/pwm으로 다룬다.
// 칩 번호(pwmchipN)는 probe 순서로 바뀌므로 드라이버·장치 경로 glob으로 찾는다.
class SysfsPwmChannel {
public:
    SysfsPwmChannel() = default;
    ~SysfsPwmChannel();

    SysfsPwmChannel(const SysfsPwmChannel&) = delete;
    SysfsPwmChannel& operator=(const SysfsPwmChannel&) = delete;

    // export → duty 0 → period → enable 순서로 연다.
    bool open(const std::string& chip_glob,
              int channel,
              int64_t period_ns,
              std::string* error = nullptr);
    bool set_duty_ns(int64_t duty_ns);
    // unexport만으로는 출력이 꺼지지 않으므로 duty 0·enable 0을 먼저 쓴다.
    void close();

    bool is_open() const { return duty_fd_ >= 0; }
    int64_t period_ns() const { return period_ns_; }

private:
    std::string chip_dir_;
    std::string channel_dir_;
    int channel_ = -1;
    int64_t period_ns_ = 0;
    int duty_fd_ = -1;
};
