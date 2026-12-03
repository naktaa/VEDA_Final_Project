#pragma once

#include <cstdint>
#include <string>

enum class PtzMode {
    kManual,
    kVr
};

struct PtzConfig {
    // dtoverlay=i2c-pwm-pca9685a,addr=0x40 로 바인딩된 PCA9685의 pwmchip
    std::string pwm_chip = "/sys/bus/i2c/drivers/pca9685-pwm/1-0040/pwm/pwmchip*";
    int pwm_frequency_hz = 50;
    int pan_channel = 0;
    int tilt_channel = 1;
    float pan_center_deg = 90.0f;
    float pan_left_deg = 180.0f;
    float pan_right_deg = 0.0f;
    float tilt_center_deg = 90.0f;
    float tilt_up_deg = 0.0f;
    float tilt_down_deg = 180.0f;
    int imu_timeout_ms = 1000;
};

struct PtzStatus {
    bool servo_ready = false;
    std::string mode = "manual";
    float pitch = 0.0f;
    float roll = 0.0f;
    float yaw = 0.0f;
    uint64_t client_timestamp_ms = 0;
    float pan = 90.0f;
    float tilt = 90.0f;
    std::string active_source = "hold";
};

class PtzController {
public:
    PtzController() = default;
    ~PtzController();
    PtzController(const PtzController&) = delete;
    PtzController& operator=(const PtzController&) = delete;
    PtzController(PtzController&&) = delete;
    PtzController& operator=(PtzController&&) = delete;

    bool start(const PtzConfig& cfg);
    void stop();

    bool set_mode(PtzMode mode);
    PtzMode mode() const;
    bool zero_vr_reference();
    void handle_mqtt_command(const std::string& command, bool active);
    void handle_imu(float pitch, float roll, float yaw, uint64_t client_timestamp_ms);

    PtzStatus latest_status() const;
    bool servo_ready() const;

private:
    struct Impl;
    Impl* impl_ = nullptr;
};
