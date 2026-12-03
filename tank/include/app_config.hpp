#pragma once

#include <string>

#include "http_vr_server.hpp"
#include "mqtt_drive.hpp"
#include "ptz_control.hpp"
#include "rc_control_types.hpp"

struct CameraConfig {
    int width = 640;
    int height = 480;
    int fps = 20;
    int frame_duration_us = 50000;
    int exposure_us = 8000;
    bool flip = true;
    double hfov_deg = 62.2;
    double vfov_deg = 48.8;
    bool libcamera_xrgb = false;
    std::string capture_backend = "libcamera";
};

struct ImuConfig {
    // i2cdev: /dev/i2c-N 직접 접근(FIFO·INT, target_hz 적용)
    // iio: bsp/의 mpu6050_iio 드라이버 버퍼(100Hz 고정, IRQ 타임스탬프)
    std::string backend = "i2cdev";
    int bus = 1;
    int addr = 0x68;
    std::string int_gpio_chip = "/dev/gpiochip0";
    int int_line_offset = 17;
    int int_pin_wpi = -1;
    int target_hz = 500;
    bool use_fifo = true;
    double gyro_sensitivity = 131.0;

    int axis_roll = 2;
    int axis_pitch = 0;
    int axis_yaw = 1;
    int sign_roll = 1;
    int sign_pitch = -1;
    int sign_yaw = -1;
};

struct EisRuntimeConfig {
    int lk_max_features = 180;
    int lk_min_features = 12;
    int lk_min_inliers = 10;
    double lk_quality = 0.01;
    double lk_min_dist = 24.0;
    double lk_ransac_thresh = 2.5;
    double lk_confidence_gate = 0.55;
    double lk_kalman_q = 0.004;
    double lk_kalman_r = 0.5;

    double lk_translation_alpha = 0.55;
    double lk_translation_max_corr_px = 20.0;
    double lk_translation_turn_scale = 0.60;

    double lk_rotation_anchor_alpha = 0.92;
    double lk_rotation_gain = 0.18;

    double gyro_gain_roll = 1.20;
    double gyro_gain_pitch = 1.20;
    double gyro_gain_yaw = 0.45;
    double gyro_max_roll_deg = 5.0;
    double gyro_max_pitch_deg = 4.0;
    double gyro_max_yaw_deg = 8.0;
    double gyro_hp_lpf_alpha = 0.90;
    double gyro_hp_gain_roll = 1.0;
    double gyro_hp_gain_pitch = 1.0;
    double gyro_hp_gain_yaw = 1.0;
    double gyro_large_rot_thresh_deg = 3.5;
    double gyro_large_rot_gain_scale = 0.40;

    double crop_budget_percent = 18.0;
    double turn_enter_yaw_rate_dps = 42.0;
    double turn_exit_yaw_rate_dps = 18.0;
    int turn_hold_frames = 3;
    int recover_frames = 12;
    double turn_follow_correction_scale = 0.25;
    std::string rs_mode = "off";
    double rs_readout_time_ms = 12.0;
    int rs_band_count = 6;

    bool debug_overlay = false;
    bool debug_log = true;
};

struct PipelineConfig {
    double tracking_clahe_clip = 2.0;
    double display_gain = 1.10;
    double display_gamma = 1.15;
    double display_denoise_strength = 0.0;
    bool display_sharpen_enable = false;
};

struct RtspConfig {
    std::string port = "8555";
    std::string path = "/cam";
    bool raw_enable = true;
    std::string raw_path = "/raw";
    int bitrate = 2500000;
    int iframe_period = 20;
};

struct CalibrationConfig {
    double bias_x = 0.0;
    double bias_y = 0.0;
    double bias_z = 0.0;
    double imu_offset_ms = 0.0;
    std::string ts_source = "sensor";
    std::string last_calibration = "";
    int bias_duration_ms = 2500;
    int sweep_duration_ms = 8000;
    double coarse_range_ms = 50.0;
    double coarse_step_ms = 0.5;
    double fine_range_ms = 5.0;
    double fine_step_ms = 0.1;
};

struct ManualDriveConfig {
    int default_pwm = 200;
};

struct ControllerConfig {
    bool enabled = true;
    std::string input_device;
    std::string device_name_hint = "VR-PARK";
    int idle_stop_ms = 180;
    int speed_step = 10;
    bool log_only = false;
};

struct AppConfig {
    CameraConfig camera;
    ImuConfig imu;
    EisRuntimeConfig eis;
    PipelineConfig pipeline;
    RtspConfig rtsp;
    MqttConfig mqtt{
        "mqtt-broker.local",
        1883,
        30,
        "wiserisk/rc/control",
        "wiserisk/rc/goal",
        "wiserisk/p1/pose",
        "wiserisk/rc/safety",
        "wiserisk/rc/status",
        50,
    };
    RcControlParams auto_control;
    RcMotorParams motor;
    ManualDriveConfig manual_drive;
    ControllerConfig controller;
    HttpVrConfig http;
    PtzConfig ptz;
    CalibrationConfig calib;
};

std::string make_default_config_text();
bool ensure_local_config_exists(const std::string& template_path,
                                const std::string& local_path,
                                bool* created = nullptr,
                                std::string* error = nullptr);
bool load_app_config(const std::string& path, AppConfig& config, std::string* error = nullptr);
bool write_app_config(const std::string& path, const AppConfig& config, std::string* error = nullptr);
