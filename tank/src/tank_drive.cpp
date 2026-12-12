#include "tank_drive.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <string>

#include "stm32_link.hpp"

namespace tank_drive {

namespace {

using Clock = std::chrono::steady_clock;

// 모터 PWM·방향은 NUCLEO-F103RB가 구동한다(firmware/stm32). Pi는 커널 드라이버(bsp/drivers/stm32_motor)에 좌·우 값만 쓴다. 실구동 미검증.
// GPIO14/15 PL011 (config.txt: enable_uart=1, dtoverlay=disable-bt, dtoverlay=stm32-motor, 시리얼 콘솔 끔)
constexpr const char* kMotorDevice = STM32_MOTOR_DEVICE;

Stm32Link g_link;

bool g_motor_ready = false;
int g_manual_pwm = 200;
int g_left_cmd = 0;
int g_right_cmd = 0;
int g_left_pwm = 0;
int g_right_pwm = 0;
int g_last_print_l = 999;
int g_last_print_r = 999;
int g_last_print_lpwm = -1;
int g_last_print_rpwm = -1;
Clock::time_point g_last_motion;
int g_motion_hold_timeout_ms = 200;
bool g_idle_autostop_enabled = true;
DriveSource g_active_source = DriveSource::kManualKey;
bool g_link_ready_last = false;
std::mutex g_state_mutex;

struct SourceDriveState {
    int left_cmd = 0;
    int right_cmd = 0;
    int left_pwm = 0;
    int right_pwm = 0;
    bool active = false;
    Clock::time_point last_update{};
};

std::array<SourceDriveState, 4> g_source_states{};

int clamp_pwm(int v) {
    return std::max(0, std::min(255, v));
}

int normalize_cmd(int v) {
    return (v > 0) ? 1 : (v < 0 ? -1 : 0);
}

bool uses_manual_pwm(DriveSource source) {
    return source == DriveSource::kManualKey ||
           source == DriveSource::kQt ||
           source == DriveSource::kController;
}

std::size_t source_index(DriveSource source) {
    switch (source) {
    case DriveSource::kManualKey:
        return 0;
    case DriveSource::kQt:
        return 1;
    case DriveSource::kController:
        return 2;
    case DriveSource::kAuto:
        return 3;
    }
    return 0;
}

DriveSource index_source(std::size_t index) {
    switch (index) {
    case 0:
        return DriveSource::kManualKey;
    case 1:
        return DriveSource::kQt;
    case 2:
        return DriveSource::kController;
    case 3:
        return DriveSource::kAuto;
    default:
        return DriveSource::kManualKey;
    }
}

int source_priority(DriveSource source) {
    switch (source) {
    case DriveSource::kQt:
    case DriveSource::kController:
        return 2;
    case DriveSource::kAuto:
        return 1;
    case DriveSource::kManualKey:
    default:
        return 0;
    }
}

int signed_drive(int cmd, int pwm) {
    if (cmd == 0) {
        return 0;
    }
    return (cmd > 0) ? clamp_pwm(pwm) : -clamp_pwm(pwm);
}

void apply_drive(int left_cmd, int right_cmd, int left_pwm, int right_pwm) {
    if (!g_motor_ready) {
        return;
    }
    g_link.set_drive(signed_drive(left_cmd, left_pwm), signed_drive(right_cmd, right_pwm));
}

void stop_all() {
    apply_drive(0, 0, 0, 0);
}

void log_state_if_changed() {
    if (g_left_cmd != g_last_print_l ||
        g_right_cmd != g_last_print_r ||
        g_left_pwm != g_last_print_lpwm ||
        g_right_pwm != g_last_print_rpwm) {
        std::fprintf(stderr,
                     "[TANK] source=%d L=%d(%d) R=%d(%d) manual_pwm=%d\n",
                     static_cast<int>(g_active_source),
                     g_left_cmd,
                     g_left_pwm,
                     g_right_cmd,
                     g_right_pwm,
                     g_manual_pwm);
        std::fflush(stderr);
        g_last_print_l = g_left_cmd;
        g_last_print_r = g_right_cmd;
        g_last_print_lpwm = g_left_pwm;
        g_last_print_rpwm = g_right_pwm;
    }
}

void print_help() {
    std::fprintf(stderr, "\n=== Tank Manual Drive ===\n");
    std::fprintf(stderr, "W/S : forward/backward\n");
    std::fprintf(stderr, "A/D : rotate left/right\n");
    std::fprintf(stderr, "Q/E : pivot left/right\n");
    std::fprintf(stderr, "Space/X : stop\n");
    std::fprintf(stderr, "+/- : speed up/down\n");
    std::fprintf(stderr, "H : help\n");
    std::fprintf(stderr, "=========================\n\n");
}

void refresh_manual_pwm_locked() {
    for (std::size_t i = 0; i < g_source_states.size(); ++i) {
        DriveSource source = index_source(i);
        if (!uses_manual_pwm(source)) {
            continue;
        }

        SourceDriveState& state = g_source_states[i];
        if (!state.active) {
            continue;
        }
        state.left_pwm = (state.left_cmd != 0) ? g_manual_pwm : 0;
        state.right_pwm = (state.right_cmd != 0) ? g_manual_pwm : 0;
        state.last_update = Clock::now();
    }
}

void set_state(SourceDriveState& state,
               int left_cmd,
               int right_cmd,
               int left_pwm,
               int right_pwm,
               Clock::time_point stamp) {
    state.left_cmd = normalize_cmd(left_cmd);
    state.right_cmd = normalize_cmd(right_cmd);
    state.left_pwm = (state.left_cmd != 0) ? clamp_pwm(left_pwm) : 0;
    state.right_pwm = (state.right_cmd != 0) ? clamp_pwm(right_pwm) : 0;
    state.active = (state.left_cmd != 0 || state.right_cmd != 0) &&
                   (state.left_pwm > 0 || state.right_pwm > 0);
    state.last_update = stamp;
}

int speed_to_pwm(double speed_cmps, const RcMotorParams& params) {
    const double abs_speed = std::fabs(speed_cmps);
    if (abs_speed < params.speed_deadband_cmps) {
        return 0;
    }

    const double ratio = std::min(1.0, abs_speed / std::max(0.1, params.wheel_max_speed_cmps));
    int pwm = static_cast<int>(std::lround(ratio * params.pwm_max));
    if (pwm > 0) {
        pwm = std::max(pwm, params.pwm_min_effective);
    }
    return std::min(pwm, params.pwm_max);
}

void apply_selected_drive_locked() {
    std::size_t best_index = g_source_states.size();
    int best_priority = -1;
    Clock::time_point best_time = Clock::time_point::min();

    for (std::size_t i = 0; i < g_source_states.size(); ++i) {
        const SourceDriveState& state = g_source_states[i];
        if (!state.active) {
            continue;
        }

        const DriveSource source = index_source(i);
        const int priority = source_priority(source);
        if (priority > best_priority ||
            (priority == best_priority && state.last_update >= best_time)) {
            best_priority = priority;
            best_time = state.last_update;
            best_index = i;
        }
    }

    if (best_index == g_source_states.size()) {
        g_active_source = DriveSource::kManualKey;
        g_left_cmd = 0;
        g_right_cmd = 0;
        g_left_pwm = 0;
        g_right_pwm = 0;
    } else {
        const SourceDriveState& selected = g_source_states[best_index];
        g_active_source = index_source(best_index);
        g_left_cmd = selected.left_cmd;
        g_right_cmd = selected.right_cmd;
        g_left_pwm = selected.left_pwm;
        g_right_pwm = selected.right_pwm;
    }

    g_last_motion = Clock::now();
    apply_drive(g_left_cmd, g_right_cmd, g_left_pwm, g_right_pwm);
    log_state_if_changed();
}

} // namespace

bool init() {
    std::lock_guard<std::mutex> lock(g_state_mutex);
    std::string error;
    if (!g_link.open(kMotorDevice, &error)) {
        std::fprintf(stderr, "[TANK] motor link init failed: %s; motor control disabled.\n", error.c_str());
        g_motor_ready = false;
        return false;
    }

    g_motor_ready = true;
    g_active_source = DriveSource::kManualKey;
    g_source_states = {};
    g_link_ready_last = false;
    g_last_motion = Clock::now();
    g_left_cmd = 0;
    g_right_cmd = 0;
    g_left_pwm = 0;
    g_right_pwm = 0;
    stop_all();
    std::fprintf(stderr,
                 "[TANK] motor link opened (%s, manual PWM=%d); waiting for STM32 READY\n",
                 kMotorDevice,
                 g_manual_pwm);
    return true;
}

void shutdown() {
    std::lock_guard<std::mutex> lock(g_state_mutex);
    g_source_states = {};
    g_left_cmd = 0;
    g_right_cmd = 0;
    g_left_pwm = 0;
    g_right_pwm = 0;
    stop_all();
    g_link.close();
    g_motor_ready = false;
}

bool handle_key(char ch) {
    int left_cmd = 0;
    int right_cmd = 0;

    switch (ch) {
    case 'w':
    case 'W':
        left_cmd = 1;
        right_cmd = 1;
        break;
    case 's':
    case 'S':
        left_cmd = -1;
        right_cmd = -1;
        break;
    case 'a':
    case 'A':
        left_cmd = -1;
        right_cmd = 1;
        break;
    case 'd':
    case 'D':
        left_cmd = 1;
        right_cmd = -1;
        break;
    case 'q':
    case 'Q':
        left_cmd = 0;
        right_cmd = 1;
        break;
    case 'e':
    case 'E':
        left_cmd = 1;
        right_cmd = 0;
        break;
    case 'x':
    case 'X':
    case ' ':
        stop_from(DriveSource::kManualKey);
        return true;
    case '+':
    case '=':
        adjust_speed(10);
        return true;
    case '-':
    case '_':
        adjust_speed(-10);
        return true;
    case 'h':
    case 'H':
        print_help();
        return true;
    default:
        return false;
    }

    command_drive_from(DriveSource::kManualKey, left_cmd, right_cmd);
    return true;
}

void command_drive(int left_cmd, int right_cmd) {
    command_drive_from(DriveSource::kManualKey, left_cmd, right_cmd);
}

void command_drive_from(DriveSource source, int left_cmd, int right_cmd) {
    std::lock_guard<std::mutex> lock(g_state_mutex);
    SourceDriveState& state = g_source_states[source_index(source)];
    const Clock::time_point now = Clock::now();
    set_state(state,
              left_cmd,
              right_cmd,
              (left_cmd != 0) ? g_manual_pwm : 0,
              (right_cmd != 0) ? g_manual_pwm : 0,
              now);
    apply_selected_drive_locked();
}

void command_auto(const RcCommand& cmd, const RcMotorParams& params) {
    double left_speed = cmd.speed_cmps - (cmd.yaw_rate_rps * params.track_width_cm * 0.5);
    double right_speed = cmd.speed_cmps + (cmd.yaw_rate_rps * params.track_width_cm * 0.5);

    if (std::fabs(left_speed) < params.speed_deadband_cmps) {
        left_speed = 0.0;
    }
    if (std::fabs(right_speed) < params.speed_deadband_cmps) {
        right_speed = 0.0;
    }

    const int left_cmd = (left_speed > 0.0) ? 1 : (left_speed < 0.0 ? -1 : 0);
    const int right_cmd = (right_speed > 0.0) ? 1 : (right_speed < 0.0 ? -1 : 0);
    int left_pwm = speed_to_pwm(left_speed, params);
    int right_pwm = speed_to_pwm(right_speed, params);

    const bool pure_rotate =
        std::fabs(cmd.speed_cmps) < params.speed_deadband_cmps &&
        left_cmd != 0 &&
        right_cmd != 0 &&
        left_cmd == -right_cmd;
    if (pure_rotate) {
        const double effort = std::max(0.0, std::min(1.0, cmd.turn_effort));
        const int rotate_pwm = static_cast<int>(
            std::lround(params.pwm_min_effective +
                        ((params.pwm_max - params.pwm_min_effective) * effort)));
        left_pwm = rotate_pwm;
        right_pwm = rotate_pwm;
    }

    std::lock_guard<std::mutex> lock(g_state_mutex);
    SourceDriveState& state = g_source_states[source_index(DriveSource::kAuto)];
    set_state(state, left_cmd, right_cmd, left_pwm, right_pwm, Clock::now());
    apply_selected_drive_locked();
}

void stop() {
    std::lock_guard<std::mutex> lock(g_state_mutex);
    for (SourceDriveState& state : g_source_states) {
        set_state(state, 0, 0, 0, 0, Clock::now());
    }
    apply_selected_drive_locked();
}

void stop_from(DriveSource source) {
    std::lock_guard<std::mutex> lock(g_state_mutex);
    SourceDriveState& state = g_source_states[source_index(source)];
    set_state(state, 0, 0, 0, 0, Clock::now());
    apply_selected_drive_locked();
}

int adjust_speed(int delta) {
    std::lock_guard<std::mutex> lock(g_state_mutex);
    g_manual_pwm = clamp_pwm(g_manual_pwm + delta);
    refresh_manual_pwm_locked();
    std::fprintf(stderr, "[TANK] manual PWM=%d\n", g_manual_pwm);
    std::fflush(stderr);
    apply_selected_drive_locked();
    return g_manual_pwm;
}

void set_manual_speed(int pwm) {
    std::lock_guard<std::mutex> lock(g_state_mutex);
    g_manual_pwm = clamp_pwm(pwm);
    refresh_manual_pwm_locked();
    apply_selected_drive_locked();
}

DriveStatusSnapshot get_status_snapshot() {
    std::lock_guard<std::mutex> lock(g_state_mutex);
    DriveStatusSnapshot snapshot;
    snapshot.motor_ready = g_motor_ready && g_link.is_ready();
    snapshot.moving = (g_left_cmd != 0 || g_right_cmd != 0);
    snapshot.manual_pwm = g_manual_pwm;
    snapshot.left_cmd = g_left_cmd;
    snapshot.right_cmd = g_right_cmd;
    snapshot.left_pwm = g_left_pwm;
    snapshot.right_pwm = g_right_pwm;
    snapshot.active_source = g_active_source;
    return snapshot;
}

void set_idle_autostop(bool enabled, int timeout_ms) {
    std::lock_guard<std::mutex> lock(g_state_mutex);
    g_idle_autostop_enabled = enabled;
    g_motion_hold_timeout_ms = std::max(0, timeout_ms);
}

void tick() {
    std::lock_guard<std::mutex> lock(g_state_mutex);

    // 링크가 끊기면(STM32 READY 상실·Pi 명령 200ms 끊김·응답 없음) 모든 입력원을 멈춘다. 링크가 돌아와도 새 명령이 올 때까지 정지.
    // take_ready_loss는 READY 상실·명령 끊김 사건을, is_ready 변화는 STATUS가 500ms 넘게 없는 경우를 맡는다.
    const bool ready_lost = g_link.take_ready_loss();
    const bool link_ready = g_link.is_ready();
    if (ready_lost || (g_link_ready_last && !link_ready)) {
        std::fprintf(stderr, "[TANK] motor link lost (STM32 READY lost or drive updates stalled); all drive sources stopped\n");
        for (SourceDriveState& state : g_source_states) {
            set_state(state, 0, 0, 0, 0, Clock::now());
        }
        apply_selected_drive_locked();
    }
    g_link_ready_last = link_ready;

    // 매 tick 현재 명령을 다시 넘긴다. 드라이버는 200ms 넘게 갱신이 없으면 STOP을 보낸다.
    apply_drive(g_left_cmd, g_right_cmd, g_left_pwm, g_right_pwm);

    if (!g_idle_autostop_enabled) {
        return;
    }

    const auto idle_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - g_last_motion).count();
    if ((g_left_cmd != 0 || g_right_cmd != 0) && idle_ms > g_motion_hold_timeout_ms) {
        SourceDriveState& active_state = g_source_states[source_index(g_active_source)];
        set_state(active_state, 0, 0, 0, 0, Clock::now());
        apply_selected_drive_locked();
    }
}

} // namespace tank_drive
