#include "stm32_link.hpp"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>

#include "motor_proto.h"

namespace {

// 커널 드라이버의 static_assert와 같은 크기여야 read/write 길이 검사를 통과한다.
static_assert(sizeof(stm32_motor_cmd) == 4, "stm32_motor_cmd must match the driver");
static_assert(sizeof(stm32_motor_state) == 8, "stm32_motor_state must match the driver");

void set_error(std::string* error, const std::string& message) {
    if (error) {
        *error = message;
    }
}

} // namespace

Stm32Link::~Stm32Link() {
    close();
}

bool Stm32Link::open(const std::string& device, std::string* error) {
    close();

    fd_ = ::open(device.c_str(), O_RDWR | O_CLOEXEC);
    if (fd_ < 0) {
        // EBUSY면 다른 프로세스(devcheck 등)가 이미 열고 있다.
        set_error(error, "open " + device + ": " + std::strerror(errno));
        return false;
    }

    ready_ = false;
    logged_ = false;
    return true;
}

void Stm32Link::close() {
    if (fd_ < 0) {
        return;
    }

    ::close(fd_);
    fd_ = -1;
    ready_ = false;
}

void Stm32Link::set_drive(int left, int right) {
    if (fd_ < 0) {
        return;
    }

    const stm32_motor_cmd cmd{static_cast<__s16>(left), static_cast<__s16>(right)};
    // 실패해도 다시 시도하지 않는다. 다음 tick이 다시 쓰고, 200ms 넘게 못 쓰면 드라이버가 STOP을 보낸다.
    const ssize_t written = ::write(fd_, &cmd, sizeof(cmd));
    (void)written;
}

bool Stm32Link::is_ready() const {
    return ready_;
}

bool Stm32Link::take_ready_loss() {
    if (fd_ < 0) {
        return false;
    }

    stm32_motor_state state{};
    if (::read(fd_, &state, sizeof(state)) != static_cast<ssize_t>(sizeof(state))) {
        ready_ = false;
        return false;
    }

    ready_ = state.ready != 0;
    log_if_changed(state);
    return state.ready_lost != 0;
}

void Stm32Link::log_if_changed(const stm32_motor_state& state) {
    if (logged_ && state.flags == last_logged_.flags && state.ready == last_logged_.ready &&
        state.left == last_logged_.left && state.right == last_logged_.right) {
        return;
    }

    std::fprintf(stderr,
                 "[STM32] status ready=%d idle_stop=%d iwdg_reset=%d L=%d R=%d rx_errors=%u\n",
                 state.ready,
                 (state.flags & MP_STATUS_IDLE_STOP) ? 1 : 0,
                 (state.flags & MP_STATUS_IWDG_RESET) ? 1 : 0,
                 state.left,
                 state.right,
                 static_cast<unsigned>(state.rx_errors));
    last_logged_ = state;
    logged_ = true;
}
