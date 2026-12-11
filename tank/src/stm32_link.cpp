#include "stm32_link.hpp"

#include <array>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

namespace {

constexpr auto kSendPeriod = std::chrono::milliseconds(20);
constexpr auto kStatusTimeout = std::chrono::milliseconds(500);
// tank tick 스레드가 20ms마다 set_drive를 부른다. 이보다 오래 없으면 Pi 쪽이 멈춘 것으로 본다.
constexpr auto kDriveStaleTimeout = std::chrono::milliseconds(200);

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

    fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
        set_error(error, "open " + device + ": " + std::strerror(errno));
        return false;
    }

    termios tio{};
    if (tcgetattr(fd_, &tio) != 0) {
        set_error(error, "tcgetattr " + device + ": " + std::strerror(errno));
        ::close(fd_);
        fd_ = -1;
        return false;
    }
    cfmakeraw(&tio);
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cflag &= ~(CSTOPB | CRTSCTS);
    cfsetispeed(&tio, B115200);
    cfsetospeed(&tio, B115200);
    if (tcsetattr(fd_, TCSANOW, &tio) != 0) {
        set_error(error, "tcsetattr " + device + ": " + std::strerror(errno));
        ::close(fd_);
        fd_ = -1;
        return false;
    }
    // 포트를 열기 전에 쌓인 바이트(부팅 잔여 등)는 버린다.
    tcflush(fd_, TCIOFLUSH);

    mp_parser_reset(&parser_);
    left_ = 0;
    right_ = 0;
    {
        std::lock_guard<std::mutex> lock(status_mutex_);
        stm32_ready_ = false;
        last_status_ = Clock::time_point{};
    }
    last_flags_ = 0xFF;
    last_left_ = 0;
    last_right_ = 0;
    last_set_drive_ = 0;
    ready_lost_ = false;
    drive_stale_ = false;

    running_ = true;
    thread_ = std::thread(&Stm32Link::run, this);
    return true;
}

void Stm32Link::close() {
    if (thread_.joinable()) {
        running_ = false;
        thread_.join();
    }
    if (fd_ < 0) {
        return;
    }

    // 스레드가 멈춘 뒤 STOP을 한 번 더 보내고 송신이 끝날 때까지 기다린다.
    mp_frame frame{};
    mp_make_empty(&frame, MP_TYPE_STOP, seq_++);
    send(frame);
    tcdrain(fd_);
    ::close(fd_);
    fd_ = -1;
}

void Stm32Link::set_drive(int left, int right) {
    left_ = left;
    right_ = right;
    last_set_drive_ = Clock::now().time_since_epoch().count();
}

bool Stm32Link::is_ready() const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return stm32_ready_ && Clock::now() - last_status_ < kStatusTimeout;
}

bool Stm32Link::take_ready_loss() {
    if (!ready_lost_) {
        return false;
    }

    // 표시를 지우기 전에 명령부터 0으로 만든다. 반대 순서면 송신 스레드가 옛 명령을 한 번 보낼 틈이 생긴다.
    left_ = 0;
    right_ = 0;
    ready_lost_ = false;
    return true;
}

bool Stm32Link::send(const mp_frame& frame) {
    std::array<uint8_t, MP_FRAME_MAX> buf{};
    const std::size_t len = mp_encode(&frame, buf.data(), buf.size());
    if (len == 0) {
        return false;
    }

    // 13바이트 이하라 커널 송신 버퍼가 차지 않는 한 한 번에 써진다. 덜 써지면 이번 주기는 버린다.
    const ssize_t written = ::write(fd_, buf.data(), len);
    return written == static_cast<ssize_t>(len);
}

void Stm32Link::read_responses() {
    std::array<uint8_t, 64> buf{};

    for (;;) {
        const ssize_t n = ::read(fd_, buf.data(), buf.size());
        if (n <= 0) {
            return;
        }

        for (ssize_t i = 0; i < n; ++i) {
            if (mp_parser_feed(&parser_, buf[static_cast<std::size_t>(i)]) != MP_FEED_FRAME) continue;

            mp_status status{};
            if (mp_read_status(&parser_.frame, &status) == 0) {
                handle_status(status);
            }
        }
    }
}

void Stm32Link::handle_status(const mp_status& status) {
    const bool ready = (status.flags & MP_STATUS_READY) != 0;
    bool was_ready = false;
    {
        std::lock_guard<std::mutex> lock(status_mutex_);
        was_ready = stm32_ready_;
        stm32_ready_ = ready;
        last_status_ = Clock::now();
    }

    // STM32가 리셋되거나 무명령 정지로 READY를 내렸다. tank가 take_ready_loss()로 가져갈 때까지 STOP만 보낸다.
    if (was_ready && !ready) {
        ready_lost_ = true;
    }

    if (status.flags != last_flags_ || status.left != last_left_ || status.right != last_right_) {
        std::fprintf(stderr,
                     "[STM32] status ready=%d idle_stop=%d iwdg_reset=%d L=%d R=%d rx_errors=%u\n",
                     (status.flags & MP_STATUS_READY) ? 1 : 0,
                     (status.flags & MP_STATUS_IDLE_STOP) ? 1 : 0,
                     (status.flags & MP_STATUS_IWDG_RESET) ? 1 : 0,
                     status.left,
                     status.right,
                     static_cast<unsigned>(status.rx_errors));
        last_flags_ = status.flags;
        last_left_ = status.left;
        last_right_ = status.right;
    }
}

void Stm32Link::run() {
    auto next_send = Clock::now();

    while (running_) {
        read_responses();

        mp_frame frame{};
        bool ready = false;
        {
            std::lock_guard<std::mutex> lock(status_mutex_);
            ready = stm32_ready_;
        }
        // STM32가 막 켜졌거나 IWDG로 리셋되면 READY가 꺼진다. 그때는 PING부터 다시 보낸다.
        if (ready) {
            const auto last_set = Clock::time_point(Clock::duration(last_set_drive_.load()));
            const bool stale = Clock::now() - last_set > kDriveStaleTimeout;
            if (stale != drive_stale_) {
                std::fprintf(stderr,
                             stale ? "[STM32] no drive update for >200ms; sending STOP\n"
                                   : "[STM32] drive updates resumed\n");
                drive_stale_ = stale;
            }
            if (stale || ready_lost_) {
                mp_make_empty(&frame, MP_TYPE_STOP, seq_++);
            }
            else {
                mp_make_drive(&frame, seq_++, static_cast<int16_t>(left_.load()), static_cast<int16_t>(right_.load()));
            }
        }
        else {
            mp_make_empty(&frame, MP_TYPE_PING, seq_++);
        }
        send(frame);

        next_send += kSendPeriod;
        const auto now = Clock::now();
        // 스레드가 한 주기 넘게 밀렸으면 밀린 프레임을 연달아 보내지 않고 지금부터 다시 센다.
        if (next_send < now) {
            next_send = now + kSendPeriod;
        }
        std::this_thread::sleep_until(next_send);
    }
}
