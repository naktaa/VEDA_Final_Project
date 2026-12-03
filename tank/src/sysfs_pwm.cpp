#include "sysfs_pwm.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>

#include <fcntl.h>
#include <glob.h>
#include <sys/stat.h>
#include <unistd.h>

namespace {

void set_error(std::string* error, const std::string& message) {
    if (error) {
        *error = message;
    }
}

bool write_text(const std::string& path, const std::string& value) {
    const int fd = ::open(path.c_str(), O_WRONLY | O_CLOEXEC);
    if (fd < 0) {
        return false;
    }
    const ssize_t written = ::write(fd, value.c_str(), value.size());
    const int saved_errno = errno;
    ::close(fd);
    errno = saved_errno;
    return written == static_cast<ssize_t>(value.size());
}

bool path_exists(const std::string& path) {
    struct stat st {};
    return ::stat(path.c_str(), &st) == 0;
}

} // namespace

SysfsPwmChannel::~SysfsPwmChannel() {
    close();
}

bool SysfsPwmChannel::open(const std::string& chip_glob,
                           int channel,
                           int64_t period_ns,
                           std::string* error) {
    close();

    glob_t matches {};
    const int glob_result = ::glob(chip_glob.c_str(), 0, nullptr, &matches);
    if (glob_result != 0 || matches.gl_pathc != 1) {
        set_error(error,
                  "expected one pwmchip for " + chip_glob + ", found " +
                      std::to_string(glob_result == 0 ? matches.gl_pathc : 0) +
                      " (overlay loaded?)");
        globfree(&matches);
        return false;
    }
    chip_dir_ = matches.gl_pathv[0];
    globfree(&matches);

    channel_ = channel;
    channel_dir_ = chip_dir_ + "/pwm" + std::to_string(channel);
    if (!path_exists(channel_dir_)) {
        // 이미 export된 채널이면 EBUSY가 나므로 디렉터리가 없을 때만 export한다.
        if (!write_text(chip_dir_ + "/export", std::to_string(channel))) {
            set_error(error, "failed to export " + channel_dir_ + ": " + std::strerror(errno));
            chip_dir_.clear();
            channel_dir_.clear();
            return false;
        }
        // udev가 속성 권한을 바꾸기 전에 쓰면 실패할 수 있어 잠시 기다린다.
        for (int i = 0; i < 20 && !path_exists(channel_dir_ + "/enable"); ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }

    // 새 period가 기존 duty보다 짧으면 커널이 거부하므로 duty를 먼저 0으로 둔다.
    if (!write_text(channel_dir_ + "/duty_cycle", "0") ||
        !write_text(channel_dir_ + "/period", std::to_string(period_ns)) ||
        !write_text(channel_dir_ + "/enable", "1")) {
        set_error(error, "failed to configure " + channel_dir_ + ": " + std::strerror(errno));
        write_text(chip_dir_ + "/unexport", std::to_string(channel_));
        chip_dir_.clear();
        channel_dir_.clear();
        return false;
    }

    duty_fd_ = ::open((channel_dir_ + "/duty_cycle").c_str(), O_WRONLY | O_CLOEXEC);
    if (duty_fd_ < 0) {
        set_error(error, "failed to open duty_cycle of " + channel_dir_ + ": " + std::strerror(errno));
        close();
        return false;
    }
    period_ns_ = period_ns;
    return true;
}

bool SysfsPwmChannel::set_duty_ns(int64_t duty_ns) {
    if (duty_fd_ < 0) {
        return false;
    }
    duty_ns = std::max<int64_t>(0, std::min(duty_ns, period_ns_));
    const std::string value = std::to_string(duty_ns);
    // 열어 둔 sysfs 속성은 매번 처음 위치에서 다시 써야 새 값으로 처리된다.
    return ::pwrite(duty_fd_, value.c_str(), value.size(), 0) == static_cast<ssize_t>(value.size());
}

void SysfsPwmChannel::close() {
    if (duty_fd_ >= 0) {
        set_duty_ns(0);
        ::close(duty_fd_);
        duty_fd_ = -1;
    }
    if (!channel_dir_.empty()) {
        write_text(channel_dir_ + "/enable", "0");
        write_text(chip_dir_ + "/unexport", std::to_string(channel_));
    }
    chip_dir_.clear();
    channel_dir_.clear();
    channel_ = -1;
    period_ns_ = 0;
}
