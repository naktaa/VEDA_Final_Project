#include "imu_reader.hpp"

#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <glob.h>
#include <linux/i2c-dev.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include "timebase.hpp"

namespace {

constexpr uint8_t REG_SMPLRT_DIV = 0x19;
constexpr uint8_t REG_CONFIG = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG = 0x1B;
constexpr uint8_t REG_FIFO_EN = 0x23;
constexpr uint8_t REG_INT_PIN_CFG = 0x37;
constexpr uint8_t REG_INT_ENABLE = 0x38;
constexpr uint8_t REG_INT_STATUS = 0x3A;
constexpr uint8_t REG_GYRO_XOUT_H = 0x43;
constexpr uint8_t REG_USER_CTRL = 0x6A;
constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
constexpr uint8_t REG_FIFO_COUNTH = 0x72;
constexpr uint8_t REG_FIFO_R_W = 0x74;

constexpr uint8_t USERCTRL_FIFO_EN = 0x40;
constexpr uint8_t USERCTRL_FIFO_RESET = 0x04;
constexpr uint8_t INTPINCFG_LATCH_INT_EN = 0x20;
constexpr int kInterruptTimeoutMs = 200;
constexpr int kInterruptTimeoutFallbackCount = 5;

int16_t to_i16(uint8_t high, uint8_t low) {
    return static_cast<int16_t>((high << 8) | low);
}

double pick_axis(int axis, double x, double y, double z) {
    switch (axis) {
    case 0: return x;
    case 1: return y;
    case 2: return z;
    default: return z;
    }
}

bool i2c_write_byte(int fd, uint8_t reg, uint8_t value) {
    uint8_t buffer[2] = {reg, value};
    return write(fd, buffer, 2) == 2;
}

bool i2c_read_bytes(int fd, uint8_t reg, uint8_t* data, int length) {
    if (write(fd, &reg, 1) != 1) {
        return false;
    }
    return read(fd, data, length) == length;
}

bool read_fifo_count(int fd, int* fifo_count) {
    uint8_t count_bytes[2];
    if (!i2c_read_bytes(fd, REG_FIFO_COUNTH, count_bytes, 2)) {
        return false;
    }
    if (fifo_count) {
        *fifo_count = (static_cast<int>(count_bytes[0]) << 8) | static_cast<int>(count_bytes[1]);
    }
    return true;
}

void log_interrupt_diagnostics(int fd, const char* prefix) {
    uint8_t status = 0;
    int fifo_count = -1;
    const bool have_status = i2c_read_bytes(fd, REG_INT_STATUS, &status, 1);
    const bool have_fifo_count = read_fifo_count(fd, &fifo_count);
    if (have_status || have_fifo_count) {
        std::fprintf(stderr,
                     "%s int_status=0x%02X fifo_count=%d\n",
                     prefix,
                     have_status ? status : 0,
                     have_fifo_count ? fifo_count : -1);
    } else {
        std::fprintf(stderr, "%s int diagnostics unavailable\n", prefix);
    }
    std::fflush(stderr);
}

std::string i2c_device_path(int bus) {
    return "/dev/i2c-" + std::to_string(bus);
}

constexpr const char* kDefaultImuGpioChip = "/dev/gpiochip0";

int wiringpi_to_gpio_offset(int wpi_pin) {
    switch (wpi_pin) {
    case 0: return 17;
    case 1: return 18;
    case 2: return 27;
    case 3: return 22;
    case 4: return 23;
    case 5: return 24;
    case 6: return 25;
    case 7: return 4;
    case 8: return 2;
    case 9: return 3;
    case 10: return 8;
    case 11: return 7;
    case 12: return 10;
    case 13: return 9;
    case 14: return 11;
    case 15: return 14;
    case 16: return 15;
    case 21: return 5;
    case 22: return 6;
    case 23: return 13;
    case 24: return 19;
    case 25: return 26;
    case 26: return 12;
    case 27: return 16;
    case 28: return 20;
    case 29: return 21;
    case 30: return 0;
    case 31: return 1;
    default: return -1;
    }
}

void disable_interrupt_registers(int fd) {
    i2c_write_byte(fd, REG_INT_PIN_CFG, 0x00);
    i2c_write_byte(fd, REG_INT_ENABLE, 0x00);
}

// bsp/drivers/mpu6050_iio 의 scan 형식: accel xyz, gyro xyz(be16) + 패딩 4바이트 + timestamp(s64)
constexpr const char* kIioDeviceName = "mpu6050-iio-study";
constexpr size_t kIioScanBytes = 24;
constexpr size_t kIioGyroOffset = 6;
constexpr size_t kIioTimestampOffset = 16;
constexpr int kIioNominalHz = 100;
constexpr const char* kIioScanChannels[] = {
    "in_accel_x", "in_accel_y", "in_accel_z",
    "in_anglvel_x", "in_anglvel_y", "in_anglvel_z",
    "in_timestamp",
};

bool use_iio_backend(const ImuConfig& config) {
    if (config.backend != "iio" && config.backend != "i2cdev") {
        std::fprintf(stderr, "[IMU] unknown backend=%s; using i2cdev\n", config.backend.c_str());
    }
    return config.backend == "iio";
}

bool read_sysfs(const std::string& path, std::string& value) {
    FILE* file = std::fopen(path.c_str(), "r");
    if (!file) {
        return false;
    }
    char buffer[128] = {};
    const bool ok = std::fgets(buffer, sizeof(buffer), file) != nullptr;
    std::fclose(file);
    if (!ok) {
        return false;
    }

    value = buffer;
    while (!value.empty() && (value.back() == '\n' || value.back() == '\r')) {
        value.pop_back();
    }
    return true;
}

bool write_sysfs(const std::string& path, const std::string& value) {
    FILE* file = std::fopen(path.c_str(), "w");
    if (!file) {
        return false;
    }
    const bool written = std::fputs(value.c_str(), file) != EOF;
    // sysfs 쓰기 오류는 fclose에서 드러나므로 둘 다 확인한다.
    return (std::fclose(file) == 0) && written;
}

bool find_iio_device(std::string& out_dir, std::string* error) {
    glob_t matches {};
    int found = 0;
    if (::glob("/sys/bus/iio/devices/iio:device*", 0, nullptr, &matches) == 0) {
        for (size_t i = 0; i < matches.gl_pathc; ++i) {
            std::string name;
            if (!read_sysfs(std::string(matches.gl_pathv[i]) + "/name", name) || name != kIioDeviceName) {
                continue;
            }

            out_dir = matches.gl_pathv[i];
            ++found;
        }
    }
    globfree(&matches);

    if (found != 1) {
        if (error) {
            *error = "expected one " + std::string(kIioDeviceName) + " IIO device, found " +
                     std::to_string(found) + " (mpu6050_iio module and overlay loaded?)";
        }
        return false;
    }
    return true;
}

bool read_iio_gyro_raw(const std::string& dir, cv::Vec3d& raw_counts) {
    const char* axes[] = {"x", "y", "z"};
    for (int i = 0; i < 3; ++i) {
        std::string value;
        if (!read_sysfs(dir + "/in_anglvel_" + axes[i] + "_raw", value)) {
            return false;
        }
        raw_counts[i] = std::stod(value);
    }
    return true;
}

} // namespace

ImuReader::ImuReader(size_t max_samples)
    : buffer_(max_samples) {}

ImuReader::~ImuReader() {
    stop();
}

bool ImuReader::start(const ImuConfig& imu_config,
                      const CalibrationConfig& calib_config,
                      bool refine_bias,
                      std::string* error) {
    stop();

    config_ = imu_config;
    use_iio_ = use_iio_backend(config_);
    bias_counts_ = cv::Vec3d(calib_config.bias_x, calib_config.bias_y, calib_config.bias_z);

    if (use_iio_) {
        if (refine_bias && !warmup_refine_bias()) {
            if (error) *error = "IMU warm-up bias refinement failed";
            return false;
        }
        if (!open_iio_buffer(error)) {
            return false;
        }

        running_ = true;
        ready_ = true;
        worker_ = std::thread(&ImuReader::run, this);
        return true;
    }

    resolved_int_gpio_chip_ = config_.int_gpio_chip.empty() ? kDefaultImuGpioChip : config_.int_gpio_chip;
    resolved_int_line_offset_ = config_.int_line_offset;
    if (resolved_int_line_offset_ < 0 && config_.int_pin_wpi >= 0) {
        resolved_int_line_offset_ = wiringpi_to_gpio_offset(config_.int_pin_wpi);
        if (resolved_int_line_offset_ >= 0) {
            std::fprintf(stderr,
                         "[IMU] using legacy int_pin_wpi=%d -> gpio line offset=%d on %s\n",
                         config_.int_pin_wpi,
                         resolved_int_line_offset_,
                         resolved_int_gpio_chip_.c_str());
            std::fflush(stderr);
        } else {
            std::fprintf(stderr,
                         "[IMU] unsupported legacy int_pin_wpi=%d; interrupt disabled\n",
                         config_.int_pin_wpi);
            std::fflush(stderr);
        }
    }

    if (refine_bias && !warmup_refine_bias()) {
        if (error) *error = "IMU warm-up bias refinement failed";
        if (fd_ >= 0) {
            close(fd_);
            fd_ = -1;
        }
        return false;
    }

    if (!open_device(error)) {
        return false;
    }
    if (!configure_device(error)) {
        close(fd_);
        fd_ = -1;
        return false;
    }

    use_interrupt_ = config_.use_fifo && resolved_int_line_offset_ >= 0;
    if (use_interrupt_) {
        std::string irq_error;
        if (!irq_line_.open_rising_edge(
                resolved_int_gpio_chip_,
                static_cast<unsigned int>(resolved_int_line_offset_),
                "tank_hybrid_eis_imu",
                &irq_error)) {
            disable_interrupt_registers(fd_);
            std::fprintf(stderr,
                         "[IMU] %s; falling back to FIFO polling on %s line %d\n",
                         irq_error.c_str(),
                         resolved_int_gpio_chip_.c_str(),
                         resolved_int_line_offset_);
            std::fflush(stderr);
            use_interrupt_ = false;
            if (error) {
                *error = irq_error;
            }
        } else {
            uint8_t status = 0;
            i2c_read_bytes(fd_, REG_INT_STATUS, &status, 1);
            std::vector<cv::Vec3d> pending_samples;
            const bool cleared_pending = read_fifo_samples(pending_samples);
            std::fprintf(stderr,
                         cleared_pending
                             ? "[IMU] interrupt enabled on %s line %d (cleared %zu pending FIFO samples)\n"
                             : "[IMU] interrupt enabled on %s line %d\n",
                         resolved_int_gpio_chip_.c_str(),
                         resolved_int_line_offset_,
                         pending_samples.size());
            std::fflush(stderr);
        }
    }

    running_ = true;
    ready_ = true;
    worker_ = std::thread(&ImuReader::run, this);
    return true;
}

void ImuReader::stop() {
    running_ = false;
    ready_ = false;
    if (worker_.joinable()) {
        worker_.join();
    }
    close_iio_buffer();
    irq_line_.close();
    if (fd_ >= 0) {
        close(fd_);
        fd_ = -1;
    }
}

bool ImuReader::latest_sample(ImuSample& out) const {
    std::lock_guard<std::mutex> lock(sample_mutex_);
    if (!ready_.load() && latest_sample_.sample_time_ms <= 0.0) {
        return false;
    }
    out = latest_sample_;
    return out.sample_time_ms > 0.0;
}

cv::Vec3d ImuReader::bias_counts() const {
    return bias_counts_;
}

bool ImuReader::collect_stationary_bias(const ImuConfig& config,
                                        int sample_count,
                                        int sleep_us,
                                        cv::Vec3d& out_bias_counts,
                                        std::string* error) {
    out_bias_counts = cv::Vec3d(0.0, 0.0, 0.0);

    if (use_iio_backend(config)) {
        // 버퍼가 꺼져 있을 때만 sysfs raw를 읽을 수 있다(드라이버의 claim_direct).
        std::string dir;
        if (!find_iio_device(dir, error)) {
            return false;
        }

        int valid = 0;
        for (int i = 0; i < sample_count; ++i) {
            cv::Vec3d raw_counts;
            if (read_iio_gyro_raw(dir, raw_counts)) {
                out_bias_counts += raw_counts;
                ++valid;
            }
            usleep(sleep_us);
        }

        if (valid <= 0) {
            if (error) *error = "no valid IIO gyro samples collected during bias capture";
            return false;
        }
        out_bias_counts *= (1.0 / static_cast<double>(valid));
        return true;
    }

    const std::string path = i2c_device_path(config.bus);
    const int fd = open(path.c_str(), O_RDWR);
    if (fd < 0) {
        if (error) *error = "failed to open " + path + ": " + std::strerror(errno);
        return false;
    }
    if (ioctl(fd, I2C_SLAVE, config.addr) < 0) {
        if (error) *error = "failed to set I2C slave address";
        close(fd);
        return false;
    }

    auto cleanup = [&]() {
        close(fd);
    };

    if (!i2c_write_byte(fd, REG_PWR_MGMT_1, 0x00) ||
        !i2c_write_byte(fd, REG_CONFIG, 0x03) ||
        !i2c_write_byte(fd, REG_SMPLRT_DIV, static_cast<uint8_t>(std::max(0, (1000 / std::max(1, config.target_hz)) - 1))) ||
        !i2c_write_byte(fd, REG_GYRO_CONFIG, 0x00)) {
        if (error) *error = "failed to configure MPU-6050 for bias capture";
        cleanup();
        return false;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    int valid = 0;
    for (int i = 0; i < sample_count; ++i) {
        uint8_t bytes[6];
        if (i2c_read_bytes(fd, REG_GYRO_XOUT_H, bytes, 6)) {
            out_bias_counts[0] += static_cast<double>(to_i16(bytes[0], bytes[1]));
            out_bias_counts[1] += static_cast<double>(to_i16(bytes[2], bytes[3]));
            out_bias_counts[2] += static_cast<double>(to_i16(bytes[4], bytes[5]));
            ++valid;
        }
        usleep(sleep_us);
    }

    cleanup();
    if (valid <= 0) {
        if (error) *error = "no valid gyro samples collected during bias capture";
        return false;
    }

    out_bias_counts *= (1.0 / static_cast<double>(valid));
    return true;
}

bool ImuReader::open_iio_buffer(std::string* error) {
    if (!find_iio_device(iio_dir_, error)) {
        iio_dir_.clear();
        return false;
    }

    std::string enabled;
    if (!read_sysfs(iio_dir_ + "/buffer/enable", enabled) || enabled != "0") {
        if (error) *error = "IIO buffer already active on " + iio_dir_ + "; stop the other collector first";
        iio_dir_.clear();
        return false;
    }

    // 드라이버 기본값은 monotonic이다. 다른 tank 시각(timebase)과 같은 clock으로 맞춘다.
    bool configured = write_sysfs(iio_dir_ + "/current_timestamp_clock", "monotonic_raw\n");
    for (const char* channel : kIioScanChannels) {
        configured = configured &&
                     write_sysfs(iio_dir_ + "/scan_elements/" + channel + "_en", "1\n");
    }
    configured = configured &&
                 write_sysfs(iio_dir_ + "/buffer/length", "256\n") &&
                 write_sysfs(iio_dir_ + "/buffer/watermark", "1\n");
    if (!configured) {
        if (error) *error = "failed to configure IIO buffer on " + iio_dir_ + ": " + std::strerror(errno);
        iio_dir_.clear();
        return false;
    }

    const std::string dev_path = "/dev/" + iio_dir_.substr(iio_dir_.rfind('/') + 1);
    fd_ = open(dev_path.c_str(), O_RDONLY | O_NONBLOCK);
    if (fd_ < 0) {
        if (error) *error = "failed to open " + dev_path + ": " + std::strerror(errno);
        iio_dir_.clear();
        return false;
    }
    if (!write_sysfs(iio_dir_ + "/buffer/enable", "1\n")) {
        if (error) *error = "failed to enable IIO buffer: " + std::string(std::strerror(errno));
        close(fd_);
        fd_ = -1;
        iio_dir_.clear();
        return false;
    }

    if (config_.target_hz != kIioNominalHz) {
        std::fprintf(stderr, "[IMU] iio backend runs at %d Hz; target_hz=%d ignored\n",
                     kIioNominalHz, config_.target_hz);
    }
    std::fprintf(stderr, "[IMU] iio buffer enabled: %s\n", dev_path.c_str());
    std::fflush(stderr);
    return true;
}

void ImuReader::close_iio_buffer() {
    if (iio_dir_.empty()) {
        return;
    }

    // 버퍼를 끄지 않으면 다음 실행·sysfs raw 읽기가 EBUSY로 실패한다.
    if (!write_sysfs(iio_dir_ + "/buffer/enable", "0\n")) {
        std::fprintf(stderr, "[IMU] failed to disable IIO buffer: %s\n", std::strerror(errno));
    }
    iio_dir_.clear();
}

void ImuReader::run_iio() {
    constexpr size_t kMaxScansPerRead = 32;
    uint8_t bytes[kIioScanBytes * kMaxScansPerRead];
    int64_t last_time_ns = clock_ns(CLOCK_MONOTONIC_RAW);

    while (running_) {
        pollfd event {fd_, POLLIN, 0};
        const int poll_result = poll(&event, 1, kInterruptTimeoutMs);
        if (poll_result <= 0) continue;
        if (event.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            std::fprintf(stderr, "[IMU] IIO device error (revents=0x%x); reader stopped\n", event.revents);
            ready_ = false;
            break;
        }

        const ssize_t received = read(fd_, bytes, sizeof(bytes));
        if (received <= 0) continue;

        const size_t scan_count = static_cast<size_t>(received) / kIioScanBytes;
        for (size_t i = 0; i < scan_count; ++i) {
            const uint8_t* scan = bytes + (i * kIioScanBytes);
            const uint8_t* gyro = scan + kIioGyroOffset;
            int64_t timestamp_ns = 0;
            // ARM64 리틀엔디언 s64. 정렬을 보장하려고 memcpy로 꺼낸다.
            std::memcpy(&timestamp_ns, scan + kIioTimestampOffset, sizeof(timestamp_ns));

            const cv::Vec3d raw_counts(
                static_cast<double>(to_i16(gyro[0], gyro[1])),
                static_cast<double>(to_i16(gyro[2], gyro[3])),
                static_cast<double>(to_i16(gyro[4], gyro[5])));
            const double sample_time_ms =
                static_cast<double>(timestamp_ns - monotonic_raw_origin_ns()) / 1e6;
            ImuSample sample = make_sample(raw_counts, sample_time_ms);
            buffer_.push(sample);
            {
                std::lock_guard<std::mutex> lock(sample_mutex_);
                latest_sample_ = sample;
            }
        }

        const int64_t now_ns = clock_ns(CLOCK_MONOTONIC_RAW);
        const double dt_sec = static_cast<double>(now_ns - last_time_ns) / 1e9;
        last_time_ns = now_ns;
        if (scan_count > 0 && dt_sec > 0.0 && dt_sec < 1.0) {
            const double hz = static_cast<double>(scan_count) / dt_sec;
            const double previous = actual_hz_.load();
            actual_hz_ = previous <= 0.0 ? hz : (previous * 0.9 + hz * 0.1);
        }
    }
}

bool ImuReader::open_device(std::string* error) {
    const std::string path = i2c_device_path(config_.bus);
    fd_ = open(path.c_str(), O_RDWR);
    if (fd_ < 0) {
        if (error) *error = "failed to open " + path + ": " + std::strerror(errno);
        return false;
    }
    if (ioctl(fd_, I2C_SLAVE, config_.addr) < 0) {
        if (error) *error = "failed to set IMU I2C address";
        close(fd_);
        fd_ = -1;
        return false;
    }
    return true;
}

bool ImuReader::configure_device(std::string* error) {
    const int sample_div = std::max(0, (1000 / std::max(1, config_.target_hz)) - 1);
    if (!i2c_write_byte(fd_, REG_PWR_MGMT_1, 0x00) ||
        !i2c_write_byte(fd_, REG_CONFIG, 0x03) ||
        !i2c_write_byte(fd_, REG_SMPLRT_DIV, static_cast<uint8_t>(sample_div)) ||
        !i2c_write_byte(fd_, REG_GYRO_CONFIG, 0x00)) {
        if (error) *error = "failed to configure gyro sample registers";
        return false;
    }

    if (config_.use_fifo) {
        if (!i2c_write_byte(fd_, REG_USER_CTRL, USERCTRL_FIFO_RESET) ||
            !i2c_write_byte(fd_, REG_USER_CTRL, USERCTRL_FIFO_EN) ||
            !i2c_write_byte(fd_, REG_FIFO_EN, 0x70) ||
            !i2c_write_byte(fd_, REG_INT_PIN_CFG, resolved_int_line_offset_ >= 0 ? INTPINCFG_LATCH_INT_EN : 0x00) ||
            !i2c_write_byte(fd_, REG_INT_ENABLE, resolved_int_line_offset_ >= 0 ? 0x01 : 0x00)) {
            if (error) *error = "failed to configure FIFO/interrupt mode";
            return false;
        }
    } else {
        if (!i2c_write_byte(fd_, REG_USER_CTRL, 0x00) ||
            !i2c_write_byte(fd_, REG_FIFO_EN, 0x00) ||
            !i2c_write_byte(fd_, REG_INT_PIN_CFG, 0x00) ||
            !i2c_write_byte(fd_, REG_INT_ENABLE, 0x00)) {
            if (error) *error = "failed to configure polling mode";
            return false;
        }
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    return true;
}

bool ImuReader::read_raw_rates(cv::Vec3d& raw_counts) {
    uint8_t bytes[6];
    if (!i2c_read_bytes(fd_, REG_GYRO_XOUT_H, bytes, 6)) {
        return false;
    }
    raw_counts[0] = static_cast<double>(to_i16(bytes[0], bytes[1]));
    raw_counts[1] = static_cast<double>(to_i16(bytes[2], bytes[3]));
    raw_counts[2] = static_cast<double>(to_i16(bytes[4], bytes[5]));
    return true;
}

bool ImuReader::read_fifo_samples(std::vector<cv::Vec3d>& raw_samples) {
    raw_samples.clear();

    uint8_t count_bytes[2];
    if (!i2c_read_bytes(fd_, REG_FIFO_COUNTH, count_bytes, 2)) {
        return false;
    }
    int fifo_count = (static_cast<int>(count_bytes[0]) << 8) | static_cast<int>(count_bytes[1]);
    if (fifo_count <= 0) {
        return false;
    }

    if (fifo_count >= 1024) {
        i2c_write_byte(fd_, REG_USER_CTRL, USERCTRL_FIFO_RESET);
        i2c_write_byte(fd_, REG_USER_CTRL, USERCTRL_FIFO_EN);
        return false;
    }

    fifo_count -= fifo_count % 6;
    if (fifo_count <= 0) {
        return false;
    }

    std::vector<uint8_t> bytes(static_cast<size_t>(fifo_count));
    constexpr int kReadChunkBytes = 240;
    for (int offset = 0; offset < fifo_count; offset += kReadChunkBytes) {
        const int chunk_bytes = std::min(kReadChunkBytes, fifo_count - offset);
        if (!i2c_read_bytes(fd_, REG_FIFO_R_W, bytes.data() + offset, chunk_bytes)) {
            return false;
        }
    }

    raw_samples.reserve(static_cast<size_t>(fifo_count / 6));
    for (int i = 0; i + 5 < fifo_count; i += 6) {
        raw_samples.emplace_back(
            static_cast<double>(to_i16(bytes[static_cast<size_t>(i + 0)], bytes[static_cast<size_t>(i + 1)])),
            static_cast<double>(to_i16(bytes[static_cast<size_t>(i + 2)], bytes[static_cast<size_t>(i + 3)])),
            static_cast<double>(to_i16(bytes[static_cast<size_t>(i + 4)], bytes[static_cast<size_t>(i + 5)]))
        );
    }
    return !raw_samples.empty();
}

bool ImuReader::warmup_refine_bias() {
    cv::Vec3d measured;
    std::string error;
    if (!collect_stationary_bias(config_, 180, 2000, measured, &error)) {
        std::fprintf(stderr, "[IMU] bias warm-up failed: %s\n", error.c_str());
        return false;
    }

    const bool seeded = std::abs(bias_counts_[0]) > 1e-6 ||
                        std::abs(bias_counts_[1]) > 1e-6 ||
                        std::abs(bias_counts_[2]) > 1e-6;
    if (seeded) {
        bias_counts_ = bias_counts_ * 0.75 + measured * 0.25;
    } else {
        bias_counts_ = measured;
    }
    std::fprintf(stderr, "[IMU] bias counts warm-up: gx=%.2f gy=%.2f gz=%.2f\n",
                 bias_counts_[0], bias_counts_[1], bias_counts_[2]);
    return true;
}

ImuSample ImuReader::make_sample(const cv::Vec3d& raw_counts, double sample_time_ms) const {
    const cv::Vec3d corrected = raw_counts - bias_counts_;
    const cv::Vec3d rad_s = (corrected / config_.gyro_sensitivity) * (CV_PI / 180.0);

    ImuSample sample;
    sample.sample_time_ms = sample_time_ms;
    sample.raw_counts = raw_counts;
    sample.gyro_rad_s = cv::Vec3d(
        config_.sign_roll * pick_axis(config_.axis_roll, rad_s[0], rad_s[1], rad_s[2]),
        config_.sign_pitch * pick_axis(config_.axis_pitch, rad_s[0], rad_s[1], rad_s[2]),
        config_.sign_yaw * pick_axis(config_.axis_yaw, rad_s[0], rad_s[1], rad_s[2]));
    return sample;
}

void ImuReader::run() {
    if (use_iio_) {
        run_iio();
        return;
    }

    const double period_ms = 1000.0 / std::max(1, config_.target_hz);
    int64_t last_time_ns = clock_ns(CLOCK_MONOTONIC_RAW);
    int consecutive_irq_timeouts = 0;

    while (running_) {
        std::vector<cv::Vec3d> fifo_samples;
        bool have_samples = false;
        int64_t event_ns = 0;

        if (use_interrupt_) {
            std::string irq_error;
            if (!irq_line_.wait_for_rising_edge(kInterruptTimeoutMs, &event_ns, &irq_error)) {
                if (!irq_error.empty()) {
                    disable_interrupt_registers(fd_);
                    log_interrupt_diagnostics(fd_, "[IMU] interrupt wait failed diagnostics:");
                    std::fprintf(stderr,
                                 "[IMU] interrupt wait failed: %s; switching to FIFO polling\n",
                                 irq_error.c_str());
                    std::fflush(stderr);
                    irq_line_.close();
                    use_interrupt_ = false;
                    consecutive_irq_timeouts = 0;
                } else if (++consecutive_irq_timeouts >= kInterruptTimeoutFallbackCount) {
                    disable_interrupt_registers(fd_);
                    log_interrupt_diagnostics(fd_, "[IMU] interrupt timeout diagnostics:");
                    std::fprintf(stderr,
                                 "[IMU] interrupt edge timeout x%d; switching to FIFO polling\n",
                                 consecutive_irq_timeouts);
                    std::fflush(stderr);
                    irq_line_.close();
                    use_interrupt_ = false;
                    consecutive_irq_timeouts = 0;
                }
                continue;
            }
            consecutive_irq_timeouts = 0;
            uint8_t status = 0;
            i2c_read_bytes(fd_, REG_INT_STATUS, &status, 1);
            have_samples = read_fifo_samples(fifo_samples);
        } else if (config_.use_fifo) {
            std::this_thread::sleep_for(std::chrono::milliseconds(std::max(1, 1000 / std::max(1, config_.target_hz / 4))));
            event_ns = clock_ns(CLOCK_MONOTONIC_RAW);
            have_samples = read_fifo_samples(fifo_samples);
        } else {
            cv::Vec3d raw_counts;
            event_ns = clock_ns(CLOCK_MONOTONIC_RAW);
            have_samples = read_raw_rates(raw_counts);
            if (have_samples) {
                fifo_samples.push_back(raw_counts);
            }

            const int64_t elapsed_ns = clock_ns(CLOCK_MONOTONIC_RAW) - event_ns;
            const int64_t target_period_ns = static_cast<int64_t>(1000000000.0 / std::max(1, config_.target_hz));
            const int64_t sleep_ns = target_period_ns - elapsed_ns;
            if (sleep_ns > 0) {
                const auto sleep_duration = std::chrono::nanoseconds(sleep_ns);
                std::this_thread::sleep_for(sleep_duration);
            }
        }

        if (!have_samples || fifo_samples.empty()) {
            continue;
        }

        const double end_time_ms = static_cast<double>(event_ns - monotonic_raw_origin_ns()) / 1e6;
        // FIFO returns oldest -> newest, so timestamps must increase in the same order.
        const double start_time_ms =
            end_time_ms - (static_cast<double>(fifo_samples.size() - 1U) * period_ms);
        for (size_t i = 0; i < fifo_samples.size(); ++i) {
            const double sample_time_ms = start_time_ms + (static_cast<double>(i) * period_ms);
            ImuSample sample = make_sample(fifo_samples[i], sample_time_ms);
            buffer_.push(sample);
            {
                std::lock_guard<std::mutex> lock(sample_mutex_);
                latest_sample_ = sample;
            }
        }

        const int64_t now_ns = clock_ns(CLOCK_MONOTONIC_RAW);
        const double dt_sec = static_cast<double>(now_ns - last_time_ns) / 1e9;
        last_time_ns = now_ns;
        if (dt_sec > 0.0 && dt_sec < 1.0) {
            const double hz = static_cast<double>(fifo_samples.size()) / dt_sec;
            const double previous = actual_hz_.load();
            actual_hz_ = previous <= 0.0 ? hz : (previous * 0.9 + hz * 0.1);
        }
    }
}
