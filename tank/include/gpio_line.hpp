#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

struct gpiod_chip;
struct gpiod_line;
struct gpiod_line_request;
struct gpiod_edge_event_buffer;

class GpioEdgeLine {
public:
    GpioEdgeLine() = default;
    ~GpioEdgeLine();

    GpioEdgeLine(const GpioEdgeLine&) = delete;
    GpioEdgeLine& operator=(const GpioEdgeLine&) = delete;

    bool open_rising_edge(const std::string& chip_path,
                          unsigned int offset,
                          const std::string& consumer,
                          std::string* error = nullptr);
    bool wait_for_rising_edge(int timeout_ms,
                              int64_t* event_time_ns,
                              std::string* error = nullptr);
    void close();

    bool is_open() const;

private:
    std::string chip_path_;
    unsigned int offset_ = 0;
    gpiod_chip* chip_ = nullptr;
#ifdef USE_LIBGPIOD_V2
    gpiod_line_request* request_ = nullptr;
    gpiod_edge_event_buffer* event_buffer_ = nullptr;
#else
    gpiod_line* line_ = nullptr;
#endif
};

// 여러 출력 line을 한 번에 요청하고 값을 쓴다. 처음 값은 모두 LOW다.
class GpioOutputLines {
public:
    GpioOutputLines() = default;
    ~GpioOutputLines();

    GpioOutputLines(const GpioOutputLines&) = delete;
    GpioOutputLines& operator=(const GpioOutputLines&) = delete;

    bool open(const std::string& chip_path,
              const std::vector<unsigned int>& offsets,
              const std::string& consumer,
              std::string* error = nullptr);
    // index는 open에 넘긴 offsets의 순서다.
    bool set(std::size_t index, bool high);
    void close();

    bool is_open() const;

private:
    std::vector<unsigned int> offsets_;
    gpiod_chip* chip_ = nullptr;
#ifdef USE_LIBGPIOD_V2
    gpiod_line_request* request_ = nullptr;
#else
    std::vector<gpiod_line*> lines_;
#endif
};
