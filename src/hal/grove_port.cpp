#include "hal/grove_port.hpp"

#include <spdlog/spdlog.h>

#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <linux/gpio.h>
#include <string>
#include <sys/ioctl.h>
#include <unistd.h>

namespace cap_gps::hal {
namespace {

constexpr const char* kDefaultPowerPath = "/sys/class/leds/grove_5v_out/brightness";
constexpr const char* kDefaultMuxPath   = "/sys/class/leds/grove_fun/brightness";
constexpr const char* kDefaultChipPath  = "/dev/gpiochip0";

std::string envOrDefault(const char* name, const char* fallback)
{
    const char* value = std::getenv(name);
    return value && value[0] != '\0' ? value : fallback;
}

bool envEnabled(const char* name, bool fallback)
{
    const char* value = std::getenv(name);
    if (!value || value[0] == '\0') {
        return fallback;
    }
    return std::strcmp(value, "0") != 0 && std::strcmp(value, "false") != 0 && std::strcmp(value, "off") != 0;
}

int envInt(const char* name, int fallback)
{
    const char* value = std::getenv(name);
    if (!value || value[0] == '\0') {
        return fallback;
    }
    char* end = nullptr;
    const long parsed = std::strtol(value, &end, 10);
    return end != value && parsed >= 0 && parsed <= 255 ? static_cast<int>(parsed) : fallback;
}

}  // namespace

GrovePort::GrovePort()
    : _power_path(envOrDefault("CAP_GPS_GROVE_POWER_PATH", kDefaultPowerPath)),
      _mux_path(envOrDefault("CAP_GPS_GROVE_MUX_PATH", kDefaultMuxPath)),
      _chip_path(envOrDefault("CAP_GPS_GROVE_GPIO_CHIP", kDefaultChipPath)),
      _mux_line(static_cast<unsigned int>(envInt("CAP_GPS_GROVE_MUX_LINE", 4))),
      _uart_value(envInt("CAP_GPS_GROVE_MUX_UART_VALUE", 0)),
      _managed_power(envEnabled("CAP_GPS_MANAGE_GROVE_POWER", true)),
      _managed_mux(envEnabled("CAP_GPS_MANAGE_GROVE_MUX", true))
{
}

GrovePort::~GrovePort()
{
    disable();
}

bool GrovePort::readLed(const std::string& path, int& value, std::string& error) const
{
    errno      = 0;
    std::ifstream input(path);
    if (!input) {
        error = "open " + path + " for reading: " + std::strerror(errno);
        return false;
    }
    input >> value;
    if (!input) {
        error = "read integer from " + path + " failed";
        return false;
    }
    return true;
}

bool GrovePort::writeLed(const std::string& path, int value, std::string& error) const
{
    const int fd = ::open(path.c_str(), O_WRONLY | O_CLOEXEC);
    if (fd < 0) {
        error = "open " + path + " for writing: " + std::strerror(errno);
        return false;
    }
    const std::string text = std::to_string(value) + "\n";
    const ssize_t written  = ::write(fd, text.data(), text.size());
    const int write_errno  = errno;
    const int close_result = ::close(fd);
    if (written != static_cast<ssize_t>(text.size())) {
        error = "write " + path + ": " + std::strerror(write_errno);
        return false;
    }
    if (close_result < 0) {
        error = "close " + path + ": " + std::strerror(errno);
        return false;
    }
    return true;
}

bool GrovePort::enablePower(std::string& error)
{
    if (!_managed_power) {
        spdlog::warn("Grove power: management disabled by CAP_GPS_MANAGE_GROVE_POWER");
        return true;
    }

    if (!readLed(_power_path, _previous_power, error)) {
        error += "; CardputerZero needs the grove_5v_out LED-class interface";
        return false;
    }
    spdlog::info("Grove power: {} reports brightness={}", _power_path, _previous_power);
    if (_previous_power <= 0) {
        if (!writeLed(_power_path, 1, error)) {
            error += "; enable Grove 5V in Settings > ExtPort or check permissions";
            return false;
        }
        _restore_power = true;
        int readback   = 0;
        std::string readback_error;
        if (!readLed(_power_path, readback, readback_error)) {
            spdlog::warn("Grove power: write succeeded but readback failed: {}", readback_error);
        } else if (readback <= 0) {
            spdlog::warn("Grove power: brightness still reports 0; continuing to UART probe");
        } else {
            spdlog::info("Grove power: 5 V enabled (brightness={})", readback);
        }
    } else {
        spdlog::info("Grove power: 5 V was already enabled; preserving system-owned state");
    }
    return true;
}

bool GrovePort::readGpioLine(int& value, std::string& error) const
{
    const int chip_fd = ::open(_chip_path.c_str(), O_RDONLY | O_CLOEXEC);
    if (chip_fd < 0) {
        error = "open " + _chip_path + ": " + std::strerror(errno);
        return false;
    }

    gpiohandle_request request{};
    request.lineoffsets[0] = _mux_line;
    request.lines          = 1;
    request.flags          = GPIOHANDLE_REQUEST_INPUT;
    std::strncpy(request.consumer_label, "cpz-gps-probe", sizeof(request.consumer_label) - 1);

    bool ok = ::ioctl(chip_fd, GPIO_GET_LINEHANDLE_IOCTL, &request) >= 0;
    if (!ok) {
        error = "request GPIO" + std::to_string(_mux_line) + " as input: " + std::strerror(errno);
    }
    int line_fd = ok ? request.fd : -1;

    if (ok) {
        gpiohandle_data data{};
        if (::ioctl(line_fd, GPIOHANDLE_GET_LINE_VALUES_IOCTL, &data) < 0) {
            error = "read GPIO" + std::to_string(_mux_line) + ": " + std::strerror(errno);
            ok = false;
        } else {
            value = data.values[0] != 0 ? 1 : 0;
        }
    }
    if (line_fd >= 0) {
        ::close(line_fd);
    }
    ::close(chip_fd);
    return ok;
}

bool GrovePort::requestGpioOutput(int value, std::string& error)
{
    _chip_fd = ::open(_chip_path.c_str(), O_RDONLY | O_CLOEXEC);
    if (_chip_fd < 0) {
        error = "open " + _chip_path + ": " + std::strerror(errno);
        return false;
    }

    gpiohandle_request request{};
    request.lineoffsets[0] = _mux_line;
    request.lines          = 1;
    request.flags          = GPIOHANDLE_REQUEST_OUTPUT;
    request.default_values[0] = static_cast<std::uint8_t>(value != 0 ? 1 : 0);
    std::strncpy(request.consumer_label, "cpz-gps-grove", sizeof(request.consumer_label) - 1);

    if (::ioctl(_chip_fd, GPIO_GET_LINEHANDLE_IOCTL, &request) < 0) {
        error = "request GPIO" + std::to_string(_mux_line) + " as output: " + std::strerror(errno);
        ::close(_chip_fd);
        _chip_fd = -1;
        return false;
    }
    _line_fd = request.fd;

    gpiohandle_data data{};
    data.values[0] = static_cast<std::uint8_t>(value != 0 ? 1 : 0);
    if (::ioctl(_line_fd, GPIOHANDLE_SET_LINE_VALUES_IOCTL, &data) < 0) {
        error = "set GPIO" + std::to_string(_mux_line) + ": " + std::strerror(errno);
        ::close(_line_fd);
        ::close(_chip_fd);
        _line_fd = -1;
        _chip_fd = -1;
        return false;
    }
    return true;
}

bool GrovePort::selectUart(std::string& error)
{
    if (!_managed_mux) {
        spdlog::warn("Grove mux: management disabled by CAP_GPS_MANAGE_GROVE_MUX");
        return true;
    }

    // Preferred path: the LED-class export of GPIO4. It owns the line, so a
    // chardev request would otherwise fail with EBUSY on stock images.
    int current = 0;
    if (readLed(_mux_path, current, error)) {
        _previous_mux      = current;
        _restore_mux       = true;
        if (!writeLed(_mux_path, _uart_value, error)) {
            error = "set Grove UART mux: " + error;
            return false;
        }
        int readback   = 0;
        std::string readback_error;
        if (readLed(_mux_path, readback, readback_error)) {
            spdlog::info("Grove mux: {} {} -> {} (UART)", _mux_path, current, readback);
        } else {
            spdlog::warn("Grove mux: mux set but readback failed: {}", readback_error);
        }
        return true;
    }

    spdlog::info("Grove mux: {} unavailable ({}), using gpiochip", _mux_path, error);
    error.clear();
    if (!readGpioLine(_previous_mux, error)) {
        error = "read Grove UART mux: " + error;
        return false;
    }
    if (!requestGpioOutput(_uart_value, error)) {
        return false;
    }
    _restore_mux       = true;
    _mux_via_gpiochip  = true;
    spdlog::info("Grove mux: GPIO{} {} -> {} (UART)", _mux_line, _previous_mux, _uart_value);
    return true;
}

bool GrovePort::enable(std::string& error)
{
    error.clear();
    if (_enabled) {
        return true;
    }
    if (!enablePower(error)) {
        error = "Grove 5V enable failed: " + error;
        disable();
        return false;
    }
    if (!selectUart(error)) {
        error = "Grove UART mux failed: " + error;
        disable();
        return false;
    }
    _enabled = true;
    return true;
}

void GrovePort::disable() noexcept
{
    if (_restore_mux) {
        if (_mux_via_gpiochip) {
            if (_line_fd >= 0) {
                gpiohandle_data data{};
                data.values[0] = static_cast<std::uint8_t>(_previous_mux != 0 ? 1 : 0);
                if (::ioctl(_line_fd, GPIOHANDLE_SET_LINE_VALUES_IOCTL, &data) < 0) {
                    spdlog::warn("Grove mux: failed to restore GPIO{}: {}", _mux_line, std::strerror(errno));
                }
                ::close(_line_fd);
            }
            if (_chip_fd >= 0) {
                ::close(_chip_fd);
            }
            _line_fd = -1;
            _chip_fd = -1;
            _mux_via_gpiochip = false;
        } else {
            std::string error;
            if (!writeLed(_mux_path, _previous_mux, error)) {
                spdlog::warn("Grove mux: failed to restore {}: {}", _mux_path, error);
            } else {
                spdlog::info("Grove mux: restored {} (I2C/default)", _mux_path);
            }
        }
        _restore_mux = false;
    }

    if (_restore_power) {
        std::string error;
        if (!writeLed(_power_path, _previous_power, error)) {
            spdlog::warn("Grove power: failed to restore {}: {}", _power_path, error);
        } else {
            spdlog::info("Grove power: restored brightness={}", _previous_power);
        }
        _restore_power = false;
    }
    _enabled = false;
}

}  // namespace cap_gps::hal
