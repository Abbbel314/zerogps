#include "gps/gps_backend.hpp"

#include "hal/ext5v_power.hpp"
#include "hal/grove_port.hpp"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cctype>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <sstream>
#include <string>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <thread>
#include <unistd.h>

namespace cap_gps::gps {
namespace {

constexpr const char* kDefaultDevice = "/dev/ttyS0";
constexpr const char* kDefaultConfig = "/etc/zerogps.conf";
constexpr int kCapBaud               = 115200;
constexpr int kUnitV11Baud           = 115200;
constexpr int kUnitV10Baud           = 9600;

std::string envOrDefault(const char* name, const char* fallback)
{
    const char* value = std::getenv(name);
    return value && value[0] != '\0' ? value : fallback;
}

std::string lowercase(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value;
}

std::string trim(std::string value)
{
    const auto notSpace = [](unsigned char c) { return std::isspace(c) == 0; };
    value.erase(value.begin(), std::find_if(value.begin(), value.end(), notSpace));
    value.erase(std::find_if(value.rbegin(), value.rend(), notSpace).base(), value.end());
    return value;
}

std::string readConfigValue(const std::string& path, const std::string& key)
{
    std::ifstream input(path);
    if (!input) {
        return {};
    }
    std::string line;
    while (std::getline(input, line)) {
        line = trim(line);
        if (line.empty() || line[0] == '#' || line[0] == ';') {
            continue;
        }
        const auto separator = line.find('=');
        if (separator == std::string::npos) {
            continue;
        }
        if (trim(line.substr(0, separator)) == key) {
            return trim(line.substr(separator + 1));
        }
    }
    return {};
}

// Environment wins over /etc/zerogps.conf so a one-off override still works.
std::string setting(const std::string& config_path, const char* env_name, const char* config_key,
                    const char* fallback)
{
    const char* env = std::getenv(env_name);
    if (env && env[0] != '\0') {
        return env;
    }
    const std::string value = readConfigValue(config_path, config_key);
    return value.empty() ? fallback : value;
}

unsigned int settingUnsigned(const std::string& config_path, const char* env_name, const char* config_key,
                             unsigned int fallback)
{
    const std::string text = setting(config_path, env_name, config_key, "");
    if (text.empty()) {
        return fallback;
    }
    char* end                  = nullptr;
    const unsigned long parsed = std::strtoul(text.c_str(), &end, 10);
    return end != text.c_str() && parsed > 0 && parsed <= 60000 ? static_cast<unsigned int>(parsed) : fallback;
}

std::string readTextFile(const char* path)
{
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        return {};
    }
    std::ostringstream output;
    output << input.rdbuf();
    return output.str();
}

std::string basenameOf(const std::string& path)
{
    const auto separator = path.find_last_of('/');
    return separator == std::string::npos ? path : path.substr(separator + 1);
}

bool occupiedByConsole(const std::string& device)
{
    const std::string name    = basenameOf(device);
    const std::string cmdline = readTextFile("/proc/cmdline");
    if (cmdline.find("console=" + name) != std::string::npos || cmdline.find("console=serial0") != std::string::npos) {
        return true;
    }

    std::istringstream consoles(readTextFile("/proc/consoles"));
    std::string line;
    while (std::getline(consoles, line)) {
        if (line.find(name) != std::string::npos) {
            return true;
        }
    }
    return false;
}

speed_t speedForBaud(int baud)
{
    return baud == 9600 ? B9600 : B115200;
}

}  // namespace

class LinuxSerialBackend final : public GpsBackend {
public:
    ~LinuxSerialBackend() override
    {
        close();
    }

    bool open(ReceiverInfo& info, std::string& error) override
    {
        close();
        error.clear();
        _config_path     = envOrDefault("CAP_GPS_CONFIG", kDefaultConfig);
        _device          = setting(_config_path, "CAP_GPS_UART_DEVICE", "uart_device", kDefaultDevice);
        _source_mode     = lowercase(setting(_config_path, "CAP_GPS_SOURCE", "source", "auto"));
        _switch_after_ms = settingUnsigned(_config_path, "CAP_GPS_GROVE_SWITCH_MS", "grove_switch_ms", 6000);
        _baud_probe_ms   = settingUnsigned(_config_path, "CAP_GPS_GROVE_BAUD_PROBE_MS", "grove_baud_probe_ms", 4000);
        _switch_failed   = false;
        _baud_try        = 0;
        spdlog::info("GPS config: {} (source={}, device={}, switch={}ms, probe={}ms)", _config_path, _source_mode,
                     _device, _switch_after_ms, _baud_probe_ms);

        if (occupiedByConsole(_device)) {
            error = _device + " is assigned to the serial console; disable serial login before using GPS";
            return false;
        }

        if (_source_mode == "grove") {
            if (!switchToGrove(error)) {
                return false;
            }
        } else {
            _source = Source::Cap;
            if (!_power.enable(error)) {
                error = "Cap power enable failed: " + error;
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(150));
            if (!openPort(error)) {
                return false;
            }
            if (!configureBaud(kCapBaud, error)) {
                return false;
            }
            spdlog::info("GPS backend: ready on Cap receiver {} @ {} (EXT5V={}, SPI unused)", _device, kCapBaud,
                         _power.path());
        }

        _last_data_at = std::chrono::steady_clock::now();
        fillInfo(info);
        return true;
    }

    ReadResult readAvailable(uint8_t* data, std::size_t capacity) override
    {
        if (_fd < 0) {
            return {0, "GPS UART is not open"};
        }
        if (!data || capacity == 0) {
            return {};
        }

        const ssize_t count = ::read(_fd, data, capacity);
        if (count > 0) {
            _last_data_at = std::chrono::steady_clock::now();
            return {static_cast<std::size_t>(count), {}};
        }
        if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
            return {0, "read " + _device + ": " + std::strerror(errno)};
        }

        probeOtherReceiver();
        return {};
    }

    void close() noexcept override
    {
        closePort();
        _power.disable();
        _grove.disable();
    }

    bool isOpen() const noexcept override
    {
        return _fd >= 0;
    }

private:
    enum class Source { Cap, Grove };

    bool openPort(std::string& error)
    {
        spdlog::info("GPS backend: opening {} 8N1 (read-only, nonblocking)", _device);
        _fd = ::open(_device.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (_fd < 0) {
            error = "open " + _device + ": " + std::strerror(errno);
            closePort();
            return false;
        }
        if (::flock(_fd, LOCK_EX | LOCK_NB) < 0) {
            error = "lock " + _device + ": " + std::strerror(errno);
            closePort();
            return false;
        }
        _locked = true;
        if (::ioctl(_fd, TIOCEXCL) < 0) {
            error = "request exclusive access to " + _device + ": " + std::strerror(errno);
            closePort();
            return false;
        }
        if (::tcgetattr(_fd, &_previous_termios) < 0) {
            error = "tcgetattr " + _device + ": " + std::strerror(errno);
            closePort();
            return false;
        }
        _have_previous_termios = true;
        return true;
    }

    bool configureBaud(int baud, std::string& error)
    {
        termios configuration = _previous_termios;
        ::cfmakeraw(&configuration);
        configuration.c_cflag |= CLOCAL | CREAD;
        configuration.c_cflag &= static_cast<tcflag_t>(~(PARENB | CSTOPB | CSIZE));
        configuration.c_cflag |= CS8;
#ifdef CRTSCTS
        configuration.c_cflag &= static_cast<tcflag_t>(~CRTSCTS);
#endif
        configuration.c_cc[VMIN]  = 0;
        configuration.c_cc[VTIME] = 0;
        const speed_t speed       = speedForBaud(baud);
        if (::cfsetispeed(&configuration, speed) < 0 || ::cfsetospeed(&configuration, speed) < 0 ||
            ::tcsetattr(_fd, TCSANOW, &configuration) < 0) {
            error = "configure " + _device + " for " + std::to_string(baud) + " 8N1: " + std::strerror(errno);
            closePort();
            return false;
        }
        (void)::tcflush(_fd, TCIFLUSH);
        _current_baud = baud;
        return true;
    }

    void closePort() noexcept
    {
        if (_fd >= 0) {
            if (_have_previous_termios) {
                (void)::tcsetattr(_fd, TCSANOW, &_previous_termios);
            }
            if (_locked) {
                (void)::flock(_fd, LOCK_UN);
            }
            (void)::close(_fd);
        }
        _fd                    = -1;
        _locked                = false;
        _have_previous_termios = false;
    }

    bool switchToGrove(std::string& error)
    {
        closePort();
        _power.disable();
        error.clear();
        if (!_grove.enable(error)) {
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        if (!openPort(error)) {
            return false;
        }
        if (!configureBaud(kUnitV11Baud, error)) {
            return false;
        }
        _source       = Source::Grove;
        _baud_try     = 0;
        _last_data_at = std::chrono::steady_clock::now();
        spdlog::info("GPS backend: Unit GPS v1.1 candidate on Grove {} @ {} (GPIO4=UART, Grove 5V on)", _device,
                     kUnitV11Baud);
        return true;
    }

    void probeOtherReceiver()
    {
        const auto now      = std::chrono::steady_clock::now();
        const auto silent_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(now - _last_data_at).count();

        if (_source_mode == "auto" && _source == Source::Cap && !_switch_failed &&
            silent_ms >= static_cast<long long>(_switch_after_ms)) {
            std::string error;
            if (switchToGrove(error)) {
                spdlog::info("GPS backend: no Cap NMEA for {} ms, switched to Grove Unit GPS", silent_ms);
            } else {
                _switch_failed = true;
                spdlog::warn("GPS backend: Grove switch failed: {}", error);
            }
            return;
        }

        // Unit GPS v1.0 (AT6558) speaks 9600; v1.1 (AT6668) speaks 115200.
        if (_source == Source::Grove && _baud_try == 0 &&
            silent_ms >= static_cast<long long>(_baud_probe_ms)) {
            std::string error;
            if (configureBaud(kUnitV10Baud, error)) {
                _baud_try     = 1;
                _last_data_at = std::chrono::steady_clock::now();
                spdlog::info("GPS backend: no NMEA at 115200, retrying Unit GPS v1.0 at 9600");
            } else {
                spdlog::warn("GPS backend: 9600 fallback failed: {}", error);
            }
        }
    }

    void fillInfo(ReceiverInfo& info) const
    {
        info.backend = "Linux UART";
        info.device  = _device;
        info.baud    = _current_baud;
        info.mock    = false;
        // With a Cap CC1101 there is no Cap GNSS; the same UART may actually be a
        // Grove Unit. Do not claim "CapLoRa" unless the user forces that source.
        info.module = _source == Source::Cap ? "Cap/UART" : (_baud_try == 0 ? "UnitGPS1.1" : "UnitGPS1.0");
    }

    hal::Ext5vPower _power;
    hal::GrovePort _grove;
    std::string _config_path{kDefaultConfig};
    std::string _device{kDefaultDevice};
    std::string _source_mode{"auto"};
    Source _source{Source::Cap};
    int _fd                       = -1;
    int _current_baud             = 0;
    unsigned int _switch_after_ms = 6000;
    unsigned int _baud_probe_ms   = 4000;
    unsigned int _baud_try        = 0;
    bool _switch_failed           = false;
    std::chrono::steady_clock::time_point _last_data_at{};
    termios _previous_termios{};
    bool _have_previous_termios = false;
    bool _locked                = false;
};

std::unique_ptr<GpsBackend> makeLinuxSerialBackend()
{
    return std::make_unique<LinuxSerialBackend>();
}

}  // namespace cap_gps::gps
