#pragma once

#include <cstdint>
#include <string>

namespace cap_gps::hal {

// Owns the two things a Grove Unit needs that a Cap receiver does not:
//   1. HY2.0-4P 5 V rail (grove_5v_out LED)
//   2. I2C/UART mux on CM0 GPIO4 (grove_fun LED, gpiochip fallback)
//
// Everything is restored in disable() so an I2C sensor can use the port again
// after the GPS app exits.
class GrovePort {
public:
    GrovePort();
    ~GrovePort();

    GrovePort(const GrovePort&)            = delete;
    GrovePort& operator=(const GrovePort&) = delete;

    bool enable(std::string& error);
    void disable() noexcept;

    bool isEnabled() const noexcept { return _enabled; }
    const std::string& powerPath() const noexcept { return _power_path; }
    const std::string& muxPath() const noexcept { return _mux_path; }

private:
    bool enablePower(std::string& error);
    bool selectUart(std::string& error);
    bool readLed(const std::string& path, int& value, std::string& error) const;
    bool writeLed(const std::string& path, int value, std::string& error) const;
    bool readGpioLine(int& value, std::string& error) const;
    bool requestGpioOutput(int value, std::string& error);

    std::string _power_path;
    std::string _mux_path;
    std::string _chip_path;
    unsigned int _mux_line   = 4;
    int _uart_value          = 0;  // GPIO4 low selects UART on CardputerZero
    bool _managed_power      = true;
    bool _managed_mux        = true;

    bool _enabled            = false;
    int _previous_power      = 0;
    bool _restore_power      = false;
    int _previous_mux        = 1;  // high selects I2C
    bool _restore_mux        = false;
    int _chip_fd             = -1;
    int _line_fd             = -1;
    bool _mux_via_gpiochip   = false;
};

}  // namespace cap_gps::hal
