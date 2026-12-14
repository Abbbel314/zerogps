# Cap-LoRa-1262-GPS (ZeroGps fork)

GNSS status viewer for M5Stack CardputerZero and the ATGM336H receiver built
into the Cap LoRa-1262 accessory, with auto-detection for a **Grove Unit GPS
v1.1** receiver.

Fork: https://github.com/Abbbel314/zerogps — pushes build an arm64 deb in CI;
`tagged v*` releases publish the package as a downloadable asset.
Ready-made package: https://github.com/Abbbel314/zerogps/releases/download/v1.1.1/gps_1.1.1_arm64.deb

## Features

- Show latitude, longitude, altitude, speed, course, UTC time, and fix state
- Show satellite count and HDOP/PDOP/VDOP diagnostics
- Parse common NMEA 0183 RMC, GGA, GLL, GSA, GSV, VTG, and ZDA sentences
- Report UART, receiver, sentence, and checksum status
- Use an SDL mock receiver for desktop development without GPS hardware

## Dependencies

Run the bootstrap script once after cloning this repository:

```bash
./bootstrap.sh
```

It fetches `lvgl`, `spdlog`, `smooth_ui_toolkit`, and `minmea` under
`dependencies/`. SDL builds require SDL2 development files.

## Build

For SDL desktop testing:

```bash
cmake -S . -B build/sdl -DCAP_GPS_USE_SDL=ON
cmake --build build/sdl -j8
```

For a native CardputerZero build:

```bash
cmake -S . -B build/cp0 -DCAP_GPS_USE_SDL=OFF
cmake --build build/cp0 -j8
```

The desktop and device binaries are written to `dist/sdl/` and `dist/device/`
respectively.

Run the tests with:

```bash
cmake -S . -B build/tests -DCAP_GPS_USE_SDL=ON -DBUILD_TESTING=ON
cmake --build build/tests -j8
ctest --test-dir build/tests --output-on-failure
```

## Usage

Run the SDL build with:

```bash
CAP_GPS_SDL_ZOOM=2 ./dist/sdl/M5CardputerZero-Cap-LoRa-1262-GPS
```

Key controls:

- `Z`/`C` or Left/Right: switch between Position and Details
- `F`/`X` or Up/Down: scroll Details
- `Fn+H` (desktop: `H`): show or close Help; Esc also closes Help
- Enter: retry receiver initialization after an error
- Esc: close a dialog or exit

The desktop mock starts without a fix and then supplies a sample fix.
Set `CAP_GPS_MOCK_INIT_FAIL_COUNT=N` to fail its first `N` initialization
attempts when testing the error dialog and retry flow.

## Hardware

### Receiver sources (auto-detect)

The device build reads NMEA 0183 through `/dev/ttyS0` at 8N1. It starts with
the Cap LoRa-1262 receiver (115200, `ext_5v_out` power) exactly as the stock
app does. If no bytes arrive for 6 seconds, it switches the Grove port to
UART mode and powers the Grove rail, then reads a Grove Unit GPS:

| Receiver | Port setup | Baud |
|---|---|---|
| Cap LoRa-1262 (ATGM336H) | Cap power via `ext_5v_out` | 115200 |
| **Unit GPS v1.1 (U032-V11, AT6668)** | Grove 5 V on, GPIO4 low (UART) | **115200** |
| Unit GPS v1.0 (U032, AT6558) | same Grove setup | 9600 (fallback after 4 s of silence) |

The Details screen shows the active source in the `UART` row. When Grove is
selected it shows `UnitGPS1.1 ttyS0@115200`; the Cap branch shows `Cap/UART`
because a Cap CC1101 has no GNSS and the same UART may actually be a Grove
Unit. Both Grove settings are restored when the app exits, so an I2C sensor can
use the same port afterwards.

The package installs `/etc/zerogps.conf` as a conffile. This is the supported
way to pin the source (for example **Cap CC1101 + Grove Unit GPS**):

```ini
source=grove
```

Edit it with `sudoedit /etc/zerogps.conf`, then reopen the app. `auto` keeps
the Cap-first behaviour; `grove` explicitly powers Grove 5 V and switches GPIO4
to UART on every start, so it does not depend on the port's previous state.

Environment variables override the config file (one-off testing):

| Variable | Default | Meaning |
|---|---|---|
| `CAP_GPS_CONFIG` | `/etc/zerogps.conf` | Config file path |
| `CAP_GPS_SOURCE` | `auto` | `cap`, `grove`, or `auto` |
| `CAP_GPS_UART_DEVICE` | `/dev/ttyS0` | UART device node |
| `CAP_GPS_GROVE_SWITCH_MS` | `6000` | Silence before switching from Cap to Grove |
| `CAP_GPS_GROVE_BAUD_PROBE_MS` | `4000` | Silence before trying 9600 on Grove |
| `CAP_GPS_GROVE_POWER_PATH` | `/sys/class/leds/grove_5v_out/brightness` | Grove 5 V LED |
| `CAP_GPS_GROVE_MUX_PATH` | `/sys/class/leds/grove_fun/brightness` | Grove I2C/UART mux LED |
| `CAP_GPS_GROVE_MUX_UART_VALUE` | `0` | LED brightness that selects UART (GPIO4 low) |
| `CAP_GPS_GROVE_GPIO_CHIP` | `/dev/gpiochip0` | Fallback chip if the mux LED is absent |
| `CAP_GPS_GROVE_MUX_LINE` | `4` | Fallback GPIO line |
| `CAP_GPS_MANAGE_GROVE_POWER` / `CAP_GPS_MANAGE_GROVE_MUX` | `true` | Set to `0` to leave hardware untouched |

If your image exposes the mux with inverted LED polarity, set
`CAP_GPS_GROVE_MUX_UART_VALUE=1`.

The Debian package launches the hardware app as root through a non-interactive,
command-specific sudo rule for members of the `gpio` group. The rule permits
only the installed binary with no command arguments. This is needed for
`ext_5v_out` and `grove_5v_out`; UART access alone normally works for members
of `dialout`.

A cold fix can take about 30 seconds and usually requires a clear view of the
sky. Hardware initialization errors are shown in the app.

## Package

Build the CardputerZero `arm64` Debian package on an x86 Linux or WSL2 host with
the Docker wrapper:

```bash
./packaging/docker/package_deb.sh
```

To package natively on a CardputerZero instead, run:

```bash
./packaging/deb/package_deb.sh
```

The generated package is written to `dist/`:

```text
dist/m5cardputerzero-cap-lora-1262-gps_1.1.1-m5stack1_arm64.deb
```

### Upgrading the stock GPS app

The package name is **identical** to the stock app
(`m5cardputerzero-cap-lora-1262-gps`), and this fork reports a higher version
(`1.1.1-m5stack1`). So a normal install replaces the stock binary in place:

```bash
sudo dpkg -i gps_1.1.1_arm64.deb
```

The release asset is renamed to `gps_1.1.1_arm64.deb`; the Debian **package**
name inside it stays `m5cardputerzero-cap-lora-1262-gps` so dpkg still upgrades
the stock app. Check what is installed first with
`dpkg -s m5cardputerzero-cap-lora-1262-gps | grep -E 'Package|Version'`.
No Store action is needed; the Store will not upgrade it for you.
Push a `v*` tag to run `.github/workflows/build-deb.yml`, which builds the same
package in CI and publishes it as a release asset.

See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for dependency licenses.
