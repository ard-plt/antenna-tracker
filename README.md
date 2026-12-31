# Antenna tracker

A low-cost pan/tilt antenna tracker for a fixed-wing UAV. An ESP32 reads the aircraft's position from its MAVLink
telemetry and turns the antenna on the ground so that it keeps pointing at the aircraft.

**Status:** the motors run on the bench. Homing with hall sensors and flight tests are still open.

| Front | Back |
|---|---|
| ![Assembled tracker, front](docs/images/mechanics/assembled-front.png) | ![Assembled tracker, back](docs/images/mechanics/assembled-back.png) |

<sub>Rendered from the print files. Motors are plain shapes; cables, screws and the antenna are not shown.
See also the [exploded view](docs/images/mechanics/exploded.png) and the
[12 printed parts](docs/images/mechanics/parts-overview.png).</sub>

## Features

- Follows the aircraft from MAVLink telemetry; it only listens and never sends anything to the aircraft
- Predicts the path during short signal losses, also in turns
- Pan ±270° with cable-wrap protection, tilt 0–90°
- Switches the motors off on low battery, driver fault or a slipped axis
- Can be tested completely on a PC, without any hardware

## Hardware

ESP32 DevKit V1, two NEMA 17 steppers with DRV8825 drivers, 5:1 gears on both axes, 3D-printed PETG parts, 3S Li-ion
pack. Parts list, pins and wiring: [docs/HARDWARE.md](docs/HARDWARE.md).

## Quick start

Needs [PlatformIO](https://platformio.org/); the Python tools also need `pymavlink`, and `pyserial` for the USB port.

```bash
pio test -e native                  # unit tests on the PC
pio run -e esp32dev -t upload       # build and flash the ESP32
python3 tools/tracker_console.py --serial /dev/ttyUSB0
```

In the console, `zero` takes the current position as north and level (or `home` with hall sensors), then `track`
starts following. **Before the first start with motors, work through [docs/BRINGUP.md](docs/BRINGUP.md).**

## Documentation

| | |
|---|---|
| [HARDWARE.md](docs/HARDWARE.md) | Parts, pins, wiring, power |
| [BRINGUP.md](docs/BRINGUP.md) | First start-up, step by step |
| [USAGE.md](docs/USAGE.md) | Console commands, settings, simulator, field tests |
| [DESIGN.md](docs/DESIGN.md) | Code layout and design notes |
| [ROADMAP.md](docs/ROADMAP.md) | What is done and what is open |

## License

[MIT](LICENSE) for the code and documentation. The mechanical design and its pictures are not included.
