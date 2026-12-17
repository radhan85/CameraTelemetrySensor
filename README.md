# CameraTelemetrySensor

Standalone Laptop 2 C++/Qt/OpenCV sensor application for CameraTelemetry.

## Protocol

The shared headers in `Shared/include/protocol/` preserve the Laptop 1 CTVD camera packet, GPS JSON, NMEA GGA, and motor packet formats:

- Camera UDP packets use the 20-byte `CTVD` header, big-endian fields, and JPEG payload chunks of at most 1180 bytes.
- GPS UDP JSON uses `gps_telemetry`, version `1`, and `gps_sensor` or `gps_simulated` as `data_source`.
- Motor packets are 12-byte packets with CRC-16/CCITT-FALSE, command type `1`, ACK type `2`, and the existing IDs/directions/RPM ranges.

The motor receiver validates packets and sends ACK packets, but never activates physical motors. Physical motor control remains disabled until the controller interface and failsafe specification are verified.

## Build

Dependencies: CMake 3.20+, Qt 6 Core/Network/SerialPort, and OpenCV 4.

```sh
cd ~/Documents/CameraTelemetrySensor
cmake -S . -B build
cmake --build build -j
ctest --test-dir build --output-on-failure
```

## Configuration

Edit `config/sensor.json` or pass command-line overrides:

```sh
./build/SensorService/CameraTelemetrySensor --config config/sensor.json
```

The current `config/sensor.json` receiver IP is `127.0.0.1` for same-computer localhost simulation. For two laptops, replace it with Laptop 1’s LAN IPv4 address. GPS mode defaults to simulated. `motor_simulation_enabled` is an explicit software-only command simulator setting; `motor_commands_enabled` remains false and is not used to activate physical output.

Real GPS data stops being transmitted after 5 seconds without a valid checksum-verified GGA fix. UART open and runtime errors are reported to stderr. A missing camera prevents the service from starting.

With `motor_simulation_enabled: true`, valid Left, Right, and Stop packets are logged as `SIMULATED LEFT`, `SIMULATED RIGHT`, and `SIMULATED STOP`. The simulator returns ACK status 1 (accepted by simulator) with the original command ID. Duplicate IDs are not simulated twice and receive the same accepted ACK again. CRC or field failures are rejected. With simulation disabled, valid packets receive rejected status 0. This is software-only: no UART, GPIO, driver, or physical motor output exists in this code path, and physical motor output remains permanently disabled.

Real GPS:

```sh
./build/SensorService/CameraTelemetrySensor \
  --config config/sensor.json \
  --gps-simulated false \
  --gps-device /dev/ttyUSB0 \
  --gps-baud 9600
```

Override the receiver and camera settings:

```sh
./build/SensorService/CameraTelemetrySensor \
  --receiver 192.168.0.108 \
  --camera 0 --width 640 --height 480 --fps 30
```

## Hardware status

No real camera, GPS module, motor controller, network host, firewall, or two-laptop connection is assumed or claimed as tested. USB camera device names and GPS serial ports vary. The configured GPS baud and motor command enable mode must be verified against actual hardware specifications.
