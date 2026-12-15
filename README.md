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

The initial receiver IP is `192.168.0.108`. The GPS mode defaults to simulated and the motor mode defaults to disabled.

Real GPS data stops being transmitted after 5 seconds without a valid checksum-verified GGA fix. UART open and runtime errors are reported to stderr. A missing camera prevents the service from starting.

Motor commands are always accepted only for validation and acknowledgement; `motor_commands_enabled` never activates physical motor hardware.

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
