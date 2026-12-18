# CameraTelemetrySensor

Standalone Laptop 2 C++/Qt/OpenCV sensor application for CameraTelemetry.

## Protocol

The shared headers in `Shared/include/protocol/` preserve the Laptop 1 CTVD camera packet, GPS JSON, NMEA GGA, and motor packet formats:

- Camera UDP packets use the 20-byte `CTVD` header, big-endian fields, and JPEG payload chunks of at most 1180 bytes.
- GPS UDP JSON uses `gps_telemetry`, version `1`, and `gps_sensor` or `gps_simulated` as `data_source`.
- Motor packets are 12-byte packets with CRC-16/CCITT-FALSE, command type `1`, ACK type `2`, and the existing IDs/directions/RPM ranges.

The motor receiver accepts the CameraTelemetryUDP UI text commands `L,500`, `R,500`, and `0,0` and forwards them to the configured motor UART. The current config enables UART forwarding; the software motor simulator has been removed. Received motor UART bytes print in the sender terminal.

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

The current `config/sensor.json` receiver IP is `127.0.0.1` for same-computer testing. For two laptops, replace it with Laptop 1’s LAN IPv4 address. The current GPS UART path is `/dev/ttyUSB0` at 9600 baud, and the motor UART path is `/dev/motor_controller` at 115200 baud. Both use 8N1 with no flow control and retry connection every two seconds. Update either path if your adapter appears under another `/dev/ttyUSB*`, `/dev/ttyACM*`, or stable `/dev/serial/by-id/` name. GPS simulation is disabled; pass `--gps-simulated true` to test without a GPS module. Motor UART forwarding is enabled in this config.

## UART code layout

- `SensorService/uart/uart_reader.hpp` and `.cpp` handle serial port settings, reconnect attempts, byte reception, and writes.
- `SensorService/gps/gps_reader.hpp` and `.cpp` use `UartReader` to print NMEA lines, validate GGA fixes, and expose fresh GPS data.
- `SensorService/main.cpp` connects the GPS reader and motor UART to the UDP service.

Real GPS data stops being transmitted after 5 seconds without a valid checksum-verified GGA fix. UART bytes and NMEA lines are printed to the sender terminal. UART open and runtime errors are reported to stderr. The service can run its UART and GPS functions when no camera is available.

When the motor UART is unavailable, text commands are ignored and reported in the terminal. The service does not receive a motor-controller acknowledgement, so its log confirms bytes were written to the UART, not that the controller acted on them.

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

UART settings follow `Martin_Rover` and should be checked against the connected adapters and controllers. The current config enables motor UART forwarding. No live camera, GPS, motor, network, or two-laptop hardware flow is claimed as tested.
