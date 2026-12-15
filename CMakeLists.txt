cmake_minimum_required(VERSION 3.20)

project(CameraTelemetrySensor VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_AUTOMOC ON)

enable_testing()

find_package(Qt6 REQUIRED COMPONENTS Core Network SerialPort)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio)

add_subdirectory(Shared)
add_subdirectory(SensorService)
add_subdirectory(tests)
