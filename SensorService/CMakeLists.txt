add_executable(CameraTelemetrySensor main.cpp)

target_link_libraries(CameraTelemetrySensor
    PRIVATE
        SharedProtocol
        Qt6::Core
        Qt6::Network
        Qt6::SerialPort
        ${OpenCV_LIBS}
)

target_include_directories(CameraTelemetrySensor
    PRIVATE
        ${OpenCV_INCLUDE_DIRS}
)
