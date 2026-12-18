add_executable(CameraTelemetrySensor
    main.cpp
    uart/uart_reader.cpp
    uart/uart_reader.hpp
    gps/gps_reader.cpp
    gps/gps_reader.hpp
)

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
