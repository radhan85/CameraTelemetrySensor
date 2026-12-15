add_executable(ProtocolTest SharedTests/ProtocolTest.cpp)
target_link_libraries(ProtocolTest PRIVATE SharedProtocol)
add_test(NAME ProtocolTest COMMAND ProtocolTest)

add_executable(ConfigTest SharedTests/ConfigTest.cpp)
target_link_libraries(ConfigTest PRIVATE Qt6::Core)
target_compile_definitions(ConfigTest PRIVATE
    SENSOR_CONFIG_PATH="${CMAKE_SOURCE_DIR}/config/sensor.json"
)
add_test(NAME ConfigTest COMMAND ConfigTest)
