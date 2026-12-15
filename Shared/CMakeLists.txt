add_library(SharedProtocol INTERFACE)

target_include_directories(SharedProtocol
    INTERFACE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_features(SharedProtocol INTERFACE cxx_std_17)
