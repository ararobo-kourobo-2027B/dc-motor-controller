cmake_minimum_required(VERSION 3.22)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(dc-motor-controller STATIC
    src/dc_motor_controller.cpp
)

target_include_directories(dc-motor-controller PUBLIC
    include
)

target_link_libraries(dc-motor-controller PRIVATE stm32cubemx)
target_link_libraries(dc-motor-controller PRIVATE ThreadX)
target_link_libraries(dc-motor-controller PRIVATE NetXDuo)
target_link_libraries(dc-motor-controller INTERFACE peripheral)