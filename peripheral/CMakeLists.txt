cmake_minimum_required(VERSION 3.22)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(peripheral STATIC
    src/a3921_gate_driver.cpp
)

target_include_directories(peripheral PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(peripheral PUBLIC
    stm32cubemx
)