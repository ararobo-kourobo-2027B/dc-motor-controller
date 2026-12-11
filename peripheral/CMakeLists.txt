cmake_minimum_required(VERSION 3.22)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(peripheral STATIC
    src/dc_motor_drive.cpp
    src/motor_controller.cpp
    src/a3921_gate_driver.cpp        # 元リポジトリの targets/HTMDv2.2c-g431/app/src からコピー
    src/incremental_encoder.cpp      # 同上
)

target_include_directories(peripheral PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# HAL / ThreadX のヘッダは stm32cubemx から得る (ThreadX / NetXDuo という名前のターゲットは不要)
target_link_libraries(peripheral PUBLIC stm32cubemx)
