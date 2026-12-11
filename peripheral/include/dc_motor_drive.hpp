/**
 * @file dc_motor_drive.h
 * @brief モータ駆動部 (ゲートドライバ + エンコーダ + MotorController) の入り口
 *
 * Based on gn10-motor (c) 2026 ararobo / Gento Aiba, SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief ハードウェア初期化と制御タイマー(TIM6)割り込みの開始
 * @note ThreadX のスレッドの中から1回だけ呼ぶこと (tx_application_define からは呼ばない)
 */
void dc_motor_drive_setup(void);

/**
 * @brief 制御タイマー割り込みの受け口
 * @note HAL_TIM_PeriodElapsedCallback の中から呼ぶ
 */
void dc_motor_drive_on_timer(TIM_HandleTypeDef *htim);

#ifdef __cplusplus
} // extern "C"

#include "motor_controller.hpp"

/// スレッドから set_params() / set_target() を呼ぶための参照
gn10_motor::MotorController &dc_motor_drive_motor();
#endif
