/**
 * @file dc_motor_drive.cpp
 * @brief モータ駆動部の実装
 *
 * Based on gn10-motor app.cpp (c) 2026 ararobo / Gento Aiba, SPDX-License-Identifier: Apache-2.0
 * Modified: CAN・DIPスイッチ・LED を取り除き、ThreadX のスレッドから使える形にした。
 */
#include "dc_motor_drive.hpp"

#include <cstdint>

#include "a3921_gate_driver.hpp"
#include "incremental_encoder.hpp"
#include "motor_controller.hpp"
#include "tim.h"

namespace {

/// エンコーダ1回転あたりのカウント数 (元の app.cpp と同じ値)
constexpr uint16_t ENCODER_MAX_COUNT = 4000U;

/// PWMタイマー(htim2)のオートリロード値 (元の app.cpp と同じ値)
constexpr uint16_t PWM_MAX_DUTY = 3199U;

/// 制御周期 [s] (htim6: 64MHz / 64 / 1000 = 1kHz)
constexpr float CONTROL_DT_S = 0.001f;

// コンストラクタは値を保存するだけで、ハードウェアには触れない
A3921GateDriver gate_driver_(PWM_MAX_DUTY);
IncrementalEncoder encoder_(ENCODER_MAX_COUNT);
gn10_motor::MotorController motor_(gate_driver_, encoder_);

} // namespace

extern "C" void dc_motor_drive_setup(void) {
  gate_driver_.hardware_init();
  encoder_.hardware_init();

  // 制御タイマー (htim6) 割り込み開始
  HAL_TIM_Base_Start_IT(&htim6);
}

extern "C" void dc_motor_drive_on_timer(TIM_HandleTypeDef *htim) {
  if (htim->Instance != TIM6) {
    return;
  }

  // リミットスイッチは、まずは未使用 (0)。
  // 使うときは元の app.cpp のように HAL_GPIO_ReadPin(LIM1_GPIO_Port, LIM1_Pin) を読む。
  motor_.update(CONTROL_DT_S, 0);
}

gn10_motor::MotorController &dc_motor_drive_motor() {
  return motor_;
}