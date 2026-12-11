/**
 * @file motor_controller.cpp
 * @brief DCモーター制御クラスの実装 (CAN非依存版)
 *
 * Based on gn10-motor (c) 2026 ararobo / Gento Aiba, SPDX-License-Identifier: Apache-2.0
 * Modified: gn10_can への依存を取り除いた。
 */
#include "motor_controller.hpp"

#include <algorithm>
#include <cfloat>

namespace gn10_motor {

// accel_ratio を AccelerationLimiter の max_acceleration [/s] に変換する係数 (元のコードと同じ)
static constexpr float ACCEL_SCALE = 1000.0f;
// accel_ratio = 0 のとき制限なし
static constexpr float ACCEL_NO_LIMIT = FLT_MAX;
// PID積分項の最大値: 出力正規化空間 [-1, 1] の 30%
static constexpr float DEFAULT_INTEGRAL_LIMIT = 0.3f;

MotorController::MotorController(IGateDriver &driver, IEncoder &encoder)
    : driver_(driver), encoder_(encoder), pid_(PIDConfig<float>{}), accel_limiter_(ACCEL_NO_LIMIT) {
}

// ---------------------------------------------------------------------------
// スレッド側
// ---------------------------------------------------------------------------

void MotorController::set_params(const MotorParams &params) {
  // 書き込み中に割り込みが読まないよう、先に dirty を下げてから書く。
  // 割り込み側は dirty が true のときだけコピーするので、途中の値は読まれない。
  params_dirty_.store(false);
  std::atomic_signal_fence(std::memory_order_seq_cst); // コンパイラによる並べ替えを防ぐ
  pending_params_ = params;
  std::atomic_signal_fence(std::memory_order_seq_cst);
  params_dirty_.store(true);
}

void MotorController::set_target(float target) {
  target_.store(target);
  target_fresh_.store(true);
}

// ---------------------------------------------------------------------------
// 割り込み側
// ---------------------------------------------------------------------------

void MotorController::update(float dt_s, uint8_t limit_switch_state) {
  // --- 新しいパラメータがあれば取り込む ---
  if (params_dirty_.load()) {
    params_ = pending_params_;
    params_dirty_.store(false);
    apply_params();
    reset();
    initialized_.store(true);
  }

  // パラメータを受け取るまでは制御しない
  if (!initialized_.load()) {
    return;
  }

  // --- タイムアウト処理: 目標値が更新されなければ停止 ---
  if (target_fresh_.exchange(false)) {
    no_target_count_ = 0;
  } else {
    ++no_target_count_;
  }
  if (params_.timeout_cycles != 0 && no_target_count_ >= params_.timeout_cycles) {
    stop();
    return;
  }

  // --- エンコーダ読み取り & フィードバック値計算 ---
  const int16_t count        = encoder_.read_and_reset_count();
  const float feedback_value = compute_feedback(count, dt_s);
  feedback_value_.store(feedback_value);

  // --- 制御演算: エンコーダありかつ kp != 0 なら PID、そうでなければオープンループ ---
  const float target = target_.load();
  const bool use_pid = (params_.encoder_type != EncoderType::None) && (params_.kp != 0.0f);
  float duty         = use_pid ? pid_.update(target, feedback_value, dt_s) : target;

  // --- max_duty_ratio による出力制限 ---
  duty = std::clamp(duty, -params_.max_duty_ratio, params_.max_duty_ratio);

  // --- 加速度制限 (台形制御) ---
  duty = accel_limiter_.update(duty, dt_s);

  // --- リミットスイッチによる出力制限 ---
  duty = apply_limit_switch(duty, limit_switch_state);

  // --- モーター出力 ---
  driver_.output(duty);
}

void MotorController::stop() {
  driver_.output(0.0f);
  // encoder_.reset() は呼ばない: 停止しても位置・速度情報は保持する
  pid_.reset(feedback_value_.load());
  accel_limiter_.reset(0.0f);
  no_target_count_ = 0;
}

void MotorController::reset() {
  pid_.reset(feedback_value_.load());
  accel_limiter_.reset(0.0f);
  encoder_.reset();
  no_target_count_ = 0;
}

void MotorController::apply_params() {
  PIDConfig<float> pid_config;
  pid_config.kp             = params_.kp;
  pid_config.ki             = params_.ki;
  pid_config.kd             = params_.kd;
  pid_config.integral_limit = DEFAULT_INTEGRAL_LIMIT;
  pid_config.output_limit   = params_.max_duty_ratio;
  pid_.update_config(pid_config);

  const float max_accel =
      (params_.accel_ratio > 0.0f) ? (params_.accel_ratio * ACCEL_SCALE) : ACCEL_NO_LIMIT;
  accel_limiter_.set_max_acceleration(max_accel);
}

float MotorController::apply_limit_switch(float duty, uint8_t limit_sw_state) const {
  if (params_.stop_on_forward_limit && (limit_sw_state & (1U << params_.forward_limit_id)) &&
      duty > 0.0f) {
    return 0.0f;
  }
  if (params_.stop_on_reverse_limit && (limit_sw_state & (1U << params_.reverse_limit_id)) &&
      duty < 0.0f) {
    return 0.0f;
  }
  return duty;
}

float MotorController::compute_feedback(int16_t count, float dt_s) {
  switch (params_.encoder_type) {
  case EncoderType::IncrementalSpeed:
    return encoder_.count_to_angular_velocity(count, dt_s);
  case EncoderType::IncrementalTotal:
    return encoder_.accumulate_angle_rad(count);
  case EncoderType::None:
  default:
    return 0.0f;
  }
}

} // namespace gn10_motor