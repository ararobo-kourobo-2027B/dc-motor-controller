/**
 * @file motor_controller.hpp
 * @brief DCモーター制御クラス (CAN非依存版)
 *
 * Based on gn10-motor (c) 2026 ararobo / Gento Aiba, SPDX-License-Identifier: Apache-2.0
 * Modified: gn10_can への依存を取り除き、set_params() / set_target() で
 *           設定と目標値を受け取る形に変更した。
 *
 * スレッド構成:
 *   - set_params() / set_target() : 通常のスレッドから呼ぶ (呼び出し元は1スレッドに限る)
 *   - update()                    : 制御タイマー割り込み (1ms) から呼ぶ
 *   上記の受け渡しは割り込み禁止なしで安全になるよう作ってある。
 */
#pragma once

#include <atomic>
#include <cstdint>

#include "gn10_motor/acceleration_limiter.hpp"
#include "gn10_motor/i_encoder.hpp"
#include "gn10_motor/i_gate_driver.hpp"
#include "gn10_motor/pid.hpp"

namespace gn10_motor {

/// フィードバックに使うエンコーダの種類
enum class EncoderType : uint8_t {
  None = 0,         ///< エンコーダ未使用 (オープンループ)
  IncrementalSpeed, ///< 速度 [rad/s] をフィードバックにする
  IncrementalTotal, ///< 積算角度 [rad] をフィードバックにする
};

/// 制御パラメータ (元の MotorConfig + ゲインに相当)
struct MotorParams {
  EncoderType encoder_type = EncoderType::None;

  float kp = 0.0f; ///< kp が 0 のときは PID を使わずオープンループになる
  float ki = 0.0f;
  float kd = 0.0f;

  float max_duty_ratio = 1.0f; ///< 出力デューティの上限 [0.0, 1.0]
  float accel_ratio    = 0.0f; ///< 加速度制限。0 のとき制限なし

  /// 目標値が更新されないまま、この周期数が経つと停止する。0 のときタイムアウト無効 (試験用)
  uint32_t timeout_cycles = 100;

  bool stop_on_forward_limit = false; ///< 正転側リミットスイッチで止めるか
  uint8_t forward_limit_id   = 0;     ///< 正転側のスイッチ番号 (bit位置)
  bool stop_on_reverse_limit = false; ///< 逆転側リミットスイッチで止めるか
  uint8_t reverse_limit_id   = 0;     ///< 逆転側のスイッチ番号 (bit位置)
};

class MotorController {
  public:
  MotorController(IGateDriver &driver, IEncoder &encoder);

  /**
   * @brief パラメータを設定する (スレッドから呼ぶ)
   * @note 最初に1回呼ぶまで、update() は何も出力しない (安全のため)
   */
  void set_params(const MotorParams &params);

  /**
   * @brief 目標値を設定する (スレッドから呼ぶ)
   * @note デューティ [-1.0, 1.0] (オープンループ) または 速度 [rad/s]/角度 [rad] (PID)
   *       timeout_cycles の間に再送されないと、モーターは停止する。
   */
  void set_target(float target);

  /**
   * @brief 制御を1ステップ実行する (タイマー割り込みから呼ぶ)
   * @param dt_s               制御周期 [s]
   * @param limit_switch_state リミットスイッチ状態 (ビットマップ)
   */
  void update(float dt_s, uint8_t limit_switch_state = 0);

  bool is_initialized() const {
    return initialized_.load();
  }
  float get_target() const {
    return target_.load();
  }
  float get_feedback() const {
    return feedback_value_.load();
  }

  private:
  void stop();  ///< update() からのみ呼ぶ
  void reset(); ///< update() からのみ呼ぶ
  void apply_params();
  float apply_limit_switch(float duty, uint8_t limit_sw_state) const;
  float compute_feedback(int16_t count, float dt_s);

  IGateDriver &driver_;
  IEncoder &encoder_;

  PID<float> pid_;
  AccelerationLimiter<float> accel_limiter_;

  // --- スレッド → 割り込みの受け渡し ---
  MotorParams pending_params_;
  std::atomic<bool> params_dirty_{false};
  std::atomic<float> target_{0.0f};
  std::atomic<bool> target_fresh_{false};

  // --- 割り込みだけが触る状態 ---
  MotorParams params_;
  uint32_t no_target_count_ = 0;

  // --- 割り込みが書き、スレッドが読む状態 ---
  std::atomic<float> feedback_value_{0.0f};
  std::atomic<bool> initialized_{false};
};

} // namespace gn10_motor