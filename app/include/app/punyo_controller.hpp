#pragma once

#include <cstdint>

#include "app/rgb_led.hpp"

namespace punyo {

enum class PunyoState : uint8_t {
  Idle,     // 放置状態: 消灯
  Gentle,   // 優しく扱われている: 青 → 緑 → 黄・オレンジ
  Rough,    // 乱暴に扱われている: 赤色
  Lockout,  // ずっと乱暴にされた: 消灯して1分間無反応
};

struct PunyoConfig {
  // 加速度しきい値 [m/s^2] (重力除去後の線形加速度ノルム)
  float idle_threshold_mps2 = 0.35f;   // 光り始め (青)
  float green_threshold_mps2 = 5.5f;   // 青→緑のしきい値 (緑)
  float rough_threshold_mps2 = 11.0f;  // 乱暴判定 (赤)

  // 加速度ローパスフィルタ係数 (立ち上がり滑らか / 減衰ゆっくり)
  float filter_alpha_attack = 0.25f;
  float filter_alpha_decay = 0.06f;

  // 状態遷移タイマー [ms]
  uint32_t idle_confirm_ms = 1500;  // 静止状態が続いたら消灯するまでの時間
  uint32_t rough_hold_ms = 500;     // 乱暴判定後に赤色を保持する最小時間
  uint32_t rough_lockout_accum_ms = 4000;  // 乱暴な扱いが累積したらロックアウトする時間
  uint32_t lockout_duration_ms = 60000;  // 無反応時間 (1分間)

  // 乱暴状態の LED 色
  RgbColor rough_color = {255, 0, 0};  // 鮮やかな赤色

  // 弱い動き始めの最小輝度スケール (0.0 〜 1.0)
  float gentle_min_brightness = 0.35f;

  // 色・輝度変化の平滑化係数 (0 < alpha <= 1、小さいほど滑らか)
  float color_smooth_alpha = 0.08f;
};

/**
 * @brief Toy emotion/reaction state machine driven by linear acceleration.
 */
class PunyoController {
 public:
  explicit PunyoController(const PunyoConfig& config = {});

  void reset(uint32_t now_ms);

  /**
   * @brief Advance state machine with the latest linear acceleration magnitude.
   * @param accel_norm_mps2 Gravity-free acceleration magnitude [m/s^2].
   * @param now_ms          Current timestamp from HAL_GetTick() [ms].
   * @return RGB color to display on the LED.
   */
  RgbColor update(float accel_norm_mps2, uint32_t now_ms);

  PunyoState state() const { return state_; }
  float filteredAccel() const { return filtered_accel_; }

 private:
  RgbColor computeTargetColor() const;
  RgbColor smoothColor(const RgbColor& target);

  PunyoConfig config_;
  PunyoState state_ = PunyoState::Idle;
  bool initialized_ = false;
  uint32_t last_update_ms_ = 0;

  float filtered_accel_ = 0.0f;
  uint32_t idle_accum_ms_ = 0;
  uint32_t rough_accum_ms_ = 0;
  uint32_t last_rough_ms_ = 0;
  uint32_t lockout_start_ms_ = 0;

  float cur_r_ = 0.0f;
  float cur_g_ = 0.0f;
  float cur_b_ = 0.0f;
};

}  // namespace punyo
