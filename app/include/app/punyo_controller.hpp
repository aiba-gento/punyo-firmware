#pragma once

#include <cstdint>

#include "app/rgb_led.hpp"

namespace punyo {

enum class PunyoState : uint8_t {
    Idle,     // 放置状態: 消灯
    Gentle,   // 優しく扱われている: 黄色〜オレンジ
    Rough,    // 乱暴に扱われている: 赤色
    Lockout,  // ずっと乱暴にされた: 消灯して1分間無反応
};

struct PunyoConfig {
    // 加速度しきい値 [m/s^2] (重力除去後の線形加速度ノルム)
    float idle_threshold_mps2  = 0.4f;
    float rough_threshold_mps2 = 6.0f;

    // 加速度ローパスフィルタ係数 (立ち上がり速め / 減衰緩やか)
    float filter_alpha_attack = 0.5f;
    float filter_alpha_decay  = 0.12f;

    // 状態遷移タイマー [ms]
    uint32_t idle_confirm_ms        = 1500;   // 静止状態が続いたら消灯するまでの時間
    uint32_t rough_hold_ms          = 600;    // 乱暴判定後に赤色を保持する最小時間
    uint32_t rough_lockout_accum_ms = 3000;   // 乱暴な扱いが累積したらロックアウトする時間
    uint32_t lockout_duration_ms    = 60000;  // 無反応時間 (1分間)

    // 各状態の LED 色
    RgbColor gentle_low_color  = {255, 180, 0};  // 黄色
    RgbColor gentle_high_color = {255, 45, 0};   // オレンジ
    RgbColor rough_color       = {255, 0, 0};    // 赤色

    // 色変化の平滑化係数 (0 < alpha <= 1)
    float color_smooth_alpha = 0.25f;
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
    PunyoState state_        = PunyoState::Idle;
    bool initialized_        = false;
    uint32_t last_update_ms_ = 0;

    float filtered_accel_    = 0.0f;
    uint32_t idle_accum_ms_  = 0;
    uint32_t rough_accum_ms_ = 0;
    uint32_t last_rough_ms_  = 0;
    uint32_t lockout_start_ms_ = 0;

    float cur_r_ = 0.0f;
    float cur_g_ = 0.0f;
    float cur_b_ = 0.0f;
};

}  // namespace punyo
