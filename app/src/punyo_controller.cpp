#include "app/punyo_controller.hpp"

#include <algorithm>
#include <cmath>

namespace punyo {

namespace {

uint8_t clampToByte(float value) {
    const float clamped = std::clamp(value, 0.0f, 255.0f);
    return static_cast<uint8_t>(std::lround(clamped));
}

float lerp(float a, float b, float t) {
    return a + (b - a) * t;
}

}  // namespace

PunyoController::PunyoController(const PunyoConfig& config) : config_(config) {}

void PunyoController::reset(uint32_t now_ms) {
    state_            = PunyoState::Idle;
    initialized_      = true;
    last_update_ms_   = now_ms;
    filtered_accel_   = 0.0f;
    idle_accum_ms_    = 0;
    rough_accum_ms_   = 0;
    last_rough_ms_    = now_ms;
    lockout_start_ms_ = now_ms;
    cur_r_            = 0.0f;
    cur_g_            = 0.0f;
    cur_b_            = 0.0f;
}

RgbColor PunyoController::update(float accel_norm_mps2, uint32_t now_ms) {
    if (!initialized_) {
        reset(now_ms);
    }

    const uint32_t dt_ms = now_ms - last_update_ms_;
    last_update_ms_      = now_ms;

    // ロックアウト中は1分間完全に無反応・消灯
    if (state_ == PunyoState::Lockout) {
        if ((now_ms - lockout_start_ms_) >= config_.lockout_duration_ms) {
            reset(now_ms);
        }
        return {0, 0, 0};
    }

    // 立ち上がり速め・減衰緩やかな非対称フィルタ
    const float clamped_accel = std::max(0.0f, accel_norm_mps2);
    const float alpha = (clamped_accel >= filtered_accel_)
                            ? config_.filter_alpha_attack
                            : config_.filter_alpha_decay;
    filtered_accel_ += alpha * (clamped_accel - filtered_accel_);

    const bool is_rough = (clamped_accel >= config_.rough_threshold_mps2) ||
                          (filtered_accel_ >= config_.rough_threshold_mps2);
    const bool is_idle  = (filtered_accel_ < config_.idle_threshold_mps2);

    // 乱暴な扱いの累積時間を更新（揺さぶりの折り返しで即リセットされないよう緩やかに減衰）
    if (is_rough) {
        rough_accum_ms_ += dt_ms;
        last_rough_ms_ = now_ms;
        idle_accum_ms_ = 0;
    } else {
        const uint32_t decay_ms = dt_ms / 2U;
        rough_accum_ms_         = (rough_accum_ms_ > decay_ms) ? (rough_accum_ms_ - decay_ms) : 0U;
    }

    // ずっと乱暴にされたら消灯して1分間ロックアウト
    if (rough_accum_ms_ >= config_.rough_lockout_accum_ms) {
        state_            = PunyoState::Lockout;
        lockout_start_ms_ = now_ms;
        rough_accum_ms_   = 0;
        idle_accum_ms_    = 0;
        cur_r_            = 0.0f;
        cur_g_            = 0.0f;
        cur_b_            = 0.0f;
        return {0, 0, 0};
    }

    // 状態遷移
    switch (state_) {
        case PunyoState::Idle:
            if (is_rough) {
                state_ = PunyoState::Rough;
            } else if (!is_idle) {
                state_         = PunyoState::Gentle;
                idle_accum_ms_ = 0;
            }
            break;

        case PunyoState::Gentle:
            if (is_rough) {
                state_ = PunyoState::Rough;
            } else if (is_idle) {
                idle_accum_ms_ += dt_ms;
                if (idle_accum_ms_ >= config_.idle_confirm_ms) {
                    state_ = PunyoState::Idle;
                }
            } else {
                idle_accum_ms_ = 0;
            }
            break;

        case PunyoState::Rough:
            if (!is_rough && (now_ms - last_rough_ms_) >= config_.rough_hold_ms) {
                if (is_idle) {
                    state_         = PunyoState::Idle;
                    idle_accum_ms_ = config_.idle_confirm_ms;
                } else {
                    state_         = PunyoState::Gentle;
                    idle_accum_ms_ = 0;
                }
            }
            break;

        case PunyoState::Lockout:
            break;
    }

    return smoothColor(computeTargetColor());
}

RgbColor PunyoController::computeTargetColor() const {
    switch (state_) {
        case PunyoState::Idle:
        case PunyoState::Lockout:
            return {0, 0, 0};

        case PunyoState::Gentle: {
            const float span = std::max(0.01f, config_.rough_threshold_mps2 - config_.idle_threshold_mps2);
            const float t    = std::clamp((filtered_accel_ - config_.idle_threshold_mps2) / span, 0.0f, 1.0f);
            return {
                clampToByte(lerp(static_cast<float>(config_.gentle_low_color.r),
                                 static_cast<float>(config_.gentle_high_color.r), t)),
                clampToByte(lerp(static_cast<float>(config_.gentle_low_color.g),
                                 static_cast<float>(config_.gentle_high_color.g), t)),
                clampToByte(lerp(static_cast<float>(config_.gentle_low_color.b),
                                 static_cast<float>(config_.gentle_high_color.b), t)),
            };
        }

        case PunyoState::Rough:
            return config_.rough_color;
    }
    return {0, 0, 0};
}

RgbColor PunyoController::smoothColor(const RgbColor& target) {
    const float a = std::clamp(config_.color_smooth_alpha, 0.01f, 1.0f);
    cur_r_ += a * (static_cast<float>(target.r) - cur_r_);
    cur_g_ += a * (static_cast<float>(target.g) - cur_g_);
    cur_b_ += a * (static_cast<float>(target.b) - cur_b_);
    return {clampToByte(cur_r_), clampToByte(cur_g_), clampToByte(cur_b_)};
}

}  // namespace punyo
