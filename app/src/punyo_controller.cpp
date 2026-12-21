#include "app/punyo_controller.hpp"

#include <algorithm>
#include <cmath>

namespace punyo {

namespace {

uint8_t clampToByte(float value) {
  const float clamped = std::clamp(value, 0.0f, 255.0f);
  return static_cast<uint8_t>(std::lround(clamped));
}

float lerp(float a, float b, float t) { return a + (b - a) * t; }

RgbColor hsvToRgb(float hue_deg, float value) {
  const float h = std::fmod(std::max(0.0f, hue_deg), 360.0f);
  const float c = std::clamp(value, 0.0f, 1.0f);
  const float x = c * (1.0f - std::fabs(std::fmod(h / 60.0f, 2.0f) - 1.0f));

  float rf = 0.0f;
  float gf = 0.0f;
  float bf = 0.0f;
  if (h < 60.0f) {
    rf = c;
    gf = x;
  } else if (h < 120.0f) {
    rf = x;
    gf = c;
  } else if (h < 180.0f) {
    gf = c;
    bf = x;
  } else if (h < 240.0f) {
    gf = x;
    bf = c;
  } else if (h < 300.0f) {
    rf = x;
    bf = c;
  } else {
    rf = c;
    bf = x;
  }

  return {
      clampToByte(rf * 255.0f),
      clampToByte(gf * 255.0f),
      clampToByte(bf * 255.0f),
  };
}

}  // namespace

PunyoController::PunyoController(const PunyoConfig& config) : config_(config) {}

void PunyoController::reset(uint32_t now_ms) {
  state_ = PunyoState::Idle;
  initialized_ = true;
  last_update_ms_ = now_ms;
  filtered_accel_ = 0.0f;
  idle_accum_ms_ = 0;
  rough_accum_ms_ = 0;
  last_rough_ms_ = now_ms;
  lockout_start_ms_ = now_ms;
  cur_r_ = 0.0f;
  cur_g_ = 0.0f;
  cur_b_ = 0.0f;
}

RgbColor PunyoController::update(float accel_norm_mps2, uint32_t now_ms) {
  if (!initialized_) {
    reset(now_ms);
  }

  const uint32_t dt_ms = now_ms - last_update_ms_;
  last_update_ms_ = now_ms;

  // ロックアウト中は1分間完全に無反応・消灯
  if (state_ == PunyoState::Lockout) {
    if ((now_ms - lockout_start_ms_) >= config_.lockout_duration_ms) {
      reset(now_ms);
    }
    return {0, 0, 0};
  }

  // 立ち上がり速め・減衰緩やかな非対称フィルタ
  const float clamped_accel = std::max(0.0f, accel_norm_mps2);
  const float alpha =
      (clamped_accel >= filtered_accel_) ? config_.filter_alpha_attack : config_.filter_alpha_decay;
  filtered_accel_ += alpha * (clamped_accel - filtered_accel_);

  const bool is_rough = (filtered_accel_ >= config_.rough_threshold_mps2) ||
                        (clamped_accel >= config_.rough_threshold_mps2 * 1.45f);
  const bool is_idle = (filtered_accel_ < config_.idle_threshold_mps2);

  // 乱暴な扱いの累積時間を更新（揺さぶりの折り返しで即リセットされないよう緩やかに減衰）
  if (is_rough) {
    rough_accum_ms_ += dt_ms;
    last_rough_ms_ = now_ms;
    idle_accum_ms_ = 0;
  } else {
    const uint32_t decay_ms = dt_ms / 2U;
    rough_accum_ms_ = (rough_accum_ms_ > decay_ms) ? (rough_accum_ms_ - decay_ms) : 0U;
  }

  // ずっと乱暴にされたら消灯して1分間ロックアウト
  if (rough_accum_ms_ >= config_.rough_lockout_accum_ms) {
    state_ = PunyoState::Lockout;
    lockout_start_ms_ = now_ms;
    rough_accum_ms_ = 0;
    idle_accum_ms_ = 0;
    cur_r_ = 0.0f;
    cur_g_ = 0.0f;
    cur_b_ = 0.0f;
    return {0, 0, 0};
  }

  // 状態遷移
  switch (state_) {
    case PunyoState::Idle:
      if (is_rough) {
        state_ = PunyoState::Rough;
      } else if (!is_idle) {
        state_ = PunyoState::Gentle;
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
          state_ = PunyoState::Idle;
          idle_accum_ms_ = config_.idle_confirm_ms;
        } else {
          state_ = PunyoState::Gentle;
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
      const float green_th =
          std::clamp(config_.green_threshold_mps2, config_.idle_threshold_mps2 + 0.01f,
                     config_.rough_threshold_mps2 - 0.01f);

      // 光り始め(青:240°) → 中間しきい値(緑:120°) → 乱暴(赤:0°) へ連続変化
      float hue_deg = 240.0f;
      float brightness = 1.0f;
      if (filtered_accel_ <= green_th) {
        const float u = std::clamp((filtered_accel_ - config_.idle_threshold_mps2) /
                                       std::max(0.01f, green_th - config_.idle_threshold_mps2),
                                   0.0f, 1.0f);
        hue_deg = lerp(240.0f, 120.0f, u);
        brightness = lerp(config_.gentle_min_brightness, 1.0f, std::clamp(u / 0.5f, 0.0f, 1.0f));
      } else {
        const float u = std::clamp(
            (filtered_accel_ - green_th) / std::max(0.01f, config_.rough_threshold_mps2 - green_th),
            0.0f, 1.0f);
        hue_deg = lerp(120.0f, 0.0f, u);
        brightness = 1.0f;
      }

      return hsvToRgb(hue_deg, brightness);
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
