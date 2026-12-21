#include "app/app.hpp"

#include <cmath>

// STM32 HAL
#include "i2c.h"
#include "tim.h"

// punyo
#include "app/bno055.hpp"
#include "app/punyo_controller.hpp"
#include "app/rgb_led.hpp"

namespace {

/* ----------------- 設定定数 ----------------- */
constexpr uint32_t kControlPeriodMs = 20;         // 50 Hz
constexpr uint32_t kSensorRetryIntervalMs = 500;  // センサ再接続間隔 [ms]
constexpr uint8_t kMaxConsecutiveI2cError = 5;

// RGB LED の TIM1 チャンネル割り当てと極性
// カソードコモン（GND コモン）のため active_high = true
constexpr punyo::RgbLedConfig kLedConfig{
    TIM_CHANNEL_1,  // Red   (PA8)
    TIM_CHANNEL_3,  // Green (PA10)
    TIM_CHANNEL_2,  // Blue  (PA9)
    true,           // active_high (true: カソードコモン / false: アノードコモン)
};

// おもちゃの反応パラメータ
constexpr punyo::PunyoConfig kPunyoConfig{};

/* ----------------- モジュール ----------------- */
punyo::Bno055 g_imu(&hi2c1);  // I2C アドレス 0x28 / 0x29 を自動検出
punyo::RgbLed g_led(&htim1, kLedConfig);
punyo::PunyoController g_controller(kPunyoConfig);

uint32_t g_last_control_ms = 0;
uint32_t g_last_sensor_retry_ms = 0;
uint8_t g_consecutive_errors = 0;

punyo::RgbColor hsvToRgb(float hue_deg, float value) {
  const float h = std::fmod(hue_deg, 360.0f);
  const float c = value;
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
      static_cast<uint8_t>(rf * 255.0f + 0.5f),
      static_cast<uint8_t>(gf * 255.0f + 0.5f),
      static_cast<uint8_t>(bf * 255.0f + 0.5f),
  };
}

// 起動時の虹色フェード演出（LED・PWM・MCUの動作確認用）
void playStartupAnimation() {
  constexpr uint32_t kTotalSteps = 180;
  constexpr uint32_t kFadeSteps = 30;
  constexpr uint32_t kStepMs = 10;  // 合計 約1.8秒

  for (uint32_t i = 0; i <= kTotalSteps; ++i) {
    float brightness = 1.0f;
    if (i < kFadeSteps) {
      brightness = static_cast<float>(i) / static_cast<float>(kFadeSteps);
    } else if (i > (kTotalSteps - kFadeSteps)) {
      brightness = static_cast<float>(kTotalSteps - i) / static_cast<float>(kFadeSteps);
    }
    // RgbLed 側でガンマ補正するため、ここは線形の輝度カーブを渡す
    const float hue_deg = (360.0f * static_cast<float>(i)) / static_cast<float>(kTotalSteps);
    g_led.setColor(hsvToRgb(hue_deg, brightness));
    HAL_Delay(kStepMs);
  }
  g_led.off();
}

// BNO055 未接続時の診断用青色ブリージング表示
void updateSensorErrorLed(uint32_t now_ms) {
  constexpr uint32_t kPeriodMs = 1200;
  const float phase = static_cast<float>(now_ms % kPeriodMs) / static_cast<float>(kPeriodMs);
  const float wave = 0.5f - 0.5f * std::cos(phase * 2.0f * 3.14159265f);
  const uint8_t blue = static_cast<uint8_t>(wave * wave * 180.0f + 0.5f);
  g_led.setColor(0, 0, blue);
}

}  // namespace

extern "C" {

void setup(void) {
  g_led.init();
  g_led.off();

  // まずLEDとMCUの動作確認として起動アニメーションを再生
  playStartupAnimation();

  g_imu.init();

  const uint32_t now_ms = HAL_GetTick();
  g_last_control_ms = now_ms;
  g_last_sensor_retry_ms = now_ms;
  g_consecutive_errors = 0;
  g_controller.reset(now_ms);
}

void loop(void) {
  const uint32_t now_ms = HAL_GetTick();

  if ((now_ms - g_last_control_ms) < kControlPeriodMs) {
    return;
  }
  g_last_control_ms = now_ms;

  // BNO055 未初期化・切断時は青色ブリージングで知らせつつ一定間隔で再初期化を試みる
  if (!g_imu.isInitialized()) {
    updateSensorErrorLed(now_ms);
    if ((now_ms - g_last_sensor_retry_ms) >= kSensorRetryIntervalMs) {
      g_last_sensor_retry_ms = now_ms;
      if (g_imu.init(1)) {
        g_consecutive_errors = 0;
        g_controller.reset(now_ms);
        g_led.off();
      }
    }
    return;
  }

  punyo::Vec3 linear_accel{};
  if (!g_imu.readLinearAcceleration(linear_accel)) {
    ++g_consecutive_errors;
    if (g_consecutive_errors >= kMaxConsecutiveI2cError) {
      g_led.off();
      g_consecutive_errors = 0;
      g_last_sensor_retry_ms = now_ms;
      g_imu.init(1);
    }
    return;
  }

  g_consecutive_errors = 0;

  const punyo::RgbColor color = g_controller.update(linear_accel.norm(), now_ms);
  g_led.setColor(color);
}

}  // extern "C"
