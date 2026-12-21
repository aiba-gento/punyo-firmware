#include "app/app.hpp"

// STM32 HAL
#include "i2c.h"
#include "tim.h"

// punyo
#include "app/bno055.hpp"
#include "app/punyo_controller.hpp"
#include "app/rgb_led.hpp"

namespace {

/* ----------------- 設定定数 ----------------- */
constexpr uint32_t kControlPeriodMs       = 20;   // 50 Hz
constexpr uint32_t kSensorRetryIntervalMs = 500;  // センサ再接続間隔 [ms]
constexpr uint8_t kMaxConsecutiveI2cError = 5;

// RGB LED の TIM1 チャンネル割り当てと極性
// アノードコモン LED の場合は active_high = false に変更してください
constexpr punyo::RgbLedConfig kLedConfig{
    TIM_CHANNEL_1,  // Red   (PA8)
    TIM_CHANNEL_2,  // Green (PA9)
    TIM_CHANNEL_3,  // Blue  (PA10)
    true,           // active_high (true: カソードコモン / false: アノードコモン)
};

// おもちゃの反応パラメータ
constexpr punyo::PunyoConfig kPunyoConfig{};

/* ----------------- モジュール ----------------- */
punyo::Bno055 g_imu(&hi2c1);  // I2C アドレス 0x28 / 0x29 を自動検出
punyo::RgbLed g_led(&htim1, kLedConfig);
punyo::PunyoController g_controller(kPunyoConfig);

uint32_t g_last_control_ms      = 0;
uint32_t g_last_sensor_retry_ms = 0;
uint8_t g_consecutive_errors    = 0;

}  // namespace

extern "C" {

void setup(void) {
    g_led.init();
    g_led.off();

    g_imu.init();

    const uint32_t now_ms   = HAL_GetTick();
    g_last_control_ms       = now_ms;
    g_last_sensor_retry_ms  = now_ms;
    g_consecutive_errors    = 0;
    g_controller.reset(now_ms);
}

void loop(void) {
    const uint32_t now_ms = HAL_GetTick();

    if ((now_ms - g_last_control_ms) < kControlPeriodMs) {
        return;
    }
    g_last_control_ms = now_ms;

    // BNO055 未初期化・切断時は一定間隔で再初期化を試みる
    if (!g_imu.isInitialized()) {
        g_led.off();
        if ((now_ms - g_last_sensor_retry_ms) >= kSensorRetryIntervalMs) {
            g_last_sensor_retry_ms = now_ms;
            if (g_imu.init()) {
                g_consecutive_errors = 0;
                g_controller.reset(now_ms);
            }
        }
        return;
    }

    punyo::Vec3 linear_accel{};
    if (!g_imu.readLinearAcceleration(linear_accel)) {
        ++g_consecutive_errors;
        if (g_consecutive_errors >= kMaxConsecutiveI2cError) {
            g_led.off();
            g_consecutive_errors   = 0;
            g_last_sensor_retry_ms = now_ms;
            g_imu.init();
        }
        return;
    }

    g_consecutive_errors = 0;

    const punyo::RgbColor color = g_controller.update(linear_accel.norm(), now_ms);
    g_led.setColor(color);
}

}  // extern "C"
