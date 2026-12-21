#include "app/rgb_led.hpp"

namespace punyo {

RgbLed::RgbLed(TIM_HandleTypeDef* htim, const RgbLedConfig& config)
    : htim_(htim), config_(config) {}

bool RgbLed::init() {
    if (htim_ == nullptr) {
        return false;
    }

    off();

    const bool ok_r = (HAL_TIM_PWM_Start(htim_, config_.red_channel) == HAL_OK);
    const bool ok_g = (HAL_TIM_PWM_Start(htim_, config_.green_channel) == HAL_OK);
    const bool ok_b = (HAL_TIM_PWM_Start(htim_, config_.blue_channel) == HAL_OK);
    return ok_r && ok_g && ok_b;
}

void RgbLed::setColor(const RgbColor& color) {
    setColor(color.r, color.g, color.b);
}

void RgbLed::setColor(uint8_t r, uint8_t g, uint8_t b) {
    if (htim_ == nullptr) {
        return;
    }
    setChannelDuty(config_.red_channel, r);
    setChannelDuty(config_.green_channel, g);
    setChannelDuty(config_.blue_channel, b);
}

void RgbLed::off() {
    setColor(0, 0, 0);
}

void RgbLed::setChannelDuty(uint32_t channel, uint8_t brightness) {
    const uint32_t period = __HAL_TIM_GET_AUTORELOAD(htim_);
    const uint8_t level   = config_.active_high ? brightness : static_cast<uint8_t>(255U - brightness);
    const uint32_t ccr    = (static_cast<uint32_t>(level) * period + 127U) / 255U;
    __HAL_TIM_SET_COMPARE(htim_, channel, ccr);
}

}  // namespace punyo
