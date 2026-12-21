#pragma once

#include <cstdint>

#include "main.h"

namespace punyo {

struct RgbColor {
    uint8_t r = 0;
    uint8_t g = 0;
    uint8_t b = 0;
};

struct RgbLedConfig {
    uint32_t red_channel   = TIM_CHANNEL_1;  // PA8
    uint32_t green_channel = TIM_CHANNEL_2;  // PA9
    uint32_t blue_channel  = TIM_CHANNEL_3;  // PA10
    bool active_high       = true;           // true: common-cathode, false: common-anode
};

/**
 * @brief PWM RGB LED controller driven by a 3-channel STM32 timer (TIM1).
 */
class RgbLed {
public:
    explicit RgbLed(TIM_HandleTypeDef* htim, const RgbLedConfig& config = {});

    /**
     * @brief Start PWM generation on all 3 channels and turn the LED off.
     */
    bool init();

    void setColor(const RgbColor& color);
    void setColor(uint8_t r, uint8_t g, uint8_t b);
    void off();

private:
    void setChannelDuty(uint32_t channel, uint8_t brightness);

    TIM_HandleTypeDef* htim_;
    RgbLedConfig config_;
};

}  // namespace punyo
