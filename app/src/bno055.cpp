#include "app/bno055.hpp"

#include <cmath>

namespace punyo {

namespace {

constexpr uint8_t kRegChipId     = 0x00;
constexpr uint8_t kRegPageId     = 0x07;
constexpr uint8_t kRegAccDataX   = 0x08;
constexpr uint8_t kRegLiaDataX   = 0x28;
constexpr uint8_t kRegUnitSel    = 0x3B;
constexpr uint8_t kRegOprMode    = 0x3D;
constexpr uint8_t kRegPwrMode    = 0x3E;
constexpr uint8_t kRegSysTrigger = 0x3F;

constexpr uint8_t kChipIdValue = 0xA0;

constexpr uint8_t kOprModeConfig = 0x00;
constexpr uint8_t kOprModeImu    = 0x08;  // Accel + Gyro fusion (magnetic-free)

constexpr uint8_t kPwrModeNormal = 0x00;

constexpr uint32_t kI2cTimeoutMs    = 50;
constexpr uint32_t kBootRetryCount  = 40;
constexpr uint32_t kBootRetryStepMs = 20;

constexpr float kAccelLsbPerMps2 = 100.0f;

}  // namespace

float Vec3::norm() const {
    return std::sqrt(x * x + y * y + z * z);
}

Bno055::Bno055(I2C_HandleTypeDef* hi2c, uint8_t i2c_addr_7bit)
    : hi2c_(hi2c), configured_addr_7bit_(i2c_addr_7bit) {}

bool Bno055::init() {
    initialized_ = false;
    if (hi2c_ == nullptr) {
        return false;
    }

    bool found = false;
    for (uint32_t attempt = 0; attempt < kBootRetryCount; ++attempt) {
        if (configured_addr_7bit_ != 0x00) {
            if (probeAddress(configured_addr_7bit_)) {
                found = true;
                break;
            }
        } else {
            if (probeAddress(kAddrPrimary) || probeAddress(kAddrSecondary)) {
                found = true;
                break;
            }
        }
        HAL_Delay(kBootRetryStepMs);
    }

    if (!found) {
        return false;
    }

    // Select register page 0
    if (!writeReg(kRegPageId, 0x00)) {
        return false;
    }

    // Switch to CONFIG mode before modifying settings
    if (!writeReg(kRegOprMode, kOprModeConfig)) {
        return false;
    }
    HAL_Delay(25);

    // Clear reset/self-test bits and select internal oscillator
    if (!writeReg(kRegSysTrigger, 0x00)) {
        return false;
    }

    // Normal power mode
    if (!writeReg(kRegPwrMode, kPwrModeNormal)) {
        return false;
    }
    HAL_Delay(10);

    // Unit selection: m/s^2 (100 LSB = 1 m/s^2)
    if (!writeReg(kRegUnitSel, 0x00)) {
        return false;
    }

    // Enter IMU fusion mode for gravity-compensated linear acceleration
    if (!writeReg(kRegOprMode, kOprModeImu)) {
        return false;
    }
    HAL_Delay(20);

    initialized_ = true;
    return true;
}

bool Bno055::readLinearAcceleration(Vec3& out_mps2) {
    return readVector3(kRegLiaDataX, out_mps2);
}

bool Bno055::readRawAcceleration(Vec3& out_mps2) {
    return readVector3(kRegAccDataX, out_mps2);
}

bool Bno055::probeAddress(uint8_t addr_7bit) {
    active_addr_7bit_ = addr_7bit;
    uint8_t chip_id   = 0;
    if (!readReg(kRegChipId, chip_id)) {
        return false;
    }
    return chip_id == kChipIdValue;
}

bool Bno055::writeReg(uint8_t reg, uint8_t value) {
    const uint16_t dev_addr = static_cast<uint16_t>(active_addr_7bit_ << 1);
    return HAL_I2C_Mem_Write(hi2c_, dev_addr, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, kI2cTimeoutMs) == HAL_OK;
}

bool Bno055::readReg(uint8_t reg, uint8_t& value) {
    const uint16_t dev_addr = static_cast<uint16_t>(active_addr_7bit_ << 1);
    return HAL_I2C_Mem_Read(hi2c_, dev_addr, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, kI2cTimeoutMs) == HAL_OK;
}

bool Bno055::readRegs(uint8_t start_reg, uint8_t* buffer, uint16_t length) {
    const uint16_t dev_addr = static_cast<uint16_t>(active_addr_7bit_ << 1);
    return HAL_I2C_Mem_Read(hi2c_, dev_addr, start_reg, I2C_MEMADD_SIZE_8BIT, buffer, length, kI2cTimeoutMs) == HAL_OK;
}

bool Bno055::readVector3(uint8_t start_reg, Vec3& out_mps2) {
    if (!initialized_) {
        return false;
    }

    uint8_t raw[6] = {};
    if (!readRegs(start_reg, raw, sizeof(raw))) {
        return false;
    }

    const auto x_raw = static_cast<int16_t>(static_cast<uint16_t>(raw[0]) | (static_cast<uint16_t>(raw[1]) << 8));
    const auto y_raw = static_cast<int16_t>(static_cast<uint16_t>(raw[2]) | (static_cast<uint16_t>(raw[3]) << 8));
    const auto z_raw = static_cast<int16_t>(static_cast<uint16_t>(raw[4]) | (static_cast<uint16_t>(raw[5]) << 8));

    out_mps2.x = static_cast<float>(x_raw) / kAccelLsbPerMps2;
    out_mps2.y = static_cast<float>(y_raw) / kAccelLsbPerMps2;
    out_mps2.z = static_cast<float>(z_raw) / kAccelLsbPerMps2;
    return true;
}

}  // namespace punyo
