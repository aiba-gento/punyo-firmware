#pragma once

#include <cstdint>

#include "main.h"

namespace punyo {

struct Vec3 {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;

  float norm() const;
};

/**
 * @brief I2C driver for Bosch BNO055 9-DOF IMU.
 *
 * Configures the sensor in IMU fusion mode (accelerometer + gyroscope) and reads
 * gravity-compensated linear acceleration in m/s^2.
 */
class Bno055 {
 public:
  static constexpr uint8_t kAddrPrimary = 0x28;    // ADR/COM3 = LOW
  static constexpr uint8_t kAddrSecondary = 0x29;  // ADR/COM3 = HIGH

  /**
   * @param hi2c          STM32 HAL I2C handle (e.g., &hi2c1).
   * @param i2c_addr_7bit 7-bit I2C address, or 0 to auto-detect 0x28 / 0x29.
   */
  explicit Bno055(I2C_HandleTypeDef* hi2c, uint8_t i2c_addr_7bit = 0x00);

  /**
   * @brief Probe and configure the BNO055 into IMU mode.
   * @param max_attempts Number of probe attempts (spaced by 20 ms).
   * @return true if initialization succeeded.
   */
  bool init(uint32_t max_attempts = 40);

  /**
   * @brief Read gravity-compensated linear acceleration [m/s^2].
   */
  bool readLinearAcceleration(Vec3& out_mps2);

  /**
   * @brief Read raw acceleration including gravity [m/s^2].
   */
  bool readRawAcceleration(Vec3& out_mps2);

  bool isInitialized() const { return initialized_; }
  uint8_t address7Bit() const { return active_addr_7bit_; }

 private:
  bool probeAddress(uint8_t addr_7bit);
  bool writeReg(uint8_t reg, uint8_t value);
  bool readReg(uint8_t reg, uint8_t& value);
  bool readRegs(uint8_t start_reg, uint8_t* buffer, uint16_t length);
  bool readVector3(uint8_t start_reg, Vec3& out_mps2);

  I2C_HandleTypeDef* hi2c_;
  uint8_t configured_addr_7bit_;
  uint8_t active_addr_7bit_ = kAddrPrimary;
  bool initialized_ = false;
};

}  // namespace punyo
