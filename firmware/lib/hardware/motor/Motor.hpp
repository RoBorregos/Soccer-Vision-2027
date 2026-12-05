/**
 * @file Motor.hpp
 *
 * @brief Motor class
 *
 * @date 2026-11-01
 */

#pragma once

#include "MotorInterface.h"
#include <stdint.h>

class Motor : public MotorInterface {
  public:
    Motor(uint8_t pinIn1, uint8_t pinIn2, uint8_t pinPWM, bool inverted,
          float wheelAngle, float gain);

    Motor(const Motor &) = delete;
    Motor &operator=(const Motor &) = delete;

    void init() override;

    void setSpeed(int speed) override;
    void coast() override;
    void brake() override;

    void setPWMFrequency(float hz);
    float getWheelAngle() const;
    float getGain() const;

  private:
    const uint8_t pinIn1_, pinIn2_, pinPWM_;
    const float wheelAngle_;
    const float gain_;
    const bool inverted_;
};