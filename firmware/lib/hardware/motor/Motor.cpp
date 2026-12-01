/**
 * @file Motor.cpp
 *
 * @brief Motor Class
 *
 * @date 2026-11-01
 */

#include "Motor.hpp"
#include <Arduino.h>

static const uint8_t kMaxSpeed = 255;

Motor::Motor(uint8_t pinIn1, uint8_t pinIn2, uint8_t pinPWM, bool inverted,
             float wheelAngle, float gain)
    : pinIn1_(pinIn1), pinIn2_(pinIn2), pinPWM_(pinPWM),
      wheelAngle_(wheelAngle), gain_(gain), inverted_(inverted) {}

void Motor::init() {
    pinMode(pinIn1_, OUTPUT);
    pinMode(pinIn2_, OUTPUT);
    pinMode(pinPWM_, OUTPUT);

    this->coast();
}

void Motor::setSpeed(int speed) {
    speed = constrain(speed, -kMaxSpeed, kMaxSpeed);
    if (speed == 0) {
        this->coast();
        return;
    }

    bool isForward = (speed > 0) ^ inverted_;
    digitalWrite(pinIn1_, isForward ? HIGH : LOW);
    digitalWrite(pinIn2_, isForward ? LOW : HIGH);
    analogWrite(pinPWM_, abs(speed));
}

void Motor::coast() {
    digitalWrite(pinIn1_, LOW);
    digitalWrite(pinIn2_, LOW);
    analogWrite(pinPWM_, 0);
}

void Motor::brake() {
    digitalWrite(pinIn1_, HIGH);
    digitalWrite(pinIn2_, HIGH);
    analogWrite(pinPWM_, 255);
}

void Motor::setPWMFrequency(float hz) {
#ifdef ARDUINO_ARCH_AVR
    // No implementar cambio de frecuencia aquí.
    (void)hz;
#else
    analogWriteFrequency(pinPWM_, hz);
#endif
}

float Motor::getWheelAngle() const { return wheelAngle_; }

float Motor::getGain() const { return gain_; }
