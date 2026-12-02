/**
 * @file Motors.cpp
 *
 * @brief Motors Configuration
 *
 * @date 2026-11-01
 */

#include "Motors.hpp"
#include <math.h>

static const float kOffset = 90.0f;
static const float kDegreesToRadians = M_PI / 180;
static const float kMaxPWM = 255.0f;

Motors::Motors(Motor &front_left, Motor &front_right, Motor &back_left,
               Motor &back_right)
    : motors_{&front_left, &front_right, &back_left, &back_right} {}

void Motors::init() {
    for (size_t i = 0; i < kNumMotors; i++) {
        motors_[i]->init();
    }
}

void Motors::move(float degree, float speed, float rotation) {
    if (!isfinite(degree) || !isfinite(speed) || !isfinite(rotation)) {
        coast();
        return;
    }

    rotation = fminf(fmaxf(rotation, -kMaxPWM), kMaxPWM);

    float translation[kNumMotors];
    float scale = 1.0f;

    for (size_t i = 0; i < kNumMotors; i++) {
        float angle = (degree - motors_[i]->getWheelAngle() - kOffset) *
                      kDegreesToRadians;
        translation[i] = speed * motors_[i]->getGain() * cosf(angle);

        float magnitude = fabsf(translation[i]);
        if (magnitude > 0.0f) {
            float headroom =
                kMaxPWM - (translation[i] > 0.0f ? rotation : -rotation);
            scale = fminf(scale, headroom / magnitude);
        }
    }

    for (size_t i = 0; i < kNumMotors; i++) {
        motors_[i]->setSpeed((int)lroundf(translation[i] * scale + rotation));
    }
}

void Motors::coast() {
    for (size_t i = 0; i < kNumMotors; i++) {
        motors_[i]->coast();
    }
}

void Motors::brake() {
    for (size_t i = 0; i < kNumMotors; i++) {
        motors_[i]->brake();
    }
}