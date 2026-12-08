/**
 * @file line_detection_v2.cpp
 *
 * @brief Drives straight forward until any side of the PhotoMux sees a white
 *        line, then brakes and stays stopped (latched) until reset. Uses the
 *        same LineGuard as striker-demo_v2, so it also validates its sensor
 *        map, thresholds and line semantics.
 */

#include "LineGuard.h"
#include "Motors.hpp"
#include "constants/motorConstants.hpp"
#include <Arduino.h>

namespace mc = motorConstants;

static Motor fL{mc::ids::frontLeftIn1, mc::ids::frontLeftIn2,
                mc::ids::frontLeftPwm, mc::inversions::frontLeft,
                mc::angles::frontLeft, mc::gains::frontLeft};
static Motor fR{mc::ids::frontRightIn1, mc::ids::frontRightIn2,
                mc::ids::frontRightPwm, mc::inversions::frontRight,
                mc::angles::frontRight, mc::gains::frontRight};
static Motor bL{mc::ids::backLeftIn1, mc::ids::backLeftIn2,
                mc::ids::backLeftPwm, mc::inversions::backLeft,
                mc::angles::backLeft, mc::gains::backLeft};
static Motor bR{mc::ids::backRightIn1, mc::ids::backRightIn2,
                mc::ids::backRightPwm, mc::inversions::backRight,
                mc::angles::backRight, mc::gains::backRight};
static Motors motors(fL, fR, bL, bR);

static LineGuard lines;

constexpr float kSpeed = 120.0f;
constexpr uint32_t kStartDelayMS = 3000; // time to place the robot
constexpr uint32_t kBrakeMS = 300;       // active brake, then coast
constexpr uint32_t kLoopUs = 2000;       // 500 Hz line sampling
constexpr uint32_t kPrintMS = 100;

static bool stopped = false;
static uint32_t stopMS = 0;
static uint32_t lastLoopUs = 0;

void setup() {
    Serial.begin(115200);
    while (!Serial && millis() < kStartDelayMS) {
    }
    lines.init();
    motors.init();

    fL.setPWMFrequency(20000);
    fR.setPWMFrequency(20000);
    bL.setPWMFrequency(20000);
    bR.setPWMFrequency(20000);

    motors.coast();
    Serial.println("line_detection_v2: forward until a line, then stop");
    while (millis() < kStartDelayMS) {
    }
    lastLoopUs = micros();
}

void loop() {
    uint32_t nowUs = micros();
    if (nowUs - lastLoopUs < kLoopUs)
        return;
    lastLoopUs = nowUs;
    uint32_t now = millis();

    if (stopped) {
        if (now - stopMS > kBrakeMS)
            motors.coast();
        return;
    }

    lines.update(now);
    if (lines.any()) {
        motors.brake();
        stopped = true;
        stopMS = now;
        Serial.printf("[STOP] line=%s at %lu ms. Reset to run again\n",
                      lines.mask(), (unsigned long)now);
        return;
    }

    motors.move(0.0f, kSpeed, 0.0f);

    static uint32_t lastPrintMS = 0;
    if (now - lastPrintMS > kPrintMS) {
        lastPrintMS = now;
        Serial.printf("[RUN] line=%s spd=%.0f\n", lines.mask(), kSpeed);
    }
}
