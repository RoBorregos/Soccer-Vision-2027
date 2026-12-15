/**
 * @file line_detection.cpp
 *
 * @brief line detection
 */

#include "BNO085.h"
#include "IMUInterface.h"
#include "PhotoMux.h"
#include "constants/motorConstants.hpp"
#include "constants/photoMuxConstants.hpp"
#include "motors/Motors.hpp"
#include <Arduino.h>
#include <Wire.h>
#include <hardware.h>

extern class Adafruit_BNO08x native_bno_nav;
BNO085 gyro(native_bno_nav, Wire, 0x4A, -1);

namespace pmc = photoMuxConstants;
namespace mc = motorConstants;

PhotoMux phototransistors(pmc::ids::selectPins, pmc::ids::muxPins);
PhotoMux::Sensor front[8] = {{0, 0}, {0, 1}, {0, 2}, {0, 3},
                             {0, 4}, {0, 5}, {0, 6}, {0, 7}};

PhotoMux::Sensor back[6] = {{2, 0}, {2, 1}, {2, 2}, {2, 4}, {2, 6}, {2, 7}};

PhotoMux::Sensor right[7] = {{1, 0}, {1, 1}, {1, 3}, {1, 4}, {1, 5}, {1, 7}};

PhotoMux::Sensor left[7] = {{3, 0}, {3, 1}, {3, 2}, {3, 4},
                            {3, 5}, {3, 6}, {3, 7}};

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

constexpr float kSpeed = 140.0f;
constexpr float kRotation = 100.0f;
constexpr uint32_t kMoveMS = 1500;

static void hold(float degree, float speed, float rotation, uint32_t ms) {
    motors.move(degree, speed, rotation);
    delay(ms);
    motors.coast();
}

void setup() {
    Serial.begin(115200);
    while (!Serial && millis() < 3000) {
    }
    phototransistors.begin();
    analogReadResolution(12);
    phototransistors.configureSide(FRONT, front, 8);
    phototransistors.configureSide(BACK, back, 6);
    phototransistors.configureSide(LEFT, left, 7);
    phototransistors.configureSide(RIGHT, right, 6);

    phototransistors.setThresholdRange(FRONT, pmc::ids::FRONT_THRESHOLD_MIN,
                                       pmc::ids::FRONT_THRESHOLD_MAX);
    phototransistors.setThresholdRange(LEFT, pmc::ids::LEFT_THRESHOLD_MIN,
                                       pmc::ids::LEFT_THRESHOLD_MAX);
    phototransistors.setThresholdRange(RIGHT, pmc::ids::RIGHT_THRESHOLD_MIN,
                                       pmc::ids::RIGHT_THRESHOLD_MAX);
    phototransistors.setThresholdRange(BACK, pmc::ids::BACK_THRESHOLD_MIN,
                                       pmc::ids::BACK_THRESHOLD_MAX);
    motors.init();

    fL.setPWMFrequency(20000);
    fR.setPWMFrequency(20000);
    bL.setPWMFrequency(20000);
    bR.setPWMFrequency(20000);
}

void loop() {
    // One By One
    // oneByOne();

    // Rotate
    // hold(0, 0, kRotation, kMoveMS);

    // Foward
    if (phototransistors.isLineDetected(FRONT) ||
        phototransistors.isLineDetected(BACK) ||
        phototransistors.isLineDetected(LEFT)) {
        motors.coast();
    } else {
        motors.move(0, kSpeed, 0);
    }

    // Right
    // hold(90,kSpeed,0,kMoveMS);

    // Backwards
    // hold(180,kSpeed,0,kMoveMS);

    // Left
    // hold(270,kSpeed,0,kMoveMS);
}