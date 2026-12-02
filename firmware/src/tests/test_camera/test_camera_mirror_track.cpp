/**
 * @file test_camera_mirror_track.cpp
 *
 * @brief Mirror (omni) camera on Serial2: the robot rotates in place to face
 *        the ball. Ball angle is in [-180, 180] (0 = front), so it turns the
 *        short way even when the ball is behind. Stops inside +/-7 deg.
 */

#include "Camera.hpp"
#include "Motors.hpp"
#include "PIDController.h"
#include "constants/motorConstants.hpp"
#include "constants/pidConstants.hpp"
#include <Arduino.h>

namespace mc = motorConstants;
namespace pidc = pidConstants::ballTracking;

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

static Camera camera(Serial2, true);

constexpr float kDeadband = 10.0f; // allowed error (deg)
constexpr float kMinRot = 35.0f;
constexpr float kMaxRot = 120.0f;
// Flip the sign (+1 / -1) if the robot turns away from the ball
constexpr float kRotSign = 1.0f;
constexpr uint32_t kLostMS = 250;
constexpr uint32_t kPrintMS = 200;

static PIDController pid(pidc::kP, pidc::kI, pidc::kD);

static uint32_t lastFrame = 0;
static uint32_t lastFrameMS = 0;
static uint32_t lastSeenMS = 0;
static float rot = 0.0f;
static float lastDt = 0.0f;

void setup() {
    Serial.begin(115200);
    camera.init(115200);
    motors.init();

    pid.setTarget(0.0f); // ball in front
    pid.setOutputLimit(kMaxRot);
    pid.setMinOutput(kMinRot);
    pid.setDeadband(kDeadband);

    Serial.println("test_camera_mirror_track: mirror camera on Serial2");
    delay(3000);
}

void loop() {
    camera.read();

    if (camera.frameCount() != lastFrame) {
        lastFrame = camera.frameCount();
        uint32_t frameMS = camera.lastUpdateMS();
        lastDt = (frameMS - lastFrameMS) * 0.001f;
        lastFrameMS = frameMS;

        if (camera.ballSeen) {
            lastSeenMS = millis();
            rot = pid.update(camera.ballAngle, lastDt);
        }
    }

    bool lost = millis() - lastSeenMS > kLostMS;
    bool aligned = !lost && rot == 0.0f;

    static uint32_t lastPrintMS = 0;
    if (millis() - lastPrintMS > kPrintMS) {
        lastPrintMS = millis();
        if (!camera.fresh())
            Serial.println("[mirror] no data on Serial2");
        else if (lost)
            Serial.println("[mirror] data OK, ball not seen");
        else
            Serial.printf("[mirror] %s ball dist=%.1f ang=%.1f rot=%.1f "
                          "dt=%.0fms\n",
                          aligned ? "ALIGNED" : "TURNING", camera.ballDistance,
                          camera.ballAngle, rot, lastDt * 1000.0f);
    }

    if (lost) {
        pid.reset();
        rot = 0.0f;
        motors.coast();
        return;
    }

    if (aligned) {
        motors.coast();
        return;
    }

    motors.move(0.0f, 0.0f, kRotSign * rot);
}
