/**
 * @file test_score_track.cpp
 *
 * @brief Rotate in place to aim at the blue goal (mirror camera, Serial2).
 *        - Blue goal NOT seen: hold the heading captured at power-on (0 deg).
 *        - Blue goal seen: face the center of the goal, as if shooting.
 *
 *        A single heading PID runs on the IMU yaw; the camera only moves the
 *        target. On every camera frame with the goal visible the target
 *        becomes the absolute heading of the goal (yaw - goalAngle), so the
 *        loop stays fast and smooth even with a slow/noisy camera.
 */

#include "BNO085.h"
#include "Camera.hpp"
#include "Motors.hpp"
#include "PIDController.h"
#include "constants/motorConstants.hpp"
#include "constants/pidConstants.hpp"
#include "helpers.h"
#include <Adafruit_BNO08x.h>
#include <Arduino.h>
#include <Wire.h>

namespace mc = motorConstants;
namespace pidc = pidConstants::heading;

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

static Adafruit_BNO08x native_bno_nav;
static BNO085 gyro(native_bno_nav, Wire, 0x4A, -1);

// enemyYellow = false -> camera.goalAngle is the BLUE goal
static Camera camera(Serial2, true, false);

constexpr float kMaxRot = 120.0f;
constexpr float kHoldDeadband = 1.0f;
constexpr float kGoalDeadband = 4.0f;
constexpr float kCamToImu = -1.0f;
constexpr float kTargetAlpha = 0.5f;
constexpr uint32_t kGoalLostMS = 300;
constexpr uint32_t kLoopUs = 10000;
constexpr uint32_t kStaleMs = 500;
constexpr uint32_t kPrintMS = 200;

enum class Mode { Hold, Goal };

static PIDController pid(pidc::kP, pidc::kI, pidc::kD);
static Mode mode = Mode::Hold;
static bool enabled = true;
static float homeYaw = 0.0f;
static float goalTarget = 0.0f;
static uint32_t lastFrame = 0;
static uint32_t lastGoalMS = 0;
static uint32_t lastLoopUs = 0;
static float lastYaw = 0.0f;
static uint32_t lastYawChangeMs = 0;

static void setMode(Mode m) {
    if (m == mode)
        return;
    mode = m;
    pid.reset();
    pid.setDeadband(m == Mode::Goal ? kGoalDeadband : kHoldDeadband);
}

void setup() {
    Serial.begin(115200);
    Wire.begin();
    camera.init(115200);
    motors.init();

    fL.setPWMFrequency(20000);
    fR.setPWMFrequency(20000);
    bL.setPWMFrequency(20000);
    bR.setPWMFrequency(20000);

    if (!gyro.init()) {
        Serial.println("test_score_track: BNO085 init FAILED");
        while (true) {
            motors.coast();
            delay(100);
        }
    }

    uint32_t start = millis();
    while (millis() - start < 1000)
        gyro.update();

    homeYaw = gyro.getYaw();
    lastYaw = homeYaw;
    lastYawChangeMs = millis();

    pid.setTarget(homeYaw);
    pid.setOutputLimit(kMaxRot);
    pid.setDeadband(kHoldDeadband);

    Serial.println("test_score_track: aim at blue goal, else hold 0 deg");
    lastLoopUs = micros();
}

void loop() {
    gyro.update();
    camera.read();

    float yaw = gyro.getYaw();

    if (camera.frameCount() != lastFrame) {
        lastFrame = camera.frameCount();
        if (camera.goalSeen) {
            float goalAng = wrap(camera.goalAngle, -180.0f, 180.0f);
            float target = wrap(yaw + kCamToImu * goalAng, -180.0f, 180.0f);
            if (mode == Mode::Goal) {
                float delta = wrap(target - goalTarget, -180.0f, 180.0f);
                target =
                    wrap(goalTarget + kTargetAlpha * delta, -180.0f, 180.0f);
            }
            goalTarget = target;
            lastGoalMS = millis();
        }
    }

    bool goalVisible = camera.fresh() && lastGoalMS != 0 &&
                       millis() - lastGoalMS < kGoalLostMS;
    setMode(goalVisible ? Mode::Goal : Mode::Hold);
    pid.setTarget(mode == Mode::Goal ? goalTarget : homeYaw);

    uint32_t now = micros();
    if (now - lastLoopUs < kLoopUs)
        return;
    float dt = (now - lastLoopUs) * 0.000001f;
    lastLoopUs = now;

    if (yaw != lastYaw) {
        lastYaw = yaw;
        lastYawChangeMs = millis();
    }

    float rot = 0.0f;
    if (enabled) {
        rot = pid.update(yaw, dt);
        if (rot != 0.0f && millis() - lastYawChangeMs > kStaleMs) {
            enabled = false;
            Serial.println("test_score_track: IMU stale, motors disabled");
        }
    }

    if (!enabled || rot == 0.0f)
        motors.coast();
    else
        motors.move(0.0f, 0.0f, rot);

    static uint32_t lastPrintMS = 0;
    if (millis() - lastPrintMS > kPrintMS) {
        lastPrintMS = millis();
        float yaw0 = wrap(yaw - homeYaw, -180.0f, 180.0f);
        float tgt0 = wrap(pid.getTarget() - homeYaw, -180.0f, 180.0f);
        if (!camera.fresh())
            Serial.print("[score] no cam | ");
        Serial.printf("%s yaw=%.1f target=%.1f err=%.1f rot=%.1f",
                      mode == Mode::Goal ? "GOAL" : "HOLD", yaw0, tgt0,
                      pid.getError(), rot);
        if (camera.goalSeen)
            Serial.printf(" goalAng=%.1f goalDist=%.1f", camera.goalAngle,
                          camera.goalDistance);
        Serial.println();
    }
}
