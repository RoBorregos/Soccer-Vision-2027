/**
 * @file striker-demo_v1.cpp
 *
 * @brief Striker demo v1: get behind the ball while facing the centre of the
 *        enemy goal, then push the ball into the goal.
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
#include <math.h>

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

// Enemy goal colour
constexpr bool kEnemyYellow = true;
static Camera mirrorCam(Serial2, true, kEnemyYellow);
static Camera frontCam(Serial1, false, kEnemyYellow);

constexpr float kCamToImu = -1.0f;

// ---- Heading control
constexpr float kMaxRot = 120.0f;
constexpr float kHeadingDeadband = 4.0f;
constexpr float kGoalAlpha = 0.5f;

// ---- Quadrants
constexpr float kFrontEnterDeg = 25.0f;
constexpr float kFrontExitDeg = 35.0f;
constexpr float kBackEnterDeg = 120.0f;
constexpr float kBackExitDeg = 105.0f;

// ---- Approach geometry
constexpr float kOrbitRadiusPx = 25.0f;
constexpr float kNearPx = 30.0f;
constexpr float kBehindPx = 20.0f; 

constexpr float kSlowPx = 40.0f;
constexpr float kAwayFactor = 1.5f;
constexpr float kSideMinOffsetDeg = 30.0f;
constexpr float kBackMinOffsetDeg = 70.0f;
constexpr float kMaxPushSteerDeg = 30.0f;

// ---- Push conditions
constexpr float kAimDeg = 10.0f;
constexpr float kAlignDeg = 10.0f;
constexpr float kFrontNearPx = 45.0f;
constexpr float kFrontCenterDeg = 15.0f;

// ---- Front camera model and fusion
constexpr float kFrontSign = -1.0f;     // to the mirror convention
constexpr float kFrontFocalPx = 230.0f; // QVGA focal length in pixels

constexpr float kFrontDyPx[] = {0.0f, 40.0f, 80.0f, 120.0f};
constexpr float kMirrorEqPx[] = {12.0f, 25.0f, 50.0f, 100.0f};
constexpr float kFuseMaxDiffDeg = 25.0f; // cameras disagree

// ---- Speeds
constexpr float kApproachMaxSpeed = 110.0f;
constexpr float kApproachMinSpeed = 70.0f;
constexpr float kOrbitSpeed = 80.0f;
constexpr float kPushSpeed = 140.0f;
constexpr float kBackoffSpeed = 110.0f;
constexpr float kAccelPerSec = 350.0f;

// ---- Timing
constexpr uint32_t kLoopUs = 10000;
constexpr uint32_t kFreshMS = 150; // a camera observation still counts as live
constexpr uint32_t kBallLostMS = 300;
constexpr uint32_t kGoalLostMS = 300;
constexpr uint32_t kBlindMemoryMS = 400;  // ball vanished while touching
constexpr uint32_t kNothingSeenMS = 1000; // then face the power-on heading
constexpr uint32_t kPushMaxMS = 2000;
constexpr uint32_t kBackoffMS = 400;
constexpr uint32_t kImuStaleMS = 500;  // no IMU sample
constexpr uint32_t kImuRetryMS = 1000; // re-init attempts while lost
constexpr uint32_t kStartDelayMS = 3000;
constexpr uint32_t kPrintMS = 200;

constexpr float kRadToDeg = 180.0f / (float)M_PI;

enum class State { kSearch, kApproach, kPush, kBackoff };
enum class Quadrant { kFront, kLeft, kRight, kBack };

// Last sighting of an object
struct Track {
    float heading = 0.0f;
    float distance = 0.0f;
    uint32_t seenMS = 0; // never seen
};

// Raw sighting from one camera (heading already absolute, distance in 
struct Obs {
    float heading = 0.0f;
    float distance = 0.0f;
    uint32_t ms = 0; // 0 = never seen
};

static PIDController pid(pidc::kP, pidc::kI, pidc::kD);

static State state = State::kSearch;
static Quadrant quadrant = Quadrant::kFront;
static float backSide = 1.0f;
static uint32_t stateStartMS = 0;

static Track ball, goal;
static Obs mirrorBall, mirrorGoal, frontBall, frontGoal;
static char ballSrc = '-', goalSrc = '-';
static float frontDy = 0.0f;
static uint32_t lastMirrorFrame = 0;
static uint32_t lastFrontFrame = 0;
static uint32_t nearAlignedMS = 0;
static uint32_t ballAwayMS = 0; 
static uint32_t frontNearMS = 0;
static uint32_t anySeenMS = 0;
static float homeYaw = 0.0f;

static uint32_t lastLoopUs = 0;
static float yawOffset = 0.0f;
static float lastGoodYaw = 0.0f;
static bool imuLost = false;
static uint32_t lastImuRetryMS = 0;
static float currentSpeed = 0.0f;

static float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static float wrap180(float deg) { return wrap(deg, -180.0f, 180.0f); }

static bool recent(uint32_t eventMS, uint32_t windowMS, uint32_t now) {
    return eventMS != 0 && now - eventMS < windowMS;
}

// Robot-relative angle
static float relAngle(float heading, float yaw) {
    return kCamToImu * wrap180(heading - yaw);
}

// Ball angle measured from the goal direction
static float ballFromGoal() {
    return kCamToImu * wrap180(ball.heading - goal.heading);
}

static const char *stateName(State s) {
    switch (s) {
    case State::kSearch:
        return "SEARCH";
    case State::kApproach:
        return "APPROACH";
    case State::kPush:
        return "PUSH";
    case State::kBackoff:
        return "BACKOFF";
    }
    return "?";
}

static const char *quadrantName(Quadrant q) {
    switch (q) {
    case Quadrant::kFront:
        return "FRONT";
    case Quadrant::kLeft:
        return "LEFT";
    case Quadrant::kRight:
        return "RIGHT";
    case Quadrant::kBack:
        return "BACK";
    }
    return "?";
}

static void setState(State s, uint32_t now) {
    if (s == state)
        return;
    Serial.printf("[state] %s -> %s\n", stateName(state), stateName(s));
    state = s;
    stateStartMS = now;
}

// Front camera (dist, ang)
static float frontBearing(float dist, float ang, float *dy) {
    float a = ang / kRadToDeg;
    float dx = dist * sinf(a);
    *dy = dist * cosf(a);
    return kFrontSign * atanf(dx / kFrontFocalPx) * kRadToDeg;
}

// Linear interpolation on the front dy
static float frontToMirrorPx(float dy) {
    constexpr size_t n = sizeof(kFrontDyPx) / sizeof(kFrontDyPx[0]);
    if (dy <= kFrontDyPx[0])
        return kMirrorEqPx[0];
    for (size_t i = 1; i < n; i++) {
        if (dy <= kFrontDyPx[i]) {
            float t =
                (dy - kFrontDyPx[i - 1]) / (kFrontDyPx[i] - kFrontDyPx[i - 1]);
            return kMirrorEqPx[i - 1] +
                   t * (kMirrorEqPx[i] - kMirrorEqPx[i - 1]);
        }
    }
    return kMirrorEqPx[n - 1];
}

static void readCameras(float yaw, uint32_t now) {
    mirrorCam.read();
    frontCam.read();

    if (mirrorCam.frameCount() != lastMirrorFrame) {
        lastMirrorFrame = mirrorCam.frameCount();
        if (mirrorCam.ballSeen || mirrorCam.goalSeen)
            anySeenMS = now;

        if (mirrorCam.goalSeen) {
            mirrorGoal.heading = wrap180(yaw + kCamToImu * mirrorCam.goalAngle);
            mirrorGoal.distance = mirrorCam.goalDistance;
            mirrorGoal.ms = now;
        }
        if (mirrorCam.ballSeen) {
            mirrorBall.heading = wrap180(yaw + kCamToImu * mirrorCam.ballAngle);
            mirrorBall.distance = mirrorCam.ballDistance;
            mirrorBall.ms = now;
        }
    }

    if (frontCam.frameCount() != lastFrontFrame) {
        lastFrontFrame = frontCam.frameCount();
        if (frontCam.ballSeen || frontCam.goalSeen)
            anySeenMS = now;

        float dy;
        if (frontCam.goalSeen) {
            float bearing =
                frontBearing(frontCam.goalDistance, frontCam.goalAngle, &dy);
            frontGoal.heading = wrap180(yaw + kCamToImu * bearing);
            frontGoal.distance = 0.0f; // unused for the goal
            frontGoal.ms = now;
        }
        if (frontCam.ballSeen) {
            float bearing =
                frontBearing(frontCam.ballDistance, frontCam.ballAngle, &dy);
            frontBall.heading = wrap180(yaw + kCamToImu * bearing);
            frontBall.distance = frontToMirrorPx(dy);
            frontBall.ms = now;
            frontDy = dy;

            if (frontCam.ballDistance < kFrontNearPx &&
                fabsf(frontCam.ballAngle) < kFrontCenterDeg)
                frontNearMS = now;
        }
    }
}

// Front camera first
static const Obs &pickObs(const Obs &front, const Obs &mirror, uint32_t now,
                          char *src) {
    bool f = recent(front.ms, kFreshMS, now);
    bool m = recent(mirror.ms, kFreshMS, now);
    if (f && (!m || fabsf(wrap180(front.heading - mirror.heading)) <
                        kFuseMaxDiffDeg)) {
        *src = 'F';
        return front;
    }
    if (m) {
        *src = 'M';
        return mirror;
    }
    *src = '-';
    return front.ms > mirror.ms ? front : mirror;
}

static void fuseCameras(uint32_t now) {
    const Obs &g = pickObs(frontGoal, mirrorGoal, now, &goalSrc);
    if (g.ms != 0 && g.ms != goal.seenMS) {
        float target = g.heading;
        if (recent(goal.seenMS, kGoalLostMS, now))
            target = wrap180(goal.heading +
                             kGoalAlpha * wrap180(target - goal.heading));
        goal.heading = target;
        goal.seenMS = g.ms;
    }

    const Obs &b = pickObs(frontBall, mirrorBall, now, &ballSrc);
    if (b.ms != 0 && b.ms != ball.seenMS) {
        ball.heading = b.heading;
        // Thresholds are in mirror px: prefer its distance while it is live
        ball.distance = recent(mirrorBall.ms, kFreshMS, now)
                            ? mirrorBall.distance
                            : b.distance;
        ball.seenMS = b.ms;

        float phi = fabsf(ballFromGoal());
        if (ball.distance < kNearPx && phi < kAlignDeg) {
            nearAlignedMS = b.ms;
        } else if (ball.distance > kNearPx * kAwayFactor ||
                   phi > kFrontExitDeg) {
            nearAlignedMS = 0;
            ballAwayMS = b.ms;
        }
    }
}

static void updateQuadrant(float phi) {
    float a = fabsf(phi);
    switch (quadrant) {
    case Quadrant::kFront:
        if (a <= kFrontExitDeg)
            return;
        break;
    case Quadrant::kBack:
        if (a >= kBackExitDeg)
            return;
        break;
    default:
        break;
    }

    if (a < kFrontEnterDeg) {
        quadrant = Quadrant::kFront;
    } else if (a > kBackEnterDeg) {
        if (quadrant != Quadrant::kBack)
            backSide = phi >= 0.0f ? 1.0f : -1.0f;
        quadrant = Quadrant::kBack;
    } else {
        quadrant = phi > 0.0f ? Quadrant::kLeft : Quadrant::kRight;
    }
}

static float tangentOffset(float distPx) {
    if (distPx <= kOrbitRadiusPx)
        return 90.0f;
    return asinf(kOrbitRadiusPx / distPx) * kRadToDeg;
}

static void behindPoint(float ballRel, float goalRel, float *x, float *y) {
    float b = ballRel / kRadToDeg;
    float g = goalRel / kRadToDeg;
    *x = ball.distance * cosf(b) - kBehindPx * cosf(g);
    *y = ball.distance * sinf(b) - kBehindPx * sinf(g);
}

static float approachDirection(float ballRel, float goalRel) {
    float offset = tangentOffset(ball.distance);
    switch (quadrant) {
    case Quadrant::kFront: {
        float x, y;
        behindPoint(ballRel, goalRel, &x, &y);
        return atan2f(y, x) * kRadToDeg;
    }
    case Quadrant::kLeft:
        return ballRel + fmaxf(kSideMinOffsetDeg, offset);
    case Quadrant::kRight:
        return ballRel - fmaxf(kSideMinOffsetDeg, offset);
    case Quadrant::kBack:
        return ballRel + backSide * fmaxf(kBackMinOffsetDeg, offset);
    }
    return ballRel;
}

static float approachSpeed(float ballRel, float goalRel) {
    if (quadrant != Quadrant::kFront)
        return kOrbitSpeed;
    float x, y;
    behindPoint(ballRel, goalRel, &x, &y);
    float t = clampf(hypotf(x, y) / kSlowPx, 0.0f, 1.0f);
    return kApproachMinSpeed + (kApproachMaxSpeed - kApproachMinSpeed) * t;
}

static void rampSpeed(float target, float dt) {
    float step = kAccelPerSec * dt;
    if (currentSpeed < target)
        currentSpeed = fminf(target, currentSpeed + step);
    else
        currentSpeed = fmaxf(target, currentSpeed - step);
}

void setup() {
    Serial.begin(115200);
    Wire.begin();
    mirrorCam.init(115200);
    frontCam.init(115200);
    motors.init();

    fL.setPWMFrequency(20000);
    fR.setPWMFrequency(20000);
    bL.setPWMFrequency(20000);
    bR.setPWMFrequency(20000);

    if (!gyro.init()) {
        Serial.println("striker-demo_v1: BNO085 init FAILED");
        while (true) {
            motors.coast();
            delay(100);
        }
    }

    uint32_t start = millis();
    while (millis() - start < kStartDelayMS)
        gyro.update();

    homeYaw = gyro.getYaw();
    goal.heading = homeYaw;
    lastGoodYaw = homeYaw;

    pid.setTarget(homeYaw);
    pid.setOutputLimit(kMaxRot);
    pid.setDeadband(kHeadingDeadband);

    Serial.println("striker-demo_v1: get behind the ball, aim, push");
    stateStartMS = millis();
    lastLoopUs = micros();
}

void loop() {
    gyro.update();
    uint32_t now = millis();

    if (now - gyro.lastSampleMS() >= kImuStaleMS) {
        if (!imuLost) {
            imuLost = true;
            lastImuRetryMS = now;
            Serial.println("striker-demo_v1: IMU lost, coasting and retrying");
        }
        if (now - lastImuRetryMS >= kImuRetryMS) {
            lastImuRetryMS = now;
            gyro.reinit();
        }
        motors.coast();
        currentSpeed = 0.0f;
        return;
    }
    if (imuLost) {
        imuLost = false;
        yawOffset = wrap180(lastGoodYaw - gyro.getYaw());
        pid.reset();
        lastLoopUs = micros();
        Serial.printf(
            "striker-demo_v1: IMU back (resets=%lu), yaw re-anchored\n",
            (unsigned long)gyro.resetCount());
    }
    float yaw = wrap180(gyro.getYaw() + yawOffset);
    lastGoodYaw = yaw;

    readCameras(yaw, now);

    // 100 Hz
    uint32_t nowUs = micros();
    if (nowUs - lastLoopUs < kLoopUs)
        return;
    float dt = (nowUs - lastLoopUs) * 0.000001f;
    lastLoopUs = nowUs;

    // ---- Perception
    fuseCameras(now);

    if (!recent(anySeenMS, kNothingSeenMS, now))
        goal.heading = homeYaw;

    bool ballVisible = recent(ball.seenMS, kBallLostMS, now);
    bool goalVisible = recent(goal.seenMS, kGoalLostMS, now);
    bool frontNear = recent(frontNearMS, kBallLostMS, now);
    bool blindHint = recent(nearAlignedMS, kBlindMemoryMS, now);
    bool ballAtFront = frontNear || blindHint;

    float goalRel = relAngle(goal.heading, yaw);
    float ballRel = relAngle(ball.heading, yaw);
    float phi = ballFromGoal();
    if (ballVisible)
        updateQuadrant(phi);

    bool aimed = goalVisible && fabsf(goalRel) < kAimDeg;

    // ---- Decision
    switch (state) {
    case State::kSearch:
        if (ballVisible)
            setState(State::kApproach, now);
        break;

    case State::kApproach:
        if (aimed && ballAtFront)
            setState(State::kPush, now);
        else if (!ballVisible && !ballAtFront)
            setState(State::kSearch, now);
        break;

    case State::kPush:
        if (!goalVisible || ballAwayMS > stateStartMS)
            setState(State::kApproach, now);
        else if (now - stateStartMS > kPushMaxMS)
            setState(State::kBackoff, now);
        break;

    case State::kBackoff:
        if (now - stateStartMS > kBackoffMS)
            setState(State::kSearch, now);
        break;
    }

    // ---- Action
    pid.setTarget(goal.heading);
    float rot = pid.update(yaw, dt);

    float dir = 0.0f;
    float targetSpeed = 0.0f;
    switch (state) {
    case State::kSearch:
        break;
    case State::kApproach:
        dir = approachDirection(ballRel, goalRel);
        targetSpeed = approachSpeed(ballRel, goalRel);
        break;
    case State::kPush:
        dir = clampf(goalRel, -kMaxPushSteerDeg, kMaxPushSteerDeg);
        targetSpeed = kPushSpeed;
        break;
    case State::kBackoff:
        dir = 180.0f;
        targetSpeed = kBackoffSpeed;
        break;
    }
    dir = wrap180(dir);
    rampSpeed(targetSpeed, dt);

    if (currentSpeed < 1.0f && rot == 0.0f)
        motors.coast();
    else
        motors.move(dir, currentSpeed, rot);

    static uint32_t lastPrintMS = 0;
    if (now - lastPrintMS > kPrintMS) {
        lastPrintMS = now;
        Serial.printf(
            "[%s|%s] ball=%s%c rel=%.0f d=%.0f phi=%.0f | goal=%s%c "
            "rel=%.0f | front=%d blind=%d | dir=%.0f spd=%.0f "
            "rot=%.0f | cal: fRel=%.0f mRel=%.0f fdy=%.0f md=%.0f\n",
            stateName(state), quadrantName(quadrant), ballVisible ? "Y" : "n",
            ballSrc, ballRel, ball.distance, phi, goalVisible ? "Y" : "n",
            goalSrc, goalRel, frontNear, blindHint, dir, currentSpeed, rot,
            relAngle(frontBall.heading, yaw), relAngle(mirrorBall.heading, yaw),
            frontDy, mirrorBall.distance);
    }
}