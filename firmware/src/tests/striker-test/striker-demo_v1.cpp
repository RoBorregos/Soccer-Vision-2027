/**
 * @file striker-demo_v1.cpp
 *
 * @brief Striker demo v1: get behind the ball while facing the centre of the
 *        enemy goal, then push the ball into the goal.
 *
 * Sensors
 *  - Mirror (omni) camera, Serial2: ball and goal angles in [-180, 180],
 *    0 = front, + = left. Distances are image pixels (valid ~10..100 px).
 *    The ball disappears when it touches the robot (inside the robot radius).
 *  - Frontal camera, Serial1: confirms the ball right in front of the robot,
 *    covering part of the mirror blind zone.
 *  - BNO085: every camera frame is converted into an absolute IMU heading, so
 *    the 100 Hz control loop does not wait for the (slower) cameras.
 *
 * Behaviour
 *  - SEARCH:   no ball -> no translation, keep facing the goal. If no camera
 *              sees anything for 1 s, face the power-on heading (0 deg).
 *  - APPROACH: always face the goal centre (or its last known heading when it
 *              is not visible). Translation depends on the quadrant of the
 *              ball measured from the goal direction, phi = ball - goal:
 *                FRONT  ball between robot and goal: drive to a point just
 *                       behind the ball on the goal-ball line (aligns
 *                       sideways when close, without touching the ball).
 *                LEFT / RIGHT  orbit tangentially to reach the back of the
 *                       ball.
 *                BACK   ball behind the robot: go around it on a latched side.
 *  - PUSH:     goal seen and centred + ball close and aligned (or it just
 *              vanished into the blind zone, or the front camera sees it) ->
 *              drive straight into the goal. Never starts without the goal.
 *  - BACKOFF:  after a push timeout, reverse briefly to release the ball.
 *
 * Every *Px / speed constant below must be calibrated on the field.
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

// Enemy goal colour: true -> yellow, false -> blue
constexpr bool kEnemyYellow = true;
static Camera mirrorCam(Serial2, true, kEnemyYellow);
static Camera frontCam(Serial1, false, kEnemyYellow);

// ---- Sign conventions (validated in test_score_track / test_camera_ball_v2)
// Absolute heading of an object seen at mirror angle a: yaw + kCamToImu * a
constexpr float kCamToImu = -1.0f;

// ---- Heading control
constexpr float kMaxRot = 120.0f;
constexpr float kHeadingDeadband = 4.0f;
constexpr float kGoalAlpha = 0.5f; // low-pass on the goal heading per frame

// ---- Quadrants, phi = ball - goal (deg). Enter/exit pairs give hysteresis.
constexpr float kFrontEnterDeg = 25.0f;
constexpr float kFrontExitDeg = 35.0f;
constexpr float kBackEnterDeg = 120.0f;
constexpr float kBackExitDeg = 105.0f;

// ---- Approach geometry (mirror pixels)
constexpr float kOrbitRadiusPx = 25.0f; // keep-out circle around the ball
constexpr float kNearPx = 30.0f;        // ball "close" to the robot
constexpr float kBehindPx = 20.0f;  // FRONT target: this far behind the ball,
                                    // on the goal-ball line (< kNearPx)
constexpr float kSlowPx = 40.0f;    // full approach speed beyond this from it
constexpr float kAwayFactor = 1.5f; // ball farther than kNearPx * this
constexpr float kSideMinOffsetDeg = 30.0f;
constexpr float kBackMinOffsetDeg = 70.0f;
constexpr float kMaxPushSteerDeg = 30.0f;

// ---- Push conditions
constexpr float kAimDeg = 10.0f;      // robot facing the goal centre
constexpr float kAlignDeg = 10.0f;    // ball on the goal-ball line
constexpr float kFrontNearPx = 45.0f; // front camera (test_camera_ball_v2)
constexpr float kFrontCenterDeg = 15.0f;

// ---- Speeds (PWM 0..255)
constexpr float kApproachMaxSpeed = 150.0f;
constexpr float kApproachMinSpeed = 80.0f;
constexpr float kOrbitSpeed = 130.0f;
constexpr float kPushSpeed = 200.0f;
constexpr float kBackoffSpeed = 110.0f;
constexpr float kAccelPerSec = 400.0f;

// ---- Timing
constexpr uint32_t kLoopUs = 10000;
constexpr uint32_t kBallLostMS = 300;
constexpr uint32_t kGoalLostMS = 300;
constexpr uint32_t kBlindMemoryMS = 400;  // ball vanished while touching
constexpr uint32_t kNothingSeenMS = 1000; // then face the power-on heading
constexpr uint32_t kPushMaxMS = 2000;
constexpr uint32_t kBackoffMS = 400;
constexpr uint32_t kImuStaleMS = 500;
constexpr uint32_t kStartDelayMS = 3000;
constexpr uint32_t kPrintMS = 200;

constexpr float kRadToDeg = 180.0f / (float)M_PI;

enum class State { kSearch, kApproach, kPush, kBackoff };
enum class Quadrant { kFront, kLeft, kRight, kBack };

// Last sighting of an object, stored as an absolute IMU heading
struct Track {
    float heading = 0.0f;
    float distance = 0.0f;
    uint32_t seenMS = 0; // 0 = never seen
};

static PIDController pid(pidc::kP, pidc::kI, pidc::kD);

static State state = State::kSearch;
static Quadrant quadrant = Quadrant::kFront;
static float backSide = 1.0f; // latched orbit side while in BACK
static uint32_t stateStartMS = 0;

static Track ball, goal;
static uint32_t lastMirrorFrame = 0;
static uint32_t lastFrontFrame = 0;
static uint32_t nearAlignedMS = 0; // mirror: ball close and on the goal line
static uint32_t ballAwayMS = 0;    // mirror: ball clearly off the goal line
static uint32_t frontNearMS = 0;   // front camera: ball close and centred
static uint32_t anySeenMS = 0;     // any camera saw the ball or the goal
static float homeYaw = 0.0f;       // power-on heading (facing enemy goal)

static bool enabled = true;
static uint32_t lastLoopUs = 0;
static float lastYaw = 0.0f;
static uint32_t lastYawChangeMS = 0;
static float currentSpeed = 0.0f;

static float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static float wrap180(float deg) { return wrap(deg, -180.0f, 180.0f); }

static bool recent(uint32_t eventMS, uint32_t windowMS, uint32_t now) {
    return eventMS != 0 && now - eventMS < windowMS;
}

// Robot-relative angle (mirror convention, + left) of an absolute heading
static float relAngle(float heading, float yaw) {
    return kCamToImu * wrap180(heading - yaw);
}

// Ball angle measured from the goal direction (independent of the yaw)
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

static void readCameras(float yaw, uint32_t now) {
    mirrorCam.read();
    frontCam.read();

    if (mirrorCam.frameCount() != lastMirrorFrame) {
        lastMirrorFrame = mirrorCam.frameCount();
        if (mirrorCam.ballSeen || mirrorCam.goalSeen)
            anySeenMS = now;

        if (mirrorCam.goalSeen) {
            float target = wrap180(yaw + kCamToImu * mirrorCam.goalAngle);
            if (recent(goal.seenMS, kGoalLostMS, now)) {
                float delta = wrap180(target - goal.heading);
                target = wrap180(goal.heading + kGoalAlpha * delta);
            }
            goal.heading = target;
            goal.distance = mirrorCam.goalDistance;
            goal.seenMS = now;
        }

        if (mirrorCam.ballSeen) {
            ball.heading = wrap180(yaw + kCamToImu * mirrorCam.ballAngle);
            ball.distance = mirrorCam.ballDistance;
            ball.seenMS = now;

            float phi = fabsf(ballFromGoal());
            if (ball.distance < kNearPx && phi < kAlignDeg) {
                nearAlignedMS = now;
            } else if (ball.distance > kNearPx * kAwayFactor ||
                       phi > kFrontExitDeg) {
                nearAlignedMS = 0;
                ballAwayMS = now;
            }
        }
    }

    if (frontCam.frameCount() != lastFrontFrame) {
        lastFrontFrame = frontCam.frameCount();
        if (frontCam.ballSeen || frontCam.goalSeen)
            anySeenMS = now;
        if (frontCam.ballSeen && frontCam.ballDistance < kFrontNearPx &&
            fabsf(frontCam.ballAngle) < kFrontCenterDeg)
            frontNearMS = now;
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

// Angle (deg) to pass tangentially to a circle of kOrbitRadiusPx on the ball
static float tangentOffset(float distPx) {
    if (distPx <= kOrbitRadiusPx)
        return 90.0f;
    return asinf(kOrbitRadiusPx / distPx) * kRadToDeg;
}

// Point kBehindPx behind the ball on the goal-ball line, in the robot frame
// (x = front, y = left). Driving to it slides the robot onto the line
// sideways when it is already close, instead of hitting the ball off-axis.
static void behindPoint(float ballRel, float goalRel, float *x, float *y) {
    float b = ballRel / kRadToDeg;
    float g = goalRel / kRadToDeg;
    *x = ball.distance * cosf(b) - kBehindPx * cosf(g);
    *y = ball.distance * sinf(b) - kBehindPx * sinf(g);
}

// Drive direction (move() convention: 0 = front, + = left)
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

    // Let the IMU settle; the robot must start facing the enemy goal
    uint32_t start = millis();
    while (millis() - start < kStartDelayMS)
        gyro.update();

    homeYaw = gyro.getYaw();
    goal.heading = homeYaw; // IMU memory until the goal is seen
    lastYaw = homeYaw;
    lastYawChangeMS = millis();

    pid.setTarget(homeYaw);
    pid.setOutputLimit(kMaxRot);
    pid.setDeadband(kHeadingDeadband);

    Serial.println("striker-demo_v1: get behind the ball, aim, push");
    stateStartMS = millis();
    lastLoopUs = micros();
}

void loop() {
    gyro.update();
    float yaw = gyro.getYaw();
    uint32_t now = millis();
    readCameras(yaw, now);

    uint32_t nowUs = micros();
    if (nowUs - lastLoopUs < kLoopUs)
        return;
    float dt = (nowUs - lastLoopUs) * 0.000001f;
    lastLoopUs = nowUs;

    if (yaw != lastYaw) {
        lastYaw = yaw;
        lastYawChangeMS = now;
    }

    // ---- Perception
    // Nothing seen for a while: forget the goal memory, face power-on heading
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

    // ---- Action: heading always towards the goal (or its last heading)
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

    // ---- Safety: frozen IMU while trying to turn -> stop for good
    if (enabled && rot != 0.0f && now - lastYawChangeMS > kImuStaleMS) {
        enabled = false;
        Serial.println("striker-demo_v1: IMU stale, motors disabled");
    }

    if (!enabled || (currentSpeed < 1.0f && rot == 0.0f))
        motors.coast();
    else
        motors.move(dir, currentSpeed, rot);

    static uint32_t lastPrintMS = 0;
    if (now - lastPrintMS > kPrintMS) {
        lastPrintMS = now;
        Serial.printf("[%s|%s] ball=%s rel=%.0f d=%.0f phi=%.0f | goal=%s "
                      "rel=%.0f | front=%d blind=%d | dir=%.0f spd=%.0f "
                      "rot=%.0f\n",
                      stateName(state), quadrantName(quadrant),
                      ballVisible ? "Y" : "n", ballRel, ball.distance, phi,
                      goalVisible ? "Y" : "n", goalRel, frontNear, blindHint,
                      dir, currentSpeed, rot);
    }
}
