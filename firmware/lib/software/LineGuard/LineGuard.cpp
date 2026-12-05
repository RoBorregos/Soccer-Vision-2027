/**
 * @file LineGuard.cpp
 *
 * @brief PhotoMux based line keeper (see LineGuard.h)
 */

#include "LineGuard.h"
#include "../../../include/constants/photoMuxConstants.hpp"
#include <Arduino.h>
#include <math.h>

namespace pmc = photoMuxConstants;

namespace {
constexpr float kDegToRad = (float)M_PI / 180.0f;
constexpr float kRadToDeg = 180.0f / (float)M_PI;

// Robot frame direction of each Side (FRONT, LEFT, RIGHT, BACK)
constexpr float kSideDeg[] = {0.0f, -90.0f, 90.0f, 180.0f};
constexpr uint8_t kOpposite[] = {BACK, RIGHT, LEFT, FRONT};
constexpr char kSideChar[] = {'F', 'L', 'R', 'B'};

template <size_t N>
void configure(PhotoMux &mux, Side side, const PhotoMux::Sensor (&map)[N],
               int minThreshold, int maxThreshold) {
    mux.configureSide(side, map, N);
    mux.setThresholdRange(side, minThreshold, maxThreshold);
}
} // namespace

LineGuard::LineGuard() : mux_(pmc::ids::selectPins, pmc::ids::muxPins) {}

void LineGuard::init() {
    mux_.begin();
    analogReadResolution(pmc::guard::kAdcBits);

    configure(mux_, FRONT, pmc::sensors::front, pmc::ids::FRONT_THRESHOLD_MIN,
              pmc::ids::FRONT_THRESHOLD_MAX);
    configure(mux_, LEFT, pmc::sensors::left, pmc::ids::LEFT_THRESHOLD_MIN,
              pmc::ids::LEFT_THRESHOLD_MAX);
    configure(mux_, RIGHT, pmc::sensors::right, pmc::ids::RIGHT_THRESHOLD_MIN,
              pmc::ids::RIGHT_THRESHOLD_MAX);
    configure(mux_, BACK, pmc::sensors::back, pmc::ids::BACK_THRESHOLD_MIN,
              pmc::ids::BACK_THRESHOLD_MAX);
}

void LineGuard::update(uint32_t nowMS) {
    for (uint8_t i = 0; i < kSides; i++) {
        // 2027 PhotoMux: isLineDetected() is true over green, false on white
        if (!mux_.isLineDetected(static_cast<Side>(i)))
            lastSeenMS_[i] = nowMS;

        active_[i] =
            lastSeenMS_[i] != 0 && nowMS - lastSeenMS_[i] < pmc::guard::kHoldMS;
        mask_[i] = active_[i] ? kSideChar[i] : '.';
    }
}

bool LineGuard::at(Side side) const { return active_[side]; }

bool LineGuard::any() const {
    for (uint8_t i = 0; i < kSides; i++) {
        if (active_[i])
            return true;
    }
    return false;
}

void LineGuard::filter(float *dirDeg, float *speed) const {
    if (!any())
        return;

    float x = *speed * cosf(*dirDeg * kDegToRad); // forward
    float y = *speed * sinf(*dirDeg * kDegToRad); // right

    for (uint8_t i = 0; i < kSides; i++) {
        if (!active_[i])
            continue;
        float ux = cosf(kSideDeg[i] * kDegToRad);
        float uy = sinf(kSideDeg[i] * kDegToRad);

        // Never move towards the line
        float towards = x * ux + y * uy;
        if (towards > 0.0f) {
            x -= towards * ux;
            y -= towards * uy;
            towards = 0.0f;
        }

        // Leave it at kEscapeSpeed at least, unless the opposite side is
        // also on a line (robot straddling): then only block that axis
        if (active_[kOpposite[i]])
            continue;
        float away = -towards;
        if (away < pmc::guard::kEscapeSpeed) {
            x -= (pmc::guard::kEscapeSpeed - away) * ux;
            y -= (pmc::guard::kEscapeSpeed - away) * uy;
        }
    }

    *speed = hypotf(x, y);
    *dirDeg = atan2f(y, x) * kRadToDeg;
}
