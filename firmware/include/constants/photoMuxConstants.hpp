#pragma once

#include "PhotoMux.h"
#include <Arduino.h>
#include <stdint.h>

namespace photoMuxConstants {
namespace ids {
constexpr uint8_t selectPins[3] = {16, 15, 14};
constexpr uint8_t muxPins[4] = {A6, A7, A9, A14};

// Thresholds para detección de línea
const int LEFT_THRESHOLD_MIN = 1000;
const int LEFT_THRESHOLD_MAX = 17000;

const int FRONT_THRESHOLD_MIN = 10000;
const int FRONT_THRESHOLD_MAX = 23809;

const int RIGHT_THRESHOLD_MIN = 32000;
const int RIGHT_THRESHOLD_MAX = 87108;

const int BACK_THRESHOLD_MIN = 4000;
const int BACK_THRESHOLD_MAX = 19351;
} // namespace ids

// Phototransistor map per side: {mux index, mux channel}
namespace sensors {
constexpr PhotoMux::Sensor front[] = {{0, 0}, {0, 1}, {0, 2}, {0, 3},
                                      {0, 4}, {0, 5}, {0, 6}, {0, 7}};
constexpr PhotoMux::Sensor right[] = {{1, 0}, {1, 1}, {1, 3},
                                      {1, 4}, {1, 5}, {1, 7}};
constexpr PhotoMux::Sensor back[] = {{2, 0}, {2, 1}, {2, 2},
                                     {2, 4}, {2, 6}, {2, 7}};
constexpr PhotoMux::Sensor left[] = {{3, 0}, {3, 1}, {3, 2}, {3, 4},
                                     {3, 5}, {3, 6}, {3, 7}};
} // namespace sensors

// LineGuard tuning
namespace guard {
constexpr uint8_t kAdcBits = 12;      // thresholds are calibrated at 12 bit
constexpr uint32_t kHoldMS = 150;     // a side stays active after last seen
constexpr float kEscapeSpeed = 90.0f; // push back into the field
} // namespace guard
} // namespace photoMuxConstants
