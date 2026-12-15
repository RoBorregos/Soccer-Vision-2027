#pragma once

#include <stdint.h>

namespace photoMuxConstants {
namespace ids {
constexpr uint8_t selectPins[3] = {16, 15, 14};
constexpr uint8_t muxPins[4] = {A6, A7, A9, A14};

// Thresholds para detección de línea
const int LEFT_THRESHOLD_MIN = 1000;
const int LEFT_THRESHOLD_MAX = 4667;

const int FRONT_THRESHOLD_MIN = 10000;
const int FRONT_THRESHOLD_MAX = 23107;

const int RIGHT_THRESHOLD_MIN = 32000;
const int RIGHT_THRESHOLD_MAX = 87108;

const int BACK_THRESHOLD_MIN = 4000;
const int BACK_THRESHOLD_MAX = 19035;
} // namespace ids

} // namespace photoMuxConstants