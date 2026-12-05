/**
 * @file LineGuard.h
 *
 * @brief Keeps the robot inside the white lines: samples the PhotoMux sides
 *        and filters any drive command so it never pushes towards a line.
 */

#pragma once

#include "PhotoMux.h"
#include <stdint.h>

class LineGuard {
  public:
    LineGuard();

    // Configures mux pins, sensor map, thresholds and ADC resolution
    void init();

    // Samples every side; a side stays active kHoldMS after its last hit
    void update(uint32_t nowMS);

    bool at(Side side) const;
    bool any() const;

    // Robot frame command (deg: 0 front, 90 right). Removes the component
    // heading into an active line and adds an escape back into the field.
    void filter(float *dirDeg, float *speed) const;

    // "FLRB" mask for logs, '.' when a side is clear
    const char *mask() const { return mask_; }

  private:
    static constexpr uint8_t kSides = 4; // indexed by Side

    PhotoMux mux_;
    uint32_t lastSeenMS_[kSides] = {0, 0, 0, 0};
    bool active_[kSides] = {false, false, false, false};
    char mask_[kSides + 1] = "....";
};
