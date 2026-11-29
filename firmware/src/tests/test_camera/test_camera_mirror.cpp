/**
 * @file test_camera_mirror.cpp
 *
 * @brief Mirror (omni) OpenMV on Serial2: prints the parsed frame, or the raw
 *        line when it does not match the 7-field protocol.
 *
 * Wiring (Teensy 4.1 <-> OpenMV):
 *   OpenMV P4 (UART3 TX) -> Teensy pin 7 (RX2)
 *   OpenMV P5 (UART3 RX) -> Teensy pin 8 (TX2)   (optional)
 *   GND                  -> GND
 */

#include "Camera.hpp"
#include <Arduino.h>

static Camera camera(Serial2, true);

constexpr uint32_t kPrintMS = 200;

void setup() {
    Serial.begin(115200);
    camera.init(115200);
    delay(1000);
    Serial.println("test_camera_mirror: waiting for OpenMV on Serial2 (pin 7 = RX2)");
}

void loop() {
    // Peek raw bytes without consuming them, so Camera::read() still parses
    static uint32_t lastBytesMS = 0;
    if (Serial2.available())
        lastBytesMS = millis();

    camera.read();

    static uint32_t lastPrintMS = 0;
    static uint32_t lastFrame = 0;
    uint32_t now = millis();
    if (now - lastPrintMS < kPrintMS)
        return;
    lastPrintMS = now;

    uint32_t frames = camera.frameCount();
    float hz = (frames - lastFrame) * 1000.0f / kPrintMS;
    lastFrame = frames;

    if (!camera.fresh()) {
        if (now - lastBytesMS < 500)
            Serial.println("[mirror] bytes arriving but no valid 7-field line "
                           "(check protocol on the OpenMV)");
        else
            Serial.println("[mirror] no bytes on Serial2 (check wiring/baud)");
        return;
    }

    Serial.printf("[mirror] %.0fHz | ball %s d=%.1f a=%.1f | goal %s d=%.1f "
                  "a=%.1f | own %s d=%.1f a=%.1f\n",
                  hz, camera.ballSeen ? "Y" : "n", camera.ballDistance,
                  camera.ballAngle, camera.goalSeen ? "Y" : "n",
                  camera.goalDistance, camera.goalAngle,
                  camera.ownSeen ? "Y" : "n", camera.ownDistance,
                  camera.ownAngle);
}
