#pragma once
#include "IMUInterface.h"
#include <Arduino.h>
class Adafruit_BNO08x;
class TwoWire;

class BNO085 : public IMUInterface {
  private:
    Adafruit_BNO08x &bno; // Reference to the static hardware memory
    TwoWire &i2cBus;

    float yaw;
    uint8_t i2cAddr;
    int interruptPin;
    uint32_t lastSampleMs_ = 0; // millis() of the last rotation sample
    uint32_t resetCount_ = 0;   // sensor resets seen (hits, brownouts)

    bool enableReports();

  public:
    // Constructor accepts the hardware instance reference
    BNO085(Adafruit_BNO08x &hardwareInstance, TwoWire &bus, uint8_t i2cAddr,
           int interruptPin);
    ~BNO085() override = default;

    bool init() override;
    void update() override;
    float getYaw() const override;

    // Restart the I2C link and the reports (e.g. the bus hung after a hit).
    // The yaw reference may change: callers should re-anchor afterwards.
    bool reinit();
    uint32_t lastSampleMS() const { return lastSampleMs_; }
    uint32_t resetCount() const { return resetCount_; }
};
