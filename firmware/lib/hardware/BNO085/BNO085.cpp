
#include "BNO085.h"
#include <Adafruit_BNO08x.h>
#include <math.h>

BNO085::BNO085(Adafruit_BNO08x &hardwareInstance, TwoWire &bus, uint8_t i2cAddr,
               int interruptPin)
    : bno(hardwareInstance), // We bind our wrapper directly to the injected
                             // static memory
      i2cBus(bus), i2cAddr(i2cAddr), interruptPin(interruptPin), yaw(0.0f) {}

bool BNO085::enableReports() {
    return bno.enableReport(SH2_ROTATION_VECTOR, 10000);
}

bool BNO085::init() {
    if (!bno.begin_I2C(i2cAddr, &i2cBus, interruptPin)) {
        return false;
    }

    return enableReports();
}

bool BNO085::reinit() { return init(); }

float BNO085::getYaw() const { return this->yaw; }

void BNO085::update() {
    // After a reset (hit, brownout) the sensor stops reporting until the
    // reports are enabled again; without this the yaw freezes for good.
    if (bno.wasReset()) {
        resetCount_++;
        enableReports();
    }

    sh2_SensorValue_t sensorValue;
    if (!bno.getSensorEvent(&sensorValue)) {
        return;
    }

    if (sensorValue.sensorId != SH2_ROTATION_VECTOR) {
        return;
    }

    float i = sensorValue.un.rotationVector.i;       // q1
    float j = sensorValue.un.rotationVector.j;       // q2
    float k = sensorValue.un.rotationVector.k;       // q3
    float real = sensorValue.un.rotationVector.real; // q0

    float yawRadians =
        atan2(2.0f * (real * k + i * j), real * real + i * i - j * j - k * k);

    this->yaw = yawRadians * 180.0f / PI;
    lastSampleMs_ = millis();
}