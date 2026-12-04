/**
 * @file test_motors.cpp
 *
 * @brief motors test
 */

#include "constants/motorConstants.hpp"
#include "motors/Motors.hpp"
#include <Arduino.h>
#include "BNO085.h"
#include <Wire.h>
#include <hardware.h>
#include <EEPROM.h>

extern class Adafruit_BNO08x native_bno_nav;
BNO085 gyro(native_bno_nav, Wire, 0x4A, -1);
namespace mc = motorConstants;

static Motor fL{mc::ids::frontLeftIn1, mc::ids::frontLeftIn2,
                mc::ids::frontLeftPwm, mc::inversions::frontLeft,
                mc::angles::frontLeft};
static Motor fR{mc::ids::frontRightIn1, mc::ids::frontRightIn2,
                mc::ids::frontRightPwm, mc::inversions::frontRight,
                mc::angles::frontRight};
static Motor bL{mc::ids::backLeftIn1, mc::ids::backLeftIn2,
                mc::ids::backLeftPwm, mc::inversions::backLeft,
                mc::angles::backLeft};
static Motor bR{mc::ids::backRightIn1, mc::ids::backRightIn2,
                mc::ids::backRightPwm, mc::inversions::backRight,
                mc::angles::backRight};

static Motors motors(fL, fR, bL, bR);

constexpr float kSpeed = 160.0f;
constexpr float kRotation = 100.0f;
constexpr uint32_t kMoveMS = 1000;
constexpr int measurements = int(kMoveMS)/5;
static bool flag = true;

static void hold(float degree, float speed, float rotation, uint32_t ms) {
    motors.move(degree, speed, rotation);
    unsigned long start_time = millis();
    unsigned long current_time = millis();
    int count = 0;
    float data[measurements][2] = {0};
   
    while (count < measurements && millis() - start_time < ms) {

        if (millis() - current_time >= 5) {

            gyro.update();

            data[count][0] = gyro.getYawRadians();
            data[count][1] = gyro.getAccelerationAngular();

            current_time = millis();
            count++;
        }
    }

    EEPROM.put(0, data);
    //delay(ms);
    motors.coast();
}

static void getData(float (&data)[measurements][2]) {
    EEPROM.get(0, data);
    for (int i = 0; i < measurements; i++) {
        for (int j = 0; j < 2; j++) {
            Serial.print(data[i][j]);
            Serial.print("\t");
        }
        Serial.println();
    }
}

void setup() {
    Serial.begin(115200);
    Wire.begin();
    while (!Serial && millis() < 3000) {
    }
    motors.init();

    fL.setPWMFrequency(20000);
    fR.setPWMFrequency(20000);
    bL.setPWMFrequency(20000);
    bR.setPWMFrequency(20000);

    if (gyro.init()) { // Initialize the BNO085 sensor
        Serial.println("BNO085 sensor initialized successfully.");
    } else {
        Serial.println("Failed to initialize BNO085 sensor!");
    }
    

    float data[measurements][2];
    getData(data);
}

void loop() {
    delay(4000);
    // One By One
    // oneByOne();

    // Rotate
    // hold(0, kSpeed, 0, kMoveMS);
      
    

    // Foward
    //hold(0, kSpeed, 0, kMoveMS);

    // Right
    // hold(90,kSpeed,0,kMoveMS);

    // Backwards
    // hold(180,kSpeed,0,kMoveMS);

    // Left
    // hold(270,kSpeed,0,kMoveMS);

    
}