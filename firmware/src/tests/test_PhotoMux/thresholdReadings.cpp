/**
 * @file avgReadings.cpp
 *
 * @brief photo readings
 */

#include "PhotoMux.h"
#include "constants/photoMuxConstants.hpp"
#include <Arduino.h>
#include <Wire.h>

namespace pmc = photoMuxConstants;

PhotoMux phototransistors(pmc::ids::selectPins, pmc::ids::muxPins);
PhotoMux::Sensor front[8] = {{0, 0}, {0, 1}, {0, 2}, {0, 3},
                             {0, 4}, {0, 5}, {0, 6}, {0, 7}};

PhotoMux::Sensor back[6] = {{2, 0}, {2, 1}, {2, 2}, {2, 4}, {2, 6}, {2, 7}};

PhotoMux::Sensor right[7] = {{1, 0}, {1, 1}, {1, 3}, {1, 4}, {1, 5}, {1, 7}};

PhotoMux::Sensor left[7] = {{3, 0}, {3, 1}, {3, 2}, {3, 4},
                            {3, 5}, {3, 6}, {3, 7}};

const Side CURRENT_SENSOR[3] = {LEFT, FRONT, BACK};
const int NUM_SENSORS = 3;
const int NUM_SAMPLES = 500;

// Cambia esto por tu forma real de leer el sensor de cada lado
int readSensor(Side side) { return phototransistors.getAverage(side); }

const char *sideName(Side side) {
    switch (side) {
    case LEFT:
        return "LEFT";
    case FRONT:
        return "FRONT";
    case BACK:
        return "BACK";
    default:
        return "?";
    }
}

void waitForSerial(const char *msg) {
    Serial.println(msg);
    while (!Serial.available()) {
    }
    while (Serial.available())
        Serial.read(); // limpia el buffer
}

void sampleSurface(Side side, const char *surface, int &minVal, int &maxVal) {
    minVal = 32767;
    maxVal = 0;

    for (int n = 0; n < NUM_SAMPLES; n++) {
        int v = readSensor(side);
        if (v < minVal)
            minVal = v;
        if (v > maxVal)
            maxVal = v;
        delay(5); // ~2.5 s en total
    }

    Serial.print("== ");
    Serial.print(sideName(side));
    Serial.print(" | ");
    Serial.print(surface);
    Serial.print(" ==  min: ");
    Serial.print(minVal);
    Serial.print("  max: ");
    Serial.println(maxVal);
}

void setup() {
    Serial.begin(115200);
    while (!Serial && millis() < 3000) {
    }
    phototransistors.begin();
    analogReadResolution(12);
    phototransistors.configureSide(FRONT, front, 8);
    phototransistors.configureSide(BACK, back, 6);
    phototransistors.configureSide(LEFT, left, 7);
    phototransistors.configureSide(RIGHT, right, 6);

    phototransistors.setThresholdRange(FRONT, pmc::ids::FRONT_THRESHOLD_MIN,
                                       pmc::ids::FRONT_THRESHOLD_MAX);
    phototransistors.setThresholdRange(LEFT, pmc::ids::LEFT_THRESHOLD_MIN,
                                       pmc::ids::LEFT_THRESHOLD_MAX);
    phototransistors.setThresholdRange(RIGHT, pmc::ids::RIGHT_THRESHOLD_MIN,
                                       pmc::ids::RIGHT_THRESHOLD_MAX);
    phototransistors.setThresholdRange(BACK, pmc::ids::BACK_THRESHOLD_MIN,
                                       pmc::ids::BACK_THRESHOLD_MAX);

    int maxGreen[NUM_SENSORS];
    int minWhite[NUM_SENSORS];

    for (int i = 0; i < NUM_SENSORS; i++) {
        Side side = CURRENT_SENSOR[i];
        int greenMin, greenMax, whiteMin, whiteMax;

        Serial.println();
        Serial.print(">>> Sensor ");
        Serial.print(i + 1);
        Serial.print("/");
        Serial.print(NUM_SENSORS);
        Serial.print(": ");
        Serial.println(sideName(side));

        char msg[64];

        snprintf(msg, sizeof(msg),
                 "[%s] Pon el sensor sobre VERDE y manda cualquier caracter...",
                 sideName(side));
        waitForSerial(msg);
        sampleSurface(side, "VERDE", greenMin, greenMax);

        snprintf(
            msg, sizeof(msg),
            "[%s] Pon el sensor sobre BLANCO y manda cualquier caracter...",
            sideName(side));
        waitForSerial(msg);
        sampleSurface(side, "BLANCO", whiteMin, whiteMax);

        maxGreen[i] = greenMax;
        minWhite[i] = whiteMin;
    }

    Serial.println();
    Serial.println("== RESUMEN ==");
    for (int i = 0; i < NUM_SENSORS; i++) {
        Serial.print(sideName(CURRENT_SENSOR[i]));
        Serial.print("  maxVerde: ");
        Serial.print(maxGreen[i]);
        Serial.print("  minBlanco: ");
        Serial.print(minWhite[i]);
        Serial.print("  threshold sugerido: ");
        Serial.println((maxGreen[i] + minWhite[i]) / 2);
    }
}

void loop() { delay(500); }