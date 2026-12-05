/**
 * @file avgReadings.cpp
 *
 * @brief photo readings
 */

#include <Arduino.h>
#include "constants/photoMuxConstants.hpp"
#include "PhotoMux.h"
#include <Wire.h>

namespace pmc = photoMuxConstants;

PhotoMux phototransistors(pmc::ids::selectPins, pmc::ids::muxPins);
PhotoMux::Sensor front[8] = {
  {0, 0}, 
  {0, 1}, 
  {0, 2}, 
  {0, 3}, 
  {0, 4}, 
  {0, 5}, 
  {0, 6},
  {0, 7}
};

PhotoMux::Sensor back[6] = {
  {2, 0},
  {2, 1},
  {2, 2}, 
  {2, 4},
  {2, 6},
  {2, 7}
};

PhotoMux::Sensor right[7] = {
  {1, 0}, 
  {1, 1},
  {1, 3}, 
  {1, 4}, 
  {1, 5}, 
  {1, 7}
};

PhotoMux::Sensor left[7] = {
  {3, 0}, 
  {3, 1}, 
  {3, 2}, 
  {3, 4}, 
  {3, 5}, 
  {3, 6},
  {3, 7}
};

const int NUM_SAMPLES = 500;
const Side CURRENT_SENSOR = BACK;


void waitForSerial(const char* msg) {
  Serial.println(msg);
  while (!Serial.available()) {}
  while (Serial.available()) Serial.read();  // limpia el buffer
}

void sampleSurface(const char* name, int &minVal, int &maxVal) {
  minVal = 32767;
  maxVal = 0;

  for (int n = 0; n < NUM_SAMPLES; n++) {
    int v = phototransistors.getAverage(CURRENT_SENSOR);  // cambia "sensor" por el nombre de tu objeto
    if (v < minVal) minVal = v;
    if (v > maxVal) maxVal = v;
    delay(5);  // ~2.5 s en total
  }

  Serial.print("== ");
  Serial.print(name);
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

    phototransistors.setThresholdRange(FRONT, pmc::ids::FRONT_THRESHOLD_MIN, pmc::ids::FRONT_THRESHOLD_MAX);
    phototransistors.setThresholdRange(LEFT,  pmc::ids::LEFT_THRESHOLD_MIN, pmc::ids::LEFT_THRESHOLD_MAX);
    phototransistors.setThresholdRange(RIGHT, pmc::ids::RIGHT_THRESHOLD_MIN, pmc::ids::RIGHT_THRESHOLD_MAX);
    phototransistors.setThresholdRange(BACK,  pmc::ids::BACK_THRESHOLD_MIN, pmc::ids::BACK_THRESHOLD_MAX);

    int greenMax, greenMin, whiteMax, whiteMin;

    waitForSerial("Pon el sensor sobre VERDE y manda cualquier caracter...");
    sampleSurface("VERDE", greenMin, greenMax);

    waitForSerial("Pon el sensor sobre BLANCO y manda cualquier caracter...");
    sampleSurface("BLANCO", whiteMin, whiteMax);

    Serial.println("== RESUMEN ==");
    Serial.print("maxVerde: ");
    Serial.println(greenMax);
    Serial.print("minBlanco: ");
    Serial.println(whiteMin);
    Serial.print("threshold sugerido: ");
    Serial.println((greenMax + whiteMin) / 2);
}

void loop() {
  delay(500);
}