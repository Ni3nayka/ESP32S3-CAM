#pragma once

#include <Arduino.h>

class PowerManager {
 public:
  // Must be called as the first operation in setup() so a BAT-only boot can
  // latch its own supply before the PWR button is released.
  bool begin();

  // Call regularly from the main loop and from a long-running stream loop.
  // At most one tiny I2C ADC read is performed per call when a sample is due.
  void service();

  bool isReady() const;
  float getBatteryVoltage() const;
  uint8_t getBatteryPercent() const;
  bool batteryIsLow() const;
  bool batteryIsCritical() const;
  void logStatus() const;

 private:
  bool writeRegister(uint8_t reg, uint8_t value);
  bool readAdc(uint16_t *rawValue);
  void finishVoltageMeasurement();
  static uint8_t voltageToPercent(float voltage);

  bool ready_ = false;
  uint32_t nextSampleAt_ = 0;
  uint16_t adcSum_ = 0;
  uint8_t adcSamples_ = 0;
  float batteryVoltage_ = NAN;
  bool lowReported_ = false;
  bool criticalReported_ = false;
};
