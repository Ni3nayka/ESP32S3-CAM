#include "power_manager.h"

#include <Wire.h>

namespace {

constexpr uint8_t IO_EXTENSION_ADDRESS = 0x24;
constexpr uint8_t IO_EXTENSION_DIRECTION_REGISTER = 0x02;
constexpr uint8_t IO_EXTENSION_OUTPUT_REGISTER = 0x03;
constexpr uint8_t IO_EXTENSION_ADC_REGISTER = 0x06;
constexpr uint8_t EXIO_BAT_EN_BIT = 5;

constexpr int I2C_SDA_GPIO = 8;
constexpr int I2C_SCL_GPIO = 7;
constexpr uint32_t I2C_FREQUENCY_HZ = 100000;
constexpr float ADC_TO_BATTERY_VOLTS = 3.0F * 3.3F / 1023.0F;
constexpr float BATTERY_VOLTAGE_CALIBRATION = 1.0F;
constexpr float LOW_BATTERY_VOLTAGE = 3.40F;
constexpr float CRITICAL_BATTERY_VOLTAGE = 3.20F;
constexpr uint8_t ADC_SAMPLES_PER_MEASUREMENT = 8;
constexpr uint32_t ADC_INTER_SAMPLE_MS = 50;
constexpr uint32_t BATTERY_MEASUREMENT_PERIOD_MS = 30000;

// The CH32V003 expander and OV3660 share one physical I2C bus. Controller 1
// is initialized here first, then passed to esp_camera as its existing SCCB
// bus (see camera_config_t::sccb_i2c_port). This is the topology used by the
// official Waveshare BSP.
TwoWire powerI2c(1);

}  // namespace

bool PowerManager::begin() {
  powerI2c.begin(I2C_SDA_GPIO, I2C_SCL_GPIO, I2C_FREQUENCY_HZ);
  // Official mapping: BAT_EN is EXIO5. The CH32V003 direction bit is 0 for
  // output; every other expander pin stays in its reset/input state.
  const uint8_t direction = static_cast<uint8_t>(0xFF & ~(1U << EXIO_BAT_EN_BIT));
  const uint8_t output = static_cast<uint8_t>(1U << EXIO_BAT_EN_BIT);
  ready_ = writeRegister(IO_EXTENSION_DIRECTION_REGISTER, direction) &&
           writeRegister(IO_EXTENSION_OUTPUT_REGISTER, output);
  nextSampleAt_ = millis() + 1000;
  return ready_;
}

void PowerManager::service() {
  if (!ready_ || static_cast<int32_t>(millis() - nextSampleAt_) < 0) {
    return;
  }

  uint16_t rawValue = 0;
  if (!readAdc(&rawValue)) {
    // Diagnostics are queried over CTL1; never inject text into USB frames.
    nextSampleAt_ = millis() + BATTERY_MEASUREMENT_PERIOD_MS;
    adcSum_ = 0;
    adcSamples_ = 0;
    return;
  }

  adcSum_ += rawValue;
  ++adcSamples_;
  if (adcSamples_ >= ADC_SAMPLES_PER_MEASUREMENT) {
    finishVoltageMeasurement();
    adcSum_ = 0;
    adcSamples_ = 0;
    nextSampleAt_ = millis() + BATTERY_MEASUREMENT_PERIOD_MS;
  } else {
    nextSampleAt_ = millis() + ADC_INTER_SAMPLE_MS;
  }
}

bool PowerManager::isReady() const {
  return ready_;
}

float PowerManager::getBatteryVoltage() const {
  return batteryVoltage_;
}

uint8_t PowerManager::getBatteryPercent() const {
  return isnan(batteryVoltage_) ? 0 : voltageToPercent(batteryVoltage_);
}

bool PowerManager::batteryIsLow() const {
  return !isnan(batteryVoltage_) && batteryVoltage_ <= LOW_BATTERY_VOLTAGE;
}

bool PowerManager::batteryIsCritical() const {
  return !isnan(batteryVoltage_) && batteryVoltage_ <= CRITICAL_BATTERY_VOLTAGE;
}

void PowerManager::logStatus() const {
  // Kept for source compatibility. Status is exposed by get_status instead.
}

bool PowerManager::writeRegister(uint8_t reg, uint8_t value) {
  powerI2c.beginTransmission(IO_EXTENSION_ADDRESS);
  powerI2c.write(reg);
  powerI2c.write(value);
  return powerI2c.endTransmission(true) == 0;
}

bool PowerManager::readAdc(uint16_t *rawValue) {
  powerI2c.beginTransmission(IO_EXTENSION_ADDRESS);
  powerI2c.write(IO_EXTENSION_ADC_REGISTER);
  if (powerI2c.endTransmission(false) != 0) {
    return false;
  }
  if (powerI2c.requestFrom(static_cast<int>(IO_EXTENSION_ADDRESS), 2, 1) != 2) {
    return false;
  }
  const uint8_t lowByte = powerI2c.read();
  const uint8_t highByte = powerI2c.read();
  *rawValue = static_cast<uint16_t>(lowByte | (highByte << 8));
  return true;
}

void PowerManager::finishVoltageMeasurement() {
  const float averageAdc = static_cast<float>(adcSum_) / adcSamples_;
  batteryVoltage_ = averageAdc * ADC_TO_BATTERY_VOLTS * BATTERY_VOLTAGE_CALIBRATION;

  if (batteryIsCritical()) {
    if (!criticalReported_) {
      criticalReported_ = true;
    }
    return;
  }
  criticalReported_ = false;
  if (batteryIsLow()) {
    if (!lowReported_) {
      lowReported_ = true;
    }
  } else {
    lowReported_ = false;
  }
}

uint8_t PowerManager::voltageToPercent(float voltage) {
  struct Point {
    float voltage;
    uint8_t percent;
  };
  constexpr Point curve[] = {
      {3.20F, 0}, {3.30F, 5}, {3.50F, 15}, {3.60F, 25},
      {3.70F, 45}, {3.80F, 60}, {3.90F, 75}, {4.00F, 85},
      {4.10F, 93}, {4.20F, 100},
  };
  if (voltage <= curve[0].voltage) {
    return curve[0].percent;
  }
  for (size_t index = 1; index < sizeof(curve) / sizeof(curve[0]); ++index) {
    if (voltage <= curve[index].voltage) {
      const Point &lower = curve[index - 1];
      const Point &upper = curve[index];
      const float fraction = (voltage - lower.voltage) /
                             (upper.voltage - lower.voltage);
      return static_cast<uint8_t>(roundf(
          lower.percent + fraction * (upper.percent - lower.percent)));
    }
  }
  return 100;
}
