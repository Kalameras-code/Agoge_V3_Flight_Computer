// =====================================================================
//  SensorInit.h - one-time sensor start-up (call SensorInit() from setup())
// =====================================================================
#pragma once

#include "SensorCommon.h"

// Average pad pressure so altitude reads 0 m AGL at launch
static bool calibrateGround() {
  const int64_t period_us = 1000000LL / SENSOR_RATE_HZ;
  double sum = 0;
  uint16_t good = 0;
  int64_t t = now_us();
  for (uint16_t i = 0; i < GROUND_SAMPLES; i++) {
    t += period_us;
    while (now_us() < t) delay(1);
    if (MS5611read()) { sum += pressure_Pa; good++; }
  }
  if (good < GROUND_SAMPLES / 2) return false;
  groundPressure_Pa = (float)(sum / good);
  return true;
}

// Call once from setup(), before the sensor task starts.
void SensorInit() {
  sensorMux = xSemaphoreCreateMutex();

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(I2C_CLOCK_HZ);

  mpuConfigure();
  Serial.println(mpu.testConnection() ? F("MPU6050 connected.")
                                      : F("MPU6050 connection FAILED - check wiring/pins."));

  MS5611setup();

  Serial.println(F("# calibrating ground pressure - keep rocket still"));
  bool cal = false;
  for (uint8_t i = 0; i < 5 && !cal; i++) {
    cal = calibrateGround();
    if (!cal) {
      Serial.println(F("# calibration failed, retrying"));
      MS5611setup();
      delay(200);
    }
  }
  if (cal) {
    Serial.printf("# ground_Pa=%.2f rate_Hz=%lu\n", groundPressure_Pa, (unsigned long)SENSOR_RATE_HZ);
  } else {
    // Don't hang the whole flight computer because the baro is missing.
    groundPressure_Pa = SEA_LEVEL_PA;
    Serial.println(F("# WARNING: ground calibration FAILED - baro altitude is vs. sea level, not the pad"));
  }
}
