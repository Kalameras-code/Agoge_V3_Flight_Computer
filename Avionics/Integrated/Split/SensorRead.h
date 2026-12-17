// =====================================================================
//  SensorRead.h - periodic sensor reading (SensorRead() runs inside sensorTask)
// =====================================================================
#pragma once

#include "SensorCommon.h"

// Reads IMU + baro once and publishes the result. Called every 20 ms by sensorTask.
void SensorRead() {
  static SensorData d = {};           // keeps last good values if a read fails
  static int64_t tBaroPrev_us = 0;
  static float   altPrev_m = 0.0f;
  static bool    haveFilter = false;
  static uint8_t imuErrors = 0, baroErrors = 0;
  static uint32_t lastPrintMs = 0;

  int64_t tSample_us = now_us();
  d.t_us = tSample_us;
  d.seq++;

  // ---- IMU: check the chip ACKs first so a dead bus is detected, then read ----
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() == 0) {
    int16_t rax, ray, raz, rgx, rgy, rgz;
    mpu.getMotion6(&rax, &ray, &raz, &rgx, &rgy, &rgz);
    d.ax = rax / ACCEL_LSB_PER_G;
    d.ay = ray / ACCEL_LSB_PER_G;
    d.az = raz / ACCEL_LSB_PER_G;
    d.gx = rgx / GYRO_LSB_PER_DPS;
    d.gy = rgy / GYRO_LSB_PER_DPS;
    d.gz = rgz / GYRO_LSB_PER_DPS;
    d.imuOk = true;
    imuErrors = 0;
  } else {
    d.imuOk = false;
    imuErrors++;
  }

  // ---- Barometer ----
  bool baroGood = MS5611read();
  float alt = 0.0f;
  if (baroGood) {
    alt = pressureToAlt(pressure_Pa);
    baroGood = isfinite(alt);
  }

  if (baroGood) {
    if (!haveFilter) {
      d.altFilt_m = alt;
      altPrev_m = alt;
      d.vspeed_mps = 0.0f;
      haveFilter = true;
    } else {
      d.altFilt_m += EMA_ALPHA * (alt - d.altFilt_m);
      float dt_s = (tSample_us - tBaroPrev_us) * 1e-6f;
      d.vspeed_mps = (dt_s > 0.0f) ? (d.altFilt_m - altPrev_m) / dt_s : 0.0f;
      altPrev_m = d.altFilt_m;
    }
    tBaroPrev_us = tSample_us;
    d.alt_m = alt;
    d.pressure_Pa = pressure_Pa;
    d.temperature_C = temperature_C;
    d.baroOk = true;
    baroErrors = 0;
  } else {
    d.baroOk = false;
    baroErrors++;
  }

  // ---- Bus recovery ----
  if (imuErrors >= MAX_ERRORS_REINIT || baroErrors >= MAX_ERRORS_REINIT) {
    i2cRestart();
    imuErrors = 0;
    baroErrors = 0;
  }

  // ---- Publish ----
  if (xSemaphoreTake(sensorMux, pdMS_TO_TICKS(2)) == pdTRUE) {
    sensorLatest = d;
    xSemaphoreGive(sensorMux);
  }

#if SENSOR_PRINT
  if (millis() - lastPrintMs >= 200) {
    lastPrintMs = millis();
    Serial.printf("IMU:%d Baro:%d | Alt:%.2fm Vs:%.2fm/s P:%.0fPa T:%.1fC | A(g):%.2f,%.2f,%.2f | G(dps):%.1f,%.1f,%.1f\n",
                  d.imuOk, d.baroOk, d.altFilt_m, d.vspeed_mps, d.pressure_Pa, d.temperature_C,
                  d.ax, d.ay, d.az, d.gx, d.gy, d.gz);
  }
#endif
}

// Non-blocking copy of the latest sensor data. Leaves `out` untouched if busy.
bool SensorGet(SensorData& out) {
  if (xSemaphoreTake(sensorMux, 0) != pdTRUE) return false;
  out = sensorLatest;
  xSemaphoreGive(sensorMux);
  return true;
}

void sensorTask(void* pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(SENSOR_PERIOD_MS);

  for (;;) {
    SensorRead();
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}
