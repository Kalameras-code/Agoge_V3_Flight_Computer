#pragma once

#include "MS5611_Module.h"
#include <Wire.h>
#include "esp_timer.h"

static const uint32_t BARO_RATE_HZ        = 50;
static const uint16_t BARO_GROUND_SAMPLES = 100;
static const float    BARO_EMA_ALPHA      = 0.25f;
static const uint8_t  BARO_MAX_ERRORS     = 10;
static const float    BARO_SEA_LEVEL_PA   = 101325.0f;

struct BaroData {
  int64_t t_us;
  float pressure_Pa;
  float temperature_C;
  float alt_m;
  float altFilt_m;
  float vspeed_mps;
  bool  ok;
};

BaroData baroData = {};
static float    groundPressure_Pa = 0.0f;
static float    baroAltPrev_m     = 0.0f;
static int64_t  baroTPrev_us      = 0;
static bool     baroHaveFilter    = false;
static uint8_t  baroConsecErrors  = 0;
static int      baroSdaPin = -1, baroSclPin = -1;
static uint32_t baroClockHz = 400000;

static inline int64_t MS5611now_us() { return esp_timer_get_time(); }

static inline float MS5611pressureToAlt(float p_Pa) {
  return 44330.0f * (1.0f - powf(p_Pa / groundPressure_Pa, 0.190295f));
}

bool MS5611calibrateGround() {
  const int64_t period_us = 1000000LL / BARO_RATE_HZ;
  double sum = 0;
  uint16_t good = 0;
  int64_t t = MS5611now_us();
  for (uint16_t i = 0; i < BARO_GROUND_SAMPLES; i++) {
    t += period_us;
    while (MS5611now_us() < t) delay(1);
    if (MS5611read()) { sum += pressure_Pa; good++; }
  }
  if (good < BARO_GROUND_SAMPLES / 2) return false;
  groundPressure_Pa = (float)(sum / good);
  return true;
}

void MS5611recover() {
  Wire.end();
  Wire.begin(baroSdaPin, baroSclPin);
  Wire.setClock(baroClockHz);
  MS5611setup();
}

bool MS5611altInit(int sdaPin, int sclPin, uint32_t clockHz = 400000) {
  baroSdaPin = sdaPin;
  baroSclPin = sclPin;
  baroClockHz = clockHz;

  MS5611setup();

  bool cal = false;
  for (uint8_t i = 0; i < 5 && !cal; i++) {
    cal = MS5611calibrateGround();
    if (!cal) {
      MS5611setup();
      delay(200);
    }
  }
  if (!cal) groundPressure_Pa = BARO_SEA_LEVEL_PA;
  return cal;
}

bool MS5611altRead() {
  int64_t tSample_us = MS5611now_us();
  baroData.t_us = tSample_us;

  bool ok = MS5611read();
  float alt = 0.0f;
  if (ok) {
    alt = MS5611pressureToAlt(pressure_Pa);
    ok = isfinite(alt);
  }

  if (ok) {
    baroConsecErrors = 0;

    if (!baroHaveFilter) {
      baroData.altFilt_m = alt;
      baroAltPrev_m = alt;
      baroData.vspeed_mps = 0.0f;
      baroHaveFilter = true;
    } else {
      baroData.altFilt_m += BARO_EMA_ALPHA * (alt - baroData.altFilt_m);
      float dt_s = (tSample_us - baroTPrev_us) * 1e-6f;
      baroData.vspeed_mps = (dt_s > 0.0f) ? (baroData.altFilt_m - baroAltPrev_m) / dt_s : 0.0f;
      baroAltPrev_m = baroData.altFilt_m;
    }
    baroTPrev_us = tSample_us;

    baroData.alt_m = alt;
    baroData.pressure_Pa = pressure_Pa;
    baroData.temperature_C = temperature_C;
    baroData.ok = true;
  } else {
    baroData.ok = false;
    baroConsecErrors++;
    if (baroConsecErrors >= BARO_MAX_ERRORS) {
      MS5611recover();
      baroConsecErrors = 0;
    }
  }
  return baroData.ok;
}
