#include <Wire.h>
#include "MS5611_Altitude.h"

#define SDA_PIN 8
#define SCL_PIN 9
static const uint32_t I2C_CLOCK_HZ     = 400000;
static const uint32_t SAMPLE_PERIOD_US = 1000000UL / BARO_RATE_HZ;

static uint32_t seq           = 0;
static uint32_t overruns      = 0;
static int64_t  tPrev_us      = 0;
static int64_t  nextSample_us = 0;

void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(I2C_CLOCK_HZ);

  Serial.println("# calibrating ground pressure - keep rocket still");
  if (MS5611altInit(SDA_PIN, SCL_PIN, I2C_CLOCK_HZ)) {
    Serial.printf("# ground_Pa=%.2f rate_Hz=%lu\n", groundPressure_Pa, (unsigned long)BARO_RATE_HZ);
  } else {
    Serial.println("# WARNING: ground calibration FAILED - altitude is vs. sea level, not the pad");
  }
  Serial.println("seq,t_us,dt_us,pressure_Pa,temperature_C,alt_m,alt_filt_m,vspeed_mps,status,error");

  tPrev_us      = MS5611now_us();
  nextSample_us = tPrev_us + SAMPLE_PERIOD_US;
}

void loop() {
  int64_t t = MS5611now_us();
  if (t < nextSample_us) return;

  if (t - nextSample_us > (int64_t)SAMPLE_PERIOD_US) {

    overruns++;
    nextSample_us = t;
  }
  nextSample_us += SAMPLE_PERIOD_US;

  bool ok = MS5611altRead();
  int64_t tSample_us = baroData.t_us;

  char line[128];
  int n;

  if (ok) {
    n = snprintf(line, sizeof(line), "%lu,%lld,%lld,%.2f,%.2f,%.3f,%.3f,%.2f,OK,0\n",
                 (unsigned long)seq, (long long)tSample_us, (long long)(tSample_us - tPrev_us),
                 baroData.pressure_Pa, baroData.temperature_C,
                 baroData.alt_m, baroData.altFilt_m, baroData.vspeed_mps);
  } else {
    n = snprintf(line, sizeof(line), "%lu,%lld,%lld,,,,,,ERROR,%d\n",
                 (unsigned long)seq, (long long)tSample_us, (long long)(tSample_us - tPrev_us),
                 MS5611error);
  }

  tPrev_us = tSample_us;
  seq++;

  if (n > 0) Serial.write((const uint8_t*)line, (size_t)n);
}
