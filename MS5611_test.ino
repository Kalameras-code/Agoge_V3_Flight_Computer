#include "MS5611_Module.h"
#include "esp_timer.h"

// ---------------- Config ----------------
static const uint32_t SAMPLE_RATE_HZ   = 50;                       // target rate
static const uint32_t SAMPLE_PERIOD_US = 1000000UL / SAMPLE_RATE_HZ;
static const uint16_t GROUND_SAMPLES   = 100;                      // samples averaged for pad reference
static const float    EMA_ALPHA        = 0.25f;                    // altitude smoothing (0..1, higher = faster)
static const uint8_t  MAX_ERRORS_REINIT = 10;                      // consecutive errors before re-init

// ---------------- State ----------------
static float    groundPressure_Pa = 0.0f;
static float    altFiltered_m     = 0.0f;
static float    altPrev_m         = 0.0f;
static int64_t  tPrev_us          = 0;
static bool     haveFilter        = false;
static uint32_t seq               = 0;
static uint32_t overruns          = 0;
static uint8_t  consecErrors      = 0;
static int64_t  nextSample_us     = 0;

static inline int64_t now_us() { return esp_timer_get_time(); }

// International barometric formula, altitude relative to groundPressure_Pa
static inline float pressureToAlt(float p_Pa) {
  return 44330.0f * (1.0f - powf(p_Pa / groundPressure_Pa, 0.190295f));
}

// Average pad pressure so altitude reads 0 m AGL at launch
static bool calibrateGround() {
  double sum = 0;
  uint16_t good = 0;
  int64_t t = now_us();
  for (uint16_t i = 0; i < GROUND_SAMPLES; i++) {
    t += SAMPLE_PERIOD_US;
    while (now_us() < t) { /* wait */ }
    if (MS5611read()) { sum += pressure_Pa; good++; }
  }
  if (good < GROUND_SAMPLES / 2) return false;
  groundPressure_Pa = (float)(sum / good);
  return true;
}

void setup() {
  Serial.begin(115200);
  Wire.begin(8, 9);
  Wire.setClock(400000);          // MS5611 supports 400 kHz I2C; cuts bus time vs 100 kHz
  MS5611setup();

  Serial.println("# calibrating ground pressure - keep rocket still");
  while (!calibrateGround()) {
    Serial.println("# calibration failed, retrying");
    MS5611setup();
    delay(200);
  }
  Serial.printf("# ground_Pa=%.2f rate_Hz=%lu\n", groundPressure_Pa, (unsigned long)SAMPLE_RATE_HZ);
  Serial.println("seq,t_us,dt_us,pressure_Pa,temperature_C,alt_m,alt_filt_m,vspeed_mps,status,error");

  tPrev_us      = now_us();
  nextSample_us = tPrev_us + SAMPLE_PERIOD_US;
}

void loop() {
  int64_t t = now_us();
  if (t < nextSample_us) return;                 // non-blocking: nothing else is delayed

  if (t - nextSample_us > (int64_t)SAMPLE_PERIOD_US) {
    // Fell more than one period behind: count it and resync instead of bursting
    overruns++;
    nextSample_us = t;
  }
  nextSample_us += SAMPLE_PERIOD_US;

  int64_t tSample_us = now_us();                 // timestamp taken just before the read
  bool ok = MS5611read();

  char line[128];
  int n;

  if (ok) {
    consecErrors = 0;
    float alt = pressureToAlt(pressure_Pa);

    if (!haveFilter) { altFiltered_m = alt; altPrev_m = alt; haveFilter = true; }
    else             { altFiltered_m += EMA_ALPHA * (alt - altFiltered_m); }

    float dt_s = (tSample_us - tPrev_us) * 1e-6f;
    float vs   = (dt_s > 0.0f) ? (altFiltered_m - altPrev_m) / dt_s : 0.0f;
    altPrev_m  = altFiltered_m;

    n = snprintf(line, sizeof(line), "%lu,%lld,%lld,%.2f,%.2f,%.3f,%.3f,%.2f,OK,0\n",
                 (unsigned long)seq, (long long)tSample_us, (long long)(tSample_us - tPrev_us),
                 pressure_Pa, temperature_C, alt, altFiltered_m, vs);
  } else {
    consecErrors++;
    n = snprintf(line, sizeof(line), "%lu,%lld,%lld,,,,,,ERROR,%d\n",
                 (unsigned long)seq, (long long)tSample_us, (long long)(tSample_us - tPrev_us),
                 MS5611error);

    if (consecErrors >= MAX_ERRORS_REINIT) {     // recover from a wedged I2C bus / sensor
      Wire.end();
      Wire.begin(8, 9);
      Wire.setClock(400000);
      MS5611setup();
      consecErrors = 0;
    }
  }

  tPrev_us = tSample_us;
  seq++;

  if (n > 0) Serial.write((const uint8_t*)line, (size_t)n);   // one write per line
}
