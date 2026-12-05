#include "MS5611_Module.h"

void setup() {
  Serial.begin(115200);
  Wire.begin(8, 9);
  Wire.setClock(100000);
  MS5611setup();
  Serial.println("time_ms,pressure_Pa,temperature_C,status,error");
}

void loop() {
  if (MS5611read()) {
    Serial.printf("%lu,%.2f,%.2f,OK,0\n",
                  (unsigned long)MS5611time_ms, pressure_Pa, temperature_C);
  } else {
    Serial.printf("%lu,,,ERROR,%d\n",
                  (unsigned long)MS5611time_ms, MS5611error);
  }
  delay(1000); // bench-only example; not a precise scheduler
}
