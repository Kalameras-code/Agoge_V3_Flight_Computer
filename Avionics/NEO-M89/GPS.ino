#define ESI 0

#include "GPS_Module.h"

#define PIN_GPS_RX 44
#define PIN_GPS_TX 43

void setup() {
  Serial.begin(115200);
  gpsInit(PIN_GPS_RX, PIN_GPS_TX);
}

void loop() {
  static uint32_t lastPrintMs = 0;
  uint32_t t0 = micros();

  gpsUpdate();

  if (millis() - lastPrintMs >= 100) {
    lastPrintMs = millis();
    Serial.printf("Healthy:%d | Fallback:%d | Sats:%lu | Lat:%.6f Lng:%.6f | AGL:%.1fm | Spd:%.1fm/s | MaxTask:%luus | BadSum:%lu\n",
                  status.healthy, status.failsafeFallback,
                  gps.satellites.isValid() ? gps.satellites.value() : 0UL,
                  gps.location.isValid() ? gps.location.lat() : 0.0,
                  gps.location.isValid() ? gps.location.lng() : 0.0,
                  status.aglAltM, status.speedMs,
                  (unsigned long)status.maxTaskUs,
                  (unsigned long)gps.failedChecksum());
    status.maxTaskUs = 0;
  }

  uint32_t dt = micros() - t0;
  if (dt > status.maxTaskUs) status.maxTaskUs = dt;

  delay(5);
}
