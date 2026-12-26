#pragma once

#include <Arduino.h>
#include <TinyGPSPlus.h>

#ifndef ESI
#define ESI 0
#endif

const uint32_t GPS_INIT_BAUD   = 9600;
const uint32_t GPS_FLIGHT_BAUD = 115200;

const uint8_t  FREEZE_STRIKE_LIMIT = 5;
const uint32_t GPS_TIMEOUT_MS      = 350;

struct GpsStat {
  bool healthy = false;
  bool failsafeFallback = false;
  float aglAltM = 0.0f;
  float speedMs = 0.0f;
  uint32_t lastValidFixMs = 0;
  uint32_t maxTaskUs = 0;
};

HardwareSerial GPSSerial(2);
TinyGPSPlus gps;
GpsStat status;

double prevLat = 0.0, prevLng = 0.0;
double homeLat = 0.0, homeLng = 0.0;
float prevRawAlt = 0.0f, padAltM = 0.0f;
uint8_t freezeStrikes = 0;
bool padZeroed = false;

void sendUBX(const uint8_t* msg, size_t len) {
  GPSSerial.write(msg, len);
  GPSSerial.flush();
  delay(50);
}

void NeoM8N() {
  const uint8_t nav5[] = {0xB5,0x62,0x06,0x24,0x24,0x00,0xFF,0xFF,0x08,0x03,0,0,0,0,0x10,0x27,0,0,5,0,0xFA,0,0xFA,0,0x64,0,0x2C,1,0,0x3C,0,0,0,0,0,0,0,0,0,0,0,0,0x54,0x24};
  const uint8_t noGLL[] = {0xB5,0x62,0x06,0x01,8,0,0xF0,1,0,0,0,0,0,0,0,0x2A};
  const uint8_t noGSA[] = {0xB5,0x62,0x06,0x01,8,0,0xF0,2,0,0,0,0,0,0,1,0x31};
  const uint8_t noGSV[] = {0xB5,0x62,0x06,0x01,8,0,0xF0,3,0,0,0,0,0,0,2,0x38};
  const uint8_t noVTG[] = {0xB5,0x62,0x06,0x01,8,0,0xF0,5,0,0,0,0,0,0,4,0x46};
  const uint8_t rate10Hz[] = {0xB5,0x62,0x06,0x08,6,0,0x64,0,1,0,1,0,0x7A,0x12};
  const uint8_t baud115200[] = {0xB5,0x62,0x06,0,0x14,0,1,0,0,0,0xD0,8,0,0,0,0xC2,1,0,7,0,3,0,0,0,0,0,0xC0,0x7E};

  sendUBX(nav5, sizeof(nav5));
  sendUBX(noGLL, sizeof(noGLL));
  sendUBX(noGSA, sizeof(noGSA));
  sendUBX(noGSV, sizeof(noGSV));
  sendUBX(noVTG, sizeof(noVTG));
  sendUBX(rate10Hz, sizeof(rate10Hz));
  sendUBX(baud115200, sizeof(baud115200));
  delay(100);
  GPSSerial.updateBaudRate(GPS_FLIGHT_BAUD);
}

bool gpsHasNmea(uint32_t timeoutMs) {
  uint32_t before = gps.passedChecksum();
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    while (GPSSerial.available()) gps.encode(GPSSerial.read());
    if (gps.passedChecksum() > before) return true;
    delay(5);
  }
  return false;
}

void gpsInit(int rxPin, int txPin) {
  GPSSerial.setRxBufferSize(1024);

  GPSSerial.begin(GPS_FLIGHT_BAUD, SERIAL_8N1, rxPin, txPin);
  if (!gpsHasNmea(1100)) {
    GPSSerial.updateBaudRate(GPS_INIT_BAUD);
    NeoM8N();
  }
}

void GpsSafety() {
  if (!gps.location.isValid() || !gps.altitude.isValid()) {
    status.healthy = false;
    status.failsafeFallback = true;
    return;
  }

  double lat = gps.location.lat();
  double lng = gps.location.lng();
  float rawAlt = (float)gps.altitude.meters();
  float spd = gps.speed.isValid() ? (float)gps.speed.mps() : 0.0f;

  if (!padZeroed) {
    padAltM = rawAlt;
    homeLat = lat;
    homeLng = lng;
    padZeroed = true;
  }
  float relAlt = rawAlt - padAltM;

  bool flatlined = (lat == prevLat && lng == prevLng && rawAlt == prevRawAlt && spd > 3.0f);

  freezeStrikes = flatlined ? (freezeStrikes + 1) : 0;
  prevLat = lat;
  prevLng = lng;
  prevRawAlt = rawAlt;

  if (freezeStrikes < FREEZE_STRIKE_LIMIT) {
    status.healthy = true;
    status.failsafeFallback = false;
    status.aglAltM = relAlt;
    status.speedMs = spd;
    status.lastValidFixMs = millis();
  } else {
    status.healthy = false;
    status.failsafeFallback = true;
  }
}

void gpsUpdate() {
  int count = 0;
  while (GPSSerial.available() && count++ < 256) {
    if (gps.encode(GPSSerial.read())) {
      GpsSafety();
    }
  }

#if ESI
  while (Serial.available() && count++ < 512) {
    if (gps.encode(Serial.read())) {
      GpsSafety();
    }
  }
#endif

  if (status.lastValidFixMs == 0 || (millis() - status.lastValidFixMs > GPS_TIMEOUT_MS)) {
    status.healthy = false;
    status.failsafeFallback = true;
  }
}
