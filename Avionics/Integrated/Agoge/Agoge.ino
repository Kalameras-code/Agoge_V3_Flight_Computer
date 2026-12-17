#include <Arduino.h>
#include <Wire.h>
#include <MPU6050.h>
#include "MS5611_Module.h"
#include "esp_timer.h"
#include <TinyGPSPlus.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <LittleFS.h>

#define PIN_SDA      8
#define PIN_SCL      9
#define PIN_GPS_RX   44
#define PIN_GPS_TX   43
#define PIN_EJECT1   4
#define PIN_EJECT2   5

#define ESI 0
#define SENSOR_PRINT 1

const uint32_t GPS_INIT_BAUD   = 9600;
const uint32_t GPS_FLIGHT_BAUD = 115200;
const uint8_t  FREEZE_STRIKE_LIMIT = 5;
const uint32_t GPS_TIMEOUT_MS      = 350;

const char*    AP_SSID       = "SPEAR-Agoge";
const char*    AP_PASS       = "agoge-spear";
const char*    MDNS_NAME     = "agoge";
const char*    LOG_PATH      = "/flight.csv";
const uint32_t LOG_PERIOD_MS = 200;

const uint32_t I2C_CLOCK_HZ     = 400000;
const uint8_t  MPU_ADDR         = 0x68;
const float    ACCEL_LSB_PER_G  = 2048.0f;
const float    GYRO_LSB_PER_DPS = 16.4f;
const uint32_t SENSOR_RATE_HZ   = 50;
const uint32_t SENSOR_PERIOD_MS = 1000 / SENSOR_RATE_HZ;
const uint16_t GROUND_SAMPLES   = 100;
const float    EMA_ALPHA        = 0.25f;
const uint8_t  MAX_ERRORS_REINIT = 10;
const float    SEA_LEVEL_PA     = 101325.0f;

struct SensorData {
  uint32_t seq;
  int64_t  t_us;
  float ax, ay, az;
  float gx, gy, gz;
  float pressure_Pa;
  float temperature_C;
  float alt_m;
  float altFilt_m;
  float vspeed_mps;
  bool  imuOk, baroOk;
};

struct GpsStat {
  bool healthy = false;
  bool failsafeFallback = false;
  float aglAltM = 0.0f;
  float speedMs = 0.0f;
  uint32_t lastValidFixMs = 0;
  uint32_t maxTaskUs = 0;
};

struct Snap {
  uint32_t ms;
  double lat, lng, hlat, hlng;
  float agl, spd;
  uint8_t sats;
  bool healthy, fallback, hasFix;
  SensorData sens;
};

MPU6050 mpu;
SensorData sensorLatest = {};
SemaphoreHandle_t sensorMux;
static float groundPressure_Pa = 0.0f;

HardwareSerial GPSSerial(2);
TinyGPSPlus gps;
GpsStat status;

Snap snap = {};
SemaphoreHandle_t snapMux;
QueueHandle_t logQueue = NULL;
File logFile;
volatile bool clearRequested = false;
WebServer server(80);

double prevLat = 0.0, prevLng = 0.0;
double homeLat = 0.0, homeLng = 0.0;
float prevRawAlt = 0.0f, padAltM = 0.0f;
uint8_t freezeStrikes = 0;
bool padZeroed = false;

void ejectInit() {
  pinMode(PIN_EJECT1, OUTPUT);
  pinMode(PIN_EJECT2, OUTPUT);
  digitalWrite(PIN_EJECT1, LOW);
  digitalWrite(PIN_EJECT2, LOW);
}

static inline int64_t now_us() { return esp_timer_get_time(); }

static inline float pressureToAlt(float p_Pa) {
  return 44330.0f * (1.0f - powf(p_Pa / groundPressure_Pa, 0.190295f));
}

static void mpuConfigure() {
  mpu.initialize();
  mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_16);
  mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_2000);
}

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

static void i2cRestart() {
  Wire.end();
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(I2C_CLOCK_HZ);
  mpuConfigure();
  MS5611setup();
}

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

    groundPressure_Pa = SEA_LEVEL_PA;
    Serial.println(F("# WARNING: ground calibration FAILED - baro altitude is vs. sea level, not the pad"));
  }
}

void SensorRead() {
  static SensorData d = {};
  static int64_t tBaroPrev_us = 0;
  static float   altPrev_m = 0.0f;
  static bool    haveFilter = false;
  static uint8_t imuErrors = 0, baroErrors = 0;
  static uint32_t lastPrintMs = 0;

  int64_t tSample_us = now_us();
  d.t_us = tSample_us;
  d.seq++;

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

  if (imuErrors >= MAX_ERRORS_REINIT || baroErrors >= MAX_ERRORS_REINIT) {
    i2cRestart();
    imuErrors = 0;
    baroErrors = 0;
  }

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

static bool gpsHasNmea(uint32_t timeoutMs) {
  uint32_t before = gps.passedChecksum();
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    while (GPSSerial.available()) gps.encode(GPSSerial.read());
    if (gps.passedChecksum() > before) return true;
    delay(5);
  }
  return false;
}

void gpsInit() {
  GPSSerial.setRxBufferSize(1024);

  GPSSerial.begin(GPS_FLIGHT_BAUD, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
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

void updateSnap() {
  static SensorData sd = {};
  SensorGet(sd);

  if (xSemaphoreTake(snapMux, 0) != pdTRUE) return;
  snap.ms       = millis();
  snap.hasFix   = gps.location.isValid();
  snap.lat      = snap.hasFix ? gps.location.lat() : 0.0;
  snap.lng      = snap.hasFix ? gps.location.lng() : 0.0;
  snap.hlat     = homeLat;
  snap.hlng     = homeLng;
  snap.agl      = status.aglAltM;
  snap.spd      = status.speedMs;
  snap.sats     = gps.satellites.isValid() ? (uint8_t)gps.satellites.value() : 0;
  snap.healthy  = status.healthy;
  snap.fallback = status.failsafeFallback;
  snap.sens     = sd;
  xSemaphoreGive(snapMux);
}

void gpsRead() {
  static uint32_t lastPrintMs = 0;
  static uint32_t lastLogMs = 0;
  uint32_t t0 = micros();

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

  updateSnap();

  if (millis() - lastLogMs >= LOG_PERIOD_MS) {
    lastLogMs = millis();
    if (logQueue) xQueueSend(logQueue, &snap, 0);
  }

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
}

void openLog() {
  bool fresh = !LittleFS.exists(LOG_PATH);
  logFile = LittleFS.open(LOG_PATH, FILE_APPEND);
  if (logFile && fresh) {
    logFile.println(F("ms,lat,lng,agl_m,spd_ms,sats,healthy,fix,"
                      "baro_alt_m,vspd_ms,press_Pa,temp_C,"
                      "ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,imu_ok,baro_ok"));
  }
}

void logTask(void* pvParameters) {
  Snap r;
  uint32_t lastFlush = 0;
  openLog();

  for (;;) {
    if (clearRequested) {
      if (logFile) logFile.close();
      LittleFS.remove(LOG_PATH);
      openLog();
      clearRequested = false;
    }

    if (xQueueReceive(logQueue, &r, pdMS_TO_TICKS(100)) == pdTRUE && logFile) {
      logFile.printf("%lu,%.7f,%.7f,%.1f,%.1f,%u,%d,%d,%.2f,%.2f,%.1f,%.2f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%d,%d\n",
                     (unsigned long)r.ms, r.lat, r.lng, r.agl, r.spd,
                     (unsigned)r.sats, r.healthy, r.hasFix,
                     r.sens.altFilt_m, r.sens.vspeed_mps, r.sens.pressure_Pa, r.sens.temperature_C,
                     r.sens.ax, r.sens.ay, r.sens.az,
                     r.sens.gx, r.sens.gy, r.sens.gz,
                     r.sens.imuOk, r.sens.baroOk);
    }

    if (millis() - lastFlush > 1000) {
      if (logFile) logFile.flush();
      lastFlush = millis();
    }
  }
}

void logInit() {
  if (!LittleFS.begin(true)) {
    Serial.println(F("LittleFS mount failed - logging disabled"));
    return;
  }
  logQueue = xQueueCreate(32, sizeof(Snap));
  xTaskCreatePinnedToCore(logTask, "LogTask", 6144, NULL, 1, NULL, 0);
}

const char PAGE[] PROGMEM = R"rawliteral(
<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Agoge FC</title>
<style>
body{font-family:system-ui,sans-serif;margin:0;padding:12px;background:#111;color:#eee}
#st{font-size:1.2em;font-weight:bold;padding:10px;border-radius:6px;margin-bottom:10px}
.ok{background:#1b5e20}.warn{background:#b26a00}.bad{background:#b71c1c}
canvas{width:100%;max-width:520px;aspect-ratio:1;background:#1c1c1c;border:1px solid #444;display:block}
table{margin:10px 0;font-size:1.05em}td{padding:3px 14px 3px 0}td:first-child{color:#aaa}
a.btn,button{display:inline-block;background:#2962ff;color:#fff;border:0;border-radius:6px;padding:10px 14px;margin:4px 6px 4px 0;font-size:1em;text-decoration:none}
button.red{background:#6d1b1b}
</style></head><body>
<div id="st" class="warn">Connecting...</div>
<canvas id="c" width="520" height="520"></canvas>
<table>
<tr><td>Distance from pad</td><td id="dist">-</td></tr>
<tr><td>Bearing from pad</td><td id="brg">-</td></tr>
<tr><td>GPS altitude (AGL)</td><td id="agl">-</td></tr>
<tr><td>Baro altitude (AGL)</td><td id="balt">-</td></tr>
<tr><td>Vertical speed</td><td id="vs">-</td></tr>
<tr><td>Speed (GPS)</td><td id="spd">-</td></tr>
<tr><td>Accel</td><td id="acc">-</td></tr>
<tr><td>Baro temp</td><td id="tmp">-</td></tr>
<tr><td>Satellites</td><td id="sat">-</td></tr>
<tr><td>Last position</td><td id="pos">-</td></tr>
</table>
<a class="btn" href="/log.csv">Download log (CSV)</a>
<button class="red" onclick="clearLog()">Clear log</button>
<script>
const cv=document.getElementById('c'),cx=cv.getContext('2d');
let trail=[],last=null,lastOk=0,rel=null;
const $=id=>document.getElementById(id);
function toRel(d){const R=Math.PI/180;return{x:(d.lng-d.hlng)*111320*Math.cos(d.hlat*R),y:(d.lat-d.hlat)*110540};}
function draw(){
  const W=cv.width,H=cv.height;cx.clearRect(0,0,W,H);
  let m=10;for(const p of trail){m=Math.max(m,Math.abs(p.x),Math.abs(p.y));}
  const s=(W/2-30)/m,ox=W/2,oy=H/2;
  cx.strokeStyle='#333';cx.beginPath();cx.moveTo(ox,0);cx.lineTo(ox,H);cx.moveTo(0,oy);cx.lineTo(W,oy);cx.stroke();
  cx.fillStyle='#888';cx.font='14px sans-serif';cx.fillText('N',ox+6,16);cx.fillText(Math.round(m)+' m',W-70,H-8);
  cx.strokeStyle='#4fc3f7';cx.lineWidth=2;cx.beginPath();
  trail.forEach((p,i)=>{const x=ox+p.x*s,y=oy-p.y*s;i?cx.lineTo(x,y):cx.moveTo(x,y);});cx.stroke();
  cx.fillStyle='#66bb6a';cx.beginPath();cx.arc(ox,oy,6,0,7);cx.fill();
  if(rel){cx.fillStyle='#ff5252';cx.beginPath();cx.arc(ox+rel.x*s,oy-rel.y*s,7,0,7);cx.fill();}
}
function show(){
  const age=Date.now()-lastOk,st=$('st');
  if(age>2000){st.className='bad';st.textContent=lastOk?'LINK LOST - last position shown':'NO LINK';}
  else if(!last||!last.fix){st.className='warn';st.textContent='NO GPS FIX';}
  else if(last.fb){st.className='warn';st.textContent='FALLBACK (GPS data not trusted)';}
  else{st.className='ok';st.textContent='HEALTHY';}
  if(last&&last.fix&&rel){
    const dist=Math.hypot(rel.x,rel.y);let b=Math.atan2(rel.x,rel.y)*180/Math.PI;if(b<0)b+=360;
    $('dist').textContent=dist.toFixed(0)+' m';$('brg').textContent=b.toFixed(0)+'\u00b0';
    $('agl').textContent=last.agl.toFixed(1)+' m';$('spd').textContent=last.spd.toFixed(1)+' m/s';
    $('sat').textContent=last.sats;$('pos').textContent=last.lat.toFixed(6)+', '+last.lng.toFixed(6);
  }
  if(last){
    $('balt').textContent=last.baro?last.balt.toFixed(1)+' m':'SENSOR FAIL';
    $('vs').textContent=last.baro?last.vs.toFixed(1)+' m/s':'-';
    $('tmp').textContent=last.baro?last.temp.toFixed(1)+' \u00b0C':'-';
    $('acc').textContent=last.imu?Math.hypot(last.ax,last.ay,last.az).toFixed(2)+' g':'SENSOR FAIL';
  }
}
async function poll(){
  const ac=new AbortController(),t=setTimeout(()=>ac.abort(),1500);
  try{
    const r=await fetch('/data',{cache:'no-store',signal:ac.signal});
    const d=await r.json();lastOk=Date.now();last=d;
    if(d.fix){rel=toRel(d);trail.push(rel);if(trail.length>3000)trail.shift();}
  }catch(e){}
  clearTimeout(t);show();draw();
}
async function clearLog(){
  if(!confirm('Delete the recorded log on the board?'))return;
  try{await fetch('/clear');}catch(e){}
}
setInterval(poll,500);poll();
</script></body></html>
)rawliteral";

void handleRoot() {
  server.send_P(200, "text/html", PAGE);
}

void handleData() {
  Snap s;
  if (xSemaphoreTake(snapMux, pdMS_TO_TICKS(20)) != pdTRUE) {
    server.send(503, "text/plain", "busy");
    return;
  }
  s = snap;
  xSemaphoreGive(snapMux);

  char buf[640];
  snprintf(buf, sizeof(buf),
           "{\"fix\":%d,\"ok\":%d,\"fb\":%d,\"lat\":%.7f,\"lng\":%.7f,\"hlat\":%.7f,\"hlng\":%.7f,"
           "\"agl\":%.1f,\"spd\":%.1f,\"sats\":%u,\"ms\":%lu,"
           "\"imu\":%d,\"baro\":%d,\"balt\":%.2f,\"vs\":%.2f,\"p\":%.1f,\"temp\":%.2f,"
           "\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f}",
           s.hasFix, s.healthy, s.fallback, s.lat, s.lng, s.hlat, s.hlng,
           s.agl, s.spd, (unsigned)s.sats, (unsigned long)s.ms,
           s.sens.imuOk, s.sens.baroOk, s.sens.altFilt_m, s.sens.vspeed_mps,
           s.sens.pressure_Pa, s.sens.temperature_C,
           s.sens.ax, s.sens.ay, s.sens.az, s.sens.gx, s.sens.gy, s.sens.gz);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buf);
}

void handleLog() {
  File f = LittleFS.open(LOG_PATH, "r");
  if (!f) {
    server.send(404, "text/plain", "No log yet");
    return;
  }
  server.sendHeader("Content-Disposition", "attachment; filename=flight.csv");
  server.streamFile(f, "text/csv");
  f.close();
}

void handleClear() {
  clearRequested = true;
  server.send(200, "text/plain", "Log cleared");
}

void wifiInit() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.on("/log.csv", handleLog);
  server.on("/clear", handleClear);
  server.begin();

  if (MDNS.begin(MDNS_NAME)) {
    MDNS.addService("http", "tcp", 80);
  } else {
    Serial.println(F("mDNS failed - use the IP address instead"));
  }

  Serial.print(F("WiFi AP up. Join \""));
  Serial.print(AP_SSID);
  Serial.print(F("\" then open http://"));
  Serial.print(MDNS_NAME);
  Serial.print(F(".local  (or http://"));
  Serial.print(WiFi.softAPIP());
  Serial.println(F(")"));
}

void gpsTask(void* pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(5);

  for (;;) {
    gpsRead();
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

void setup() {
  ejectInit();
  Serial.begin(115200);
  snapMux = xSemaphoreCreateMutex();

  SensorInit();
  gpsInit();
  logInit();
  wifiInit();

  xTaskCreatePinnedToCore(sensorTask, "SensorTask", 4096, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(gpsTask,    "GPSTask",    6144, NULL, 2, NULL, 1);

  Serial.println(F("Agoge FC: sensors + GPS + WiFi + logging ready."));
}

void loop() {
  server.handleClient();
  delay(2);
}
