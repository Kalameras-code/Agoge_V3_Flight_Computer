#include <Wire.h>
#include <MPU6050.h>

// Shared I2C pins
#define SDA_PIN 8
#define SCL_PIN 9

MPU6050 mpu;

// IMU (16g accel, 2000 dps gyro)
float ax = 0.0, ay = 0.0, az = 0.0;   // g
float gx = 0.0, gy = 0.0, gz = 0.0;   // deg/s

void mpuReadings() {
  int16_t raw_ax, raw_ay, raw_az, raw_gx, raw_gy, raw_gz;
  mpu.getMotion6(&raw_ax, &raw_ay, &raw_az, &raw_gx, &raw_gy, &raw_gz);

 
  ax = raw_ax / 2048.0;
  ay = raw_ay / 2048.0;
  az = raw_az / 2048.0;

  gx = raw_gx / 16.4;
  gy = raw_gy / 16.4;
  gz = raw_gz / 16.4;
}

void setup() {
  Serial.begin(115200);

  Wire.begin(SDA_PIN, SCL_PIN);
  mpu.initialize();

  mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_16);
  mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_2000);

  if (mpu.testConnection()) {
    Serial.println("MPU6050 connected.");
  } else {
    Serial.println("MPU6050 connection FAILED - check wiring/pins.");
  }
}

void loop() {
  mpuReadings();


  Serial.print("Accel (g): ");
  Serial.print(ax, 2); Serial.print(", ");
  Serial.print(ay, 2); Serial.print(", ");
  Serial.print(az, 2);

  Serial.print(" | Gyro (deg/s): ");
  Serial.print(gx, 2); Serial.print(", ");
  Serial.print(gy, 2); Serial.print(", ");
  Serial.println(gz, 2);

  delay(20);  // same loop delay as the last flight code
}
