#include <Arduino.h>
#include <Wire.h>

extern "C" {
  #include "math_utils.h"
  #include "quarternion.h"
  #include "estimator.h"
}

#define SDA_PIN       8
#define SCL_PIN       9
#define MPU_ADDR      0x68

// Scale factors for ±500 deg/s and ±4g
#define GYRO_SCALE    (DEG_TO_RAD / 65.5f)
#define ACCEL_SCALE   (1.0f / 8192.0f)

estimator_t est;
vec3_t gyro_bias = {0.0f, 0.0f, 0.0f};
unsigned long last_us = 0;
unsigned long last_print_ms = 0;

void mpu_write(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

void mpu_read_raw(vec3_t *gyro, vec3_t *accel) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // ACCEL_XOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // skip temperature
  int16_t gx = (Wire.read() << 8) | Wire.read();
  int16_t gy = (Wire.read() << 8) | Wire.read();
  int16_t gz = (Wire.read() << 8) | Wire.read();

  accel->x = ax * ACCEL_SCALE;
  accel->y = ay * ACCEL_SCALE;
  accel->z = az * ACCEL_SCALE;

  gyro->x = gx * GYRO_SCALE;
  gyro->y = gy * GYRO_SCALE;
  gyro->z = gz * GYRO_SCALE;
}

void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  delay(100);

  // Wake up MPU6050 & configure ranges + 42 Hz DLPF
  mpu_write(0x6B, 0x00); // PWR_MGMT_1: wake up
  mpu_write(0x1A, 0x03); // CONFIG: DLPF = 42 Hz
  mpu_write(0x1B, 0x08); // GYRO_CONFIG: ±500 deg/s
  mpu_write(0x1C, 0x08); // ACCEL_CONFIG: ±4g

  // Calibrate gyro bias (keep board flat and still)
  vec3_t g, a;
  for (int i = 0; i < 500; i++) {
    mpu_read_raw(&g, &a);
    gyro_bias.x += g.x;
    gyro_bias.y += g.y;
    gyro_bias.z += g.z;
    delay(2);
  }
  gyro_bias.x /= 500.0f;
  gyro_bias.y /= 500.0f;
  gyro_bias.z /= 500.0f;

  estimator_init(&est, 1.5f, 0.02f);
  last_us = micros();
}

void loop() {
  unsigned long now_us = micros();
  if (now_us - last_us >= 5000) { // 200 Hz loop
    float dt = (now_us - last_us) * 1e-6f;
    last_us = now_us;

    vec3_t gyro, accel;
    mpu_read_raw(&gyro, &accel);
    gyro.x -= gyro_bias.x;
    gyro.y -= gyro_bias.y;
    gyro.z -= gyro_bias.z;

    estimator_update(&est, gyro, accel, dt);
  }

  // Stream quaternion at 50 Hz
  if (millis() - last_print_ms >= 20) {
    last_print_ms = millis();
    Serial.printf("%.4f,%.4f,%.4f,%.4f\n", est.q.w, est.q.x, est.q.y, est.q.z);
  }
}