// Mock KalmanMPU6050.h for testing
#ifndef KALMAN_MPU6050_H
#define KALMAN_MPU6050_H

#include <Arduino.h>

// Minimal IMU class for testing
class KalmanMPU6050 {
public:
  void init() {}
  void read() {}
  float getRawGyroZ() { return 0; }
  float getRoll() { return 0; }
  float getPitch() { return 0; }
  float getRawAccelX() { return 0; }
  float getRawAccelY() { return 0; }
  float getRawAccelZ() { return 1; }
};

#endif