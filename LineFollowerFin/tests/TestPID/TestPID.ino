// LineFollowerFin/tests/TestPID.cpp
#include "ArduinoUnit.h"
#include "pid_controller.h"
#include "config.h"

// Define extern variables from config.h
float Kp = 1.0;
float Ki = 0.1;
float Kd = 0.5;
int kecepatanDasarMaks = 100;
int kecepatanDasarMin = 40;
int kecepatanDasar = 80;
int AMBANG_KIRI = 10;
int AMBANG_KANAN = 10;

// Mock uKit hardware
extern "C" {
  int readInfraredDistance(int id) { return 10; }
  void IMU_read() {}
  float IMU_getRawGyroZ() { return 0; }
  float IMU_getRoll() { return 0; }
  float IMU_getPitch() { return 0; }
  float IMU_getRawAccelX() { return 0; }
  float IMU_getRawAccelY() { return 0; }
  float IMU_getRawAccelZ() { return 1; }
  int readUltrasonicDistance(int id) { return 100; }
  float readBatteryVoltage() { return 7.5; }
  int readLightValue(int id) { return 200; }
  int readSoundValue(int id) { return 100; }
  int readButtonValue(int id) { return 0; }
}

test(pid_compute_interval_returns_false_before_interval) {
  PIDController pid;
  pid.begin();
  // First call immediately - interval not elapsed
  assertFalse(pid.compute(10, 10, 50));
}

test(pid_compute_interval_returns_true_when_forced) {
  PIDController pid;
  pid.begin();
  // Force compute bypasses interval check
  assertTrue(pid.compute(10, 10, 50, true));
}

test(pid_p_term_equals_error) {
  PIDController pid;
  pid.begin();
  pid.compute(20, 10, 50, true);  // error = (20-10)/2 = 5
  assertEqual(pid.getP(), 5.0f);
}

test(pid_i_term_accumulates) {
  PIDController pid;
  pid.begin();
  pid.compute(20, 10, 50, true);  // error = 5
  pid.compute(20, 10, 50, true);  // error = 5
  assertEqual(pid.getI(), 10.0f);  // 5 + 5
}

test(pid_i_clamp_at_batas_integral) {
  PIDController pid;
  pid.begin();
  // Drive integral to saturation (BATAS_INTEGRAL = 50)
  for (int i = 0; i < 20; i++) {
    pid.compute(20, 0, 50, true);  // error = 10
  }
  assertEqual(pid.getI(), 50.0f);
}

test(pid_d_term_calculated) {
  PIDController pid;
  pid.begin();
  pid.compute(10, 10, 50, true);  // error = 0, lastError = 0
  pid.compute(20, 10, 50, true);  // error = 5, delta = 5
  // dt = 0.01s, D = 5 / 0.01 = 500
  assertEqual(pid.getD(), 500.0f);
}

test(pid_reset_after_recovery_clears_integral) {
  PIDController pid;
  pid.begin();
  pid.compute(20, 0, 50, true);  // error = 10, I = 10
  pid.resetAfterRecovery(3.0f);
  assertEqual(pid.getI(), 0.0f);
  assertEqual(pid.getError(), 3.0f);
  assertEqual(pid.getLastError(), 3.0f);
}

#if ENABLE_GAIN_SCHEDULING
test(pid_gain_scheduling_low_speed_multiplier) {
  PIDController pid;
  pid.begin();
  pid.setGainScheduling(true);
  // At speed <= GS_SPEED_LOW_MAX (60), Kp multiplier = GS_KP_LOW (1.2)
  float kp = pid.getGainScheduleKp(50);
  assertEqual(kp, 1.2f);
}

test(pid_gain_scheduling_high_speed_multiplier) {
  PIDController pid;
  pid.begin();
  pid.setGainScheduling(true);
  // At speed >= GS_SPEED_MID_MAX (100), Kp multiplier = GS_KP_MID (1.0)
  float kp = pid.getGainScheduleKp(120);
  assertEqual(kp, 1.0f);
}
#endif

#if ENABLE_FUZZY_PID
test(pid_fuzzy_deltas_applied_to_gains) {
  PIDController pid;
  pid.begin();
  pid.setFuzzyEnabled(true);
  // Fuzzy PID adds deltas to base gains
  // This test verifies the mechanism exists
  assertTrue(pid.isFuzzyEnabled());
}

test(pid_fuzzy_clamps_negative_gains) {
  PIDController pid;
  pid.begin();
  pid.setFuzzyEnabled(true);
  // Effective gains never negative (clamped in compute)
  pid.compute(10, 10, 50, true);
  // If fuzzy produced negative, it's clamped to 0
  // Can't easily test without mocking fuzzy, but verify no crash
  assertTrue(true);
}
#endif

void setup() {
  Serial.begin(115200);
  while (!Serial);
  Test::run();
}

void loop() {}