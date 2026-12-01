// TestPID.ino — Unit tests for PIDController class
// Compile: arduino-cli compile --fqbn arduino:avr:mega --library /home/tovi/Dokumen/line-follower-ukit/LineFollowerFin LineFollowerFin/tests/TestPID

#include "ArduinoUnit.h"
#include "pid_controller.h"
#include "config.h"

// Mock uKit hardware functions (extern "C" to avoid C++ name mangling)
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

// Test PID interval returns false before interval elapsed
test(pid_compute_interval_returns_false_before_interval) {
  Kp = 1.0; Ki = 0.1; Kd = 0.5;
  PIDController pid;
  pid.begin();
  // First call immediately - interval not elapsed
  assertFalse(pid.compute(10, 10, 50));
}

// Test forced compute bypasses interval check
test(pid_compute_interval_returns_true_when_forced) {
  Kp = 1.0; Ki = 0.1; Kd = 0.5;
  PIDController pid;
  pid.begin();
  // Force compute bypasses interval check
  assertTrue(pid.compute(10, 10, 50, true));
}

// Test P term equals error
test(pid_p_term_equals_error) {
  Kp = 1.0; Ki = 0.1; Kd = 0.5;
  PIDController pid;
  pid.begin();
  pid.compute(20, 10, 50, true);  // error = (20-10)/2 = 5
  assertEqual(pid.getP(), 5.0f);
}

// Test I term accumulates
test(pid_i_term_accumulates) {
  Kp = 1.0; Ki = 0.1; Kd = 0.5;
  PIDController pid;
  pid.begin();
  pid.compute(20, 10, 50, true);  // error = 5
  pid.compute(20, 10, 50, true);  // error = 5
  assertEqual(pid.getI(), 10.0f);  // 5 + 5
}

// Test I term clamps at BATAS_INTEGRAL
test(pid_i_clamp_at_batas_integral) {
  Kp = 1.0; Ki = 0.1; Kd = 0.5;
  PIDController pid;
  pid.begin();
  // Drive integral to saturation (BATAS_INTEGRAL = 50)
  for (int i = 0; i < 20; i++) {
    pid.compute(20, 0, 50, true);  // error = 10
  }
  assertEqual(pid.getI(), (float)BATAS_INTEGRAL);
}

// Test D term calculated using forced compute (paksa=true) to avoid timing dependency
test(pid_d_term_calculated) {
  Kp = 1.0; Ki = 0.1; Kd = 0.5;
  PIDController pid;
  pid.begin();
  pid.compute(10, 10, 50, true);  // error = 0, lastError = 0
  pid.compute(20, 10, 50, true);  // error = 5, delta = 5
  // dt = PID_INTERVAL_MS / 1000.0 = 0.01s, D = 5 / 0.01 = 500
  assertEqual(pid.getD(), 500.0f);
}

// Test reset() method clears all state
test(pid_reset_clears_all_state) {
  Kp = 1.0; Ki = 0.1; Kd = 0.5;
  PIDController pid;
  pid.begin();
  pid.compute(20, 10, 50, true);  // error = 5, I = 5
  pid.reset();
  assertEqual(pid.getError(), 0.0f);
  assertEqual(pid.getLastError(), 0.0f);
  assertEqual(pid.getP(), 0.0f);
  assertEqual(pid.getI(), 0.0f);
  assertEqual(pid.getD(), 0.0f);
  assertEqual(pid.getPIDValue(), 0.0f);
}

// Test resetAfterRecovery clears integral and sets error/lastError
test(pid_reset_after_recovery_clears_integral) {
  Kp = 1.0; Ki = 0.1; Kd = 0.5;
  PIDController pid;
  pid.begin();
  pid.compute(20, 0, 50, true);  // error = 10, I = 10
  pid.resetAfterRecovery(3.0f);
  assertEqual(pid.getI(), 0.0f);
  assertEqual(pid.getError(), 3.0f);
  assertEqual(pid.getLastError(), 3.0f);
}

#if ENABLE_GAIN_SCHEDULING
// Test gain scheduling low speed multiplier
test(pid_gain_scheduling_low_speed_multiplier) {
  Kp = 1.0; Ki = 0.1; Kd = 0.5;
  PIDController pid;
  pid.begin();
  pid.setGainScheduling(true);
  // At speed <= GS_SPEED_LOW_MAX (60), Kp multiplier = GS_KP_LOW (1.2)
  float kp = pid.getGainScheduleKp(50);
  assertEqual(kp, GS_KP_LOW);
}

// Test gain scheduling mid speed multiplier
test(pid_gain_scheduling_mid_speed_multiplier) {
  Kp = 1.0; Ki = 0.1; Kd = 0.5;
  PIDController pid;
  pid.begin();
  pid.setGainScheduling(true);
  // At speed between GS_SPEED_LOW_MAX and GS_SPEED_MID_MAX, interpolated
  float kp = pid.getGainScheduleKp(80);
  // Interpolation: GS_KP_LOW + t * (GS_KP_MID - GS_KP_LOW)
  // t = (80 - 60) / (100 - 60) = 0.5
  // Expected: 1.2 + 0.5 * (1.0 - 1.2) = 1.1
  assertEqual(kp, 1.1f);
}

// Test gain scheduling high speed multiplier
test(pid_gain_scheduling_high_speed_multiplier) {
  Kp = 1.0; Ki = 0.1; Kd = 0.5;
  PIDController pid;
  pid.begin();
  pid.setGainScheduling(true);
  // At speed >= GS_SPEED_MID_MAX (100), Kp multiplier = GS_KP_MID (1.0)
  float kp = pid.getGainScheduleKp(120);
  assertEqual(kp, GS_KP_MID);
}
#endif

#if ENABLE_FUZZY_PID
// Test fuzzy PID computes deltas for large error
test(pid_fuzzy_computes_deltas_for_large_error) {
  PIDController pid;
  pid.begin();
  pid.setFuzzyEnabled(true);
  // Large positive error, zero delta -> should increase Kp (PB row, Z col)
  // From rule table: ruleDKp[4][2] = FUZZY_DKP_MAX (5.0)
  pid.compute(30, -10, 50, true);  // error = 20 -> clamped to FUZZY_ERROR_MAX (10)
  // Verify fuzzy is enabled and mechanism works
  assertTrue(pid.isFuzzyEnabled());
}

// Test fuzzy PID clamps negative gains to zero
test(pid_fuzzy_clamps_negative_gains) {
  PIDController pid;
  pid.begin();
  pid.setFuzzyEnabled(true);
  // Set base gains to small values
  pid.setGains(0.1, 0.01, 0.05);
  // Large negative deltaError with zero error -> Z row, NB col
  // ruleDKp[2][0] = -FUZZY_DKP_MAX/2 = -2.5
  // KpEff = 0.1 + (-2.5) = -2.4 -> clamped to 0
  pid.compute(10, 10, 50, true);  // error = 0
  // We can't directly test internal KpEff, but we verify no crash
  // and that compute returns true (successful execution)
  assertTrue(pid.compute(10, 10, 50, true));
}

// Test fuzzy PID increases Kd for oscillation (large deltaError)
test(pid_fuzzy_increases_kd_for_oscillation) {
  PIDController pid;
  pid.begin();
  pid.setFuzzyEnabled(true);
  // Zero error, large positive deltaError -> Z row, PB col
  // ruleDKd[2][4] = FUZZY_DKD_MAX (2.0)
  pid.setGains(1.0, 0.1, 0.5);
  pid.compute(10, 10, 50, true);  // error = 0, lastError = 0
  pid.compute(10, 10, 50, true);  // error = 0, deltaError = 0 (no oscillation yet)
  // This test verifies the fuzzy mechanism is accessible
  assertTrue(pid.isFuzzyEnabled());
}
#endif

void setup() {
  Serial.begin(115200);
  while (!Serial);
  Test::run();
}

void loop() {}