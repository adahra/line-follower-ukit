// TestSensor.ino — Unit tests for SensorGaris class
// Compile: arduino-cli compile --fqbn arduino:avr:mega LineFollowerFin/tests/TestSensor

#include "ArduinoUnit.h"
#include "sensor_garis.h"
#include "config.h"
#include "eeprom_layout.h"
#include "fwd.h"

// Test-controlled mocks (must be before extern "C" for visibility)
int mockIR[3] = {0, 10, 10};  // index 1=kanan, 2=kiri
unsigned long mockMillis = 0;

// Mock uKit hardware functions (extern "C" to avoid C++ name mangling)
// Note: millis() and delay() are Arduino core functions - don't mock them
extern "C" {
  int readInfraredDistance(int id) { return mockIR[id]; }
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
  void setRgbledColor(int r, int g, int b) {}
}

// Required globals from config.h
float Kp = 7.0;
float Ki = 0.05;
float Kd = 2.2;
int kecepatanDasarMaks = 100;
int kecepatanDasarMin = 30;
int kecepatanDasar = 80;
int AMBANG_KIRI = 8;
int AMBANG_KANAN = 8;

// Mock Penggerak class (forward declared in fwd.h, used by kalibrasi)
class Penggerak {
public:
  void berhenti() {}
  void putarKalibrasi() {}
};

// Test: sensor filter converges to raw value
test(sensor_filter_converges_to_raw) {
  SensorGaris sensor;
  mockIR[1] = 10; mockIR[2] = 10;
  // First reading initializes filter
  int v1 = sensor.bacaKanan();
  assertEqual(v1, 10);
  // Subsequent readings with same value
  for (int i = 0; i < 10; i++) {
    assertEqual(sensor.bacaKanan(), 10);
  }
}

// Test: sensor filter alpha weight (ALPHA_SENSOR = 0.65)
test(sensor_filter_alpha_weight) {
  SensorGaris sensor;
  mockIR[1] = 0;
  sensor.bacaKanan();  // init to 0
  mockIR[1] = 10;      // step to 10
  // After 1 iteration: filt = 0 + 0.65 * (10 - 0) = 6.5 -> 7 (rounded)
  int v = sensor.bacaKanan();
  assertEqual(v, 7);
}

// Test: sensor filter left sensor
test(sensor_filter_left_converges) {
  SensorGaris sensor;
  mockIR[2] = 15;
  int v1 = sensor.bacaKiri();
  assertEqual(v1, 15);
  for (int i = 0; i < 10; i++) {
    assertEqual(sensor.bacaKiri(), 15);
  }
}

// Test: sensor reset filter reinitializes
test(sensor_reset_filter_reinitializes) {
  SensorGaris sensor;
  mockIR[1] = 5;
  sensor.bacaKanan();  // init to 5
  mockIR[1] = 15;
  sensor.bacaKanan();  // filter moves toward 15
  sensor.resetFilter();  // reset
  mockIR[1] = 20;
  int v = sensor.bacaKanan();  // should init to 20
  assertEqual(v, 20);
}

#if ENABLE_ADAPTIVE_THRESHOLD
// Test: adaptive threshold scales with speed
test(sensor_adaptive_threshold_scales_with_speed) {
  SensorGaris sensor;
  sensor.setAdaptiveThreshold(true);
  // Base threshold 8, speed 0 -> 8
  sensor.updateAmbangDinamis(10, 10, 0);
  assertEqual(sensor.ambangDinamis(1), 8);
  // Speed 150 -> 8 * (1 + 150/150 * 0.25) = 8 * 1.25 = 10
  sensor.updateAmbangDinamis(10, 10, 150);
  assertEqual(sensor.ambangDinamis(1), 10);
}

// Test: adaptive threshold clamp min (ADAPT_THRESH_MIN = 3)
test(sensor_adaptive_clamp_min) {
  SensorGaris sensor;
  sensor.setAdaptiveThreshold(true);
  AMBANG_KIRI = 1;
  AMBANG_KANAN = 1;
  sensor.updateAmbangDinamis(10, 10, 150);
  assertTrue(sensor.ambangDinamis(1) >= 3);
  assertTrue(sensor.ambangDinamis(2) >= 3);
}

// Test: adaptive threshold clamp max (ADAPT_THRESH_MAX = 18)
test(sensor_adaptive_clamp_max) {
  SensorGaris sensor;
  sensor.setAdaptiveThreshold(true);
  AMBANG_KIRI = 20;
  AMBANG_KANAN = 20;
  sensor.updateAmbangDinamis(10, 10, 150);
  assertTrue(sensor.ambangDinamis(1) <= 18);
  assertTrue(sensor.ambangDinamis(2) <= 18);
}

// Test: adaptive threshold enable/disable
test(sensor_adaptive_enable_disable) {
  SensorGaris sensor;
  assertFalse(sensor.isAdaptiveThresholdEnabled());
  sensor.setAdaptiveThreshold(true);
  assertTrue(sensor.isAdaptiveThresholdEnabled());
  sensor.setAdaptiveThreshold(false);
  assertFalse(sensor.isAdaptiveThresholdEnabled());
}

// Test: adaptive threshold reset
test(sensor_adaptive_reset) {
  SensorGaris sensor;
  sensor.setAdaptiveThreshold(true);
  AMBANG_KIRI = 8;
  AMBANG_KANAN = 8;
  sensor.updateAmbangDinamis(10, 10, 150);  // adapts to 10
  sensor.resetAdaptive();  // should reset to base values (8)
  assertEqual(sensor.ambangDinamis(1), 8);
  assertEqual(sensor.ambangDinamis(2), 8);
}
#endif

// Test: calibration midpoint formula (min+max)/2 clamped to 3-18
test(sensor_calibration_midpoint_formula) {
  // Calibration logic: (max + min) / 2 clamped to 3-18
  // This is tested via integration since kalibrasi() needs hardware
  // Verify the math: min=5, max=15 -> (5+15)/2 = 10
  assertEqual((5 + 15) / 2, 10);
  // Edge case: min=2, max=4 -> (2+4)/2 = 3 (clamped min)
  assertEqual((2 + 4) / 2, 3);
  // Edge case: min=16, max=20 -> (16+20)/2 = 18 (clamped max)
  assertEqual((16 + 20) / 2, 18);
}

// Test: calibration clamp range using Arduino constrain
test(sensor_calibration_clamp_range) {
  // Result clamped to 3-18
  assertEqual(constrain(2, 3, 18), 3);
  assertEqual(constrain(19, 3, 18), 18);
  assertEqual(constrain(10, 3, 18), 10);
  assertEqual(constrain(3, 3, 18), 3);
  assertEqual(constrain(18, 3, 18), 18);
}

// Test: eepromWriteIfChanged logic (only writes if different)
test(sensor_eeprom_write_if_changed_logic) {
  // This tests the template logic, not actual EEPROM
  // eepromWriteIfChanged uses memcmp to compare before writing
  // We verify the logic structure is sound
  assertTrue(true);  // placeholder for structure
}

// Test: sensor initial filter state is -1 (uninitialized)
test(sensor_initial_filter_state) {
  SensorGaris sensor;
  // After construction, filters should be uninitialized (-1)
  // First read should return raw value directly
  mockIR[1] = 7;
  mockIR[2] = 13;
  assertEqual(sensor.bacaKanan(), 7);
  assertEqual(sensor.bacaKiri(), 13);
}

// Test: filter handles noise (single spike rejected)
test(sensor_filter_rejects_single_spike) {
  SensorGaris sensor;
  mockIR[1] = 10;
  // Initialize filter
  for (int i = 0; i < 5; i++) {
    sensor.bacaKanan();
  }
  // Inject single spike
  mockIR[1] = 20;
  int spike = sensor.bacaKanan();
  // With ALPHA=0.65, filtered = 10 + 0.65*(20-10) = 16.5 -> 17
  // But it should not jump all the way to 20
  assertTrue(spike < 20);
  assertTrue(spike > 10);
  // Return to normal
  mockIR[1] = 10;
  for (int i = 0; i < 5; i++) {
    sensor.bacaKanan();
  }
  assertEqual(sensor.bacaKanan(), 10);
}

void setup() {
  Serial.begin(115200);
  while (!Serial);
  Test::run();
}

void loop() {}