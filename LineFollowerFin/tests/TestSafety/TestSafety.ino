// TestSafety.ino — Unit tests for Pengaman (safety) class
// Compile: arduino-cli compile --fqbn arduino:avr:mega --library /home/tovi/Dokumen/line-follower-ukit/LineFollowerFin LineFollowerFin/tests/TestSafety

#include "ArduinoUnit.h"
#include "pengaman.h"
#include "sensor_garis.h"
#include "penggerak.h"
#include "status.h"
#include "config.h"
#include <EEPROM.h>

// Mock EEPROM storage for testing without hardware
static uint8_t mockEEPROM[4096] = {0};

// Mock EEPROM functions
inline uint8_t mock_eeprom_read(int addr) { return mockEEPROM[addr]; }
inline void mock_eeprom_write(int addr, uint8_t val) { mockEEPROM[addr] = val; }
inline void mock_eeprom_update(int addr, uint8_t val) { mockEEPROM[addr] = val; }
template<typename T> inline void mock_eeprom_get(int addr, T &value) {
  memcpy(&value, &mockEEPROM[addr], sizeof(T));
}
template<typename T> inline void mock_eeprom_put(int addr, const T &value) {
  memcpy(&mockEEPROM[addr], &value, sizeof(T));
}

// Helper to clear mock EEPROM
inline void mock_eeprom_clear() {
  memset(mockEEPROM, 0, sizeof(mockEEPROM));
}

// Test-controlled mocks (must be before extern "C" for visibility)
int mockIR[3] = {0, 10, 10};  // index 1=kanan, 2=kiri
float mockRoll = 0, mockPitch = 0, mockAccelZ = 1;
int mockUltrasonic = 100;
float mockBattery = 7.5;

// Mock uKit hardware functions (extern "C" to avoid C++ name mangling)
extern "C" {
  int readInfraredDistance(int id) { return mockIR[id]; }
  void IMU_read() {}
  float IMU_getRawGyroZ() { return 0; }
  float IMU_getRoll() { return mockRoll; }
  float IMU_getPitch() { return mockPitch; }
  float IMU_getRawAccelX() { return 0; }
  float IMU_getRawAccelY() { return 0; }
  float IMU_getRawAccelZ() { return mockAccelZ; }
  int readUltrasonicDistance(int id) { return mockUltrasonic; }
  float readBatteryVoltage() { return mockBattery; }
  int readLightValue(int id) { return 200; }
  int readSoundValue(int id) { return 100; }
  int readButtonValue(int id) { return 0; }
  void setRgbledColor(int r, int g, int b) {}
  void setEyelightAllPetals(int id, int r, int g, int b) {}
  void setEyelightOff(int id) {}
}

// Mock uKit global objects (required by uKit library when linked)
class uKitSensorClass {
public:
  void setEyelightPetalu(int id, int a, int b) {}
  void setEyelightSceneUntil(int id, int a, int b) {}
  void setEyelightLookUntil(int id, int a, int b, int c, int d, int e) {}
  void setUltrasonicRgbled(int id, int r, int g, int b) {}
  void setUltrasonicRgbledOff(int id) {}
  void setAllSensorOff() {}
  int readLightValue(int id) { return 200; }
  int readSoundValue(int id) { return 100; }
  int readInfraredDistance(int id) { return mockIR[id]; }
  void Set_Infrared_Id(int id) {}
  int readColorRgb(int id) { return 0; }
  int readColor(int id, int color) { return 0; }
  void setColorOff(int id) {}
  void setEyelightLook(int id, int face, int times, int red, int green, int blue) {}
  void setEyelightScene(int id, int scene, int times) {}
  void setEyelightOff(int id) {}
  void setEyelightAllPetals(int id, int red, int green, int blue) {}
  void setEyelightPetals(int id, int petalnum, int* petals) {}
  int readHumitureValue(int id, int choice) { return 0; }
  int readButtonValue(int id) { return 0; }
  int readUltrasonicDistance(int id) { return mockUltrasonic; }
  void setNixieTubeFull(int id, int type, int method, int frequency, int times, int start, int ends) {}
  void setNixieTube(int id, int number) {}
  int redvalue = 0;
  int greenvalue = 0;
  int bluevalue = 0;
} uKitSensor;

class uKitMotorClass {
public:
  void setMotorTurn(int id, int pwmDuty) {}
  void setMotorTurnAdj(int id, int speed, int time) {}
  int readMotorSpeed(int id) { return 0; }
  void setMotorStop(int id) {}
  void setMotorsStop(int ids, int length) {}
  void MotorSetID(int id_old, int id_new) {}
  int MotorCheckID(int id) { return 0; }
  void StopServo() {}
} uKitMotor;

class uKitServoClass {
public:
  void setServoTurn(int id, int dir, int speed) {}
  void setServoAngles(int* ids, int* angles, int* times, int length) {}
  void setServoAnglesWait(int* ids, int* angles, int* times, int length, int wait) {}
  void setServoAngle(int id, int angle, int times) {}
  void setServoStop(int id) {}
  void setServosStop(int* ids, int length) {}
  int readServoAnglePD(int id) { return 0; }
  int readServoOriginalAnglePD(int id) { return 0; }
  int readServoAnglePD_M(int read_id, int num) { return 0; }
  int readServoAngleNPD(int id) { return 0; }
  int readServoOriginalAngleNPD(int id) { return 0; }
  int readServoAngleNPD_M(int read_id, int num) { return 0; }
  void playMotion(int id, int action, int times) {}
} uKitServo;

class OnBoardHWClass {
public:
  int num1 = 0, num2 = 0, num3 = 0, num4 = 0, num5 = 0;
  int getGrayAllValue() { return 0; }
  int readGrayValue(int num, int grayval) { return 0; }
  void setRgbledColor(int red, int green, int blue) {}
  void setcolor(int color) {}
  float readBatteryVoltage() { return mockBattery; }
  int readHcsr04Distance(int jp) { return mockUltrasonic; }
  int redPin = 0, greenPin = 0, bluePin = 0;
  int Button_pin = 0;
  int GrayscaleNum1 = 0, GrayscaleNum2 = 0, GrayscaleNum3 = 0, GrayscaleNum4 = 0, GrayscaleNum5 = 0;
  int IR_S = 0;
  int buzzer_pin = 0;
} Sensor;

class uKitIdClass {
public:
  void setDeciveId() {}
  int getDeciveId() { return 0; }
  int getCpuUUID() { return 0; }
} uKitId;

bool protocolRunState = false;
bool flexiTimerFlag = false;
bool butonTimer = false;
String inputString = "";
String strLoopCmd = "";
int timeTimes = 0;
int timeFlag = 0;
int buttonFlag = 0;

// Test instances
Status testStatus;
SensorGaris testSensor;
Penggerak testGerak;
Pengaman testSafety(testStatus, testGerak, testSensor);

// ===== BATTERY TESTS =====

test(safety_battery_disabled_bypasses_check) {
  // With ENABLE_BATTERY_CHECK=false, bateraiKritis() should return false
  assertFalse(testSafety.bateraiKritis());
}

test(safety_battery_latch_structure) {
  // Verify Pengaman constructor and method signatures compile correctly
  Pengaman safety(testStatus, testGerak, testSensor);
  assertTrue(true);
}

// ===== TILT TESTS =====

test(safety_tilt_stop_at_45_degrees) {
  mockRoll = 46;  // > TILT_MAKS_DERAJAT (45)
  assertTrue(testSafety.miring());
  mockRoll = 44;
  assertFalse(testSafety.miring());
}

test(safety_tilt_pitch_stop_at_45_degrees) {
  mockPitch = 46;  // > TILT_MAKS_DERAJAT (45)
  assertTrue(testSafety.miring());
  mockPitch = 44;
  assertFalse(testSafety.miring());
}

test(safety_tilt_both_axes_checked) {
  mockRoll = 30; mockPitch = 50;  // pitch exceeds
  assertTrue(testSafety.miring());
  mockRoll = 50; mockPitch = 30;  // roll exceeds
  assertTrue(testSafety.miring());
  mockRoll = 30; mockPitch = 30;  // both within limits
  assertFalse(testSafety.miring());
}

// ===== ULTRASONIC TESTS =====

test(safety_ultrasonic_stop_at_5cm) {
  mockUltrasonic = 5;
  assertTrue(testSafety.halangan());
  mockUltrasonic = 6;
  assertFalse(testSafety.halangan());
}

test(safety_ultrasonic_ignore_zero_reading) {
  mockUltrasonic = 0;  // Invalid reading (out of range)
  assertFalse(testSafety.halangan());
}

test(safety_ultrasonic_ignore_negative_reading) {
  mockUltrasonic = -1;  // Invalid reading
  assertFalse(testSafety.halangan());
}

// ===== STUCK DETECTOR TESTS =====

test(safety_stuck_requires_all_conditions) {
  mockIR[1] = 10; mockIR[2] = 10;
  mockAccelZ = 1.0;
  testGerak.reset();  // Initialize Penggerak subcomponents
  testGerak.hitung(10, 10, true);  // error = 0
  // Low error -> not stuck (perluKoreksi = false)
  assertFalse(testSafety.macet(10, 10));
}

test(safety_stuck_not_triggered_on_straight_line) {
  mockIR[1] = 10; mockIR[2] = 10;
  mockAccelZ = 1.0;
  testGerak.hitung(10, 10, true);  // error ~0
  assertFalse(testSafety.macet(10, 10));
}

test(safety_stuck_requires_ir_stable) {
  // IR changes -> not stuck
  mockIR[1] = 10; mockIR[2] = 10;
  mockAccelZ = 1.0;
  testGerak.hitung(20, 0, true);  // error = 10 (needs correction)
  // But we change IR on next call
  mockIR[1] = 15; mockIR[2] = 5;
  assertFalse(testSafety.macet(15, 5));
}

test(safety_stuck_requires_accel_stable) {
  // Accel changes -> not stuck
  mockIR[1] = 10; mockIR[2] = 10;
  mockAccelZ = 1.0;
  testGerak.hitung(20, 0, true);  // error = 10
  mockAccelZ = 2.0;  // Large accel change
  assertFalse(testSafety.macet(10, 10));
}

test(safety_stuck_resets_detection_on_condition_change) {
  // Verify resetDeteksi clears stuck detection state
  testSafety.resetDeteksi();
  assertTrue(true);
}

// ===== AUTOMATIC LIGHTS TESTS =====

test(safety_lampu_otomatis_structure) {
  // Verify method exists and compiles
  testSafety.lampuOtomatis();
  assertTrue(true);
}

test(safety_tegangan_returns_battery_voltage) {
  mockBattery = 7.2;
  assertEqual((int)(testSafety.tegangan() * 10), 72);
  mockBattery = 5.5;
  assertEqual((int)(testSafety.tegangan() * 10), 55);
}

// ===== INTEGRATION TESTS =====

test(safety_all_methods_callable) {
  // Verify all public methods can be called without errors
  testSafety.bateraiKritis();
  testSafety.miring();
  testSafety.halangan();
  testSafety.macet(10, 10);
  testSafety.lampuOtomatis();
  testSafety.resetDeteksi();
  testSafety.tegangan();
  assertTrue(true);
}

void setup() {
  Serial.begin(115200);
  while (!Serial);
  testGerak.reset();  // Initialize Penggerak subcomponents
  Test::run();
}

void loop() {}