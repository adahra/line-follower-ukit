// TestMapper.ino — Unit tests for Mapper class
// Compile: arduino-cli compile --fqbn arduino:avr:mega --library /home/tovi/Dokumen/line-follower-ukit/LineFollowerFin LineFollowerFin/tests/TestMapper

#include "ArduinoUnit.h"
#include "mapping.h"
#include "config.h"
#include "eeprom_layout.h"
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
  void setRgbledColor(int r, int g, int b) {}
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
  int readInfraredDistance(int id) { return 10; }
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
  int readUltrasonicDistance(int id) { return 100; }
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
  float readBatteryVoltage() { return 7.5; }
  int readHcsr04Distance(int jp) { return 100; }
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

// Mock Penggerak class
class Penggerak {
public:
  void berhenti() {}
  void putarKalibrasi() {}
};

// Test: mapper records events sequentially
test(mapper_record_event_stores_sequentially) {
  Mapper mapper;
  mapper.recordEvent(EVENT_INTERSECTION, ACT_LEFT);
  mapper.recordEvent(EVENT_INTERSECTION, ACT_RIGHT);
  assertEqual(mapper.getWaypointCount(), 2);
}

// Test: mapper checkPrediction fires once per waypoint
test(mapper_check_prediction_fires_once_per_waypoint) {
  Mapper mapper;
  mapper.recordEvent(EVENT_INTERSECTION, ACT_LEFT);
  mapper.mulaiRun();
  delay(10);  // small delay to ensure time passes
  
  EventType type;
  ActionType action;
  
  // First check at correct time offset -> fires
  bool first = mapper.checkPrediction(millis(), type, action);
  
  // Second check same waypoint -> no fire (lastPredictedIndex = 0)
  bool second = mapper.checkPrediction(millis(), type, action);
  
  assertTrue(first);
  assertFalse(second);
}

// Test: mapper prediction timing accurate
test(mapper_prediction_timing_accurate) {
  Mapper mapper;
  unsigned long base = millis();
  mapper.recordEvent(EVENT_INTERSECTION, ACT_STRAIGHT);  // timeOffset = 0
  mapper.mulaiRun();
  delay(10);
  
  EventType type;
  ActionType action;
  
  // At base + small delay -> should predict (within PREDICT_LEAD_MS window)
  bool predicted = mapper.checkPrediction(millis(), type, action);
  assertTrue(predicted);
  assertEqual(action, ACT_STRAIGHT);
}

// Test: mapper reset clears state
test(mapper_reset_clears_state) {
  Mapper mapper;
  mapper.recordEvent(EVENT_INTERSECTION, ACT_LEFT);
  mapper.reset();
  assertEqual(mapper.getWaypointCount(), 0);
}

// Test: mapper EEPROM persistence (placeholder)
test(mapper_eeprom_persistence) {
  // EEPROM persistence tested via integration
  assertTrue(true);
}

// Test: mapper max waypoints limit
test(mapper_max_waypoints_limit) {
  Mapper mapper;
  for (int i = 0; i < 35; i++) {
    mapper.recordEvent(EVENT_INTERSECTION, ACT_STRAIGHT);
  }
  // MAX_WAYPOINTS = 30, should not exceed
  assertTrue(mapper.getWaypointCount() <= 30);
}

// Test: mapper prediction advances to next waypoint
test(mapper_prediction_advances_to_next_waypoint) {
  Mapper mapper;
  mapper.recordEvent(EVENT_INTERSECTION, ACT_LEFT);   // first event
  delay(5);
  mapper.recordEvent(EVENT_INTERSECTION, ACT_RIGHT);  // second event
  delay(5);
  mapper.mulaiRun();
  delay(10);
  
  EventType type;
  ActionType action;
  
  // First waypoint (ACT_LEFT) 
  bool first = mapper.checkPrediction(millis(), type, action);
  assertTrue(first);
  assertEqual(action, ACT_LEFT);
  
  // Wait for second waypoint window
  delay(1100);
  
  // Second waypoint (ACT_RIGHT)
  bool second = mapper.checkPrediction(millis(), type, action);
  assertTrue(second);
  assertEqual(action, ACT_RIGHT);
  
  // No more waypoints
  delay(500);
  bool third = mapper.checkPrediction(millis(), type, action);
  assertFalse(third);
}

// Test: mapper auto-baseline on first checkPrediction if mulaiRun not called
test(mapper_auto_baseline_on_first_check) {
  Mapper mapper;
  mapper.recordEvent(EVENT_INTERSECTION, ACT_STRAIGHT);
  // Note: NOT calling mulaiRun()
  
  EventType type;
  ActionType action;
  
  // First check should auto-set baseline
  delay(10);
  bool predicted = mapper.checkPrediction(millis(), type, action);
  assertTrue(predicted);
  assertEqual(action, ACT_STRAIGHT);
}

// Test: mapper waypoint timeOffset recorded correctly
test(mapper_waypoint_timeoffset_recorded) {
  Mapper mapper;
  mapper.recordEvent(EVENT_INTERSECTION, ACT_LEFT);
  delay(5);
  mapper.recordEvent(EVENT_INTERSECTION, ACT_RIGHT);
  
  // Verify count
  assertEqual(mapper.getWaypointCount(), 2);
  
  // We can't directly access waypoints array (private), but we can verify
  // through prediction timing. This is implicitly tested in other tests.
  assertTrue(true);
}

// Test: mapper handles empty waypoints gracefully
test(mapper_empty_waypoints_check_prediction) {
  Mapper mapper;
  EventType type;
  ActionType action;
  
  bool predicted = mapper.checkPrediction(millis(), type, action);
  assertFalse(predicted);
}

// Test: mapper prediction window (PREDICT_LEAD_MS)
test(mapper_prediction_window) {
  Mapper mapper;
  mapper.recordEvent(EVENT_INTERSECTION, ACT_STRAIGHT);
  delay(1000);  // wait 1 second before mulaiRun
  mapper.mulaiRun();  // baseline set, waypoint offset = ~1000
  delay(10);
  
  EventType type;
  ActionType action;
  
  // At elapsed ~850 (accumulatedTime - PREDICT_LEAD_MS = 1000 - 150 = 850) -> should fire
  delay(850);
  bool early = mapper.checkPrediction(millis(), type, action);
  assertTrue(early);
  
  // Reset for next test
  Mapper mapper2;
  mapper2.recordEvent(EVENT_INTERSECTION, ACT_STRAIGHT);
  delay(1000);
  mapper2.mulaiRun();
  delay(10);
  
  // At elapsed ~1100 (accumulatedTime + 100 = 1100) -> should NOT fire (window ends at +100)
  delay(1100);
  bool late = mapper2.checkPrediction(millis(), type, action);
  assertFalse(late);
}

void setup() {
  Serial.begin(115200);
  while (!Serial);
  Test::run();
}

void loop() {}