// Mock ukit_extern.h for testing
#ifndef UKIT_EXTERN_H
#define UKIT_EXTERN_H

#include <Arduino.h>

// Mock classes
class uKitMotor {
public:
  void setMotorTurn(int id, int pwmDuty) {}
  void setMotorTurnAdj(int id, int speed, int time) {}
  int readMotorSpeed(int id) { return 0; }
  void setMotorStop(int id) {}
  void setMotorsStop(int ids, int length) {}
  void MotorSetID(int id_old, int id_new) {}
  int MotorCheckID(int id) { return 0; }
  void StopServo() {}
};
extern uKitMotor uKitMotor;

class uKitServo {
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
};
extern uKitServo uKitServo;

class uKitSensor {
public:
  void setEyelightPetalu(int id, int a, int b) {}
  void setEyelightSceneUntil(int id, int a, int b) {}
  void setEyelightLookUntil(int id, int a, int b, int c, int d, int e) {}
  void setUltrasonicRgbled(int id, int r, int g, int b) {}
  void setUltrasonicRgbledOff(int id) {}
  void setAllSensorOff() {}
  int readLightValue(int id) { return 200; }
  int readSoundValue(int id) { return 100; }
  int readInfraredDistance(int id) { extern int mockIR[3]; return mockIR[id]; }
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
};
extern uKitSensor uKitSensor;

class uKitId {
public:
  void setDeciveId() {}
  int getDeciveId() { return 0; }
  int getCpuUUID() { return 0; }
};
extern uKitId uKitId;

class OnBoardHW {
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
};
extern OnBoardHW Sensor;

class TransforRobot {
public:
  void forward(int a) {}
  void turnL(int speed) {}
  void turnR(int speed) {}
  void back(int speed) {}
  void stops() {}
  void turn_L(int speed) {}
  void turn_R(int speed) {}
  void turn_U(int speed) {}
  void one_step(int speed, int time) {}
  void motion_case(int cases, int times) {}
  void motion_forward(int times) {}
  void motion_car(int times) {}
  void motion_getup(int times) {}
  void motion_sitdown(int times) {}
  void motion_back(int times) {}
  void motion_left_shift(int times) {}
  void motion_right_shift(int times) {}
  void motion_turn_left(int times) {}
  void motion_turn_right(int times) {}
  void motion_omotion(int times) {}
  void motion_button(int times) {}
  void motion_lift(int times) {}
  void motion_lift_hand(int times) {}
  void motion_head(int times) {}
  void motion_zero(int times) {}
};
extern TransforRobot transfor_robot;

class VisionDiscrim {
public:
  void VisionIdentity(int iId, int iType, int iTimeOut) {}
  void VisionEnable(int iVal, int iType) {}
  void VisionOffset(int iId) {}
};
extern VisionDiscrim mVisionDiscrim;

class ClickButton {
public:
  void Update() {}
  int clicks = 0;
  int depressed = 0;
};
extern ClickButton button1;

// Global state variables
extern bool protocolRunState;
extern bool flexiTimerFlag;
extern bool butonTimer;
extern String inputString;
extern String strLoopCmd;
extern int timeTimes;
extern int timeFlag;
extern int buttonFlag;

// Test mock array
extern int mockIR[3];

#endif