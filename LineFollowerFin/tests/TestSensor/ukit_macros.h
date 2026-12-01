// Mock ukit_macros.h for testing
#ifndef UKIT_MACROS_H
#define UKIT_MACROS_H

// uKitSensor_API - map to mock functions
#define readInfraredDistance(id) uKitSensor.readInfraredDistance(id)
#define readLightValue(id) uKitSensor.readLightValue(id)
#define readSoundValue(id) uKitSensor.readSoundValue(id)
#define readUltrasonicDistance(id) uKitSensor.readUltrasonicDistance(id)
#define readButtonValue(id) uKitSensor.readButtonValue(id)
#define setRgbledColor(red,green,blue) Sensor.setRgbledColor(red,green,blue)
#define readBatteryVoltage() Sensor.readBatteryVoltage()

// IMU namespace mock
namespace IMU {
  inline void read() {}
  inline float getRawGyroZ() { return 0; }
  inline float getRoll() { return 0; }
  inline float getPitch() { return 0; }
  inline float getRawAccelX() { return 0; }
  inline float getRawAccelY() { return 0; }
  inline float getRawAccelZ() { return 1; }
}

#endif