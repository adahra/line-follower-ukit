// profile_manager.h — Multi-track profile storage & management.
#ifndef PROFILE_MANAGER_H
#define PROFILE_MANAGER_H

#include <Arduino.h>
#include <EEPROM.h>
#include "config.h"
#include "eeprom_layout.h"
#include "track_classifier.h"

#define TRACK_PROFILE_VERSION 1
#define PROFILE_MAGIC 0x5452434B  // "TRCK"
#define MAX_PROFILES 2
#define PROFILE_SIZE 256

struct TrackProfile {
  uint32_t signature_hash = 0;
  uint8_t version = 0;
  char name[12] = {0};
  uint16_t lap_count = 0;
  uint32_t last_updated = 0;

  float Kp = 7.0f;
  float Ki = 0.05f;
  float Kd = 2.2f;
  int16_t speed_max = 85;
  int16_t speed_min = 40;
  uint8_t turbo_enabled = 1;
  int16_t ambang_kiri = 8;
  int16_t ambang_kanan = 8;

  uint8_t segment_count = 0;
  TrackSegment segments[20];

  uint32_t best_lap_ms = 0;
  uint32_t avg_lap_ms = 0;
  uint16_t convergence_laps = 0;
};

class ProfileManager {
public:
  ProfileManager();
  
  void begin();
  
  int findMatchingProfile(uint32_t signatureHash, uint8_t threshold = SIGNATURE_MATCH_THRESHOLD);
  
  bool activateProfile(int index);
  
  int saveProfile(const TrackFeatures& features,
                  float Kp, float Ki, float Kd,
                  int16_t speedMax, int16_t speedMin,
                  int16_t ambangKiri, int16_t ambangKanan,
                  const char* name = "Auto");
  
  const TrackProfile* getActiveProfile() const;
  const TrackProfile* getProfile(int index) const;
  int getProfileCount() const { return profileCount_; }
  int getActiveIndex() const { return activeIndex_; }
  
  void listProfiles();
  bool deleteProfile(int index);
  bool renameProfile(int index, const char* name);
  void printProfile(int index) const;

private:
  TrackProfile profiles_[MAX_PROFILES];
  int profileCount_ = 0;
  int activeIndex_ = -1;
  
  void loadFromEEPROM();
  void saveToEEPROM(int slot);
  void saveHeader();
  uint32_t profileAddr(int slot, int offset) const;
  static void eepromWriteIfChanged(uint32_t addr, const void* value, size_t size);
};

#endif // PROFILE_MANAGER_H