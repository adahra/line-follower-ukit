// profile_manager.cpp — Multi-track profile storage implementation.
#include "profile_manager.h"
#include "ukit_wrapper.h"

ProfileManager::ProfileManager() {
  profileCount_ = 0;
  activeIndex_ = -1;
  memset(profiles_, 0, sizeof(profiles_));
}

void ProfileManager::begin() {
  loadFromEEPROM();
  if (profileCount_ > 0 && activeIndex_ >= 0 && activeIndex_ < profileCount_) {
    Serial.print(F("Profile manager: "));
    Serial.print(profileCount_);
    Serial.print(F(" profiles loaded, active: "));
    Serial.println(profiles_[activeIndex_].name);
  } else {
    Serial.println(F("Profile manager: no profiles found"));
  }
}

uint32_t ProfileManager::profileAddr(int slot, int offset) const {
  return (uint32_t)EEPROM_ADDR::EE_ADDR_NEXT_FREE + (uint32_t)slot * PROFILE_SIZE + (uint32_t)offset;
}

void ProfileManager::eepromWriteIfChanged(uint32_t addr, const void* value, size_t size) {
  uint8_t buffer[64];
  if (size > sizeof(buffer)) return;
  EEPROM.get(addr, buffer);
  if (memcmp(buffer, value, size) != 0) {
    EEPROM.put(addr, value);
  }
}

void ProfileManager::loadFromEEPROM() {
  profileCount_ = 0;
  activeIndex_ = -1;
  memset(profiles_, 0, sizeof(profiles_));

  uint32_t magic = 0;
  EEPROM.get(EEPROM_ADDR::EE_ADDR_NEXT_FREE, magic);
  if (magic != PROFILE_MAGIC) {
    return;
  }

  uint16_t count = 0;
  EEPROM.get(EEPROM_ADDR::EE_ADDR_NEXT_FREE + 4, count);
  if (count > MAX_PROFILES) count = MAX_PROFILES;

  uint16_t active = 0;
  EEPROM.get(EEPROM_ADDR::EE_ADDR_NEXT_FREE + 6, active);
  if (active < count) activeIndex_ = active;
  else activeIndex_ = -1;

  for (int i = 0; i < count; i++) {
    uint32_t base = profileAddr(i, 0);
    TrackProfile p;
    EEPROM.get(base, p);
    
    if (p.version == TRACK_PROFILE_VERSION && p.signature_hash != 0) {
      profiles_[profileCount_++] = p;
    }
  }
}

void ProfileManager::saveHeader() {
  uint32_t magic = PROFILE_MAGIC;
  eepromWriteIfChanged(EEPROM_ADDR::EE_ADDR_NEXT_FREE, &magic, 4);
  eepromWriteIfChanged(EEPROM_ADDR::EE_ADDR_NEXT_FREE + 4, &profileCount_, 2);
  eepromWriteIfChanged(EEPROM_ADDR::EE_ADDR_NEXT_FREE + 6, &activeIndex_, 2);
}

void ProfileManager::saveToEEPROM(int slot) {
  if (slot < 0 || slot >= profileCount_) return;
  
  uint32_t base = profileAddr(slot, 0);
  TrackProfile& p = profiles_[slot];
  p.version = TRACK_PROFILE_VERSION;
  p.last_updated = millis();
  
  EEPROM.put(base, p);
  saveHeader();
}

int ProfileManager::findMatchingProfile(uint32_t signatureHash, uint8_t threshold) {
  for (int i = 0; i < profileCount_; i++) {
    if (profiles_[i].signature_hash == 0) continue;
    uint8_t similarity = 100;
    if (profiles_[i].signature_hash != signatureHash) {
      uint32_t xorVal = profiles_[i].signature_hash ^ signatureHash;
      uint8_t diffBits = 0;
      for (uint8_t b = 0; b < 32; b++) {
        if (xorVal & (1u << b)) diffBits++;
      }
      similarity = (uint8_t)(100.0f * (32 - diffBits) / 32.0f);
    }
    if (similarity >= threshold) {
      return i;
    }
  }
  return -1;
}

bool ProfileManager::activateProfile(int index) {
  if (index < 0 || index >= profileCount_) return false;
  activeIndex_ = index;
  saveHeader();
  return true;
}

int ProfileManager::saveProfile(const TrackFeatures& features,
                                float Kp, float Ki, float Kd,
                                int16_t speedMax, int16_t speedMin,
                                int16_t ambangKiri, int16_t ambangKanan,
                                const char* name) {
  int slot = -1;
  
  if (profileCount_ < MAX_PROFILES) {
    slot = profileCount_;
    profileCount_++;
  } else {
    uint32_t oldestTime = 0xFFFFFFFF;
    for (int i = 0; i < MAX_PROFILES; i++) {
      if (profiles_[i].last_updated < oldestTime) {
        oldestTime = profiles_[i].last_updated;
        slot = i;
      }
    }
  }
  
  if (slot < 0) return -1;
  
  TrackProfile& p = profiles_[slot];
  memset(&p, 0, sizeof(TrackProfile));
  
  p.signature_hash = features.segment_hash;
  p.version = TRACK_PROFILE_VERSION;
  strncpy(p.name, name, 11);
  p.name[11] = '\0';
  p.Kp = Kp;
  p.Ki = Ki;
  p.Kd = Kd;
  p.speed_max = speedMax;
  p.speed_min = speedMin;
  p.ambang_kiri = ambangKiri;
  p.ambang_kanan = ambangKanan;
  p.turbo_enabled = 1;
  p.segment_count = min(20, (int)features.segment_count);
  
  for (uint8_t i = 0; i < p.segment_count; i++) {
    p.segments[i] = features.segments[i];
  }
  
  saveToEEPROM(slot);
  
  if (activeIndex_ < 0) {
    activeIndex_ = slot;
    saveHeader();
  }
  
  return slot;
}

const TrackProfile* ProfileManager::getActiveProfile() const {
  if (activeIndex_ >= 0 && activeIndex_ < profileCount_) {
    return &profiles_[activeIndex_];
  }
  return nullptr;
}

const TrackProfile* ProfileManager::getProfile(int index) const {
  if (index >= 0 && index < profileCount_) {
    return &profiles_[index];
  }
  return nullptr;
}

void ProfileManager::listProfiles() {
  Serial.println(F("--- Saved Profiles ---"));
  for (int i = 0; i < profileCount_; i++) {
    const TrackProfile& p = profiles_[i];
    Serial.print(i);
    Serial.print(F(": "));
    Serial.print(p.name);
    Serial.print(F(" (sig=0x"));
    Serial.print(p.signature_hash, HEX);
    Serial.print(F(") laps="));
    Serial.print(p.lap_count);
    if (p.best_lap_ms > 0) {
      Serial.print(F(" best="));
      Serial.print(p.best_lap_ms / 1000.0f, 2);
      Serial.print(F("s"));
    }
    if (i == activeIndex_) Serial.print(F(" [ACTIVE]"));
    Serial.println();
  }
  Serial.println(F("----------------------"));
}

bool ProfileManager::deleteProfile(int index) {
  if (index < 0 || index >= profileCount_) return false;
  
  for (int i = index; i < profileCount_ - 1; i++) {
    profiles_[i] = profiles_[i + 1];
  }
  memset(&profiles_[profileCount_ - 1], 0, sizeof(TrackProfile));
  profileCount_--;
  
  if (activeIndex_ >= profileCount_) {
    activeIndex_ = profileCount_ > 0 ? 0 : -1;
  }
  
  saveHeader();
  for (int i = 0; i < profileCount_; i++) {
    saveToEEPROM(i);
  }
  return true;
}

bool ProfileManager::renameProfile(int index, const char* name) {
  if (index < 0 || index >= profileCount_) return false;
  strncpy(profiles_[index].name, name, 11);
  profiles_[index].name[11] = '\0';
  saveToEEPROM(index);
  return true;
}

void ProfileManager::printProfile(int index) const {
  if (index < 0 || index >= profileCount_) return;
  const TrackProfile& p = profiles_[index];
  Serial.print(F("Profile "));
  Serial.print(index);
  Serial.print(F(": "));
  Serial.println(p.name);
  Serial.print(F("  Signature: 0x"));
  Serial.println(p.signature_hash, HEX);
  Serial.print(F("  PID: Kp="));
  Serial.print(p.Kp);
  Serial.print(F(" Ki="));
  Serial.print(p.Ki);
  Serial.print(F(" Kd="));
  Serial.println(p.Kd);
  Serial.print(F("  Speed: "));
  Serial.print(p.speed_min);
  Serial.print(F("-"));
  Serial.println(p.speed_max);
  Serial.print(F("  Thresholds: L="));
  Serial.print(p.ambang_kiri);
  Serial.print(F(" R="));
  Serial.println(p.ambang_kanan);
  Serial.print(F("  Segments: "));
  Serial.println(p.segment_count);
  for (uint8_t i = 0; i < p.segment_count; i++) {
    const TrackSegment& s = p.segments[i];
    Serial.print(F("    "));
    Serial.print(i);
    Serial.print(F(": type="));
    Serial.print(s.type);
    Serial.print(F(" len="));
    Serial.print(s.length_ms);
    Serial.print(F("ms err="));
    Serial.print(s.avg_error / 100.0f, 2);
    if (s.type == SEG_INTERSECTION) {
      Serial.print(F(" act="));
      Serial.print(s.action);
    }
    Serial.println();
  }
}