// fwd.h — forward declarations untuk menghindari circular include.
// Include di paling atas .ino dan header yang butuh referensi class lain.
#ifndef FWD_H
#define FWD_H

// Forward declaration for EEPROM write helper template
template <typename T> inline void eepromPutHemat(int addr, const T &nilai);

class Status;
class SensorGaris;
class Penggerak;
class Pengaman;
class Antarmuka;
class Mapper;
class LapTimer;
class BluetoothCtrl;
class RcCtrl;
class FuzzyPID;      // Optional: uncomment when using Fuzzy PID
class PathPlanner;  // Optional: uncomment when using PathPlanner
class TrackClassifier;
class ProfileManager;

#endif
