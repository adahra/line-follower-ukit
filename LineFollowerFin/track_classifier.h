// track_classifier.h — Track feature extraction & signature for universal mode.
#ifndef TRACK_CLASSIFIER_H
#define TRACK_CLASSIFIER_H

#include <Arduino.h>
#include "config.h"
#include "mapping.h"

enum SegmentType : uint8_t {
  SEG_STRAIGHT = 0,
  SEG_CURVE_LEFT = 1,
  SEG_CURVE_RIGHT = 2,
  SEG_INTERSECTION = 3
};

enum TrackClass : uint8_t {
  TC_UNKNOWN = 0,
  TC_TIGHT_TECHNICAL = 1,
  TC_FLOWING_SWEEPERS = 2,
  TC_DRAG_STRIP = 3,
  TC_MIXED_COMPLEX = 4
};

struct TrackSegment {
  SegmentType type = SEG_STRAIGHT;
  uint16_t length_ms = 0;
  int16_t avg_error = 0;       // ×100 fixed-point
  uint8_t action = 0;          // For intersections: ACT_STRAIGHT/LEFT/RIGHT
  uint16_t max_lateral_g = 0;  // ×100 mG
};

struct TrackFeatures {
  float avg_curve_radius_m = 0.0f;
  float straight_ratio = 0.0f;
  float intersection_density = 0.0f;
  uint8_t intersection_count = 0;
  float optimal_speed_est = 0.0f;
  float max_lateral_accel = 0.0f;
  uint32_t total_lap_time_ms = 0;
  uint8_t segment_count = 0;
  TrackSegment segments[20];
  uint32_t segment_hash = 0;
  uint16_t segment_sequence[20];
  TrackClass track_class = TC_UNKNOWN;
};

class TrackClassifier {
public:
  TrackClassifier();
  
  void reset();
  
  // Call every control loop during probe/learning lap
  void update(int bacaKiri, int bacaKanan, float error, float pidValue,
              int speedKiri, int speedKanan, float imuLatAccel, uint32_t currentTimeMs);
  
  // Call at intersection detection
  void onIntersection(uint8_t action);
  
  // Call at lap completion
  void onLapComplete(uint32_t lapTimeMs, uint32_t currentTimeMs);
  
  // Finalize and return features
  TrackFeatures finalize();
  
  // Compute signature hash from features
  uint32_t computeSignature(const TrackFeatures& f);
  
  // Compare two signatures (0-100% similarity)
  uint8_t compareSignatures(uint32_t hash1, uint32_t hash2);
  
  // Classify track type from features
  TrackClass classify(const TrackFeatures& f);
  
  // Get current segment being tracked
  SegmentType getCurrentSegmentType() const { return currentSegmentType_; }
  uint8_t getSegmentCount() const { return segmentCount_; }

private:
  void finalizeCurrentSegment(uint32_t currentTimeMs);
  SegmentType classifySegment(float error) const;
  
  uint32_t segmentStartTimeMs_ = 0;
  int32_t segmentErrorSum_ = 0;
  uint16_t segmentErrorCount_ = 0;
  int32_t segmentLateralSum_ = 0;
  uint16_t segmentLateralCount_ = 0;
  SegmentType currentSegmentType_ = SEG_STRAIGHT;
  uint8_t segmentCount_ = 0;
  TrackFeatures features_;
  uint32_t lapStartTimeMs_ = 0;
  int32_t totalLateralSum_ = 0;
  uint16_t totalLateralCount_ = 0;
  uint8_t intersectionCount_ = 0;
  uint8_t intersectionActions_[20];
};

#endif // TRACK_CLASSIFIER_H