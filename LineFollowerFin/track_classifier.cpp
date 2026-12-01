// track_classifier.cpp — Track feature extraction implementation.
#include "track_classifier.h"
#include <string.h>

TrackClassifier::TrackClassifier() {
  reset();
}

void TrackClassifier::reset() {
  segmentStartTimeMs_ = 0;
  segmentErrorSum_ = 0;
  segmentErrorCount_ = 0;
  segmentLateralSum_ = 0;
  segmentLateralCount_ = 0;
  currentSegmentType_ = SEG_STRAIGHT;
  segmentCount_ = 0;
  lapStartTimeMs_ = 0;
  totalLateralSum_ = 0;
  totalLateralCount_ = 0;
  intersectionCount_ = 0;
  memset(intersectionActions_, 0, sizeof(intersectionActions_));
  memset(&features_, 0, sizeof(features_));
}

void TrackClassifier::update(int bacaKiri, int bacaKanan, float error, float pidValue,
                             int speedKiri, int speedKanan, float imuLatAccel, uint32_t currentTimeMs) {
  if (lapStartTimeMs_ == 0) {
    lapStartTimeMs_ = currentTimeMs;
    segmentStartTimeMs_ = currentTimeMs;
  }

  if (imuLatAccel != 0.0f) {
    totalLateralSum_ += (int32_t)(imuLatAccel * 100.0f);
    totalLateralCount_++;
    segmentLateralSum_ += (int32_t)(imuLatAccel * 100.0f);
    segmentLateralCount_++;
  }

  segmentErrorSum_ += (int32_t)(error * 100.0f);
  segmentErrorCount_++;

  SegmentType newSegType = classifySegment(error);
  
  if (newSegType != currentSegmentType_) {
    uint32_t segmentDuration = currentTimeMs - segmentStartTimeMs_;
    if (segmentDuration >= SEG_MIN_LENGTH_MS) {
      finalizeCurrentSegment(currentTimeMs);
      currentSegmentType_ = newSegType;
      segmentStartTimeMs_ = currentTimeMs;
      segmentErrorSum_ = (int32_t)(error * 100.0f);
      segmentErrorCount_ = 1;
      segmentLateralSum_ = 0;
      segmentLateralCount_ = 0;
    }
  }
}

void TrackClassifier::onIntersection(uint8_t action) {
  if (intersectionCount_ < 20) {
    intersectionActions_[intersectionCount_] = action;
    intersectionCount_++;
  }

  TrackSegment seg;
  seg.type = SEG_INTERSECTION;
  seg.length_ms = 150;
  seg.avg_error = 0;
  seg.action = action;
  seg.max_lateral_g = 0;
  
  if (segmentCount_ < 20) {
    features_.segments[segmentCount_] = seg;
    features_.segment_sequence[segmentCount_] = (seg.type << 8) | min(255, seg.length_ms / 50);
    segmentCount_++;
  }
}

void TrackClassifier::onLapComplete(uint32_t lapTimeMs, uint32_t currentTimeMs) {
  finalizeCurrentSegment(currentTimeMs);
  features_.total_lap_time_ms = lapTimeMs;
}

void TrackClassifier::finalizeCurrentSegment(uint32_t currentTimeMs) {
  if (segmentCount_ >= 20) return;
  
  uint32_t durationMs = currentTimeMs - segmentStartTimeMs_;
  if (durationMs < SEG_MIN_LENGTH_MS) return;

  int16_t avgError = 0;
  if (segmentErrorCount_ > 0) {
    avgError = (int16_t)(segmentErrorSum_ / segmentErrorCount_);
  }

  uint16_t maxLatG = 0;
  if (segmentLateralCount_ > 0) {
    maxLatG = (uint16_t)(segmentLateralSum_ / segmentLateralCount_);
  }

  TrackSegment seg;
  seg.type = currentSegmentType_;
  seg.length_ms = (uint16_t)min(65535u, durationMs);
  seg.avg_error = avgError;
  seg.action = 0;
  seg.max_lateral_g = maxLatG;

  features_.segments[segmentCount_] = seg;
  features_.segment_sequence[segmentCount_] = (seg.type << 8) | min(255, seg.length_ms / 50);
  segmentCount_++;
}

SegmentType TrackClassifier::classifySegment(float error) const {
  if (fabs(error) < SEG_STRAIGHT_ERROR_THRESHOLD) {
    return SEG_STRAIGHT;
  } else if (error > SEG_CURVE_ERROR_THRESHOLD) {
    return SEG_CURVE_LEFT;
  } else if (error < -SEG_CURVE_ERROR_THRESHOLD) {
    return SEG_CURVE_RIGHT;
  }
  return currentSegmentType_;
}

TrackFeatures TrackClassifier::finalize() {
  features_.segment_count = segmentCount_;
  features_.intersection_count = intersectionCount_;

  if (segmentCount_ == 0) {
    features_.segment_hash = 0;
    features_.track_class = TC_UNKNOWN;
    return features_;
  }

  uint32_t totalTime = 0;
  uint32_t straightTime = 0;
  float curveErrorSum = 0.0f;
  uint8_t curveCount = 0;

  for (uint8_t i = 0; i < segmentCount_; i++) {
    TrackSegment& seg = features_.segments[i];
    totalTime += seg.length_ms;
    if (seg.type == SEG_STRAIGHT) {
      straightTime += seg.length_ms;
    } else if (seg.type == SEG_CURVE_LEFT || seg.type == SEG_CURVE_RIGHT) {
      curveErrorSum += fabs(seg.avg_error) / 100.0f;
      curveCount++;
    }
  }

  features_.total_lap_time_ms = totalTime;
  features_.straight_ratio = totalTime > 0 ? (float)straightTime / totalTime : 0.0f;

  if (curveCount > 0) {
    float avgCurveError = curveErrorSum / curveCount;
    features_.avg_curve_radius_m = max(0.3f, 5.0f / max(1.0f, avgCurveError));
  }

  float lapDistanceEst = totalTime * 0.0006f;
  features_.intersection_density = intersectionCount_ > 0 && lapDistanceEst > 0.1f 
    ? intersectionCount_ / lapDistanceEst : 0.0f;

  if (totalLateralCount_ > 0) {
    features_.max_lateral_accel = totalLateralSum_ / 100.0f / totalLateralCount_;
  }

  if (features_.avg_curve_radius_m > 0) {
    features_.optimal_speed_est = min(1.5f, sqrt(features_.avg_curve_radius_m * 2.0f));
  }

  features_.segment_hash = computeSignature(features_);
  features_.track_class = classify(features_);

  return features_;
}

uint32_t TrackClassifier::computeSignature(const TrackFeatures& f) {
  uint32_t hash = 2166136261u;
  for (uint8_t i = 0; i < f.segment_count; i++) {
    uint16_t v = f.segment_sequence[i];
    hash ^= v;
    hash *= 16777619u;
  }
  for (uint8_t i = 0; i < f.intersection_count; i++) {
    hash ^= intersectionActions_[i];
    hash *= 16777619u;
  }
  return hash;
}

uint8_t TrackClassifier::compareSignatures(uint32_t hash1, uint32_t hash2) {
  if (hash1 == hash2) return 100;
  uint32_t xorVal = hash1 ^ hash2;
  uint8_t diffBits = 0;
  for (uint8_t i = 0; i < 32; i++) {
    if (xorVal & (1u << i)) diffBits++;
  }
  return (uint8_t)(100.0f * (32 - diffBits) / 32.0f);
}

TrackClass TrackClassifier::classify(const TrackFeatures& f) {
  if (f.straight_ratio > 0.7f && f.intersection_density < 0.5f) {
    return TC_DRAG_STRIP;
  } else if (f.avg_curve_radius_m < 0.8f && f.intersection_density > 1.0f) {
    return TC_TIGHT_TECHNICAL;
  } else if (f.avg_curve_radius_m > 1.5f && f.straight_ratio > 0.3f) {
    return TC_FLOWING_SWEEPERS;
  } else if (f.intersection_count > 4) {
    return TC_MIXED_COMPLEX;
  }
  return TC_UNKNOWN;
}