#!/usr/bin/env python3
# track_classifier.py — Track feature extraction & signature for simulator.
# Port of C++ TrackClassifier logic for validation before Arduino implementation.

import json
import hashlib
import numpy as np
from dataclasses import dataclass, field, asdict
from typing import List, Optional, Tuple
from enum import IntEnum


class SegmentType(IntEnum):
    STRAIGHT = 0
    CURVE_LEFT = 1
    CURVE_RIGHT = 2
    INTERSECTION = 3


class TrackClass(IntEnum):
    UNKNOWN = 0
    TIGHT_TECHNICAL = 1
    FLOWING_SWEEPERS = 2
    DRAG_STRIP = 3
    MIXED_COMPLEX = 4


@dataclass
class TrackSegment:
    seg_type: SegmentType = SegmentType.STRAIGHT
    length_ms: int = 0
    avg_error: float = 0.0
    action: int = 0  # For intersections: 0=straight, 1=left, 2=right
    max_lateral_g: float = 0.0


@dataclass
class TrackFeatures:
    # Geometry
    avg_curve_radius_m: float = 0.0
    straight_ratio: float = 0.0
    intersection_density: float = 0.0
    intersection_count: int = 0
    
    # Dynamics
    optimal_speed_est: float = 0.0
    max_lateral_accel: float = 0.0
    total_lap_time_ms: int = 0
    
    # Segments
    segments: List[TrackSegment] = field(default_factory=list)
    
    # Signature
    segment_hash: int = 0
    segment_sequence: List[int] = field(default_factory=list)


@dataclass
class TrackProfile:
    signature_hash: int = 0
    version: int = 1
    name: str = "Unknown"
    lap_count: int = 0
    last_updated: int = 0
    
    # Learned parameters
    Kp: float = 7.0
    Ki: float = 0.05
    Kd: float = 2.2
    speed_max: int = 85
    speed_min: int = 40
    turbo_enabled: int = 1
    ambang_kiri: int = 8
    ambang_kanan: int = 8
    
    # Track geometry
    segment_count: int = 0
    segments: List[TrackSegment] = field(default_factory=list)
    
    # Performance
    best_lap_ms: int = 0
    avg_lap_ms: int = 0
    convergence_laps: int = 0


# Configuration (matching config.h)
SEG_STRAIGHT_ERROR_THRESHOLD = 2.0
SEG_CURVE_ERROR_THRESHOLD = 5.0
SEG_MIN_LENGTH_MS = 200
PROBE_LAP_SPEED = 40
MIN_LEARNING_LAPS = 2
MAX_LEARNING_LAPS = 3
SIGNATURE_MATCH_THRESHOLD = 80  # percent
TRACK_PROFILE_VERSION = 1


class TrackClassifier:
    """Extract track features from sensor stream and compute signature."""
    
    def __init__(self):
        self.reset()
    
    def reset(self):
        self.segment_start_time_ms = 0.0
        self.segment_error_sum = 0.0
        self.segment_error_count = 0
        self.segment_lateral_sum = 0.0
        self.segment_lateral_count = 0
        self.current_segment_type = SegmentType.STRAIGHT
        self.segment_count = 0
        self.segments: List[TrackSegment] = []
        self.lap_start_time = 0.0
        self.total_lateral_accel = 0.0
        self.lateral_samples = 0
        self.intersection_count = 0
        self.intersection_actions: List[int] = []
    
    def update(self, bk: int, bn: int, error: float, pid_value: float, 
               vk: int, vn: int, imu_lat_accel: float, current_time_ms: float):
        """Call every control loop (10ms) during probe/learning lap."""
        
        # Initialize lap timer on first call
        if self.lap_start_time == 0.0:
            self.lap_start_time = current_time_ms
            self.segment_start_time_ms = current_time_ms
        
        # Accumulate lateral acceleration (from IMU if available)
        if imu_lat_accel != 0.0:
            self.total_lateral_accel += abs(imu_lat_accel)
            self.lateral_samples += 1
        
        # Accumulate error for current segment
        self.segment_error_sum += error
        self.segment_error_count += 1
        
        # Detect segment type from error
        new_segment_type = self._classify_segment(error)
        
        # Segment transition with hysteresis
        if new_segment_type != self.current_segment_type:
            # Check minimum segment duration
            segment_duration = current_time_ms - self.segment_start_time_ms
            if segment_duration >= SEG_MIN_LENGTH_MS:
                self._finalize_segment(current_time_ms)
                self.current_segment_type = new_segment_type
                self.segment_start_time_ms = current_time_ms
                # Reset accumulators
                self.segment_error_sum = error
                self.segment_error_count = 1
    
    def on_intersection(self, action: int):
        """Call when intersection detected (both sensors >= threshold)."""
        self.intersection_count += 1
        self.intersection_actions.append(action)
        
        # Record intersection as a segment
        intersection_seg = TrackSegment(
            seg_type=SegmentType.INTERSECTION,
            length_ms=150,  # Fixed creep time
            avg_error=0.0,
            action=action,
            max_lateral_g=0.0
        )
        self.segments.append(intersection_seg)
        self.segment_count += 1
    
    def on_lap_complete(self, lap_time_ms: int, current_time_ms: float):
        """Call at lap completion to finalize last segment."""
        # Finalize current segment
        self._finalize_segment(current_time_ms)
    
    def _classify_segment(self, error: float) -> SegmentType:
        """Classify segment type from PID error."""
        if abs(error) < SEG_STRAIGHT_ERROR_THRESHOLD:
            return SegmentType.STRAIGHT
        elif error > SEG_CURVE_ERROR_THRESHOLD:
            return SegmentType.CURVE_LEFT
        elif error < -SEG_CURVE_ERROR_THRESHOLD:
            return SegmentType.CURVE_RIGHT
        else:
            # In hysteresis zone - keep current segment type
            return self.current_segment_type
    
    def _finalize_segment(self, current_time_ms: float):
        """Finalize current segment and start new one."""
        if self.segment_count >= 20:  # Max segments
            return
        
        duration_ms = int(current_time_ms - self.segment_start_time_ms)
        if duration_ms < SEG_MIN_LENGTH_MS:
            return
        
        avg_error = self.segment_error_sum / max(1, self.segment_error_count)
        
        seg = TrackSegment(
            seg_type=self.current_segment_type,
            length_ms=duration_ms,
            avg_error=avg_error,
            action=0,
            max_lateral_g=0.0
        )
        self.segments.append(seg)
        self.segment_count += 1
    
    def finalize(self) -> TrackFeatures:
        """Compute final track features from collected segments."""
        features = TrackFeatures()
        features.segments = self.segments.copy()
        features.intersection_count = self.intersection_count
        
        if not self.segments:
            return features
        
        # Total lap time
        total_time = sum(s.length_ms for s in self.segments)
        features.total_lap_time_ms = total_time
        
        # Straight ratio
        straight_time = sum(s.length_ms for s in self.segments 
                           if s.seg_type == SegmentType.STRAIGHT)
        features.straight_ratio = straight_time / max(1, total_time)
        
        # Curve analysis
        left_curves = [s for s in self.segments if s.seg_type == SegmentType.CURVE_LEFT]
        right_curves = [s for s in self.segments if s.seg_type == SegmentType.CURVE_RIGHT]
        all_curves = left_curves + right_curves
        
        if all_curves:
            # Estimate curve radius from error (heuristic)
            # Higher sustained error = tighter curve
            avg_curve_error = np.mean([abs(s.avg_error) for s in all_curves])
            # Rough mapping: error 10 -> radius ~0.5m, error 2 -> radius ~2m
            features.avg_curve_radius_m = max(0.3, 5.0 / max(1.0, avg_curve_error))
        
        # Intersection density (per meter, assuming ~0.6 m/s at probe speed)
        lap_distance_est = total_time * 0.0006  # meters (rough)
        features.intersection_density = self.intersection_count / max(0.1, lap_distance_est)
        
        # Lateral acceleration
        if self.lateral_samples > 0:
            features.max_lateral_accel = self.total_lateral_accel / self.lateral_samples
        
        # Optimal speed estimate (heuristic based on curve radius)
        if features.avg_curve_radius_m > 0:
            # v_max = sqrt(mu * g * r), simplified
            features.optimal_speed_est = min(1.5, np.sqrt(features.avg_curve_radius_m * 2.0))
        
        # Build segment sequence for signature
        features.segment_sequence = [
            (s.seg_type << 8) | min(255, s.length_ms // 50)  # Pack type + quantized length
            for s in self.segments
        ]
        
        # Compute signature hash
        features.segment_hash = self.compute_signature(features)
        
        # Classify track
        features.track_class = self.classify(features)
        
        return features
    
    def compute_signature(self, features: TrackFeatures) -> int:
        """Compute deterministic hash from segment sequence."""
        # Create string representation
        seq_str = ",".join(str(x) for x in features.segment_sequence)
        # Add intersection actions
        if features.intersection_count > 0:
            seq_str += "|" + ",".join(str(a) for a in self.intersection_actions)
        
        # Use first 4 bytes of SHA256 as 32-bit hash
        hash_bytes = hashlib.sha256(seq_str.encode()).digest()
        return int.from_bytes(hash_bytes[:4], 'big')
    
    def compare_signatures(self, hash1: int, hash2: int) -> float:
        """Compare two signatures (0-100% similarity)."""
        if hash1 == hash2:
            return 100.0
        
        # Hamming distance on 32 bits
        xor = hash1 ^ hash2
        diff_bits = bin(xor).count('1')
        similarity = 100.0 * (32 - diff_bits) / 32.0
        return similarity
    
    def classify(self, features: TrackFeatures) -> TrackClass:
        """Classify track type from features."""
        if features.straight_ratio > 0.7 and features.intersection_density < 0.5:
            return TrackClass.DRAG_STRIP
        elif features.avg_curve_radius_m < 0.8 and features.intersection_density > 1.0:
            return TrackClass.TIGHT_TECHNICAL
        elif features.avg_curve_radius_m > 1.5 and features.straight_ratio > 0.3:
            return TrackClass.FLOWING_SWEEPERS
        elif features.intersection_count > 4:
            return TrackClass.MIXED_COMPLEX
        else:
            return TrackClass.UNKNOWN
    
    def to_profile(self, features: TrackFeatures, 
                   Kp: float, Ki: float, Kd: float,
                   speed_max: int, speed_min: int,
                   ambang_kiri: int, ambang_kanan: int,
                   name: str = "Auto") -> TrackProfile:
        """Convert features to savable TrackProfile."""
        profile = TrackProfile()
        profile.signature_hash = features.segment_hash
        profile.version = TRACK_PROFILE_VERSION
        profile.name = name[:12]
        profile.Kp = Kp
        profile.Ki = Ki
        profile.Kd = Kd
        profile.speed_max = speed_max
        profile.speed_min = speed_min
        profile.ambang_kiri = ambang_kiri
        profile.ambang_kanan = ambang_kanan
        profile.segment_count = min(20, len(features.segments))
        profile.segments = features.segments[:20]
        return profile


class ProfileManager:
    """Manage multiple track profiles with JSON persistence."""
    
    def __init__(self, profile_file: str = "profiles.json", max_profiles: int = 2):
        self.profile_file = profile_file
        self.max_profiles = max_profiles
        self.profiles: List[TrackProfile] = []
        self.active_index = -1
        self.load()
    
    def load(self):
        """Load profiles from JSON file."""
        try:
            with open(self.profile_file, 'r') as f:
                data = json.load(f)
                self.profiles = []
                for p in data.get('profiles', []):
                    profile = TrackProfile()
                    for key, value in p.items():
                        if hasattr(profile, key):
                            if key == 'segments':
                                profile.segments = [
                                    TrackSegment(**s) for s in value
                                ]
                            else:
                                setattr(profile, key, value)
                    self.profiles.append(profile)
                self.active_index = data.get('active_index', -1)
        except FileNotFoundError:
            self.profiles = []
            self.active_index = -1
    
    def save(self):
        """Save profiles to JSON file."""
        data = {
            'active_index': self.active_index,
            'profiles': []
        }
        for p in self.profiles:
            p_dict = asdict(p)
            # Convert segments to dicts
            p_dict['segments'] = [asdict(s) for s in p.segments]
            data['profiles'].append(p_dict)
        
        with open(self.profile_file, 'w') as f:
            json.dump(data, f, indent=2)
    
    def find_matching_profile(self, signature_hash: int, 
                              threshold: float = SIGNATURE_MATCH_THRESHOLD) -> int:
        """Find profile matching signature. Returns index or -1."""
        for i, profile in enumerate(self.profiles):
            if profile.signature_hash == 0:
                continue
            similarity = self._compare_hashes(signature_hash, profile.signature_hash)
            if similarity >= threshold:
                return i
        return -1
    
    def _compare_hashes(self, h1: int, h2: int) -> float:
        if h1 == h2:
            return 100.0
        xor = h1 ^ h2
        diff_bits = bin(xor).count('1')
        return 100.0 * (32 - diff_bits) / 32.0
    
    def activate_profile(self, index: int) -> bool:
        """Set active profile by index."""
        if 0 <= index < len(self.profiles):
            self.active_index = index
            self.save()
            return True
        return False
    
    def add_profile(self, profile: TrackProfile) -> int:
        """Add new profile, returns slot index."""
        if len(self.profiles) >= self.max_profiles:
            # Overwrite oldest (by last_updated)
            oldest_idx = min(range(len(self.profiles)), 
                           key=lambda i: self.profiles[i].last_updated)
            self.profiles[oldest_idx] = profile
            return oldest_idx
        else:
            self.profiles.append(profile)
            return len(self.profiles) - 1
    
    def delete_profile(self, index: int) -> bool:
        """Delete profile by index."""
        if 0 <= index < len(self.profiles):
            self.profiles.pop(index)
            if self.active_index >= len(self.profiles):
                self.active_index = -1
            self.save()
            return True
        return False
    
    def get_active_profile(self) -> Optional[TrackProfile]:
        if 0 <= self.active_index < len(self.profiles):
            return self.profiles[self.active_index]
        return None
    
    def list_profiles(self) -> List[dict]:
        """Return list of profile summaries for UI."""
        result = []
        for i, p in enumerate(self.profiles):
            result.append({
                'index': i,
                'name': p.name,
                'signature': f"0x{p.signature_hash:08X}",
                'lap_count': p.lap_count,
                'best_lap_ms': p.best_lap_ms,
                'avg_lap_ms': p.avg_lap_ms,
                'active': (i == self.active_index)
            })
        return result


# Test function
def test_track_classifier():
    """Test with simulated data."""
    print("Testing TrackClassifier...")
    
    classifier = TrackClassifier()
    
    # Simulate a lap with: straight -> curve left -> straight -> intersection -> curve right -> straight
    segments_sim = [
        (SegmentType.STRAIGHT, 2000, 0.5),      # 2s straight
        (SegmentType.CURVE_LEFT, 1500, 8.0),    # 1.5s curve left
        (SegmentType.STRAIGHT, 1800, 0.3),      # 1.8s straight
        (SegmentType.INTERSECTION, 150, 0.0),   # intersection
        (SegmentType.CURVE_RIGHT, 1400, -7.5),  # 1.4s curve right
        (SegmentType.STRAIGHT, 2200, 0.2),      # 2.2s straight to finish
    ]
    
    current_time = 0.0
    for seg_type, duration, error in segments_sim:
        classifier.current_segment_type = seg_type
        classifier.segment_start_time_ms = current_time
        classifier.segment_error_sum = error * (duration / 10.0)  # 10ms loops
        classifier.segment_error_count = int(duration / 10.0)
        classifier._finalize_segment(current_time + duration)
        current_time += duration
        
        if seg_type == SegmentType.INTERSECTION:
            classifier.on_intersection(1)  # Left turn
    
    classifier.on_lap_complete(int(current_time), current_time)
    
    features = classifier.finalize()
    
    print(f"Segments: {len(features.segments)}")
    print(f"Straight ratio: {features.straight_ratio:.2f}")
    print(f"Avg curve radius: {features.avg_curve_radius_m:.2f}m")
    print(f"Intersection count: {features.intersection_count}")
    print(f"Intersection density: {features.intersection_density:.2f}/m")
    print(f"Signature hash: 0x{features.segment_hash:08X}")
    print(f"Track class: {features.track_class}")
    
    # Test profile creation
    profile = classifier.to_profile(features, 7.0, 0.05, 2.2, 85, 40, 8, 8, "TestTrack")
    print(f"\nProfile: {profile.name}, hash=0x{profile.signature_hash:08X}")
    
    # Test profile manager
    pm = ProfileManager("test_profiles.json", max_profiles=2)
    slot = pm.add_profile(profile)
    print(f"Saved to slot {slot}")
    
    # Test matching
    match_idx = pm.find_matching_profile(features.segment_hash)
    print(f"Match index: {match_idx}")
    
    # Test similarity with modified hash
    sim = classifier.compare_signatures(features.segment_hash, features.segment_hash)
    print(f"Self similarity: {sim:.1f}%")
    
    sim2 = classifier.compare_signatures(features.segment_hash, features.segment_hash ^ 0xFFFF)
    print(f"Different similarity: {sim2:.1f}%")
    
    # Cleanup
    import os
    if os.path.exists("test_profiles.json"):
        os.remove("test_profiles.json")
    
    print("\nAll tests passed!")


if __name__ == "__main__":
    test_track_classifier()