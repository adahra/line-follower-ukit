# Unit Test Infrastructure + Core Test Cases — Design Spec

**Date:** 2026-12-01  
**Project:** LineFollowerFin (uKit Explore 2 / Arduino Mega2560)  
**Status:** Approved for implementation

---

## 1. Overview

Add unit test infrastructure using **ArduinoUnit** (single-header framework) with per-module test files under `LineFollowerFin/tests/`. Implement core test cases for all critical modules: PID Controller, Sensor Filter & Calibration, Mapper/Racing Prediction, Safety Checks, and Track Classifier.

Tests run on-target (Mega2560) via Serial at 115200 baud, outputting TAP format for CI parsing.

---

## 2. Architecture

### 2.1 Directory Structure

```
LineFollowerFin/
├── tests/
│   ├── ArduinoUnit.h              # Vendored single-header framework
│   ├── TestPID.cpp                # PIDController tests
│   ├── TestSensor.cpp             # SensorGaris tests
│   ├── TestMapper.cpp             # Mapper tests
│   ├── TestSafety.cpp             # Pengaman tests
│   ├── TestTrackClassifier.cpp    # TrackClassifier tests
│   └── TestRunner.ino             # Optional combined runner
```

### 2.2 Test File Template

```cpp
// tests/TestPID.cpp
#include "ArduinoUnit.h"
#include "../pid_controller.h"
#include "../config.h"

// Mock uKit hardware functions
extern "C" {
  int readInfraredDistance(int id) { return 10; }
  void IMU_read() {}
  float IMU_getRawGyroZ() { return 0; }
  // ... other mocks
}

test(pid_compute_interval) {
  PIDController pid;
  pid.begin();
  // First call before interval -> false
  assertFalse(pid.compute(10, 10, 50));
  // Force compute
  assertTrue(pid.compute(10, 10, 50, true));
}

test(pid_integral_clamp) {
  PIDController pid;
  pid.begin();
  // Drive integral to saturation
  for (int i = 0; i < 100; i++) pid.compute(20, 0, 50, true);
  assertEqual(pid.getI(), 50.0f);  // BATAS_INTEGRAL
}

void setup() {
  Serial.begin(115200);
  while (!Serial);
  Test::run();
}
void loop() {}
```

### 2.3 Mocking Strategy

- Define weak mock functions in each test file for uKit externs (`readInfraredDistance`, `IMU::read`, `readUltrasonicDistance`, `readBatteryVoltage`, `readLightValue`, `readSoundValue`, `readButtonValue`)
- Mocks return deterministic values for repeatable tests
- No hardware required; tests run on any Mega2560 (or simulator)

---

## 3. Core Test Cases

### 3.1 PID Controller (`TestPID.cpp`)

| Test | Description |
|------|-------------|
| `pid_compute_interval` | Returns false before `PID_INTERVAL_MS`, true after |
| `pid_p_term` | Proportional term equals error |
| `pid_i_term_accumulates` | Integral accumulates error each interval |
| `pid_i_clamp` | Integral clamped to ±`BATAS_INTEGRAL` (50) |
| `pid_d_term` | Derivative = (error - lastError) / dt |
| `pid_reset_after_recovery` | Clears I, sets error & lastError to provided value |
| `pid_gain_scheduling_low_speed` | Multipliers at `GS_SPEED_LOW_MAX` boundary |
| `pid_gain_scheduling_mid_speed` | Interpolated multipliers between low/mid |
| `pid_gain_scheduling_high_speed` | Multipliers at `GS_SPEED_MID_MAX` boundary |
| `pid_fuzzy_deltas_applied` | Fuzzy dKp/dKd/dKi added to base gains |
| `pid_fuzzy_clamp_negative` | Effective gains never negative |

### 3.2 Sensor Filter & Calibration (`TestSensor.cpp`)

| Test | Description |
|------|-------------|
| `sensor_filter_converges` | Exponential filter approaches raw value |
| `sensor_filter_alpha` | Alpha = 0.65 gives expected weight |
| `sensor_adaptive_threshold_scales` | `ambangDinamis()` increases with speed |
| `sensor_adaptive_clamp_min` | Never below `ADAPT_THRESH_MIN` (3) |
| `sensor_adaptive_clamp_max` | Never above `ADAPT_THRESH_MAX` (18) |
| `sensor_calibration_midpoint` | Threshold = (max + min) / 2 |
| `sensor_calibration_clamp` | Result clamped to 3–18 |
| `sensor_eeprom_roundtrip` | Save/load preserves Kp, Ki, Kd, speed, thresholds |

### 3.3 Mapper / Racing Prediction (`TestMapper.cpp`)

| Test | Description |
|------|-------------|
| `mapper_record_event` | Events stored sequentially with time offsets |
| `mapper_check_prediction_once` | Each waypoint predicted only once |
| `mapper_prediction_timing` | Prediction fires at correct `timeOffset` |
| `mapper_reset_clears` | Count and index reset |
| `mapper_eeprom_persistence` | Save/load preserves waypoint array |
| `mapper_max_waypoints` | Respects `MAX_WAYPOINTS` (30) limit |

### 3.4 Safety Checks (`TestSafety.cpp`)

| Test | Description |
|------|-------------|
| `safety_battery_latch` | Once `bateraiKritis()` true, stays true until restart |
| `safety_battery_disabled` | `ENABLE_BATTERY_CHECK=false` bypasses check |
| `safety_tilt_stop` | `miring()` true when \|roll\| or \|pitch\| > 45° |
| `safety_ultrasonic_stop` | `halangan()` true at distance ≤ 5cm |
| `safety_ultrasonic_ignore_zero` | Distance 0 (invalid) does not trigger |
| `safety_stuck_requires_all` | `macet()` needs IR stable + accel stable + error ≥ 2.0 |
| `safety_stuck_not_on_straight` | Low error (~0) does not trigger stuck |

### 3.5 Track Classifier (`TestTrackClassifier.cpp`)

| Test | Description |
|------|-------------|
| `classifier_segment_straight` | Low error → `SEG_STRAIGHT` |
| `classifier_segment_curve_left` | Negative error → `SEG_CURVE_LEFT` |
| `classifier_segment_curve_right` | Positive error → `SEG_CURVE_RIGHT` |
| `classifier_intersection_action` | `onIntersection()` stores action |
| `classifier_signature_deterministic` | Same features → same hash |
| `classifier_compare_symmetric` | `compare(a,b) == compare(b,a)` |
| `classifier_profile_match_threshold` | Similarity ≥ 80% → match |

---

## 4. CI Integration

Extend `.github/workflows/compile.yml`:

```yaml
jobs:
  compile:
    steps:
      # ... existing steps ...
      - name: Compile PID tests
        run: arduino-cli compile --fqbn arduino:avr:mega LineFollowerFin/tests/TestPID
      - name: Compile Sensor tests
        run: arduino-cli compile --fqbn arduino:avr:mega LineFollowerFin/tests/TestSensor
      - name: Compile Mapper tests
        run: arduino-cli compile --fqbn arduino:avr:mega LineFollowerFin/tests/TestMapper
      - name: Compile Safety tests
        run: arduino-cli compile --fqbn arduino:avr:mega LineFollowerFin/tests/TestSafety
      - name: Compile TrackClassifier tests
        run: arduino-cli compile --fqbn arduino:avr:mega LineFollowerFin/tests/TestTrackClassifier
```

Future: add `arduino-cli upload` + serial capture for on-device test execution in CI.

---

## 5. Constraints & Non-Goals

- **No host-only testing** — tests compile & run on target (Mega2560)
- **No dynamic allocation** — all `Test` objects static
- **Optional features gated** — test code wrapped in `#if ENABLE_*` matching config.h
- **No test framework as library dependency** — ArduinoUnit vendored in `tests/`
- **No integration tests** — this spec covers unit tests only; existing integration tests (`TestBluetooth`, `TestLapTimer`, `TestPathPlanner`) remain unchanged

---

## 6. Implementation Order

1. Vendor `ArduinoUnit.h` into `tests/`
2. Create `TestPID.cpp` (highest value — core control loop)
3. Create `TestSensor.cpp`
4. Create `TestMapper.cpp`
5. Create `TestSafety.cpp`
6. Create `TestTrackClassifier.cpp`
7. Update CI workflow
8. Verify all compile on Mega2560

---

## 7. Acceptance Criteria

- [ ] All 5 test files compile without errors on `arduino:avr:mega`
- [ ] Each test file contains ≥5 test cases covering the table above
- [ ] CI workflow compiles all test sketches
- [ ] Tests run on device and output TAP via Serial
- [ ] No increase in main sketch flash/RAM (tests are separate sketches)
- [ ] Mock functions provide deterministic behavior for all uKit externs used

---

## 8. References

- ArduinoUnit: https://github.com/mmurdoch/arduinounit
- Existing test sketches: `LineFollowerFin/tests/TestBluetooth/`, `TestLapTimer/`, `TestPathPlanner/`
- Config flags: `config.h` lines 141, 206, 228, 239, 248, 265, 276, 284, 308