# Filter Unit Tests

This directory contains unit tests for the MedianFilter and ExtendedKalmanFilter components using Google Test (gtest), following the same pattern as the Matrix component tests.

## Overview

This setup uses **Google Test with CMake** for comprehensive C++ unit testing. Tests run on your computer (Linux/macOS/Windows) for fast development cycles, with no ESP-IDF dependencies or ESP32 hardware required.

## Prerequisites

1. CMake 3.14 or higher
2. C++ compiler with C++20 support (g++, clang++, etc.)
3. Make utility
4. Internet connection (for downloading Google Test)

## Running Tests

### Option 1: Use the provided script (Recommended)
```bash
cd quadcopter_firmware
./run_tests.sh
```

### Option 2: Manual execution with Make
```bash
cd quadcopter_firmware/test
make test              # Run all tests
make test-median       # Run MedianFilter tests only
```

### Option 3: Manual execution with CMake
```bash
cd quadcopter_firmware/test
mkdir build && cd build
cmake ..
make
ctest --output-on-failure
```

### Option 4: Run test executables directly
```bash
cd quadcopter_firmware/test
make test-direct
# or after building:
# ./build/median_filter_tests
```

## Test Structure

```
test/
├── CMakeLists.txt                  # CMake configuration with gtest
├── test_median_filter.cpp          # MedianFilter unit tests
├── test_extended_kalman_filter.cpp # ExtendedKalmanFilter unit tests
├── Logger.h                        # Mock logger for EKF tests
├── Makefile                        # Convenience wrapper for CMake
├── README.md                       # This file
└── build/                          # Generated build directory
    ├── median_filter_tests         # MedianFilter test executable
    ├── ekf_tests                   # ExtendedKalmanFilter test executable
```

The tests reference the original source files in `../main/Filters/` - **no duplication needed!**

## Current Test Coverage

### MedianFilter Tests (Organized by Test Suites)

**MedianFilterConstructorTests:**
- ✅ Valid window sizes
- ✅ Invalid window size (zero)
- ✅ Window size one

**MedianFilterBasicTests:**
- ✅ Single value handling
- ✅ Two values (even count median)
- ✅ Three values (odd count median)
- ✅ Empty filter exception handling

**MedianFilterSlidingWindowTests:**
- ✅ Basic sliding window functionality
- ✅ Window size one behavior
- ✅ Complex sliding window sequences

**MedianFilterDataTypeTests:**
- ✅ Integer data types
- ✅ Floating-point precision

**MedianFilterEdgeCaseTests:**
- ✅ Duplicate values
- ✅ Negative values
- ✅ All same values

**MedianFilterComprehensiveTests:**
- ✅ Random value sequences
- ✅ Stress testing
- ✅ Large window sizes

**MedianFilterBugRegressionTests:**
- ✅ Sliding window bug scenario (fixed delayed removal issue)
- ✅ Delayed removal edge cases
- ✅ Heap balancing after removal
- ✅ Alternating high/low values
- ✅ Many delayed removals stress test

**Total MedianFilter Tests: 23 comprehensive test cases organized in 7 test suites**

### ExtendedKalmanFilter Tests (Organized by Test Suites)

These are *functional* tests of the sensor fusion: a static (or climbing) vehicle at a
known attitude is simulated, physically consistent sensor data is fed at the rates of the
vehicle (IMU 1 kHz, compass 50 Hz, one barometer reading every 48 IMU cycles (about 21 Hz),
rangefinder 20 Hz), and the filter state is checked against the simulated truth.

**EKFAttitudeTests:**
- ✅ Yaw converges to the magnetic heading when level
- ✅ Yaw-only mag update does not corrupt roll/pitch when tilted (regression test for the
  old 3-axis mag update, which leaked yaw error into roll/pitch whenever the vehicle tilted)

**EKFAltitudeFusionTests:**
- ✅ Rangefinder dominates the barometer below the 4m ceiling, and the baro-vs-range
  disagreement is absorbed by the barometer bias state
- ✅ Physical climb through the 4m ceiling: barometer (minus its learned bias) carries
  altitude once the rangefinder drops out

**EKFRobustnessTests:**
- ✅ Magnetometer samples with distorted field magnitude are rejected
- ✅ Accelerometer update is skipped during high acceleration (gravity-model gate)
- ✅ predict() integrates a long dt (scheduler stall) in sub-steps and caps it at 200 ms
- ✅ Magnetometer update is skipped near gimbal lock (pitch ±90°, yaw unobservable)
- ✅ Covariance stays symmetric, positive on the diagonal, and finite after a long run

**EKFGPSTests / GPSLocalFrameTests:** GPS position/velocity fusion, ZUPT, innovation gate,
dropout and re-acquisition, local-frame conversion.

**Added 2026-12 (filter fault handling, gates and yaw alignment):**
- **EKFProcessNoiseTests** - small process-noise settings still grow the covariance
- **EKFPredictStallTests** - long-dt sub-stepping in steps of at most 20 ms: rotation only as
  far as the gyro rate before the stall corroborates it, position, covariance, boundaries
- **EKFInputValidationTests** - every mutator refuses NaN / Inf / absurd arguments untouched;
  the IMU bounds sit just above the sensor ranges (2200 deg/s, 200 m/s^2)
- **EKFHealthNetTests** - corrupted state/covariance is restored with attitude preserved;
  escalation to a hard re-initialisation (which keeps the attitude, a 6 deg uncertainty and
  its heading flag) and its hold-off
- **EKFYawAlignmentTests** - first usable compass sample sets yaw for every boot heading;
  exact covariance map
- **EKFCompassGateTests** - strength gate: bounded rejection, baseline re-learned from the mean
  of the last 50 rejected samples, yaw set directly only after a streak with the motors
  stopped (default configuration); yaw-innovation gate (off by default): bounded rejection
  and clipped forced fusion
- **EKFCovarianceProjectionTests** - the covariance follows the quaternion normalisation;
  five minutes without a compass keep it healthy
- **EKFYawHoldTests** - yaw variance is held while the compass is rejected or silent (from
  predict only after 0.1 s without a sample, so never at 50 Hz), without touching the state
- **EKFReacquisitionTests** - the first sample fused after a compass silence gets the yaw
  variance of the drift that may have built up; filter-time clocks
- **EKFAltitudeGateTests** - rangefinder and barometer jump gates: only a jump is withheld,
  never an innovation that grows; a lasting step is taken up without a velocity kick (by the
  barometer bias while the rangefinder holds the altitude, which only an accepted rangefinder
  update makes it do); exact re-anchor covariance maps; the first sample after a dropout of
  more than 0.5 s is taken up at once; a gate value that is zero, negative or not a finite
  number switches the gate off
- **EKFDiagnosticsTests** - counters, covariance sanity through every event
- **EKFRealRatesTests** - whole flights with sensor noise and gyro errors: boot alignment,
  take-off, hover, manoeuvre, compass outage and return, rangefinder step, accelerometer
  error with and without rangefinder, barometer step

**Total ExtendedKalmanFilter Tests: 119 tests organized in 17 test suites**

## Whole-flight simulators

`test/sim/` holds two simulators that run the real filter and controller through whole simulated flights
(327 filter scenarios, 68 landing scenarios) and compare the results with stored references, plus mutation
checks of the unit tests. See [sim/README.md](sim/README.md).

## Google Test Assertions

Common gtest assertions available:
- `EXPECT_EQ(expected, actual)` - Exact equality
- `EXPECT_FLOAT_EQ(expected, actual)` - Float equality with tolerance
- `EXPECT_NEAR(actual, expected, tolerance)` - Custom tolerance
- `EXPECT_TRUE(condition)` / `EXPECT_FALSE(condition)`
- `EXPECT_THROW(statement, exception_type)`
- `EXPECT_GE(val1, val2)` / `EXPECT_LE(val1, val2)` - Greater/less than or equal
- `SUCCEED()` - Mark test as passed
- `FAIL() << "message"` - Force test failure
