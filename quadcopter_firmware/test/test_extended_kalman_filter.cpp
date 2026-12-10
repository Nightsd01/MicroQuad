// ExtendedKalmanFilter unit tests
//
// These are functional tests of the sensor fusion behavior, not just the
// matrix algebra: a static (or climbing) vehicle at a known attitude is
// simulated, physically consistent sensor data is fed at realistic rates
// (IMU 1 kHz, compass 50 Hz, barometer about 21 Hz, rangefinder 20 Hz - see
// RIG_MAG_EVERY below), and the filter state is checked against the simulated
// truth.
//
// Conventions (matching the firmware):
//  - Accelerometer reads body z = +9.81 m/s^2 when sitting level
//  - Altitude and vertical velocity are positive-up
//  - Barometer measures altitude + a slowly drifting bias
//  - Rangefinder measures altitude directly (valid below ~4m)

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <limits>
#include <random>
#include <string>
#include <vector>

#include "ExtendedKalmanFilter.h"
#include "GPSLocalFrame.h"

// Test-only window into the filter's private state (the filter declares this
// struct a friend; nothing in the firmware defines it). Used to corrupt the
// state/covariance for the health-net tests and to verify that refused calls
// leave the internal auxiliary filters untouched.
struct ExtendedKalmanFilterTestAccess
{
  static Matrix<float, STATE_DIM, 1> &x(ExtendedKalmanFilter &f) { return f._x; }
  static Matrix<float, STATE_DIM, STATE_DIM> &P(ExtendedKalmanFilter &f) { return f._PCovariance; }
  static Matrix<float, STATE_DIM, 1> &xGood(ExtendedKalmanFilter &f) { return f._x_good; }
  static Matrix<float, STATE_DIM, STATE_DIM> &PGood(ExtendedKalmanFilter &f) { return f._P_good; }
  static float *accelLpf(ExtendedKalmanFilter &f) { return f._accel_lpf; }
  static float &accelVibration(ExtendedKalmanFilter &f) { return f._accel_vibration; }
  static float &magBaseline(ExtendedKalmanFilter &f) { return f._mag_norm_baseline; }
  static int &magSampleCount(ExtendedKalmanFilter &f) { return f._mag_norm_sample_count; }
  static int magRealignStreak(ExtendedKalmanFilter &f) { return f._mag_realign_streak; }
  static uint32_t hardReinits(ExtendedKalmanFilter &f) { return f._hard_reinit_count; }
  // filter-time clocks, microseconds
  static uint32_t &usSinceMagSample(ExtendedKalmanFilter &f) { return f._us_since_mag_sample; }
  static uint32_t &usMagSilentUnfused(ExtendedKalmanFilter &f) { return f._us_mag_silent_unfused; }
  static uint32_t &usSinceRangeFused(ExtendedKalmanFilter &f) { return f._us_since_range_fused; }
  // the jump gates of the rangefinder and the barometer (y_ref, y_pending, pending, us_in_place, us_withheld,
  // move_chi2, us_since_sample), and the configuration (to switch a gate off in a copy of a filter)
  using Gate = ExtendedKalmanFilter::JumpGate;
  static Gate &rangeGate(ExtendedKalmanFilter &f) { return f._range_gate; }
  static Gate &baroGate(ExtendedKalmanFilter &f) { return f._baro_gate; }
  static ExtendedKalmanFilter::Config &config(ExtendedKalmanFilter &f) { return f._config; }
  // the measurement noise that the filter took from its configuration when it was constructed
  static float &rangeNoise(ExtendedKalmanFilter &f) { return f._R_range_finder; }
  static float &baroNoise(ExtendedKalmanFilter &f) { return f._R_baro; }
  // mean and mean deviation of the raw gyro samples, deg/s (the rate before a loop stall)
  static float *gyroLpf(ExtendedKalmanFilter &f) { return f._gyro_lpf; }
  static float *gyroDev(ExtendedKalmanFilter &f) { return f._gyro_dev; }
};

namespace
{
using Access = ExtendedKalmanFilterTestAccess;

constexpr float G = 9.81f;
constexpr float DEG = (float)M_PI / 180.0f;
constexpr float IMU_DT = 0.001f;  // 1 kHz IMU

// Sensor rates of every rig in this file, in IMU cycles per sample: the rates
// on the vehicle (2026-12). The compass delivers at 50 Hz (not the 200 Hz that
// main.cpp asks for: the driver sets 50 Hz itself), so the 50 samples from
// which the field strength is learned take 1.0 s and the boot alignment
// happens with the 51st, 1.0 s after the first one.
constexpr int RIG_MAG_EVERY = 20;    // 50 Hz
constexpr int RIG_BARO_EVERY = 48;   // one reading every 48 cycles, about 21 Hz
constexpr int RIG_RANGE_EVERY = 50;  // 20 Hz
// Warm-up used by most tests: the boot alignment plus some settling
constexpr float BOOT_S = 1.5f;

Matrix<float, 4, 1> quatFromAxisAngle(float x, float y, float z, float angleRad)
{
  Matrix<float, 4, 1> q;
  float s = std::sin(angleRad / 2.0f);
  q(0, 0) = std::cos(angleRad / 2.0f);
  q(1, 0) = x * s;
  q(2, 0) = y * s;
  q(3, 0) = z * s;
  return q;
}

// ZYX (yaw-pitch-roll) Euler angles -> quaternion, matching the filter's
// getYawPitchRollDegreesFromQuaternion convention
Matrix<float, 4, 1> quatFromYawPitchRoll(float yawRad, float pitchRad, float rollRad)
{
  Matrix<float, 4, 1> qz = quatFromAxisAngle(0, 0, 1, yawRad);
  Matrix<float, 4, 1> qy = quatFromAxisAngle(0, 1, 0, pitchRad);
  Matrix<float, 4, 1> qx = quatFromAxisAngle(1, 0, 0, rollRad);
  return quaternionMultiplyHamiltonProduct(quaternionMultiplyHamiltonProduct(qz, qy), qx);
}

struct SimResult
{
  float yawDeg, pitchDeg, rollDeg, altM, velzMps, baroBiasM;
};

// Run the filter for `seconds` with a static vehicle at attitude q_true and
// true altitude altTrue. Baro reads altTrue + baroBiasTrue; the rangefinder
// reads altTrue when rangeValid. All sensor values are derived from q_true so
// they are physically consistent with each other.
SimResult runStaticSim(
    ExtendedKalmanFilter &ekf,
    const Matrix<float, 4, 1> &q_true,
    float altTrue,
    float baroBiasTrue,
    bool rangeValid,
    float seconds,
    float magScale = 1.0f)
{
  Matrix<float, 3, 3> R_bw = quaternionToRotationMatrix(q_true);
  Matrix<float, 3, 3> R_wb = R_bw.transpose();

  // Static vehicle: accelerometer measures +g projected into the body frame
  Matrix<float, 3, 1> gravityWorld = {{0.0f}, {0.0f}, {G}};
  Matrix<float, 3, 1> accelBody = R_wb * gravityWorld;

  // Magnetometer measures the reference field in the body frame; magScale
  // models a soft-iron calibration whose output isn't unit-magnitude
  Matrix<float, 3, 1> magRef = MAGNETIC_REFERENCE_VECTOR;
  Matrix<float, 3, 1> magBody = (R_wb * magRef) * magScale;

  const int steps = (int)(seconds / IMU_DT);
  for (int i = 0; i < steps; i++) {
    ekf.predict(0, 0, 0, accelBody(0, 0), accelBody(1, 0), accelBody(2, 0), IMU_DT);
    ekf.updateAccelerometer(accelBody(0, 0), accelBody(1, 0), accelBody(2, 0));
    if (i % RIG_MAG_EVERY == 0) {
      ekf.updateMagnetometer(magBody(0, 0), magBody(1, 0), magBody(2, 0));
    }
    if (i % RIG_BARO_EVERY == 0) {
      ekf.updateBarometer(altTrue + baroBiasTrue);
    }
    if (rangeValid && i % RIG_RANGE_EVERY == 0) {
      ekf.updateRangefinder(altTrue);
    }
  }

  auto ypr = ekf.getYawPitchRollDegrees();
  return {ypr(0, 0), ypr(1, 0), ypr(2, 0), ekf.getAltitude(), ekf.getVerticalVelocity(), ekf.getBarometerBias()};
}

// --- Dynamic (horizontal-motion) sim harness for the GPS-fused states ---

struct DynSimOptions
{
  float seconds = 10.0f;
  // Truth world-frame horizontal acceleration profile; null = stationary
  std::function<void(float t, float &axWorld, float &ayWorld)> accelWorld;
  bool fuseGpsPosition = true;
  bool fuseGpsVelocity = true;
  float gpsPosNoiseSigma = 0.0f;  // gaussian noise added to GPS position, m
  float hdop = 1.0f;
  float gpsVelSigma = 0.3f;    // sigma handed to updateGPSVelocity
  float gpsDropStartS = -1.0f;  // GPS silent inside [start, end)
  float gpsDropEndS = -1.0f;
  bool zupt = false;            // apply ZUPT at 10 Hz
  float accelBiasBodyX = 0.0f;  // injected IMU accel bias (model error), m/s^2
};

struct DynTruth
{
  float px, py, vx, vy;
};

// Level-flight dynamic sim: integrates a truth trajectory from accelWorld,
// derives physically consistent body-frame specific force (a_world + g), and
// fuses GPS position/velocity from the integrated truth at 10 Hz. Truth
// starts at the origin with zero velocity; runs at the same sensor rates as
// runStaticSim. Deterministic (fixed RNG seed).
DynTruth runDynamicSim(ExtendedKalmanFilter &ekf, const Matrix<float, 4, 1> &q_true, const DynSimOptions &opt)
{
  Matrix<float, 3, 3> R_bw = quaternionToRotationMatrix(q_true);
  Matrix<float, 3, 3> R_wb = R_bw.transpose();
  Matrix<float, 3, 1> magRef = MAGNETIC_REFERENCE_VECTOR;
  Matrix<float, 3, 1> magBody = R_wb * magRef;

  std::mt19937 rng(42);
  std::normal_distribution<float> posNoise(0.0f, opt.gpsPosNoiseSigma > 0 ? opt.gpsPosNoiseSigma : 1e-9f);

  float px = 0, py = 0, vx = 0, vy = 0;
  const int steps = (int)(opt.seconds / IMU_DT);
  for (int i = 0; i < steps; i++) {
    float t = i * IMU_DT;
    float ax = 0, ay = 0;
    if (opt.accelWorld) opt.accelWorld(t, ax, ay);

    // Integrate the truth trajectory
    px += vx * IMU_DT + 0.5f * ax * IMU_DT * IMU_DT;
    py += vy * IMU_DT + 0.5f * ay * IMU_DT * IMU_DT;
    vx += ax * IMU_DT;
    vy += ay * IMU_DT;

    // Specific force: world accel plus +G on world-z (static reads +G body-z)
    Matrix<float, 3, 1> fWorld = {{ax}, {ay}, {G}};
    Matrix<float, 3, 1> fBody = R_wb * fWorld;
    fBody(0, 0) += opt.accelBiasBodyX;

    ekf.predict(0, 0, 0, fBody(0, 0), fBody(1, 0), fBody(2, 0), IMU_DT);
    ekf.updateAccelerometer(fBody(0, 0), fBody(1, 0), fBody(2, 0));
    if (i % RIG_MAG_EVERY == 0) ekf.updateMagnetometer(magBody(0, 0), magBody(1, 0), magBody(2, 0));
    if (i % RIG_BARO_EVERY == 0) ekf.updateBarometer(0.0f);

    const bool gpsDropped = (opt.gpsDropStartS >= 0.0f && t >= opt.gpsDropStartS && t < opt.gpsDropEndS);
    if (i % 100 == 0 && !gpsDropped) {  // 10 Hz GPS
      if (opt.fuseGpsPosition) {
        float nx = opt.gpsPosNoiseSigma > 0 ? posNoise(rng) : 0.0f;
        float ny = opt.gpsPosNoiseSigma > 0 ? posNoise(rng) : 0.0f;
        ekf.updateGPSPosition(px + nx, py + ny, opt.hdop);
      }
      if (opt.fuseGpsVelocity) {
        ekf.updateGPSVelocity(vx, vy, opt.gpsVelSigma);
      }
    }
    if (opt.zupt && i % 100 == 50) {  // 10 Hz ZUPT, offset from GPS ticks
      ekf.updateZeroHorizontalVelocity();
    }
  }
  return {px, py, vx, vy};
}

}  // namespace

// --- Attitude / yaw-only magnetometer tests ---

TEST(EKFAttitudeTests, YawConvergesToMagneticHeadingWhenLevel)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  auto q_true = quatFromYawPitchRoll(40.0f * DEG, 0, 0);

  SimResult r = runStaticSim(ekf, q_true, 0.05f, 0.0f, true, 6.0f);

  EXPECT_NEAR(r.yawDeg, 40.0f, 3.0f);
  EXPECT_NEAR(r.pitchDeg, 0.0f, 1.0f);
  EXPECT_NEAR(r.rollDeg, 0.0f, 1.0f);
  EXPECT_NEAR(r.altM, 0.05f, 0.05f);
  EXPECT_NEAR(r.velzMps, 0.0f, 0.05f);
}

// Regression test for a real-world failure: the stored soft-iron calibration
// scaled the field to ~1.85 (not ~1.0), and a magnitude gate anchored to the
// config reference rejected every sample, disabling yaw correction entirely.
// The learned-baseline gate must adapt to any calibration scale.
TEST(EKFAttitudeTests, MagGateAdaptsToCalibrationScale)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  auto q_true = quatFromYawPitchRoll(40.0f * DEG, 0, 0);

  SimResult r = runStaticSim(ekf, q_true, 0.05f, 0.0f, true, 6.0f, 1.85f);

  EXPECT_NEAR(r.yawDeg, 40.0f, 3.0f);
  EXPECT_NEAR(r.pitchDeg, 0.0f, 1.0f);
  EXPECT_NEAR(r.rollDeg, 0.0f, 1.0f);
}

// Regression test for the old 3-axis mag update, which fabricated a zero
// body-z field measurement and corrupted roll/pitch whenever the vehicle was
// tilted. The yaw-only update must leave roll/pitch untouched.
TEST(EKFAttitudeTests, MagUpdateDoesNotCorruptRollPitchWhenTilted)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  auto q_true = quatFromYawPitchRoll(-70.0f * DEG, 0, 20.0f * DEG);

  SimResult r = runStaticSim(ekf, q_true, 0.5f, 0.0f, true, 6.0f);

  EXPECT_NEAR(r.yawDeg, -70.0f, 3.0f);
  EXPECT_NEAR(r.pitchDeg, 0.0f, 1.0f);
  EXPECT_NEAR(r.rollDeg, 20.0f, 1.0f);
}

// --- Altitude fusion tests ---

// Below the rangefinder ceiling both sensors fuse; the rangefinder's much
// smaller variance means it should dominate the altitude estimate while the
// baro-vs-range disagreement is absorbed by the barometer bias state.
TEST(EKFAltitudeFusionTests, RangefinderDominatesBaroBelowCeiling)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  auto q_true = quatFromYawPitchRoll(0, 0, 0);

  // True altitude 1.0m; baro is off by +0.8m
  SimResult r = runStaticSim(ekf, q_true, 1.0f, 0.8f, true, 10.0f);

  EXPECT_NEAR(r.altM, 1.0f, 0.10f);
  EXPECT_NEAR(r.baroBiasM, 0.8f, 0.15f);
}

// Climb through the 4m rangefinder ceiling with a physical acceleration
// profile. Above the ceiling the rangefinder drops out (the caller stops
// fusing it) and the barometer minus its learned bias must carry altitude.
TEST(EKFAltitudeFusionTests, BaroTakesOverAboveRangefinderCeiling)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  auto q_true = quatFromYawPitchRoll(0, 0, 0);

  // Converge at 1.0m with both altitude sensors, baro bias +0.8m
  runStaticSim(ekf, q_true, 1.0f, 0.8f, true, 10.0f);

  // Trapezoidal climb 1m -> 5m: +1 m/s^2 for 2s, -1 m/s^2 for 2s
  float altTrue = 1.0f, velTrue = 0.0f;
  for (int i = 0; i < 4000; i++) {
    float a = (i < 2000) ? 1.0f : -1.0f;
    velTrue += a * IMU_DT;
    altTrue += velTrue * IMU_DT;
    ekf.predict(0, 0, 0, 0, 0, G + a, IMU_DT);
    ekf.updateAccelerometer(0, 0, G + a);
    if (i % RIG_BARO_EVERY == 0) ekf.updateBarometer(altTrue + 0.8f);
    if (altTrue < 4.0f && i % RIG_RANGE_EVERY == 0) ekf.updateRangefinder(altTrue);
  }
  ASSERT_NEAR(altTrue, 5.0f, 0.01f);  // sanity check on the simulated truth

  // Hover at the top for 5s on baro alone
  SimResult r = runStaticSim(ekf, q_true, altTrue, 0.8f, false, 5.0f);

  EXPECT_NEAR(r.altM, 5.0f, 0.30f);
  EXPECT_NEAR(r.baroBiasM, 0.8f, 0.30f);
  EXPECT_NEAR(r.velzMps, 0.0f, 0.05f);
}

// --- Robustness / gating tests ---

// A field whose magnitude is far from the calibrated reference (motor
// current, nearby iron, uncalibrated sensor) must be rejected entirely.
TEST(EKFRobustnessTests, DistortedFieldMagnitudeIsRejected)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  auto q_true = quatFromYawPitchRoll(0, 0, 0);

  runStaticSim(ekf, q_true, 0.0f, 0.0f, true, 3.0f);

  // Hammer the filter with a wildly distorted field (~3x magnitude)
  for (int i = 0; i < 400; i++) {
    ekf.updateMagnetometer(1.5f, -2.0f, 1.5f);
  }

  auto ypr = ekf.getYawPitchRollDegrees();
  EXPECT_NEAR(ypr(0, 0), 0.0f, 3.0f);
}

TEST(EKFRobustnessTests, AccelUpdateSkippedDuringHighAcceleration)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);

  auto stateBefore = ekf.getState();

  // |a| - g = 2.69 m/s^2, beyond the 2.0 rejection gate: must be a no-op
  ekf.updateAccelerometer(0.0f, 0.0f, 12.5f);
  auto stateAfter = ekf.getState();
  for (size_t i = 0; i < STATE_DIM; i++) {
    EXPECT_EQ(stateBefore(i, 0), stateAfter(i, 0)) << "state index " << i;
  }

  // Positive control: a within-gate measurement must modify the covariance
  float p00Before = ekf.getCovariance()(0, 0);
  ekf.updateAccelerometer(0.0f, 0.0f, G);
  EXPECT_NE(p00Before, ekf.getCovariance()(0, 0));
}

// Prop vibration shifts the apparent gravity direction while keeping the
// accel norm near g (rectification) — the vibration gate must stop such
// samples from dragging the attitude estimate off level during spool-up.
TEST(EKFRobustnessTests, AccelUpdateSkippedDuringHighVibration)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  auto q_true = quatFromYawPitchRoll(0, 0, 0);

  runStaticSim(ekf, q_true, 0.0f, 0.0f, true, 3.0f);
  auto yprBefore = ekf.getYawPitchRollDegrees();

  // Rectified-vibration pattern: alternating +5 / -2 m/s^2 on body x has a
  // +1.5 m/s^2 mean but every sample passes the |norm - g| < 2.0 gate, so
  // without the vibration gate it would steadily tilt the roll estimate
  for (int i = 0; i < 2000; i++) {
    float ax = (i % 2 == 0) ? 5.0f : -2.0f;
    ekf.updateAccelerometer(ax, 0.0f, G);
  }

  auto yprAfter = ekf.getYawPitchRollDegrees();
  EXPECT_NEAR(yprAfter(1, 0), yprBefore(1, 0), 0.5f);
  EXPECT_NEAR(yprAfter(2, 0), yprBefore(2, 0), 0.5f);
}

// A scheduler hiccup (logging, BLE) must not produce one giant integration
// step, and a preposterous dt must not spin the attitude.
//
// CHANGED (was PredictClampsLargeDt, which expected ~2 degrees): predict used
// to clamp dt to 20 ms, which silently dropped the rotation that really
// happened during a stall. It now integrates the real elapsed time in sub-steps
// of at most 20 ms, capped at 10 sub-steps, so a 10 s dt advances the attitude
// by the 0.2 s cap at most (20 degrees at 100 deg/s) - still bounded, never
// 1000 - and by that much only if the rotation was a steady turn before the
// stall; a rate that only shows in the one sample after it counts for 20 ms.
TEST(EKFRobustnessTests, PredictCapsPreposterousDtAt200ms)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);

  ekf.predict(0, 100.0f, 0, 0, 0, G, 10.0f);

  auto ypr = ekf.getYawPitchRollDegrees();
  EXPECT_NEAR(ypr(1, 0), 2.0f, 0.01f);  // nothing vouches for the rate: 100 deg/s over 20 ms
  // The accelerometer sample is only integrated into velocity over 20 ms in
  // total, so even a 10 s dt cannot fling the altitude estimate
  EXPECT_NEAR(ekf.getAltitude(), 0.0f, 0.01f);
  EXPECT_NEAR(ekf.getVerticalVelocity(), 0.0f, 0.02f);
  EXPECT_EQ(ekf.getDiagnostics().long_dt_predicts, 1u);
  EXPECT_EQ(ekf.getDiagnostics().rejected_inputs, 0u);

  // The same sample again: one sample before the stall is not a steady turn,
  // so the second 10 s get 20 ms as well
  ekf.predict(0, 100.0f, 0, 0, 0, G, 10.0f);
  ypr = ekf.getYawPitchRollDegrees();
  EXPECT_NEAR(ypr(1, 0), 4.0f, 0.01f);
  EXPECT_EQ(ekf.getDiagnostics().long_dt_predicts, 2u);

  // Half a second of pitching at that rate in ordinary steps, and it is one:
  // the whole 0.2 s cap is integrated, and nothing beyond it
  for (int i = 0; i < 500; i++) ekf.predict(0, 100.0f, 0, 0, 0, G, 0.001f);
  ypr = ekf.getYawPitchRollDegrees();
  ASSERT_NEAR(ypr(1, 0), 54.0f, 0.02f);
  ekf.predict(0, 100.0f, 0, 0, 0, G, 10.0f);
  ypr = ekf.getYawPitchRollDegrees();
  EXPECT_NEAR(ypr(1, 0), 74.0f, 0.05f);
  EXPECT_EQ(ekf.getDiagnostics().long_dt_predicts, 3u);
}

// Yaw is unobservable at pitch +/-90 deg; the mag update must detect the
// gimbal-lock region and leave the state untouched instead of dividing by ~0.
TEST(EKFRobustnessTests, MagUpdateSkippedNearGimbalLock)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);

  // Learn the field-magnitude baseline while level, so the magnitude gate
  // passes and the gimbal-lock guard is what rejects the final update
  Matrix<float, 3, 1> magRef = MAGNETIC_REFERENCE_VECTOR;
  for (int i = 0; i < 60; i++) {
    ekf.updateMagnetometer(magRef(0, 0), magRef(1, 0), magRef(2, 0));
  }

  // Pitch up to ~89.7 deg using gyro-only prediction
  for (int i = 0; i < 100; i++) {
    ekf.predict(0, 897.0f, 0, 0, 0, 0, IMU_DT);
  }
  ASSERT_NEAR(ekf.getYawPitchRollDegrees()(1, 0), 89.7f, 0.2f);

  auto stateBefore = ekf.getState();
  ekf.updateMagnetometer(magRef(0, 0), magRef(1, 0), magRef(2, 0));

  auto stateAfter = ekf.getState();
  for (size_t i = 0; i < STATE_DIM; i++) {
    EXPECT_EQ(stateBefore(i, 0), stateAfter(i, 0)) << "state index " << i;
  }
}

TEST(EKFRobustnessTests, CovarianceStaysSymmetricAndFinite)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  auto q_true = quatFromYawPitchRoll(25.0f * DEG, 0, -10.0f * DEG);

  runStaticSim(ekf, q_true, 1.5f, 0.3f, true, 4.0f);

  const auto &P = ekf.getCovariance();
  for (size_t i = 0; i < STATE_DIM; i++) {
    EXPECT_TRUE(std::isfinite(P(i, i))) << "P diagonal " << i;
    EXPECT_GT(P(i, i), 0.0f) << "P diagonal " << i;
    for (size_t j = 0; j < STATE_DIM; j++) {
      EXPECT_TRUE(std::isfinite(P(i, j)));
      EXPECT_NEAR(P(i, j), P(j, i), 1e-5f) << "P(" << i << "," << j << ")";
    }
  }
}

// --- GPS / horizontal state tests ---

// a_world(q) = R_bw(q)*a_body is quadratic in q, so a central difference is
// exact up to float roundoff - this mechanically catches any sign error in
// the hand-derived Jacobian rows.
TEST(EKFGPSTests, JacobianMatchesFiniteDifference)
{
  Matrix<float, 4, 1> q = quatFromYawPitchRoll(33.0f * DEG, 12.0f * DEG, -7.0f * DEG);
  Matrix<float, 3, 1> a = {{1.3f}, {-2.1f}, {9.5f}};
  auto dA = partialAWorldWrtQuaternion(q, a);

  const float eps = 1e-2f;
  for (int qi = 0; qi < 4; qi++) {
    Matrix<float, 4, 1> qp = q;
    Matrix<float, 4, 1> qm = q;
    qp(qi, 0) += eps;
    qm(qi, 0) -= eps;
    Matrix<float, 3, 1> ap = quaternionToRotationMatrix(qp) * a;
    Matrix<float, 3, 1> am = quaternionToRotationMatrix(qm) * a;
    for (int row = 0; row < 3; row++) {
      float fd = (ap(row, 0) - am(row, 0)) / (2.0f * eps);
      EXPECT_NEAR(dA(row, qi), fd, 1e-2f) << "row " << row << " wrt q" << qi;
    }
  }
}

// Static vehicle, noisy GPS + ZUPT: position pins near the origin and the
// covariance meets the flight-mode health predicate (P_pos < 25, P_vel < 1)
TEST(EKFGPSTests, StaticGPSConvergence)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  auto q_true = quatFromYawPitchRoll(40.0f * DEG, 0, 0);

  DynSimOptions opt;
  opt.seconds = 5.0f;
  opt.gpsPosNoiseSigma = 1.5f;
  opt.fuseGpsVelocity = false;  // stationary: course would be garbage in reality
  opt.zupt = true;
  runDynamicSim(ekf, q_true, opt);

  auto p = ekf.getHorizontalPosition();
  EXPECT_NEAR(p(0, 0), 0.0f, 1.0f);
  EXPECT_NEAR(p(1, 0), 0.0f, 1.0f);
  const auto &P = ekf.getCovariance();
  EXPECT_LT(P(PN_IDX, PN_IDX), 25.0f);
  EXPECT_LT(P(PE_IDX, PE_IDX), 25.0f);
  EXPECT_LT(P(VN_IDX, VN_IDX), 1.0f);
  EXPECT_LT(P(VE_IDX, VE_IDX), 1.0f);
  // Vertical/attitude behavior must be unaffected by the new states
  EXPECT_NEAR(ekf.getAltitude(), 0.0f, 0.1f);
  EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), 40.0f, 3.0f);
}

// Accelerate 1 m/s^2 along world-x for 2s, then coast: the filter must track
// the resulting 2 m/s velocity and the integrated position
TEST(EKFGPSTests, ConstantVelocityTracking)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  auto q_true = quatFromYawPitchRoll(0, 0, 0);

  DynSimOptions opt;
  opt.seconds = 10.0f;
  opt.gpsPosNoiseSigma = 1.0f;
  opt.accelWorld = [](float t, float &ax, float &ay) {
    ax = (t < 2.0f) ? 1.0f : 0.0f;
    ay = 0.0f;
  };
  DynTruth truth = runDynamicSim(ekf, q_true, opt);
  ASSERT_NEAR(truth.vx, 2.0f, 0.01f);  // sanity check the simulated truth

  auto v = ekf.getHorizontalVelocity();
  auto p = ekf.getHorizontalPosition();
  EXPECT_NEAR(v(0, 0), truth.vx, 0.15f);
  EXPECT_NEAR(v(1, 0), 0.0f, 0.15f);
  EXPECT_NEAR(p(0, 0), truth.px, 1.0f);
  EXPECT_NEAR(p(1, 0), 0.0f, 1.0f);
}

// During a GPS gap uncertainty must grow (so health degrades), and the first
// fix after the gap must be ACCEPTED by the innovation gate (S grew with P)
TEST(EKFGPSTests, GPSDropoutDriftBoundedAndReacquires)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  auto q_true = quatFromYawPitchRoll(0, 0, 0);

  // Converge with GPS for 5s (truth stationary at the origin)
  DynSimOptions converge;
  converge.seconds = 5.0f;
  converge.gpsPosNoiseSigma = 1.0f;
  converge.fuseGpsVelocity = false;
  runDynamicSim(ekf, q_true, converge);
  const float pPosBeforeGap = ekf.getCovariance()(PN_IDX, PN_IDX);

  // 5s gap with an injected accel bias (model error): estimate drifts freely
  DynSimOptions gap;
  gap.seconds = 5.0f;
  gap.fuseGpsPosition = false;
  gap.fuseGpsVelocity = false;
  gap.accelBiasBodyX = 0.3f;
  runDynamicSim(ekf, q_true, gap);
  const float pPosAfterGap = ekf.getCovariance()(PN_IDX, PN_IDX);
  EXPECT_GT(pPosAfterGap, pPosBeforeGap);

  // First fix after the gap (truth is still the origin) must be accepted
  EXPECT_TRUE(ekf.updateGPSPosition(0.0f, 0.0f, 1.0f));

  // And the estimate must re-converge quickly
  DynSimOptions reacquire;
  reacquire.seconds = 2.0f;
  reacquire.gpsPosNoiseSigma = 1.0f;
  reacquire.fuseGpsVelocity = false;
  runDynamicSim(ekf, q_true, reacquire);
  auto p = ekf.getHorizontalPosition();
  EXPECT_NEAR(p(0, 0), 0.0f, 1.0f);
  EXPECT_NEAR(p(1, 0), 0.0f, 1.0f);
}

// A single wild outlier must be rejected with negligible state impact, and a
// sustained outlier streak must be visible via consecutiveGpsRejects() (the
// health monitor's trigger to fall back to Stabilize)
TEST(EKFGPSTests, InnovationGateRejectsOutlier)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  auto q_true = quatFromYawPitchRoll(0, 0, 0);

  DynSimOptions converge;
  converge.seconds = 5.0f;
  converge.gpsPosNoiseSigma = 1.0f;
  converge.fuseGpsVelocity = false;
  runDynamicSim(ekf, q_true, converge);

  auto pBefore = ekf.getHorizontalPosition();
  EXPECT_FALSE(ekf.updateGPSPosition(50.0f, 50.0f, 1.0f));
  EXPECT_EQ(ekf.consecutiveGpsRejects(), 1);
  auto pAfter = ekf.getHorizontalPosition();
  EXPECT_NEAR(pAfter(0, 0), pBefore(0, 0), 0.5f);
  EXPECT_NEAR(pAfter(1, 0), pBefore(1, 0), 0.5f);

  // Sustained multipath-style jump: keep rejecting, keep counting
  for (int i = 0; i < 24; i++) {
    for (int k = 0; k < 100; k++) {
      ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);
    }
    ekf.updateGPSPosition(50.0f, 50.0f, 1.0f);
  }
  EXPECT_GE(ekf.consecutiveGpsRejects(), 20);
}

// With no GPS at all, 10 Hz ZUPTs must bound the drift from a realistic
// accel bias (0.2 m/s^2 would otherwise integrate to 6 m/s and 90 m in 30s)
TEST(EKFGPSTests, ZUPTBoundsDriftWithoutGPS)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  auto q_true = quatFromYawPitchRoll(0, 0, 0);

  DynSimOptions opt;
  opt.seconds = 30.0f;
  opt.fuseGpsPosition = false;
  opt.fuseGpsVelocity = false;
  opt.zupt = true;
  opt.accelBiasBodyX = 0.2f;
  runDynamicSim(ekf, q_true, opt);

  auto v = ekf.getHorizontalVelocity();
  auto p = ekf.getHorizontalPosition();
  EXPECT_LT(std::sqrt(v(0, 0) * v(0, 0) + v(1, 0) * v(1, 0)), 0.1f);
  EXPECT_LT(std::sqrt(p(0, 0) * p(0, 0) + p(1, 0) * p(1, 0)), 2.0f);
}

// Regression: the horizontal extension must not change vertical/attitude
// behavior during horizontal maneuvering
TEST(EKFGPSTests, VerticalChannelUnaffectedByHorizontalMotion)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  auto q_true = quatFromYawPitchRoll(0, 0, 0);

  DynSimOptions opt;
  opt.seconds = 10.0f;
  opt.gpsPosNoiseSigma = 1.0f;
  opt.accelWorld = [](float t, float &ax, float &ay) {
    ax = (t < 2.0f) ? 1.0f : 0.0f;
    ay = 0.0f;
  };
  runDynamicSim(ekf, q_true, opt);

  EXPECT_NEAR(ekf.getAltitude(), 0.0f, 0.15f);
  EXPECT_NEAR(ekf.getVerticalVelocity(), 0.0f, 0.05f);
  auto ypr = ekf.getYawPitchRollDegrees();
  EXPECT_NEAR(ypr(1, 0), 0.0f, 1.5f);
  EXPECT_NEAR(ypr(2, 0), 0.0f, 1.5f);
}

// Same invariant as CovarianceStaysSymmetricAndFinite but with the GPS/ZUPT
// updates exercising rows/cols 10-13
TEST(EKFGPSTests, CovarianceSymmetricFiniteWithGPSAndZUPT)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  auto q_true = quatFromYawPitchRoll(25.0f * DEG, 0, -10.0f * DEG);

  DynSimOptions opt;
  opt.seconds = 4.0f;
  opt.gpsPosNoiseSigma = 1.0f;
  opt.zupt = true;
  runDynamicSim(ekf, q_true, opt);

  const auto &P = ekf.getCovariance();
  for (size_t i = 0; i < STATE_DIM; i++) {
    EXPECT_TRUE(std::isfinite(P(i, i))) << "P diagonal " << i;
    EXPECT_GT(P(i, i), 0.0f) << "P diagonal " << i;
    for (size_t j = 0; j < STATE_DIM; j++) {
      EXPECT_TRUE(std::isfinite(P(i, j)));
      EXPECT_NEAR(P(i, j), P(j, i), 1e-5f) << "P(" << i << "," << j << ")";
    }
  }
}

// --- GPSLocalFrame unit tests ---

TEST(GPSLocalFrameTests, EquirectangularConversion)
{
  GPSLocalFrame frame(0.0f, false);  // identity C
  frame.setOrigin(37.55, -122.27);   // Foster City-ish

  float x, y;
  // +0.001 deg latitude = 111.32 m north
  frame.positionWorld(37.551, -122.27, x, y);
  EXPECT_NEAR(x, 111.32f, 0.05f);
  EXPECT_NEAR(y, 0.0f, 0.01f);

  // +0.001 deg longitude = 111.32*cos(lat) m east
  frame.positionWorld(37.55, -122.269, x, y);
  EXPECT_NEAR(x, 0.0f, 0.01f);
  EXPECT_NEAR(y, 111.3195f * std::cos(37.55f * DEG), 0.05f);
}

TEST(GPSLocalFrameTests, CourseSpeedDecomposition)
{
  GPSLocalFrame frame(0.0f, false);
  float vx, vy;

  frame.velocityWorld(2.0f, 0.0f, vx, vy);  // due north
  EXPECT_NEAR(vx, 2.0f, 1e-4f);
  EXPECT_NEAR(vy, 0.0f, 1e-4f);

  frame.velocityWorld(2.0f, 90.0f, vx, vy);  // due east
  EXPECT_NEAR(vx, 0.0f, 1e-4f);
  EXPECT_NEAR(vy, 2.0f, 1e-4f);
}

TEST(GPSLocalFrameTests, CalibrationMatrixRotatesAndMirrors)
{
  // B = 30 deg, proper rotation: north maps to (cos30, -sin30)
  {
    GPSLocalFrame frame(30.0f, false);
    float vx, vy;
    frame.velocityWorld(1.0f, 0.0f, vx, vy);
    EXPECT_NEAR(vx, std::cos(30.0f * DEG), 1e-4f);
    EXPECT_NEAR(vy, -std::sin(30.0f * DEG), 1e-4f);
  }
  // B = 30 deg, mirrored: north maps to (cos30, +sin30)
  {
    GPSLocalFrame frame(30.0f, true);
    float vx, vy;
    frame.velocityWorld(1.0f, 0.0f, vx, vy);
    EXPECT_NEAR(vx, std::cos(30.0f * DEG), 1e-4f);
    EXPECT_NEAR(vy, std::sin(30.0f * DEG), 1e-4f);
  }
}

// =============================================================================
// Health / gating / alignment tests (EKF review items 1, 2, 3, 5, 6, 7)
// =============================================================================

namespace
{

constexpr float NaN = std::numeric_limits<float>::quiet_NaN();
constexpr float Inf = std::numeric_limits<float>::infinity();

// Variances a hard re-initialisation gives to what it keeps: (6 deg)^2 of
// attitude error per axis is (3 deg in rad)^2 per quaternion component;
// (0.6 deg/s in rad/s)^2 for a gyro bias
constexpr float KEPT_QUAT_VARIANCE = 0.0523599f * 0.0523599f;
constexpr float KEPT_GYRO_BIAS_VARIANCE = 0.0104720f * 0.0104720f;

float wrapDeg(float a)
{
  while (a > 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

// Everything a refused call must leave untouched, compared bit for bit
struct FilterImage
{
  float x[STATE_DIM];
  float P[STATE_DIM * STATE_DIM];
  float lpf[3];
  float vibration;
  float magBaseline;
  int magSamples;
  int magStreak;
  int gpsRejects;
  bool yawAligned;
};

FilterImage imageOf(ExtendedKalmanFilter &ekf)
{
  FilterImage im;
  std::memcpy(im.x, &Access::x(ekf)[0], sizeof im.x);
  std::memcpy(im.P, &Access::P(ekf)[0], sizeof im.P);
  std::memcpy(im.lpf, Access::accelLpf(ekf), sizeof im.lpf);
  im.vibration = Access::accelVibration(ekf);
  im.magBaseline = Access::magBaseline(ekf);
  im.magSamples = Access::magSampleCount(ekf);
  im.magStreak = Access::magRealignStreak(ekf);
  im.gpsRejects = ekf.consecutiveGpsRejects();
  im.yawAligned = ekf.isYawAligned();
  return im;
}

void expectSameImage(const FilterImage &a, const FilterImage &b, const std::string &what)
{
  EXPECT_EQ(0, std::memcmp(a.x, b.x, sizeof a.x)) << what << ": state changed";
  EXPECT_EQ(0, std::memcmp(a.P, b.P, sizeof a.P)) << what << ": covariance changed";
  EXPECT_EQ(0, std::memcmp(a.lpf, b.lpf, sizeof a.lpf)) << what << ": accel low-pass changed";
  EXPECT_EQ(0, std::memcmp(&a.vibration, &b.vibration, sizeof(float))) << what << ": vibration tracker changed";
  EXPECT_EQ(0, std::memcmp(&a.magBaseline, &b.magBaseline, sizeof(float))) << what << ": compass baseline changed";
  EXPECT_EQ(a.magSamples, b.magSamples) << what;
  EXPECT_EQ(a.magStreak, b.magStreak) << what;
  EXPECT_EQ(a.gpsRejects, b.gpsRejects) << what;
  EXPECT_EQ(a.yawAligned, b.yawAligned) << what;
}

// The rest of what a refused call must leave untouched: what the altitude
// gates and the stall rule keep from one sample to the next, with the gates'
// clocks. (Kept apart from FilterImage: a sample that is held back changes
// the notes of its gate and nothing else, and a filter without gates keeps
// other notes than the same filter with them.)
struct FilterNotes
{
  Access::Gate range, baro;
  uint32_t usSinceRangeFused;
  float gyroMean[3], gyroDeviation[3];
};

FilterNotes notesOf(ExtendedKalmanFilter &ekf)
{
  FilterNotes n;
  n.range = Access::rangeGate(ekf);
  n.baro = Access::baroGate(ekf);
  n.usSinceRangeFused = Access::usSinceRangeFused(ekf);
  std::memcpy(n.gyroMean, Access::gyroLpf(ekf), sizeof n.gyroMean);
  std::memcpy(n.gyroDeviation, Access::gyroDev(ekf), sizeof n.gyroDeviation);
  return n;
}

void expectSameNotes(const FilterNotes &a, const FilterNotes &b, const std::string &what)
{
  const auto sameGate = [&what](const Access::Gate &g, const Access::Gate &h, const char *sensor) {
    const std::string where = what + ": " + sensor + " gate, ";
    EXPECT_EQ(0, std::memcmp(&g.y_ref, &h.y_ref, sizeof(float))) << where << "last fused innovation";
    EXPECT_EQ(0, std::memcmp(&g.y_pending, &h.y_pending, sizeof(float))) << where << "held-back sample";
    EXPECT_EQ(0, std::memcmp(&g.move_chi2, &h.move_chi2, sizeof(float))) << where << "measure of quiet";
    EXPECT_EQ(g.pending, h.pending) << where << "holding back";
    EXPECT_EQ(g.us_in_place, h.us_in_place) << where << "time in the same place";
    EXPECT_EQ(g.us_withheld, h.us_withheld) << where << "time held back";
    EXPECT_EQ(g.us_since_sample, h.us_since_sample) << where << "time since its last valid sample";
  };
  sameGate(a.range, b.range, "rangefinder");
  sameGate(a.baro, b.baro, "barometer");
  EXPECT_EQ(a.usSinceRangeFused, b.usSinceRangeFused) << what;
  EXPECT_EQ(0, std::memcmp(a.gyroMean, b.gyroMean, sizeof a.gyroMean)) << what << ": gyro mean changed";
  EXPECT_EQ(0, std::memcmp(a.gyroDeviation, b.gyroDeviation, sizeof a.gyroDeviation))
      << what << ": gyro deviation changed";
}

// What a consumer can read: none of it may ever be non-finite
bool gettersFinite(ExtendedKalmanFilter &ekf)
{
  bool ok = true;
  auto q = ekf.getAttitudeQuaternion();
  auto ypr = ekf.getYawPitchRollDegrees();
  auto bg = ekf.getGyroBias();
  auto hp = ekf.getHorizontalPosition();
  auto hv = ekf.getHorizontalVelocity();
  for (int i = 0; i < 4; i++) ok = ok && std::isfinite(q(i, 0));
  for (int i = 0; i < 3; i++) ok = ok && std::isfinite(ypr(i, 0)) && std::isfinite(bg(i, 0));
  for (int i = 0; i < 2; i++) ok = ok && std::isfinite(hp(i, 0)) && std::isfinite(hv(i, 0));
  ok = ok && std::isfinite(ekf.getAltitude()) && std::isfinite(ekf.getVerticalVelocity()) && std::isfinite(ekf.getBarometerBias());
  const auto &x = ekf.getState();
  const auto &P = ekf.getCovariance();
  for (size_t i = 0; i < STATE_DIM; i++) ok = ok && std::isfinite(x(i, 0));
  for (size_t k = 0; k < STATE_DIM * STATE_DIM; k++) ok = ok && std::isfinite(P[k]);
  return ok;
}

// Finite, symmetric, non-negative variances, no |correlation| above 1
void expectCovarianceSane(ExtendedKalmanFilter &ekf, const std::string &what)
{
  const auto &P = ekf.getCovariance();
  for (size_t i = 0; i < STATE_DIM; i++) {
    ASSERT_TRUE(std::isfinite(P(i, i))) << what << " P diagonal " << i;
    EXPECT_GE(P(i, i), 0.0f) << what << " P diagonal " << i;
    for (size_t j = 0; j < STATE_DIM; j++) {
      ASSERT_TRUE(std::isfinite(P(i, j))) << what << " P(" << i << "," << j << ")";
      EXPECT_NEAR(P(i, j), P(j, i), 1e-6f * (1.0f + std::fabs(P(i, j)))) << what << " P(" << i << "," << j << ")";
      const float bound = std::sqrt(P(i, i) * P(j, j));
      EXPECT_LE(std::fabs(P(i, j)), bound * 1.001f + 1e-12f) << what << " correlation (" << i << "," << j << ")";
    }
  }
}

// A static vehicle with physically consistent sensors, stepped one IMU cycle
// at a time in the firmware's call order (predict, baro, range, mag, accel),
// with hooks to substitute individual readings
struct Rig
{
  Matrix<float, 3, 1> accelBody;
  Matrix<float, 3, 1> magBody;
  float alt = 1.0f;
  float baroBias = 0.0f;
  float range = 1.0f;  // what the rangefinder reads
  bool rangeValid = true;
  bool baroValid = true;  // false: the barometer delivers nothing
  bool allowRealign = true;
  bool fuseMag = true;
  float dt = IMU_DT;  // length of one cycle
  long i = 0;
  // optional sensor noise (deterministic)
  std::mt19937 rng{1234};
  float accelNoise = 0.0f, gyroNoiseDps = 0.0f, magNoise = 0.0f;

  explicit Rig(const Matrix<float, 4, 1> &q_true, float altitude = 1.0f) : alt(altitude), range(altitude)
  {
    Matrix<float, 3, 3> R_wb = quaternionToRotationMatrix(q_true).transpose();
    Matrix<float, 3, 1> gravityWorld = {{0.0f}, {0.0f}, {G}};
    accelBody = R_wb * gravityWorld;
    Matrix<float, 3, 1> magRef = MAGNETIC_REFERENCE_VECTOR;
    magBody = R_wb * magRef;
  }

  float n(float sigma)
  {
    if (sigma <= 0.0f) return 0.0f;
    std::normal_distribution<float> d(0.0f, sigma);
    return d(rng);
  }

  void step(ExtendedKalmanFilter &ekf)
  {
    const float ax = accelBody(0, 0) + n(accelNoise), ay = accelBody(1, 0) + n(accelNoise), az = accelBody(2, 0) + n(accelNoise);
    ekf.predict(n(gyroNoiseDps), n(gyroNoiseDps), n(gyroNoiseDps), ax, ay, az, dt);
    if (baroValid && i % RIG_BARO_EVERY == 0) ekf.updateBarometer(alt + baroBias);
    if (rangeValid && i % RIG_RANGE_EVERY == 0) ekf.updateRangefinder(range);
    if (fuseMag && i % RIG_MAG_EVERY == 0) {
      ekf.updateMagnetometer(magBody(0, 0) + n(magNoise), magBody(1, 0) + n(magNoise), magBody(2, 0) + n(magNoise), allowRealign);
    }
    ekf.updateAccelerometer(ax, ay, az);
    i++;
  }

  void run(ExtendedKalmanFilter &ekf, float seconds, const std::function<void()> &each = {})
  {
    const int steps = (int)std::lround(seconds / IMU_DT);
    for (int k = 0; k < steps; k++) {
      step(ekf);
      if (each) each();
    }
  }
};

// The body-frame field as it would be measured with the heading shifted by
// shiftDeg (a pure direction disturbance: magnitude unchanged) and scaled
Matrix<float, 3, 1> disturbedField(const Matrix<float, 3, 1> &m, float shiftDeg, float scale = 1.0f)
{
  const float c = std::cos(shiftDeg * DEG), s = std::sin(shiftDeg * DEG);
  Matrix<float, 3, 1> out;
  out(0, 0) = scale * (c * m(0, 0) - s * m(1, 0));
  out(1, 0) = scale * (s * m(0, 0) + c * m(1, 0));
  out(2, 0) = scale * m(2, 0);
  return out;
}

// Variance of the yaw angle that the covariance implies: H P H^T with
// H = d yaw / d q written out from yaw = atan2(n, d), n = 2 (q0 q3 + q1 q2),
// d = q0^2 + q1^2 - q2^2 - q3^2 (independently of the filter's own Jacobian)
double yawVariance(ExtendedKalmanFilter &ekf)
{
  const auto &x = ekf.getState();
  const double q0 = x(Q0_IDX, 0), q1 = x(Q1_IDX, 0), q2 = x(Q2_IDX, 0), q3 = x(Q3_IDX, 0);
  const double n = 2.0 * (q0 * q3 + q1 * q2), d = q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3;
  const double dn[4] = {2.0 * q3, 2.0 * q2, 2.0 * q1, 2.0 * q0};
  const double dd[4] = {2.0 * q0, 2.0 * q1, -2.0 * q2, -2.0 * q3};
  double H[4];
  for (int a = 0; a < 4; a++) H[a] = (d * dn[a] - n * dd[a]) / (n * n + d * d);
  const auto &P = ekf.getCovariance();
  double v = 0.0;
  for (int a = 0; a < 4; a++) {
    for (int b = 0; b < 4; b++) v += H[a] * (double)P(a, b) * H[b];
  }
  return v;
}

// How much covariance the quaternion-norm direction carries. In exact
// arithmetic the projection P <- J P J^T, J = I - q q^T, leaves none:
// sum_a P(i, a) q_a = 0 for every state i.
struct NormLeak
{
  double worstRelative = 0.0;  // largest |sum_a P(i, a) q_a| / max_a |P(i, a)| over the 14 rows
  int worstRow = -1;
  double qPq = 0.0;            // the variance along q itself
  bool symmetric = true;       // P(i, a) == P(a, i) bit for bit for every quaternion row/column
};

NormLeak normDirectionLeak(ExtendedKalmanFilter &ekf)
{
  const auto &x = ekf.getState();
  const auto &P = ekf.getCovariance();
  const double q[4] = {x(Q0_IDX, 0), x(Q1_IDX, 0), x(Q2_IDX, 0), x(Q3_IDX, 0)};
  NormLeak out;
  for (size_t i = 0; i < STATE_DIM; i++) {
    double w = 0.0, scale = 0.0;
    for (int a = 0; a < 4; a++) {
      w += (double)P(i, a) * q[a];
      scale = std::max(scale, std::fabs((double)P(i, a)));
      if (P(i, a) != P(a, i)) out.symmetric = false;
    }
    if (scale > 0.0 && std::fabs(w) / scale > out.worstRelative) {
      out.worstRelative = std::fabs(w) / scale;
      out.worstRow = (int)i;
    }
    if (i < 4) out.qPq += q[i] * w;
  }
  return out;
}

// The boot quaternion covariance p0 * I with the quaternion-norm direction
// projected out, p0 * (I - q q^T), and no covariance with any other state
void expectProjectedBootQuaternionBlock(ExtendedKalmanFilter &ekf, float p0)
{
  const auto &x = ekf.getState();
  const auto &P = ekf.getCovariance();
  for (int a = 0; a < 4; a++) {
    for (int b = 0; b < 4; b++) {
      EXPECT_NEAR(P(a, b), p0 * ((a == b ? 1.0f : 0.0f) - x(a, 0) * x(b, 0)), 1e-6f) << "P(" << a << "," << b << ")";
    }
    for (size_t k = Q3_IDX + 1; k < STATE_DIM; k++) {
      EXPECT_EQ(P(a, k), 0.0f) << "P(" << a << "," << k << ")";
      EXPECT_EQ(P(k, a), 0.0f) << "P(" << k << "," << a << ")";
    }
  }
}

}  // namespace

// --- Item 3: process noise must not be silently switched off ------------------

// The per-step variance is density^2 * dt; the old code compared it with 1e-12
// and dropped it, so at dt = 1 ms any gyro_bias_random_walk below 3.2e-5 added
// no process noise at all and the bias covariance could only shrink.
TEST(EKFProcessNoiseTests, SmallGyroBiasRandomWalkStillGrowsBiasCovariance)
{
  ExtendedKalmanFilter::Config config;
  config.gyro_bias_random_walk = 1e-5f;          // 1e-13 (rad/s)^2 per 1 ms step
  config.initial_gyro_bias_uncertainty = 1e-8f;  // small enough for float32 to resolve +1e-13
  ExtendedKalmanFilter ekf(config);

  for (int i = 0; i < 1000; i++) ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);

  const auto &P = ekf.getCovariance();
  for (int idx : {BG_XIDX, BGY_IDX, BGZ_IDX}) {
    EXPECT_NEAR(P(idx, idx) - 1e-8f, 1e-10f, 2e-12f) << "gyro bias index " << idx;
  }
}

TEST(EKFProcessNoiseTests, SmallBaroBiasRandomWalkStillGrowsBaroBiasCovariance)
{
  ExtendedKalmanFilter::Config config;
  config.baro_bias_random_walk = 1e-5f;  // 1e-13 m^2 per 1 ms step
  config.initial_baro_bias_uncertainty = 1e-8f;
  ExtendedKalmanFilter ekf(config);

  for (int i = 0; i < 1000; i++) ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);

  EXPECT_NEAR(ekf.getCovariance()(BBARO_IDX, BBARO_IDX) - 1e-8f, 1e-10f, 2e-12f);
}

TEST(EKFProcessNoiseTests, SmallGyroNoiseDensityStillGrowsAttitudeCovariance)
{
  ExtendedKalmanFilter::Config config;
  config.gyro_noise_density = 1e-5f;  // 1e-13 rad^2 per 1 ms step -> 2.5e-14 on q1..q3 at identity
  config.initial_quat_uncertainty = 1e-9f;
  config.gyro_bias_random_walk = 0.0f;  // isolate the attitude term (the bias couples into q)
  config.initial_gyro_bias_uncertainty = 0.0f;
  ExtendedKalmanFilter ekf(config);

  for (int i = 0; i < 1000; i++) ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);

  const auto &P = ekf.getCovariance();
  // At the identity attitude the gyro noise acts on q1..q3 only. q0 is the
  // quaternion-norm direction there and carries no uncertainty at all: the
  // configured 1e-9 is projected out by the first predict.
  EXPECT_EQ(P(Q0_IDX, Q0_IDX), 0.0f);
  for (int idx : {Q1_IDX, Q2_IDX, Q3_IDX}) {
    EXPECT_NEAR(P(idx, idx) - 1e-9f, 2.5e-11f, 1e-12f) << "quaternion index " << idx;
  }
}

// --- Item 7: loop stalls ------------------------------------------------------
//
// The rule is in the header, at predict(): a dt above 20 ms is integrated in
// equal sub-steps of at most 20 ms, at most ten of them. The one gyro sample of
// such a call is integrated over 20 ms, as in a clamped step, and over the rest
// of the gap only a STEADY TURN that was going on before the stall and still
// is: the mean rate of the last 0.1 s, if it is more than twice the mean
// deviation of the samples from it and has the sign of the new sample, and
// then the smaller of the two.

namespace
{
// Angle of the rotation that takes attitude a to attitude b, in degrees (from
// the vector part of the relative quaternion, so small angles are resolved)
float rotationBetweenDeg(const Matrix<float, 4, 1> &a, const Matrix<float, 4, 1> &b)
{
  Matrix<float, 4, 1> ac = a;
  for (int i = 1; i < 4; i++) ac(i, 0) = -ac(i, 0);
  const Matrix<float, 4, 1> r = quaternionMultiplyHamiltonProduct(ac, b);
  const float v = std::sqrt(r(1, 0) * r(1, 0) + r(2, 0) * r(2, 0) + r(3, 0) * r(3, 0));
  return 2.0f * std::atan2(v, std::fabs(r(0, 0))) / DEG;
}

float rotationFromIdentityDeg(ExtendedKalmanFilter &ekf)
{
  const Matrix<float, 4, 1> identity = {{1.0f}, {0.0f}, {0.0f}, {0.0f}};
  return rotationBetweenDeg(identity, ekf.getAttitudeQuaternion());
}

// The roll (rotation about body x, signed, degrees) that takes attitude a to
// attitude b, for attitudes that differ by a roll of less than 180 deg
float rollBetweenDeg(const Matrix<float, 4, 1> &a, const Matrix<float, 4, 1> &b)
{
  Matrix<float, 4, 1> ac = a;
  for (int i = 1; i < 4; i++) ac(i, 0) = -ac(i, 0);
  const Matrix<float, 4, 1> r = quaternionMultiplyHamiltonProduct(ac, b);
  return 2.0f * std::atan2(r(1, 0), r(0, 0)) / DEG;
}

// `ms` ordinary 1 ms predicts with a constant gyro reading (deg/s): what the
// gyro showed before a stall
void spin(ExtendedKalmanFilter &ekf, float gx, float gy, float gz, int ms)
{
  for (int i = 0; i < ms; i++) ekf.predict(gx, gy, gz, 0, 0, G, IMU_DT);
}

// The header's rule for one gyro axis, kept independently of the filter (in
// double precision, deg/s and seconds):
//  - "the mean rate of the last 0.1 s" and "the mean deviation of the samples
//    from it", both advanced by every predict with alpha = dt / (0.1 s + dt);
//  - what a predict over dt integrates: the sample over dt, or, beyond 20 ms,
//    the sample over 20 ms and over the rest of the gap (0.2 s at most in all)
//    the mean "if it is at least twice the mean deviation ... and has the
//    sign of the new sample, and then the smaller of the two".
struct RateBefore
{
  double mean = 0.0, deviation = 0.0;

  void sample(double raw, double dt)
  {
    const double alpha = dt / (0.1 + dt);
    deviation += alpha * (std::fabs(raw - mean) - deviation);
    mean += alpha * (raw - mean);
  }

  bool steady(double bias = 0.0) const { return std::fabs(mean - bias) > 2.0 * deviation; }

  // degrees; bias: the gyro bias estimate, which is taken out of mean and sample
  double rotation(double raw, double dt, double bias = 0.0) const
  {
    const double now = raw - bias, before = mean - bias;
    if (dt <= 0.02) return now * dt;
    const double covered = std::min(dt, 0.2);
    double rest = 0.0;
    if (steady(bias) && before * now > 0.0) rest = std::fabs(before) < std::fabs(now) ? before : now;
    return now * 0.02 + rest * (covered - 0.02);
  }
};

// A filter that only rolls, and the rule above fed with the same samples
struct Roller
{
  ExtendedKalmanFilter ekf{ExtendedKalmanFilter::Config()};
  RateBefore rule;

  void turn(float rate, int ms)
  {
    for (int i = 0; i < ms; i++) {
      ekf.predict(rate, 0, 0, 0, 0, G, IMU_DT);
      rule.sample(rate, IMU_DT);
    }
  }

  // One predict over dt: the roll it added (deg) and, in *byTheRule, what the
  // header says it adds
  float stall(float rate, float dt, double *byTheRule = nullptr)
  {
    if (byTheRule) *byTheRule = rule.rotation(rate, dt);
    const Matrix<float, 4, 1> before = ekf.getAttitudeQuaternion();
    ekf.predict(rate, 0, 0, 0, 0, G, dt);
    rule.sample(rate, dt);
    return rollBetweenDeg(before, ekf.getAttitudeQuaternion());
  }
};
}  // namespace

// A turn that has been going on steadily before the stall and still shows in
// the sample after it is integrated over the whole stall: one predict rotates
// the attitude as much as the same time in 1 ms steps (a 20 ms clamp lost the
// rest)
TEST(EKFPredictStallTests, SteadyTurnIsCarriedThroughTheStallLikeFineStepping)
{
  for (int axis = 0; axis < 3; axis++) {
    for (float stall : {0.03f, 0.06f, 0.1f, 0.2f}) {
      ExtendedKalmanFilter::Config config;
      ExtendedKalmanFilter coarse(config), fine(config);
      const float gx = axis == 0 ? 150.0f : 0.0f, gy = axis == 1 ? 150.0f : 0.0f, gz = axis == 2 ? 150.0f : 0.0f;
      spin(coarse, gx, gy, gz, 1500);  // 1.5 s: the mean of the last 0.1 s is the rate
      spin(fine, gx, gy, gz, 1500);
      const Matrix<float, 4, 1> before = coarse.getAttitudeQuaternion();

      coarse.predict(gx, gy, gz, 0, 0, G, stall);
      spin(fine, gx, gy, gz, (int)std::lround(stall / IMU_DT));

      EXPECT_LT(rotationBetweenDeg(coarse.getAttitudeQuaternion(), fine.getAttitudeQuaternion()), 0.03f)
          << "axis " << axis << " stall " << stall;
      // ... and it really is the whole rotation of the stall
      EXPECT_NEAR(rotationBetweenDeg(before, coarse.getAttitudeQuaternion()), 150.0f * stall, 0.03f)
          << "axis " << axis << " stall " << stall;
      EXPECT_EQ(coarse.getDiagnostics().long_dt_predicts, 1u);
      EXPECT_EQ(fine.getDiagnostics().long_dt_predicts, 0u);
    }
  }

  // A turn that has been steady for 0.3 s: the mean of the last 0.1 s has
  // reached 95 % of the rate, and that is what the rest of the gap gets -
  // 28.6 of the 30 deg that the vehicle turned during a 0.2 s stall
  Roller young;
  young.turn(150.0f, 300);
  double byTheRule = 0.0;
  const float added = young.stall(150.0f, 0.2f, &byTheRule);
  EXPECT_NEAR(added, byTheRule, 0.02);
  EXPECT_NEAR(added, 150.0f * 0.02f + 0.9495f * 150.0f * 0.18f, 0.05f);
}

// The one gyro sample of a stalled cycle cannot say what happened during the
// gap. A rate that only shows in that sample (a turn that began at the end of
// the gap, or noise) is integrated over 20 ms, as a clamped step would, and
// not multiplied by the stall length.
TEST(EKFPredictStallTests, RateThatOnlyShowsAfterTheStallCountsFor20ms)
{
  ExtendedKalmanFilter::Config config;
  for (float stall : {0.03f, 0.06f, 0.2f, 10.0f}) {
    ExtendedKalmanFilter ekf(config);
    spin(ekf, 0, 0, 0, 100);  // at rest before the stall
    ekf.predict(150.0f, 0, 0, 0, 0, G, stall);
    EXPECT_NEAR(rotationFromIdentityDeg(ekf), 150.0f * 0.02f, 0.01f) << "stall " << stall;
  }

  // The sample of one stalled call does not vouch for the next stalled call
  // either: one sample is not a steady turn (its deviation from the mean
  // before it is as large as the mean it leaves behind)
  ExtendedKalmanFilter twice(config);
  spin(twice, 0, 0, 0, 100);
  twice.predict(150.0f, 0, 0, 0, 0, G, 0.2f);
  twice.predict(150.0f, 0, 0, 0, 0, G, 0.2f);
  EXPECT_NEAR(rotationFromIdentityDeg(twice), 2.0f * 150.0f * 0.02f, 0.01f);
  EXPECT_EQ(twice.getDiagnostics().long_dt_predicts, 2u);

  // An ordinary step (dt at the single-step limit) does not look at the rate
  // before, whatever it was
  ExtendedKalmanFilter ordinary(config);
  spin(ordinary, 0, 0, 0, 100);
  ordinary.predict(150.0f, 0, 0, 0, 0, G, 0.02f);
  EXPECT_NEAR(rotationFromIdentityDeg(ordinary), 150.0f * 0.02f, 0.01f);
  EXPECT_EQ(ordinary.getDiagnostics().long_dt_predicts, 0u);
  Roller turning;
  turning.turn(150.0f, 1500);
  EXPECT_NEAR(turning.stall(40.0f, 0.02f), 40.0f * 0.02f, 0.005f);
  EXPECT_EQ(turning.ekf.getDiagnostics().long_dt_predicts, 0u);
}

// Of a steady turn, the rate that the mean before the stall and the sample
// after it both vouch for covers the rest of the gap: the smaller of the two
// when they have the same sign, nothing when they do not
TEST(EKFPredictStallTests, SmallerOfTheRatesBeforeAndAfterCoversTheRestOfTheGap)
{
  struct Case
  {
    const char *what;
    float before, now, rest;  // deg/s: steady rate before the stall, sample after it, what covers the rest of the gap
  };
  const Case cases[] = {
      {"speeding up", 50.0f, 150.0f, 50.0f},
      {"slowing down", 150.0f, 50.0f, 50.0f},
      {"unchanged", 100.0f, 100.0f, 100.0f},
      {"speeding up the other way", -50.0f, -150.0f, -50.0f},
      {"slowing down the other way", -150.0f, -50.0f, -50.0f},
      {"reversed", -100.0f, 150.0f, 0.0f},
      {"reversed the other way", 100.0f, -150.0f, 0.0f},
      {"stopped", 150.0f, 0.0f, 0.0f},
  };
  for (const Case &c : cases) {
    Roller roller;
    roller.turn(c.before, 1500);  // steady for 1.5 s: the mean is the rate, its deviation nothing
    double byTheRule = 0.0;
    const float added = roller.stall(c.now, 0.2f, &byTheRule);
    EXPECT_NEAR(added, c.now * 0.02f + c.rest * 0.18f, 0.03f) << c.what;
    EXPECT_NEAR(added, byTheRule, 0.01) << c.what;
    EXPECT_EQ(roller.ekf.getDiagnostics().long_dt_predicts, 1u);
  }
}

// A turn has to have been going on for a while before its mean stands out
// from the deviation of the samples: from rest, a constant rate counts as a
// steady turn 0.13 s after it began. A stall that comes sooner gets the 20 ms
// of a clamped step and nothing more; one that comes later gets, for the rest
// of the gap, what the mean has reached of the rate by then.
TEST(EKFPredictStallTests, TurnThatHasOnlyJustBegunIsNotCarriedThroughTheStall)
{
  for (const int ageMs : {0, 1, 10, 50, 100, 120, 125, 130, 135, 150, 200, 300}) {
    Roller roller;
    roller.turn(0.0f, 300);
    roller.turn(150.0f, ageMs);
    const bool steady = roller.rule.steady();
    double byTheRule = 0.0;
    const float added = roller.stall(150.0f, 0.2f, &byTheRule);
    EXPECT_NEAR(added, byTheRule, 0.02) << "a turn " << ageMs << " ms old";
    EXPECT_EQ(steady, ageMs > 125) << "a turn " << ageMs << " ms old";
    if (ageMs <= 125) {
      EXPECT_NEAR(added, 150.0f * 0.02f, 0.005f) << "a turn " << ageMs << " ms old";
    } else {
      // (0.13 s: the mean is 109 deg/s, 22.6 deg; 0.3 s: 142 deg/s, 28.6 deg)
      EXPECT_GT(added, 22.0f) << "a turn " << ageMs << " ms old";
      EXPECT_LT(added, 150.0f * 0.2f) << "a turn " << ageMs << " ms old";
    }
  }
}

// A vehicle that rocks or vibrates has rates of either sign around a small
// mean, and the rate it happened to have when the loop stalled says nothing
// about the gap: nothing is added, the attitude is that of a clamped step.
TEST(EKFPredictStallTests, RockingAndVibrationAreNotMultipliedByTheStallLength)
{
  // Rocking by +-3 deg at 5 Hz (a roll rate of +-94 deg/s) while drifting
  // round at 5 deg/s, stalled for 0.2 s at twelve different phases of it
  for (int stallAtMs = 1000; stallAtMs < 1240; stallAtMs += 20) {
    Roller roller;
    float rate = 0.0f;
    for (int t = 0; t <= stallAtMs; t++) {
      rate = 5.0f + 94.0f * std::sin(2.0f * (float)M_PI * 5.0f * (float)t * IMU_DT);
      if (t < stallAtMs) roller.turn(rate, 1);
    }
    ASSERT_FALSE(roller.rule.steady()) << "stalled at " << stallAtMs << " ms";
    ExtendedKalmanFilter clamped = roller.ekf;
    clamped.predict(rate, 0, 0, 0, 0, G, 0.02f);
    const float added = roller.stall(rate, 0.2f);
    EXPECT_NEAR(added, rate * 0.02f, 0.002f) << "stalled at " << stallAtMs << " ms";
    EXPECT_LT(rotationBetweenDeg(roller.ekf.getAttitudeQuaternion(), clamped.getAttitudeQuaternion()), 0.001f)
        << "stalled at " << stallAtMs << " ms";
  }

  // Both sides of the factor two between the mean and the mean deviation: a
  // turn at 30 deg/s with a vibration of +-14 deg/s on top of it (1 kHz) is a
  // steady turn, with +-16 deg/s it is not
  for (const float vibration : {14.0f, 16.0f}) {
    Roller roller;
    for (int t = 0; t < 1500; t++) roller.turn(30.0f + (t % 2 == 0 ? vibration : -vibration), 1);
    EXPECT_NEAR(roller.rule.mean, 30.0, 0.2);
    EXPECT_NEAR(roller.rule.deviation, vibration, 0.2);
    double byTheRule = 0.0;
    const float now = 30.0f + vibration;
    const float added = roller.stall(now, 0.2f, &byTheRule);
    EXPECT_NEAR(added, byTheRule, 0.01) << "vibration " << vibration;
    EXPECT_NEAR(added, now * 0.02f + (vibration < 15.0f ? 30.0f * 0.18f : 0.0f), 0.05f) << "vibration " << vibration;
  }

  // ... and the factor itself, with mean and deviation set by hand: a mean of
  // 20 deg/s is a steady turn next to a deviation of 9.99 deg/s, not next to
  // one of 10.01. (Nor next to one of exactly 10: the code asks for MORE than
  // twice the deviation, where the header's "at least twice" reads the other
  // way. Only this one value tells them apart.)
  for (const float deviation : {9.99f, 10.0f, 10.01f}) {
    ExtendedKalmanFilter ekf{ExtendedKalmanFilter::Config()};
    Access::gyroLpf(ekf)[0] = 20.0f;
    Access::gyroDev(ekf)[0] = deviation;
    ekf.predict(20.0f, 0, 0, 0, 0, G, 0.2f);
    EXPECT_NEAR(rotationFromIdentityDeg(ekf), deviation < 10.0f ? 20.0f * 0.2f : 20.0f * 0.02f, 0.005f)
        << "deviation " << deviation;
  }
}

// Each axis is judged on its own, and after the gyro bias estimate has been
// taken out of the mean and of the sample: a bias is not a turn, and must not
// pass for agreement between the two rates
TEST(EKFPredictStallTests, EachAxisIsJudgedOnItsOwnWithTheBiasEstimateTakenOut)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter stalled(config), reference(config);
  for (ExtendedKalmanFilter *f : {&stalled, &reference}) {
    // The filter believes that the gyro reads 2, -3 and 5 deg/s too much
    Access::x(*f)(BG_XIDX, 0) = 2.0f * DEG;
    Access::x(*f)(BGY_IDX, 0) = -3.0f * DEG;
    Access::x(*f)(BGZ_IDX, 0) = 5.0f * DEG;
    // x turns at 98 deg/s; y is at rest (the gyro shows its bias, steadily);
    // z really turns at 3 - 5 = -2 deg/s
    spin(*f, 100.0f, -3.0f, 3.0f, 1500);
  }
  const Matrix<float, 4, 1> before = stalled.getAttitudeQuaternion();

  // After the stall: x unchanged (a steady turn, carried in full); y reads
  // 77 = really 80 deg/s, new (20 ms; the bias it showed before is the same
  // sign as nothing); z reads 8 = really +3 deg/s, the opposite of before
  // (20 ms), although both readings are positive
  stalled.predict(100.0f, 77.0f, 8.0f, 0, 0, G, 0.2f);
  // The same rotation in 1 ms steps: 100 on x, bias + 80 * 0.02 / 0.2 on y,
  // bias + 3 * 0.02 / 0.2 on z
  spin(reference, 100.0f, 5.0f, 5.3f, 200);

  EXPECT_LT(rotationBetweenDeg(stalled.getAttitudeQuaternion(), reference.getAttitudeQuaternion()), 0.03f);
  // 98 * 0.2 = 19.6 deg about x, 80 * 0.02 = 1.6 about y, 3 * 0.02 = 0.06 about z
  EXPECT_NEAR(rotationBetweenDeg(before, stalled.getAttitudeQuaternion()), 19.67f, 0.05f);

  // One axis at a time, against the rule: the estimate says 5 deg/s too much
  struct Case
  {
    const char *what;
    float before, now;  // gyro readings, deg/s
    float rotation;     // deg in a 0.2 s stall
  };
  const Case cases[] = {
      {"at rest, then turning", 5.0f, 85.0f, 80.0f * 0.02f},
      {"turning at 45, still turning at 45", 50.0f, 50.0f, 45.0f * 0.2f},
      {"turning at -2, then at +3", 3.0f, 8.0f, 3.0f * 0.02f},
      {"turning at +3, then at -2", 8.0f, 3.0f, -2.0f * 0.02f},
      {"turning at 4, then at 1", 9.0f, 6.0f, 1.0f * 0.2f},
      {"turning at -4, then at -1", 1.0f, 4.0f, -1.0f * 0.2f},
  };
  for (const Case &c : cases) {
    Roller roller;
    Access::x(roller.ekf)(BG_XIDX, 0) = 5.0f * DEG;
    roller.turn(c.before, 1500);
    const double byTheRule = roller.rule.rotation(c.now, 0.2, 5.0);
    const float added = roller.stall(c.now, 0.2f);
    EXPECT_NEAR(added, c.rotation, 0.01f) << c.what;
    EXPECT_NEAR(added, byTheRule, 0.01) << c.what;
  }

  // Whether a turn is steady is judged after the bias has been taken out as
  // well. The samples deviate from their mean by 5 deg/s (set by hand):
  // a reading of 20 deg/s of which 15 are bias is a turn at 5 deg/s, not
  // steady; a reading of 5 deg/s with a bias of -15 is one at 20 deg/s, steady
  struct Biased
  {
    float biasDps, readingDps, rotation;
  };
  for (const Biased &b : {Biased{15.0f, 20.0f, 5.0f * 0.02f}, Biased{-15.0f, 5.0f, 20.0f * 0.2f}}) {
    ExtendedKalmanFilter ekf{ExtendedKalmanFilter::Config()};
    Access::x(ekf)(BG_XIDX, 0) = b.biasDps * DEG;
    Access::gyroLpf(ekf)[0] = b.readingDps;
    Access::gyroDev(ekf)[0] = 5.0f;
    ekf.predict(b.readingDps, 0, 0, 0, 0, G, 0.2f);
    EXPECT_NEAR(rotationFromIdentityDeg(ekf), b.rotation, 0.005f) << "bias " << b.biasDps;
  }
}

// "The rate before a stall" is the mean of the raw gyro samples over the last
// 0.1 s together with the mean deviation of the samples from it. Both are
// advanced by every predict with alpha = dt / (0.1 s + dt) - the dt of the
// call, also where it is beyond the 0.2 s that are integrated.
TEST(EKFPredictStallTests, RateBeforeAStallIsTheMeanOverATenthOfASecondWithItsMeanDeviation)
{
  ExtendedKalmanFilter::Config config;
  {
    // 100 ms after a step from rest to 100 deg/s, in 1 ms steps, the mean has
    // reached 1 - (100/101)^100 = 63.0 % of it, and the deviation, after k
    // samples k/101 * (100/101)^(k-1) of the step, is at 37.0 %
    ExtendedKalmanFilter ekf(config);
    spin(ekf, 0, 100.0f, 0, 100);
    EXPECT_NEAR(Access::gyroLpf(ekf)[1], 63.03f, 0.01f);
    EXPECT_NEAR(Access::gyroDev(ekf)[1], 36.97f, 0.01f);
    for (int axis : {0, 2}) {
      EXPECT_EQ(Access::gyroLpf(ekf)[axis], 0.0f);
      EXPECT_EQ(Access::gyroDev(ekf)[axis], 0.0f);
    }
    // The same 100 ms in fifty 2 ms steps: 1 - (100/102)^50 = 62.8 %
    ExtendedKalmanFilter coarser(config);
    for (int i = 0; i < 50; i++) coarser.predict(0, 100.0f, 0, 0, 0, G, 0.002f);
    EXPECT_NEAR(Access::gyroLpf(coarser)[1], 62.85f, 0.01f);
    EXPECT_NEAR(Access::gyroDev(coarser)[1], 37.15f, 0.01f);
  }
  {
    // One predict over 0.1 s goes half way (0.1 / 0.2), one over 10 s nearly
    // all the way (10 / 10.1)
    ExtendedKalmanFilter ekf(config);
    ekf.predict(0, 0, -80.0f, 0, 0, G, 0.1f);
    EXPECT_NEAR(Access::gyroLpf(ekf)[2], -40.0f, 1e-3f);
    EXPECT_NEAR(Access::gyroDev(ekf)[2], 40.0f, 1e-3f);
    ekf.predict(0, 0, -80.0f, 0, 0, G, 10.0f);
    EXPECT_NEAR(Access::gyroLpf(ekf)[2], -40.0f - 40.0f * 10.0f / 10.1f, 1e-3f);
    EXPECT_NEAR(Access::gyroDev(ekf)[2], 40.0f, 1e-3f);

    // A call that is refused, and one over no time at all, leave both alone
    const float mean = Access::gyroLpf(ekf)[2], deviation = Access::gyroDev(ekf)[2];
    ekf.predict(0, 0, NaN, 0, 0, G, IMU_DT);
    ekf.predict(0, 0, 500.0f, 0, 0, G, 0.0f);
    ekf.predict(0, 0, 500.0f, 0, 0, G, -IMU_DT);
    EXPECT_EQ(Access::gyroLpf(ekf)[2], mean);
    EXPECT_EQ(Access::gyroDev(ekf)[2], deviation);
  }
  {
    // Any signal and any step, three axes at once, against the rule
    ExtendedKalmanFilter ekf(config);
    RateBefore rule[3];
    std::mt19937 rng(7);
    std::uniform_real_distribution<float> uni(-1.0f, 1.0f);
    const float steps[] = {0.001f, 0.001f, 0.002f, 0.0005f, 0.001f, 0.02f, 0.001f, 0.07f, 0.004f, 0.2f, 0.001f, 3.0f};
    double worst = 0.0;
    for (int k = 0; k < 600; k++) {
      const float dt = steps[k % 12];
      const float rate[3] = {300.0f * std::sin(0.05f * (float)k), 30.0f + 40.0f * uni(rng), (float)(k % 80) - 20.0f};
      ekf.predict(rate[0], rate[1], rate[2], 0, 0, G, dt);
      for (int axis = 0; axis < 3; axis++) {
        rule[axis].sample(rate[axis], dt);
        worst = std::max(worst, std::fabs(Access::gyroLpf(ekf)[axis] - rule[axis].mean));
        worst = std::max(worst, std::fabs(Access::gyroDev(ekf)[axis] - rule[axis].deviation));
      }
    }
    EXPECT_LT(worst, 1e-3);  // deg/s
  }
}

// The mean and the mean deviation are not part of the state that a recovery
// restores. Values that cannot be right - not finite, a rate beyond what the
// gyro can deliver, a negative deviation - are started over by a recovery,
// each axis on its own ("no rotation before a stall"); valid ones are kept.
TEST(EKFPredictStallTests, RecoveryStartsADamagedRateBeforeAStallOver)
{
  struct Damage
  {
    const char *what;
    float mean, deviation;  // deg/s, of the x axis
    bool startsOver;
  };
  const Damage damages[] = {
      {"nothing", 150.0f, 0.5f, false},
      {"mean not finite", NaN, 0.5f, true},
      {"mean infinite", -Inf, 0.5f, true},
      {"mean beyond the gyro's range", 2300.0f, 0.5f, true},
      {"deviation not finite", 150.0f, NaN, true},
      {"deviation infinite", 150.0f, Inf, true},
      {"deviation negative", 150.0f, -0.5f, true},
  };
  const float alpha = IMU_DT / (0.1f + IMU_DT);
  for (const Damage &damage : damages) {
    SCOPED_TRACE(damage.what);
    ExtendedKalmanFilter ekf{ExtendedKalmanFilter::Config()};
    spin(ekf, 150.0f, 0, 0, 1500);
    Access::gyroLpf(ekf)[0] = damage.mean;
    Access::gyroDev(ekf)[0] = damage.deviation;
    Access::gyroLpf(ekf)[1] = 40.0f;  // (valid)
    Access::gyroDev(ekf)[1] = 3.0f;

    Access::P(ekf)(ALT_IDX, VELZ_IDX) = NaN;  // found by the next predict, which recovers
    ekf.predict(150.0f, 0, 0, 0, 0, G, IMU_DT);
    ASSERT_EQ(ekf.getDiagnostics().state_resets, 1u);

    // The sample of that cycle is the first one of a mean that was started
    // over, and one more of a mean that was kept
    const float mean = damage.startsOver ? 0.0f : damage.mean, deviation = damage.startsOver ? 0.0f : damage.deviation;
    EXPECT_NEAR(Access::gyroLpf(ekf)[0], mean + alpha * (150.0f - mean), 1e-3f);
    EXPECT_NEAR(Access::gyroDev(ekf)[0], deviation + alpha * (std::fabs(150.0f - mean) - deviation), 1e-3f);
    EXPECT_NEAR(Access::gyroLpf(ekf)[1], 40.0f - alpha * 40.0f, 1e-3f);
    EXPECT_NEAR(Access::gyroDev(ekf)[1], 3.0f + alpha * (40.0f - 3.0f), 1e-3f);

    // ... so the stall that follows gets its 20 ms, or the whole of a turn
    // that is still known to be steady
    const Matrix<float, 4, 1> before = ekf.getAttitudeQuaternion();
    ekf.predict(150.0f, 0, 0, 0, 0, G, 0.2f);
    EXPECT_NEAR(rollBetweenDeg(before, ekf.getAttitudeQuaternion()), damage.startsOver ? 3.0f : 30.0f, 0.05f);
    EXPECT_TRUE(gettersFinite(ekf));
  }
}

// A stall is integrated in equal sub-steps of at most 20 ms: a call over 40,
// 50, 70 or 90 ms leaves the attitude, the gyro biases and their covariance
// where 2, 3, 4 or 5 calls over the same time leave them (a single step would
// not: the linearisation is coarser; nor would steps of unequal length)
TEST(EKFPredictStallTests, StallIsSplitIntoEqualSubStepsOfAtMost20ms)
{
  ExtendedKalmanFilter::Config config;
  struct Case
  {
    float stall;
    int steps;
  };
  for (const Case &c : {Case{0.04f, 2}, Case{0.05f, 3}, Case{0.07f, 4}, Case{0.09f, 5}}) {
    SCOPED_TRACE("stall " + std::to_string(c.stall));
    ExtendedKalmanFilter one(config), many(config);
    const float gx = 400.0f, gy = -250.0f, gz = 300.0f;
    // A slightly faster turn for 1.5 s before, so that the rate of the stalled
    // call is vouched for in full
    spin(one, 1.02f * gx, 1.02f * gy, 1.02f * gz, 1500);
    spin(many, 1.02f * gx, 1.02f * gy, 1.02f * gz, 1500);
    // (There is no compass here, and predict() holds the yaw variance itself
    // once 0.1 s have passed without a sample - once per call, which is not
    // what is compared. The clock is set back: no hold within 90 ms.)
    Access::usSinceMagSample(one) = 0;
    Access::usSinceMagSample(many) = 0;
    const uint32_t holds = one.getDiagnostics().yaw_holds;

    one.predict(gx, gy, gz, 0, 0, G, c.stall);
    for (int k = 0; k < c.steps; k++) many.predict(gx, gy, gz, 0, 0, G, c.stall / (float)c.steps);
    ASSERT_EQ(one.getDiagnostics().yaw_holds, holds);
    ASSERT_EQ(many.getDiagnostics().yaw_holds, holds);
    EXPECT_EQ(one.getDiagnostics().long_dt_predicts, 1u);
    EXPECT_EQ(many.getDiagnostics().long_dt_predicts, 0u);

    EXPECT_LT(rotationBetweenDeg(one.getAttitudeQuaternion(), many.getAttitudeQuaternion()), 0.005f);
    const int block[7] = {Q0_IDX, Q1_IDX, Q2_IDX, Q3_IDX, BG_XIDX, BGY_IDX, BGZ_IDX};
    const auto &P1 = one.getCovariance();
    const auto &P2 = many.getCovariance();
    float worst = 0.0f, largest = 0.0f;
    for (int i : block) {
      for (int j : block) {
        worst = std::max(worst, std::fabs(P1(i, j) - P2(i, j)));
        largest = std::max(largest, std::fabs(P2(i, j)));
      }
    }
    EXPECT_LT(worst, 2e-5f * largest) << "largest entry " << largest;
  }

  // At most ten sub-steps: 0.2 s of a steady turn are integrated, and what is
  // beyond is dropped
  for (const float stall : {0.2f, 0.21f, 0.5f, 10.0f}) {
    Roller roller;
    roller.turn(100.0f, 1500);
    EXPECT_NEAR(roller.stall(100.0f, stall), 100.0f * 0.2f, 0.02f) << "stall " << stall;
  }
}

// During a stall the accelerometer sample is integrated into velocity over
// 20 ms in total, and the covariance has to say the same: what an attitude
// error does to the vertical velocity (F: d velz / d q = dt_vel * d a_z / d q)
// is that of 20 ms of acceleration, not of the whole stall
TEST(EKFPredictStallTests, StallCouplesVelocityToAttitudeErrorOver20msOnly)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter stalled(config);
  Rig rig(quatFromYawPitchRoll(30.0f * DEG, 12.0f * DEG, -20.0f * DEG));
  rig.run(stalled, BOOT_S);
  // (a compass sample just now: the 80 ms below are not yet compass silence)
  stalled.updateMagnetometer(rig.magBody(0, 0), rig.magBody(1, 0), rig.magBody(2, 0), false);
  // A sizeable attitude uncertainty (0.1 rad per quaternion component, normal
  // to the quaternion), uncorrelated with every other state
  {
    const Matrix<float, 4, 1> q = stalled.getAttitudeQuaternion();
    for (int a = Q0_IDX; a <= Q3_IDX; a++) {
      for (size_t j = 0; j < STATE_DIM; j++) {
        Access::P(stalled)(a, j) = 0.0f;
        Access::P(stalled)(j, a) = 0.0f;
      }
    }
    for (int a = 0; a < 4; a++) {
      for (int b = 0; b < 4; b++) Access::P(stalled)(Q0_IDX + a, Q0_IDX + b) = 0.01f * ((a == b ? 1.0f : 0.0f) - q(a, 0) * q(b, 0));
    }
  }
  ExtendedKalmanFilter single = stalled;
  const Matrix<float, STATE_DIM, STATE_DIM> P0 = stalled.getCovariance();
  // Accelerating sideways at 5 m/s^2: with gravity alone the vertical
  // acceleration does not depend on a small attitude error at all
  const float ax = rig.accelBody(0, 0) + 4.0f, ay = rig.accelBody(1, 0) - 3.0f, az = rig.accelBody(2, 0);

  stalled.predict(0, 0, 0, ax, ay, az, 0.08f);  // four sub-steps of 20 ms with 5 ms of acceleration each
  single.predict(0, 0, 0, ax, ay, az, 0.02f);   // 20 ms of acceleration in one ordinary step
  ASSERT_EQ(stalled.getDiagnostics().long_dt_predicts, 1u);
  ASSERT_EQ(single.getDiagnostics().long_dt_predicts, 0u);
  ASSERT_EQ(stalled.getDiagnostics().yaw_holds, 0u);

  double difference = 0.0, size = 0.0;
  for (int a = Q0_IDX; a <= Q3_IDX; a++) {
    const double gainedStalled = (double)stalled.getCovariance()(VELZ_IDX, a) - P0(VELZ_IDX, a);
    const double gainedSingle = (double)single.getCovariance()(VELZ_IDX, a) - P0(VELZ_IDX, a);
    difference += std::fabs(gainedStalled - gainedSingle);
    size += std::fabs(gainedSingle);
  }
  EXPECT_GT(size, 1e-4) << "(the test needs a tilted attitude that is not known exactly)";
  EXPECT_LT(difference, 0.2 * size) << "(four times as much if the stall's whole time is used)";
}

// Position must advance over the real elapsed time (up to the 0.2 s that ten
// sub-steps cover), but the single (noisy) accelerometer sample held across
// the stall is integrated into velocity over 20 ms in total, not over the
// whole stall
TEST(EKFPredictStallTests, StallIntegratesPositionOverRealTimeAndAccelOver20ms)
{
  ExtendedKalmanFilter::Config config;
  for (const float stall : {0.03f, 0.1f, 0.2f, 0.5f}) {
    ExtendedKalmanFilter ekf(config);

    // Build up 0.2 m/s of climb with ordinary 1 ms steps
    for (int i = 0; i < 100; i++) ekf.predict(0, 0, 0, 0, 0, G + 2.0f, IMU_DT);
    const float v0 = ekf.getVerticalVelocity();
    const float a0 = ekf.getAltitude();
    ASSERT_NEAR(v0, 0.2f, 1e-4f);

    // A stall whose one accelerometer sample shows +3 m/s^2
    ekf.predict(0, 0, 0, 0, 0, G + 3.0f, stall);

    const float covered = std::min(stall, 0.2f);
    EXPECT_NEAR(ekf.getVerticalVelocity(), v0 + 3.0f * 0.02f, 1e-4f) << "stall " << stall;  // not v0 + 3 * stall
    EXPECT_NEAR(ekf.getAltitude(), a0 + v0 * covered + 0.5f * 3.0f * 0.02f * covered, 1e-4f)
        << "stall " << stall;  // v0 over the real time
    EXPECT_EQ(ekf.getDiagnostics().long_dt_predicts, 1u);
  }
}

// The covariance must grow over the real elapsed time (the velocity change
// that was not integrated is covered by the velocity process noise)
TEST(EKFPredictStallTests, StallGrowsCovarianceOverRealTime)
{
  ExtendedKalmanFilter::Config config;
  config.initial_quat_uncertainty = 0.0f;  // isolate the translational terms from attitude coupling
  config.gyro_noise_density = 0.0f;
  config.initial_gyro_bias_uncertainty = 0.0f;
  ExtendedKalmanFilter ekf(config);

  const float T = 0.1f;
  ekf.predict(0, 0, 0, 0, 0, G, T);

  const auto &P = ekf.getCovariance();
  const float q = config.velz_Process_noise;
  // Continuous white-noise-acceleration model over T, starting from the boot values
  EXPECT_NEAR(P(VELZ_IDX, VELZ_IDX), config.initial_velz_uncertainty + q * T, 1e-5f);
  EXPECT_NEAR(
      P(ALT_IDX, ALT_IDX),
      config.initial_alt_uncertainty + config.initial_velz_uncertainty * T * T + q * T * T * T / 3.0f,
      1e-5f);
  EXPECT_NEAR(P(ALT_IDX, VELZ_IDX), config.initial_velz_uncertainty * T + q * T * T / 2.0f, 1e-5f);
  EXPECT_NEAR(
      P(BBARO_IDX, BBARO_IDX),
      config.initial_baro_bias_uncertainty + config.baro_bias_random_walk * config.baro_bias_random_walk * T,
      1e-6f);
  EXPECT_NEAR(P(BGZ_IDX, BGZ_IDX), config.gyro_bias_random_walk * config.gyro_bias_random_walk * T, 1e-9f);
}

TEST(EKFPredictStallTests, SubStepBoundariesAndDegenerateDt)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);

  ekf.predict(0, 0, 10.0f, 0, 0, G, 0.02f);  // exactly the single-step limit: not a stall
  EXPECT_EQ(ekf.getDiagnostics().long_dt_predicts, 0u);
  ekf.predict(0, 0, 10.0f, 0, 0, G, 0.0201f);
  EXPECT_EQ(ekf.getDiagnostics().long_dt_predicts, 1u);

  // dt == 0: nothing has happened, and it is not an error
  FilterImage before = imageOf(ekf);
  ekf.predict(0, 0, 10.0f, 0, 0, G, 0.0f);
  expectSameImage(before, imageOf(ekf), "dt == 0");
  EXPECT_EQ(ekf.getDiagnostics().rejected_inputs, 0u);

  // dt < 0 / non-finite: refused
  for (float dt : {-0.001f, NaN, Inf, -Inf}) {
    ekf.predict(0, 0, 10.0f, 0, 0, G, dt);
    expectSameImage(before, imageOf(ekf), "bad dt");
  }
  EXPECT_EQ(ekf.getDiagnostics().rejected_inputs, 4u);
  EXPECT_EQ(ekf.getDiagnostics().long_dt_predicts, 1u);
}

// --- Item 2, layer 1: input validation ----------------------------------------

// For EVERY public mutator and EVERY argument: NaN, +Inf, -Inf and an absurd
// finite value must leave the state, the covariance and every auxiliary filter
// bit-identical, and count exactly one rejected input
TEST(EKFInputValidationTests, EveryMutatorRefusesEveryBadArgument)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(40.0f * DEG, 5.0f * DEG, -12.0f * DEG));
  rig.run(ekf, BOOT_S);
  ASSERT_TRUE(ekf.updateGPSPosition(1.0f, -2.0f, 1.0f));
  ASSERT_TRUE(ekf.updateGPSVelocity(0.1f, 0.2f, 0.3f));
  ASSERT_TRUE(ekf.isYawAligned());

  const float ax = rig.accelBody(0, 0), ay = rig.accelBody(1, 0), az = rig.accelBody(2, 0);
  const float mx = rig.magBody(0, 0), my = rig.magBody(1, 0), mz = rig.magBody(2, 0);

  struct Slot
  {
    const char *name;
    float absurd;  // finite but outside the accepted range
    std::function<bool(float)> call;  // returns the mutator's own result (false where it has none)
  };
  // clang-format off
  std::vector<Slot> slots = {
      {"predict gyro x", 2e4f, [&](float v) { ekf.predict(v, 1, 2, ax, ay, az, IMU_DT); return false; }},
      {"predict gyro y", -2e4f, [&](float v) { ekf.predict(1, v, 2, ax, ay, az, IMU_DT); return false; }},
      {"predict gyro z", 2e4f, [&](float v) { ekf.predict(1, 2, v, ax, ay, az, IMU_DT); return false; }},
      {"predict accel x", 2e3f, [&](float v) { ekf.predict(1, 2, 3, v, ay, az, IMU_DT); return false; }},
      {"predict accel y", -2e3f, [&](float v) { ekf.predict(1, 2, 3, ax, v, az, IMU_DT); return false; }},
      {"predict accel z", 2e3f, [&](float v) { ekf.predict(1, 2, 3, ax, ay, v, IMU_DT); return false; }},
      {"predict dt", -0.001f, [&](float v) { ekf.predict(1, 2, 3, ax, ay, az, v); return false; }},
      {"accel x", 2e3f, [&](float v) { return ekf.updateAccelerometer(v, ay, az); }},
      {"accel y", -2e3f, [&](float v) { return ekf.updateAccelerometer(ax, v, az); }},
      {"accel z", 2e3f, [&](float v) { return ekf.updateAccelerometer(ax, ay, v); }},
      {"mag x", 2e6f, [&](float v) { ekf.updateMagnetometer(v, my, mz); return false; }},
      {"mag y", -2e6f, [&](float v) { ekf.updateMagnetometer(mx, v, mz); return false; }},
      {"mag z", 2e6f, [&](float v) { ekf.updateMagnetometer(mx, my, v); return false; }},
      {"mag x (motors running)", 2e6f, [&](float v) { ekf.updateMagnetometer(v, my, mz, false); return false; }},
      {"baro", 2e5f, [&](float v) { return ekf.updateBarometer(v); }},
      {"range", 2e3f, [&](float v) { return ekf.updateRangefinder(v); }},
      {"gps pos x", 2e6f, [&](float v) { return ekf.updateGPSPosition(v, -2.0f, 1.0f); }},
      {"gps pos y", -2e6f, [&](float v) { return ekf.updateGPSPosition(1.0f, v, 1.0f); }},
      {"gps hdop", 2e4f, [&](float v) { return ekf.updateGPSPosition(1.0f, -2.0f, v); }},
      {"gps vel x", 2e4f, [&](float v) { return ekf.updateGPSVelocity(v, 0.2f, 0.3f); }},
      {"gps vel y", -2e4f, [&](float v) { return ekf.updateGPSVelocity(0.1f, v, 0.3f); }},
      {"gps vel sigma", 2e4f, [&](float v) { return ekf.updateGPSVelocity(0.1f, 0.2f, v); }},
  };
  // clang-format on

  uint32_t expected = ekf.getDiagnostics().rejected_inputs;
  ASSERT_EQ(expected, 0u);
  for (const Slot &slot : slots) {
    for (float bad : {NaN, Inf, -Inf, slot.absurd}) {
      const FilterImage before = imageOf(ekf);
      const FilterNotes notesBefore = notesOf(ekf);
      const ExtendedKalmanFilter::Diagnostics dBefore = ekf.getDiagnostics();
      const bool result = slot.call(bad);
      const std::string what = std::string(slot.name) + " = " + std::to_string(bad);
      EXPECT_FALSE(result) << what;
      expectSameImage(before, imageOf(ekf), what);
      // (a sample that is refused is not a valid sample: it does not count for the gates, nor does time pass)
      expectSameNotes(notesBefore, notesOf(ekf), what);
      expected++;
      const ExtendedKalmanFilter::Diagnostics &d = ekf.getDiagnostics();
      EXPECT_EQ(d.rejected_inputs, expected) << what;
      // no other counter may move
      EXPECT_EQ(d.state_resets, dBefore.state_resets) << what;
      EXPECT_EQ(d.long_dt_predicts, dBefore.long_dt_predicts) << what;
      EXPECT_EQ(d.accel_vibration_skips + d.accel_norm_skips, dBefore.accel_vibration_skips + dBefore.accel_norm_skips) << what;
      EXPECT_EQ(d.mag_strength_rejects + d.mag_innovation_rejects, dBefore.mag_strength_rejects + dBefore.mag_innovation_rejects) << what;
      EXPECT_EQ(d.baro_rejects + d.range_rejects + d.range_reanchors, dBefore.baro_rejects + dBefore.range_rejects + dBefore.range_reanchors) << what;
      EXPECT_EQ(d.baro_reanchors, dBefore.baro_reanchors) << what;
      EXPECT_EQ(d.mag_reject_streak + d.baro_reject_streak + d.range_reject_streak, dBefore.mag_reject_streak + dBefore.baro_reject_streak + dBefore.range_reject_streak) << what;
    }
  }

  // Other invalid arguments: a non-positive velocity sigma and an all-zero field
  {
    const FilterImage before = imageOf(ekf);
    const FilterNotes notesBefore = notesOf(ekf);
    EXPECT_FALSE(ekf.updateGPSVelocity(0.1f, 0.2f, 0.0f));
    EXPECT_FALSE(ekf.updateGPSVelocity(0.1f, 0.2f, -0.3f));
    ekf.updateMagnetometer(0.0f, 0.0f, 0.0f);
    expectSameImage(before, imageOf(ekf), "sigma <= 0 / zero field");
    expectSameNotes(notesBefore, notesOf(ekf), "sigma <= 0 / zero field");
    EXPECT_EQ(ekf.getDiagnostics().rejected_inputs, expected + 3);
  }
  EXPECT_EQ(ekf.getDiagnostics().state_resets, 0u);

  // The filter is still alive: valid calls are accepted and keep converging
  EXPECT_TRUE(ekf.updateAccelerometer(ax, ay, az));
  EXPECT_TRUE(ekf.updateBarometer(rig.alt));
  EXPECT_TRUE(ekf.updateRangefinder(rig.alt));
  EXPECT_TRUE(ekf.updateGPSPosition(1.0f, -2.0f, 1.0f));
  rig.run(ekf, 1.0f);
  auto ypr = ekf.getYawPitchRollDegrees();
  EXPECT_NEAR(ypr(0, 0), 40.0f, 1.0f);
  EXPECT_NEAR(ypr(1, 0), 5.0f, 0.5f);
  EXPECT_NEAR(ypr(2, 0), -12.0f, 0.5f);
}

// The IMU bounds sit just above the chip's largest ranges (2000 deg/s; 16 g =
// 157 m/s^2): whatever the sensor can report is accepted in any range setting,
// anything beyond is a corrupted sample and is refused untouched. (With the
// former gyro bound of 1e4 deg/s one sample at 9000 deg/s turned the attitude
// by 9 deg.)
TEST(EKFInputValidationTests, ImuBoundsAreJustAboveTheSensorRanges)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(40.0f * DEG, 5.0f * DEG, -12.0f * DEG));
  rig.run(ekf, BOOT_S);
  const float ax = rig.accelBody(0, 0), ay = rig.accelBody(1, 0), az = rig.accelBody(2, 0);
  const auto &d = ekf.getDiagnostics();
  uint32_t refused = 0;
  for (int axis = 0; axis < 3; axis++) {
    for (const float sign : {1.0f, -1.0f}) {
      SCOPED_TRACE("axis " + std::to_string(axis) + (sign > 0.0f ? " +" : " -"));
      float gyro[3] = {0.0f, 0.0f, 0.0f}, accel[3] = {ax, ay, az};

      gyro[axis] = sign * 2200.5f;
      FilterImage before = imageOf(ekf);
      ekf.predict(gyro[0], gyro[1], gyro[2], ax, ay, az, IMU_DT);
      expectSameImage(before, imageOf(ekf), "gyro beyond the bound");
      EXPECT_EQ(d.rejected_inputs, ++refused);

      gyro[axis] = sign * 2200.0f;  // the bound itself is accepted: 2.2 deg in this cycle
      const Matrix<float, 4, 1> qBefore = ekf.getAttitudeQuaternion();
      ekf.predict(gyro[0], gyro[1], gyro[2], ax, ay, az, IMU_DT);
      EXPECT_EQ(d.rejected_inputs, refused);
      EXPECT_NEAR(rotationBetweenDeg(qBefore, ekf.getAttitudeQuaternion()), 2.2f, 0.01f);
      ekf.predict(-gyro[0], -gyro[1], -gyro[2], ax, ay, az, IMU_DT);  // (and back)

      accel[axis] = sign * 200.1f;
      before = imageOf(ekf);
      ekf.predict(0, 0, 0, accel[0], accel[1], accel[2], IMU_DT);
      EXPECT_FALSE(ekf.updateAccelerometer(accel[0], accel[1], accel[2]));
      expectSameImage(before, imageOf(ekf), "accelerometer beyond the bound");
      refused += 2;
      EXPECT_EQ(d.rejected_inputs, refused);

      accel[axis] = sign * 200.0f;  // accepted: predict integrates it ...
      const float velBefore = ekf.getVerticalVelocity();
      ekf.predict(0, 0, 0, accel[0], accel[1], accel[2], IMU_DT);
      EXPECT_EQ(d.rejected_inputs, refused);
      EXPECT_NE(ekf.getVerticalVelocity(), velBefore);
      // ... and the accelerometer update takes it as a valid sample that is far from 1 g
      const uint32_t skips = d.accel_norm_skips + d.accel_vibration_skips;
      EXPECT_FALSE(ekf.updateAccelerometer(accel[0], accel[1], accel[2]));
      EXPECT_EQ(d.rejected_inputs, refused);
      EXPECT_EQ(d.accel_norm_skips + d.accel_vibration_skips, skips + 1u);
    }
  }
  EXPECT_EQ(d.state_resets, 0u);
  EXPECT_TRUE(gettersFinite(ekf));
}

// The same NaN that used to kill the filter for good (it then reported
// "level, yaw 0" forever) now has no effect at all on the estimate
TEST(EKFInputValidationTests, BadSamplesDuringOperationDoNotDisturbTheEstimate)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter clean(config), dirty(config);
  const auto q_true = quatFromYawPitchRoll(-110.0f * DEG, 0, 15.0f * DEG);
  Rig rigClean(q_true), rigDirty(q_true);

  for (int k = 0; k < 3000; k++) {
    rigClean.step(clean);
    rigDirty.step(dirty);
    // One bad call of every kind every 7 ms, between the good ones
    if (k % 7 == 3) {
      dirty.predict(NaN, 0, 0, 0, 0, G, IMU_DT);
      dirty.updateAccelerometer(0, Inf, G);
      dirty.updateMagnetometer(NaN, NaN, NaN, false);
      dirty.updateBarometer(-Inf);
      dirty.updateRangefinder(NaN);
      dirty.updateGPSPosition(NaN, 0, 1);
      dirty.updateGPSVelocity(0, 0, NaN);
    }
    ASSERT_TRUE(gettersFinite(dirty)) << "cycle " << k;
  }

  // Bit-identical to the filter that never saw a bad sample
  expectSameImage(imageOf(clean), imageOf(dirty), "after 3 s with bad samples");
  EXPECT_EQ(dirty.getDiagnostics().rejected_inputs, 7u * 429u);
  EXPECT_EQ(dirty.getDiagnostics().state_resets, 0u);
  auto ypr = dirty.getYawPitchRollDegrees();
  EXPECT_NEAR(ypr(0, 0), -110.0f, 1.0f);
  EXPECT_NEAR(ypr(2, 0), 15.0f, 0.5f);
}

// --- Item 2, layer 2: state health net ----------------------------------------

// A state entry that turns non-finite (or absurd) between two calls must be
// recovered by the next predict with the ATTITUDE PRESERVED - not replaced by
// identity, which is what quaternion normalisation used to do silently
TEST(EKFHealthNetTests, CorruptedStateIsRecoveredByPredictWithAttitudePreserved)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter converged(config);
  Rig rig(quatFromYawPitchRoll(40.0f * DEG, 0, 20.0f * DEG));
  rig.run(converged, 2.0f);
  const auto yprBefore = converged.getYawPitchRollDegrees();
  const float altBefore = converged.getAltitude();
  ASSERT_NEAR(yprBefore(0, 0), 40.0f, 1.0f);
  ASSERT_NEAR(yprBefore(2, 0), 20.0f, 0.5f);
  ASSERT_TRUE(converged.isYawAligned());
  const float ax = rig.accelBody(0, 0), ay = rig.accelBody(1, 0), az = rig.accelBody(2, 0);

  // Every state index x every kind of bad value, each on its own copy of the
  // same converged filter (independent experiments)
  for (int idx = 0; idx < (int)STATE_DIM; idx++) {
    for (float bad : {NaN, Inf, -Inf, 1e30f}) {
      ExtendedKalmanFilter ekf = converged;
      const Matrix<float, STATE_DIM, STATE_DIM> goodP = Access::PGood(ekf);

      Access::x(ekf)(idx, 0) = bad;
      ekf.predict(0, 0, 0, ax, ay, az, IMU_DT);

      const std::string what = "state index " + std::to_string(idx) + " = " + std::to_string(bad);
      EXPECT_EQ(ekf.getDiagnostics().state_resets, 1u) << what;
      ASSERT_TRUE(gettersFinite(ekf)) << what;
      const auto ypr = ekf.getYawPitchRollDegrees();
      EXPECT_NEAR(wrapDeg(ypr(0, 0) - yprBefore(0, 0)), 0.0f, 0.01f) << what;
      EXPECT_NEAR(ypr(1, 0), yprBefore(1, 0), 0.01f) << what;
      EXPECT_NEAR(ypr(2, 0), yprBefore(2, 0), 0.01f) << what;
      EXPECT_NEAR(ekf.getAltitude(), altBefore, 0.01f) << what;
      EXPECT_TRUE(ekf.isYawAligned()) << what;
      EXPECT_EQ(Access::hardReinits(ekf), 0u) << what;
      // The covariance is the last one that passed the full check, not the boot one
      EXPECT_EQ(0, std::memcmp(&ekf.getCovariance()[0], &goodP[0], sizeof(float) * STATE_DIM * STATE_DIM)) << what;
    }
  }

  // ... and the filter keeps converging after a recovery
  ExtendedKalmanFilter ekf = converged;
  Access::x(ekf)(Q2_IDX, 0) = NaN;
  Access::x(ekf)(BGY_IDX, 0) = Inf;
  rig.run(ekf, 2.0f);
  EXPECT_EQ(ekf.getDiagnostics().state_resets, 1u);
  auto ypr = ekf.getYawPitchRollDegrees();
  EXPECT_NEAR(ypr(0, 0), 40.0f, 1.0f);
  EXPECT_NEAR(ypr(1, 0), 0.0f, 0.5f);
  EXPECT_NEAR(ypr(2, 0), 20.0f, 0.5f);
  EXPECT_NEAR(ekf.getAltitude(), 1.0f, 0.05f);
  expectCovarianceSane(ekf, "after state corruption");
}

TEST(EKFHealthNetTests, CorruptedCovarianceIsRecoveredByPredict)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter converged(config);
  Rig rig(quatFromYawPitchRoll(-75.0f * DEG, 10.0f * DEG, 0));
  rig.run(converged, 2.0f);
  const auto yprBefore = converged.getYawPitchRollDegrees();
  ASSERT_NEAR(yprBefore(0, 0), -75.0f, 1.0f);
  const float ax = rig.accelBody(0, 0), ay = rig.accelBody(1, 0), az = rig.accelBody(2, 0);

  struct Corruption
  {
    int i, j;
    float value;
    const char *what;
  };
  const std::vector<Corruption> corruptions = {
      {Q0_IDX, Q0_IDX, NaN, "NaN variance"},
      {VELZ_IDX, VELZ_IDX, Inf, "Inf variance"},
      {ALT_IDX, ALT_IDX, -1.0f, "negative variance"},
      {BGZ_IDX, BGZ_IDX, -1e-3f, "negative variance (gyro bias)"},
      {Q1_IDX, BGY_IDX, NaN, "NaN covariance, upper triangle"},
      {PN_IDX, Q2_IDX, -Inf, "-Inf covariance, lower triangle"},
      {VE_IDX, VN_IDX, NaN, "NaN covariance, horizontal block"},
  };
  // Each on its own copy of the same converged filter
  for (const Corruption &c : corruptions) {
    ExtendedKalmanFilter ekf = converged;
    const Matrix<float, STATE_DIM, STATE_DIM> goodP = Access::PGood(ekf);

    Access::P(ekf)(c.i, c.j) = c.value;
    ekf.predict(0, 0, 0, ax, ay, az, IMU_DT);

    EXPECT_EQ(ekf.getDiagnostics().state_resets, 1u) << c.what;
    ASSERT_TRUE(gettersFinite(ekf)) << c.what;
    // The covariance is the last one that passed the full check, not the boot one
    EXPECT_EQ(0, std::memcmp(&ekf.getCovariance()[0], &goodP[0], sizeof(float) * STATE_DIM * STATE_DIM)) << c.what;
    const auto ypr = ekf.getYawPitchRollDegrees();
    EXPECT_NEAR(wrapDeg(ypr(0, 0) - yprBefore(0, 0)), 0.0f, 0.01f) << c.what;
    EXPECT_NEAR(ypr(1, 0), yprBefore(1, 0), 0.01f) << c.what;
    EXPECT_NEAR(ypr(2, 0), yprBefore(2, 0), 0.01f) << c.what;
    EXPECT_EQ(Access::hardReinits(ekf), 0u) << c.what;
    EXPECT_TRUE(ekf.isYawAligned()) << c.what;
  }

  // ... and the filter keeps converging after a recovery
  ExtendedKalmanFilter ekf = converged;
  Access::P(ekf)(Q3_IDX, BGZ_IDX) = NaN;
  rig.run(ekf, 1.5f);
  EXPECT_EQ(ekf.getDiagnostics().state_resets, 1u);
  auto ypr = ekf.getYawPitchRollDegrees();
  EXPECT_NEAR(ypr(0, 0), -75.0f, 1.0f);
  EXPECT_NEAR(ypr(1, 0), 10.0f, 0.5f);
  expectCovarianceSane(ekf, "after covariance corruption");
}

// A variance that is negative only by rounding noise is not a fault: it is
// floored to zero and no recovery is counted
TEST(EKFHealthNetTests, RoundingLevelNegativeVarianceIsFlooredNotTreatedAsFault)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(0, 0, 0));
  rig.run(ekf, BOOT_S);

  // An exactly known state (zero row/column) whose variance came out at -1e-12
  for (size_t j = 0; j < STATE_DIM; j++) {
    Access::P(ekf)(PE_IDX, j) = 0.0f;
    Access::P(ekf)(j, PE_IDX) = 0.0f;
  }
  Access::P(ekf)(PE_IDX, PE_IDX) = -1e-12f;
  ASSERT_TRUE(ekf.updateBarometer(rig.alt));
  EXPECT_EQ(ekf.getCovariance()(PE_IDX, PE_IDX), 0.0f);
  EXPECT_EQ(ekf.getDiagnostics().state_resets, 0u);
}

// The four quaternion variances are mixed by every rotation, so the rounding
// noise of each scales with the LARGEST of them, not with its own size: with
// yaw unobserved (largest variance 0.1-0.3) a component that should be zero
// comes out a few 1e-7 negative (measured: up to 3e-6 of the largest). That
// is floored like any other rounding noise and must not be answered with a
// recovery - three in a row would rebuild the covariance in flight. Anything
// clearly beyond it is still a failure, and no other state has the allowance.
TEST(EKFHealthNetTests, QuaternionVarianceRoundingIsJudgedRelativeToItsBlock)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(20.0f * DEG, 0, 0));
  rig.run(ekf, BOOT_S);

  auto isolate = [&](size_t i, float variance) {
    for (size_t j = 0; j < STATE_DIM; j++) {
      Access::P(ekf)(i, j) = 0.0f;
      Access::P(ekf)(j, i) = 0.0f;
    }
    Access::P(ekf)(i, i) = variance;
  };

  // A block of small variances: the absolute tolerance (1e-7) still applies
  isolate(Q1_IDX, 1e-6f);
  isolate(Q2_IDX, 1e-6f);
  isolate(Q3_IDX, 1e-6f);
  isolate(Q0_IDX, -5e-8f);
  ASSERT_TRUE(ekf.updateBarometer(rig.alt));
  EXPECT_EQ(ekf.getDiagnostics().state_resets, 0u);
  {
    // Floored to exactly zero BEFORE the covariance projection that follows
    // every accepted update: J diag(0, 1e-6, 1e-6, 1e-6) J^T has
    // q0^2 (1 - q0^2) 1e-6 in its first entry (2.9e-8 here). Had the -5e-8 been
    // kept, the entry would be 4.6e-11 smaller.
    const auto &x = ekf.getState();
    const float q0sq = x(Q0_IDX, 0) * x(Q0_IDX, 0);
    EXPECT_NEAR(ekf.getCovariance()(Q0_IDX, Q0_IDX), q0sq * (1.0f - q0sq) * 1e-6f, 2e-12f);
  }

  // 1e-5 of the largest quaternion variance (whichever component holds it):
  // noise
  isolate(Q1_IDX, 0.2f);
  isolate(Q0_IDX, -2e-6f);
  ASSERT_TRUE(ekf.updateBarometer(rig.alt));
  EXPECT_GE(ekf.getCovariance()(Q0_IDX, Q0_IDX), 0.0f);
  EXPECT_EQ(ekf.getDiagnostics().state_resets, 0u);
  ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);
  EXPECT_EQ(ekf.getDiagnostics().state_resets, 0u);

  // 1e-3 of it: the covariance is turning indefinite - whatever the size of
  // the variances outside the quaternion block
  isolate(PN_IDX, 100.0f);
  isolate(Q0_IDX, -2e-4f);
  EXPECT_FALSE(ekf.updateBarometer(rig.alt));
  EXPECT_EQ(ekf.getDiagnostics().state_resets, 1u);
  ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);

  // The allowance is the quaternion block's alone: a gyro-bias variance of
  // -1e-6 is 100 times its tolerance, however large its neighbour is
  isolate(BGY_IDX, 1.0f);
  isolate(BG_XIDX, -1e-6f);
  EXPECT_FALSE(ekf.updateBarometer(rig.alt));
  EXPECT_EQ(ekf.getDiagnostics().state_resets, 2u);
  EXPECT_EQ(Access::hardReinits(ekf), 0u);
  EXPECT_TRUE(gettersFinite(ekf));
}

// The absolute allowance of the quaternion block is 1e-7, (0.04 deg)^2, and
// no more: with four small variances (so that the relative allowance is far
// below it) a component at -5e-8 is rounding noise and one at -5e-6 is not -
// that is already a quarter of the tilt variance of a settled filter.
TEST(EKFHealthNetTests, SmallQuaternionBlockKeepsItsTightAbsoluteTolerance)
{
  for (const float variance : {-5e-8f, -5e-6f}) {
    ExtendedKalmanFilter::Config config;
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(20.0f * DEG, 0, 0));
    rig.run(ekf, BOOT_S);
    for (int i : {Q0_IDX, Q1_IDX, Q2_IDX, Q3_IDX}) {
      for (size_t j = 0; j < STATE_DIM; j++) {
        Access::P(ekf)(i, j) = 0.0f;
        Access::P(ekf)(j, i) = 0.0f;
      }
      Access::P(ekf)(i, i) = i == Q0_IDX ? variance : 1e-6f;
    }
    const bool noise = variance > -1e-7f;
    EXPECT_EQ(ekf.updateBarometer(rig.alt), noise) << "variance " << variance;
    EXPECT_EQ(ekf.getDiagnostics().state_resets, noise ? 0u : 1u) << "variance " << variance;
    EXPECT_GE(ekf.getCovariance()(Q0_IDX, Q0_IDX), 0.0f);
    EXPECT_TRUE(gettersFinite(ekf));
  }
}

// Every mutator must notice a corrupted attitude BEFORE its own quaternion
// normalisation can launder it (NaN or zero -> identity; a zeroed quaternion
// plus a Kalman correction -> an arbitrary but "valid" attitude; a scaled one
// -> silently renormalised)
TEST(EKFHealthNetTests, EveryMutatorDetectsCorruptedAttitudeBeforeNormalising)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter converged(config);
  Rig rig(quatFromYawPitchRoll(130.0f * DEG, 0, -25.0f * DEG));
  rig.run(converged, BOOT_S);
  const auto yprBefore = converged.getYawPitchRollDegrees();
  ASSERT_NEAR(yprBefore(0, 0), 130.0f, 1.0f);
  ASSERT_NEAR(yprBefore(2, 0), -25.0f, 1.0f);

  struct Update
  {
    const char *name;
    std::function<void(ExtendedKalmanFilter &, Rig &)> call;
  };
  const std::vector<Update> updates = {
      {"predict", [](ExtendedKalmanFilter &f, Rig &r) { f.predict(0, 0, 0, r.accelBody(0, 0), r.accelBody(1, 0), r.accelBody(2, 0), IMU_DT); }},
      {"accel", [](ExtendedKalmanFilter &f, Rig &r) { f.updateAccelerometer(r.accelBody(0, 0), r.accelBody(1, 0), r.accelBody(2, 0)); }},
      {"mag", [](ExtendedKalmanFilter &f, Rig &r) { f.updateMagnetometer(r.magBody(0, 0), r.magBody(1, 0), r.magBody(2, 0)); }},
      {"baro", [](ExtendedKalmanFilter &f, Rig &r) { f.updateBarometer(r.alt + 0.3f); }},
      {"range", [](ExtendedKalmanFilter &f, Rig &r) { f.updateRangefinder(r.alt + 0.1f); }},
      {"gps position", [](ExtendedKalmanFilter &f, Rig &) { f.updateGPSPosition(0.5f, 0.5f, 1.0f); }},
      {"gps velocity", [](ExtendedKalmanFilter &f, Rig &) { f.updateGPSVelocity(0.2f, -0.1f, 0.3f); }},
      {"zupt", [](ExtendedKalmanFilter &f, Rig &) { f.updateZeroHorizontalVelocity(); }},
  };
  const char *kinds[] = {"NaN quaternion", "zero quaternion", "Inf component", "quaternion scaled by 2"};
  for (const Update &u : updates) {
    for (int kind = 0; kind < 4; kind++) {
      ExtendedKalmanFilter ekf = converged;
      const std::string what = std::string(u.name) + " / " + kinds[kind];
      for (int i = 0; i < 4; i++) {
        if (kind == 0) Access::x(ekf)(i, 0) = NaN;
        if (kind == 1) Access::x(ekf)(i, 0) = 0.0f;
        if (kind == 3) Access::x(ekf)(i, 0) *= 2.0f;
      }
      if (kind == 2) Access::x(ekf)(Q2_IDX, 0) = Inf;

      u.call(ekf, rig);

      EXPECT_EQ(ekf.getDiagnostics().state_resets, 1u) << what;
      ASSERT_TRUE(gettersFinite(ekf)) << what;
      const auto ypr = ekf.getYawPitchRollDegrees();
      EXPECT_NEAR(wrapDeg(ypr(0, 0) - yprBefore(0, 0)), 0.0f, 0.01f) << what;  // NOT yaw 0
      EXPECT_NEAR(ypr(1, 0), yprBefore(1, 0), 0.01f) << what;
      EXPECT_NEAR(ypr(2, 0), yprBefore(2, 0), 0.01f) << what;                  // NOT level
      EXPECT_EQ(Access::hardReinits(ekf), 0u) << what;
    }
  }
}

// A covariance that has stopped being positive semi-definite can make the
// accelerometer innovation covariance singular; Matrix::invert() throws on
// that. It must end in a recovery, never in an escaping exception.
TEST(EKFHealthNetTests, SingularInnovationCovarianceRecoversInsteadOfThrowing)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(0, 0, 0));
  rig.run(ekf, BOOT_S);

  // At the identity attitude H P H^T = (2g)^2 * diag(P22, P11, P00), so these
  // (invalid) variances make S = H P H^T + R exactly zero
  Access::P(ekf).zeros();
  const float v = -config.accel_noise_variance / (4.0f * G * G);
  Access::P(ekf)(Q0_IDX, Q0_IDX) = v;
  Access::P(ekf)(Q1_IDX, Q1_IDX) = v;
  Access::P(ekf)(Q2_IDX, Q2_IDX) = v;
  Access::x(ekf)(Q0_IDX, 0) = 1.0f;
  Access::x(ekf)(Q1_IDX, 0) = 0.0f;
  Access::x(ekf)(Q2_IDX, 0) = 0.0f;
  Access::x(ekf)(Q3_IDX, 0) = 0.0f;

  bool fused = true;
  EXPECT_NO_THROW(fused = ekf.updateAccelerometer(0.0f, 0.0f, G));
  EXPECT_FALSE(fused);
  EXPECT_EQ(ekf.getDiagnostics().state_resets, 1u);
  EXPECT_TRUE(gettersFinite(ekf));
  expectCovarianceSane(ekf, "after singular S");
}

// Escalation: a fault that comes back in three consecutive predict cycles
// cannot be cured by restoring the last good state; only then is the
// covariance rebuilt, and even then the attitude is kept
TEST(EKFHealthNetTests, PersistentFaultEscalatesToHardReinitKeepingAttitude)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(-150.0f * DEG, 0, 30.0f * DEG));
  rig.run(ekf, 2.0f);
  const auto yprBefore = ekf.getYawPitchRollDegrees();
  ASSERT_NEAR(yprBefore(0, 0), -150.0f, 1.0f);
  ASSERT_TRUE(ekf.isYawAligned());
  ASSERT_EQ(ekf.getDiagnostics().mag_realigns, 1u);

  for (int cycle = 1; cycle <= 3; cycle++) {
    Access::P(ekf)(Q3_IDX, Q3_IDX) = NaN;
    ekf.predict(0, 0, 0, rig.accelBody(0, 0), rig.accelBody(1, 0), rig.accelBody(2, 0), IMU_DT);
    EXPECT_EQ(ekf.getDiagnostics().state_resets, (uint32_t)cycle);
    EXPECT_EQ(Access::hardReinits(ekf), cycle == 3 ? 1u : 0u) << "cycle " << cycle;
    ASSERT_TRUE(gettersFinite(ekf));
  }

  // Hard re-initialisation with the attitude kept: the covariance is rebuilt,
  // but not with the boot values for what was kept - the attitude gets
  // (6 deg)^2 per axis, i.e. (3 deg)^2 per quaternion component (with the norm
  // direction projected out), each kept gyro bias (0.6 deg/s)^2 ...
  const auto &P = ekf.getCovariance();
  expectProjectedBootQuaternionBlock(ekf, KEPT_QUAT_VARIANCE);
  for (int i : {BG_XIDX, BGY_IDX, BGZ_IDX}) EXPECT_NEAR(P(i, i), KEPT_GYRO_BIAS_VARIANCE, 1e-9f) << "gyro bias " << i;
  EXPECT_EQ(P(ALT_IDX, ALT_IDX), config.initial_alt_uncertainty);
  EXPECT_EQ(P(VELZ_IDX, VELZ_IDX), config.initial_velz_uncertainty);
  EXPECT_EQ(P(BBARO_IDX, BBARO_IDX), config.initial_baro_bias_uncertainty);
  EXPECT_EQ(P(ALT_IDX, VELZ_IDX), 0.0f);
  // ... the heading that belongs to the kept attitude stays valid ...
  EXPECT_TRUE(ekf.isYawAligned());
  // ... and the attitude and the other states are the ones the filter had
  auto ypr = ekf.getYawPitchRollDegrees();
  EXPECT_NEAR(wrapDeg(ypr(0, 0) - yprBefore(0, 0)), 0.0f, 0.01f);
  EXPECT_NEAR(ypr(1, 0), yprBefore(1, 0), 0.01f);
  EXPECT_NEAR(ypr(2, 0), yprBefore(2, 0), 0.01f);
  EXPECT_NEAR(ekf.getAltitude(), 1.0f, 0.05f);

  // It goes on from there: yaw is not set from the compass a second time
  float worstYawStep = 0.0f, lastYaw = ypr(0, 0);
  rig.run(ekf, 2.0f, [&]() {
    const float yaw = ekf.getYawPitchRollDegrees()(0, 0);
    worstYawStep = std::max(worstYawStep, std::fabs(wrapDeg(yaw - lastYaw)));
    lastYaw = yaw;
  });
  ypr = ekf.getYawPitchRollDegrees();
  EXPECT_TRUE(ekf.isYawAligned());
  EXPECT_EQ(ekf.getDiagnostics().mag_realigns, 1u);
  EXPECT_LT(worstYawStep, 0.5f);
  EXPECT_NEAR(ypr(0, 0), -150.0f, 1.0f);
  EXPECT_NEAR(ypr(2, 0), 30.0f, 0.5f);
  EXPECT_EQ(Access::hardReinits(ekf), 1u);
  expectCovarianceSane(ekf, "after hard re-init");
}

// What the kept-attitude variance is for: the first accelerometer sample after
// a hard re-initialisation must not wrench the attitude the filter has just
// decided to keep. With the boot variance its gain is near 1 (a sample that is
// 10 deg off moved the attitude by almost 10 deg); with (6 deg)^2 against the
// accelerometer noise of 0.7 (m/s^2)^2 the gain is 0.6.
TEST(EKFHealthNetTests, AccelerometerDoesNotWrenchAKeptAttitudeAfterAHardReinit)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(40.0f * DEG, 0, 0));
  rig.run(ekf, 2.0f);
  for (int cycle = 1; cycle <= 3; cycle++) {
    Access::P(ekf)(Q3_IDX, Q3_IDX) = NaN;
    ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);
  }
  ASSERT_EQ(Access::hardReinits(ekf), 1u);
  const Matrix<float, 4, 1> kept = ekf.getAttitudeQuaternion();

  // Gravity as a vehicle rolled by 10 deg would measure it
  ASSERT_TRUE(ekf.updateAccelerometer(0.0f, G * std::sin(10.0f * DEG), G * std::cos(10.0f * DEG)));
  const float moved = rotationBetweenDeg(kept, ekf.getAttitudeQuaternion());
  // gain = g^2 P / (g^2 P + R), P = (6 deg in rad)^2 = 0.010966: 1.0553 / 1.7553 = 0.60
  EXPECT_NEAR(moved, 6.0f, 0.4f);
  EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), 40.0f, 0.5f);  // (tilt only)
}

// The yaw-aligned flag after a hard re-initialisation is the one that belongs
// to the quaternion that was kept - the snapshot's or the current one - and
// each gyro bias gets the kept-value variance only if its value was kept
TEST(EKFHealthNetTests, HardReinitKeepsTheHeadingFlagOfTheAttitudeItKeeps)
{
  ExtendedKalmanFilter::Config config;
  Rig rig(quatFromYawPitchRoll(60.0f * DEG, 0, 0));
  // Up to the point where the snapshot (taken by predict) is still unaligned
  // at yaw 0 and the compass update of the same cycle has just aligned the
  // current state to 60 deg
  auto runUntilJustAligned = [&](ExtendedKalmanFilter &ekf) {
    for (int k = 0; k < 400 && !ekf.isYawAligned(); k++) {
      ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);
      ekf.updateMagnetometer(rig.magBody(0, 0), rig.magBody(1, 0), rig.magBody(2, 0));
    }
    ASSERT_TRUE(ekf.isYawAligned());
    ASSERT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), 60.0f, 0.5f);
    ASSERT_NEAR(getYawPitchRollDegreesFromQuaternion(Access::xGood(ekf).slice<4, 1>(Q0_IDX, 0))(0, 0), 0.0f, 0.5f);
  };
  {
    // The snapshot's attitude is kept (its quaternion is intact, another entry
    // of it is not): yaw 0, NOT aligned - the next compass sample sets it
    ExtendedKalmanFilter ekf(config);
    runUntilJustAligned(ekf);
    Access::xGood(ekf)(ALT_IDX, 0) = NaN;
    Access::P(ekf)(ALT_IDX, ALT_IDX) = NaN;
    EXPECT_FALSE(ekf.updateBarometer(0.0f));
    ASSERT_EQ(Access::hardReinits(ekf), 1u);
    EXPECT_FALSE(ekf.isYawAligned());
    EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), 0.0f, 0.5f);
    expectProjectedBootQuaternionBlock(ekf, KEPT_QUAT_VARIANCE);
    ekf.updateMagnetometer(rig.magBody(0, 0), rig.magBody(1, 0), rig.magBody(2, 0));
    EXPECT_TRUE(ekf.isYawAligned());
    EXPECT_EQ(ekf.getDiagnostics().mag_realigns, 2u);
    EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), 60.0f, 0.5f);
  }
  {
    // The snapshot's quaternion is damaged, so the current attitude is kept:
    // yaw 60 deg, aligned - and no second alignment follows
    ExtendedKalmanFilter ekf(config);
    runUntilJustAligned(ekf);
    for (int i = 0; i < 4; i++) Access::xGood(ekf)(i, 0) *= 3.0f;
    Access::P(ekf)(ALT_IDX, ALT_IDX) = NaN;
    EXPECT_FALSE(ekf.updateBarometer(0.0f));
    ASSERT_EQ(Access::hardReinits(ekf), 1u);
    EXPECT_TRUE(ekf.isYawAligned());
    EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), 60.0f, 0.5f);
    ekf.updateMagnetometer(rig.magBody(0, 0), rig.magBody(1, 0), rig.magBody(2, 0));
    EXPECT_EQ(ekf.getDiagnostics().mag_realigns, 1u);
  }
  {
    // One gyro bias lost in both the snapshot and the current state: it is
    // zeroed and gets the boot variance; the two that were kept do not
    ExtendedKalmanFilter ekf(config);
    rig.run(ekf, BOOT_S);
    Access::x(ekf)(BGY_IDX, 0) = NaN;
    Access::xGood(ekf)(BGY_IDX, 0) = NaN;
    ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);
    ASSERT_EQ(Access::hardReinits(ekf), 1u);
    const auto &P = ekf.getCovariance();
    EXPECT_EQ(ekf.getGyroBias()(1, 0), 0.0f);
    EXPECT_EQ(P(BGY_IDX, BGY_IDX), config.initial_gyro_bias_uncertainty);
    EXPECT_NEAR(P(BG_XIDX, BG_XIDX), KEPT_GYRO_BIAS_VARIANCE, 1e-9f);
    EXPECT_NEAR(P(BGZ_IDX, BGZ_IDX), KEPT_GYRO_BIAS_VARIANCE, 1e-9f);
    EXPECT_TRUE(ekf.isYawAligned());
    EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), 60.0f, 1.0f);
  }
}

// The same escalation must be reached by a measurement update that fails
// every time (here a barometer update every 10 cycles), with clean predicts in
// between
TEST(EKFHealthNetTests, RepeatedlyFailingUpdateEscalatesToHardReinit)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(20.0f * DEG, 0, 0));
  rig.run(ekf, BOOT_S);
  for (int n = 1; n <= 3; n++) {
    for (int k = 0; k < 9; k++) ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);
    Access::P(ekf)(ALT_IDX, ALT_IDX) = NaN;  // makes this baro update fail
    EXPECT_FALSE(ekf.updateBarometer(rig.alt));
    EXPECT_EQ(ekf.getDiagnostics().state_resets, (uint32_t)n);
    EXPECT_EQ(Access::hardReinits(ekf), n == 3 ? 1u : 0u) << "failure " << n;
  }
  EXPECT_TRUE(gettersFinite(ekf));
  EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), 20.0f, 1.0f);  // attitude kept
}

// Recoveries that are far apart are independent events and never add up to a
// hard re-initialisation: one recovery is forgiven after 1000 clean cycles
TEST(EKFHealthNetTests, IsolatedRecoveriesNeverEscalate)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(20.0f * DEG, 0, 0));
  rig.run(ekf, BOOT_S);
  for (int n = 1; n <= 6; n++) {
    Access::P(ekf)(ALT_IDX, ALT_IDX) = NaN;
    EXPECT_FALSE(ekf.updateBarometer(rig.alt));
    for (int k = 0; k < 1100; k++) ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);
  }
  EXPECT_EQ(ekf.getDiagnostics().state_resets, 6u);
  EXPECT_EQ(Access::hardReinits(ekf), 0u);
  EXPECT_TRUE(ekf.isYawAligned());
}

// The escalation rule exactly: every cycle that needed a recovery adds 1000 to
// a score, every clean cycle takes 1 off, and a recovery that finds the score
// above 2500 is a hard re-initialisation. For a fault that repeats at a fixed
// spacing that means: up to 250 cycles apart it escalates at the third fault,
// up to 500 apart at the fourth, 501 apart at the fifth - and from 1001 apart
// never, because every fault is forgotten before the next one.
TEST(EKFHealthNetTests, EscalationDependsOnHowCloselyTheFaultsFollowEachOther)
{
  struct Spacing
  {
    int apart, escalatesAt;  // 0: not within 8 faults
  };
  for (const Spacing &c : {Spacing{1, 3}, Spacing{250, 3}, Spacing{251, 4}, Spacing{500, 4}, Spacing{501, 5}, Spacing{1001, 0}}) {
    ExtendedKalmanFilter::Config config;
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(20.0f * DEG, 0, 0));
    rig.run(ekf, BOOT_S);
    int escalatedAt = 0;
    for (int fault = 1; fault <= 8 && escalatedAt == 0; fault++) {
      ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);
      Access::P(ekf)(ALT_IDX, ALT_IDX) = NaN;  // makes this cycle's barometer update fail
      EXPECT_FALSE(ekf.updateBarometer(rig.alt));
      if (Access::hardReinits(ekf) > 0) escalatedAt = fault;
      for (int k = 1; k < c.apart; k++) ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);
    }
    EXPECT_EQ(escalatedAt, c.escalatesAt) << "faults " << c.apart << " cycles apart";
  }
}

// The same boundary for three faults at uneven spacing: they escalate if
// fewer than 500 clean cycles lie between them in total, and do not otherwise
TEST(EKFHealthNetTests, EscalationNeedsThreeRecoveriesWithinFiveHundredCleanCycles)
{
  for (int second_gap : {249, 250}) {
    ExtendedKalmanFilter::Config config;
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(20.0f * DEG, 0, 0));
    rig.run(ekf, BOOT_S);
    auto failingCycle = [&]() {
      ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);
      Access::P(ekf)(ALT_IDX, ALT_IDX) = NaN;
      EXPECT_FALSE(ekf.updateBarometer(rig.alt));
    };
    failingCycle();
    for (int k = 0; k < 250; k++) ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);
    failingCycle();
    for (int k = 0; k < second_gap; k++) ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);
    failingCycle();
    EXPECT_EQ(ekf.getDiagnostics().state_resets, 3u);
    EXPECT_EQ(Access::hardReinits(ekf), second_gap == 249 ? 1u : 0u) << "clean cycles in between: 250 + " << second_gap;
  }
}

// A hard re-initialisation is rate-limited, not forbidden. Rebuilding the
// covariance at the fault rate would hold it at its boot values (accelerometer
// gain near 1) for as long as the fault lasts, so after one rebuild every
// further recovery is a plain restore for 5000 predict cycles. But the
// hold-off runs out even if the fault never stops: every cycle answered with
// a restore loses its measurement updates, and when the covariance itself is
// what keeps failing, only another rebuild ends that.
TEST(EKFHealthNetTests, HardReinitIsRateLimitedWhileTheFaultPersists)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(20.0f * DEG, 0, 0));
  rig.run(ekf, BOOT_S);

  auto failingCycle = [&]() {
    ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);
    Access::P(ekf)(ALT_IDX, ALT_IDX) = NaN;
    EXPECT_FALSE(ekf.updateBarometer(rig.alt));
  };
  auto cleanCycles = [&](int n) {
    for (int k = 0; k < n; k++) ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);
  };

  // A barometer update that fails in every single cycle: rebuilt on the third
  // failure, and for the next 4999 cycles restored only
  for (int k = 0; k < 5002; k++) failingCycle();
  EXPECT_EQ(ekf.getDiagnostics().state_resets, 5002u);
  EXPECT_EQ(Access::hardReinits(ekf), 1u);
  // The covariance has been propagating since that one rebuild (velocity
  // variance grows by 0.1 per second); it was not reset 1667 times
  EXPECT_GT(ekf.getCovariance()(VELZ_IDX, VELZ_IDX), config.initial_velz_uncertainty + 0.4f);
  EXPECT_TRUE(gettersFinite(ekf));

  // 5000 predict cycles after the rebuild the fault is still there: rebuilt
  // again (the restores were never going to end it)
  failingCycle();
  EXPECT_EQ(Access::hardReinits(ekf), 2u);
  EXPECT_EQ(ekf.getDiagnostics().state_resets, 5003u);
  EXPECT_FLOAT_EQ(ekf.getCovariance()(VELZ_IDX, VELZ_IDX), config.initial_velz_uncertainty);

  // Half a hold-off later a new burst: no rebuild ...
  cleanCycles(2600);
  for (int k = 0; k < 5; k++) failingCycle();
  EXPECT_EQ(Access::hardReinits(ekf), 2u);

  // ... but 5205 cycles after the last rebuild the hold-off is over, clean
  // cycles or not, and a new burst escalates on its third failure as usual
  cleanCycles(2600);
  failingCycle();
  failingCycle();
  EXPECT_EQ(Access::hardReinits(ekf), 2u);
  failingCycle();
  EXPECT_EQ(Access::hardReinits(ekf), 3u);
  EXPECT_EQ(ekf.getDiagnostics().state_resets, 5011u);
  EXPECT_TRUE(gettersFinite(ekf));
  EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), 20.0f, 1.0f);  // attitude kept throughout
}

// If neither the current state nor the last good one holds a usable
// quaternion, identity is the only thing left - and only then does the
// attitude get the boot covariance and yaw the "not aligned" flag
TEST(EKFHealthNetTests, HardReinitFallsBackToLastGoodAttitudeThenIdentity)
{
  ExtendedKalmanFilter::Config config;
  {
    // Current attitude destroyed and the last good COVARIANCE unusable too:
    // nothing to restore to, so this is a hard re-init at once - but with the
    // last good attitude, not identity
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(60.0f * DEG, 0, 10.0f * DEG));
    rig.run(ekf, BOOT_S);
    for (int i = 0; i < 4; i++) Access::x(ekf)(i, 0) = NaN;
    Access::PGood(ekf)(0, 0) = NaN;
    ekf.predict(0, 0, 0, rig.accelBody(0, 0), rig.accelBody(1, 0), rig.accelBody(2, 0), IMU_DT);
    EXPECT_EQ(Access::hardReinits(ekf), 1u);
    EXPECT_EQ(ekf.getDiagnostics().state_resets, 1u);
    EXPECT_TRUE(ekf.isYawAligned());
    expectProjectedBootQuaternionBlock(ekf, KEPT_QUAT_VARIANCE);
    auto ypr = ekf.getYawPitchRollDegrees();
    EXPECT_NEAR(ypr(0, 0), 60.0f, 1.0f);
    EXPECT_NEAR(ypr(2, 0), 10.0f, 0.5f);
    EXPECT_NEAR(ekf.getAltitude(), 1.0f, 0.05f);
    EXPECT_TRUE(gettersFinite(ekf));
  }
  {
    // Attitude destroyed in three consecutive cycles: the third recovery is the
    // escalation, entered with an unusable CURRENT quaternion - the last good
    // one is used, not identity
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(60.0f * DEG, 0, 10.0f * DEG));
    rig.run(ekf, BOOT_S);
    for (int cycle = 0; cycle < 3; cycle++) {
      for (int i = 0; i < 4; i++) Access::x(ekf)(i, 0) = NaN;
      ekf.predict(0, 0, 0, rig.accelBody(0, 0), rig.accelBody(1, 0), rig.accelBody(2, 0), IMU_DT);
      ASSERT_TRUE(gettersFinite(ekf));
    }
    EXPECT_EQ(Access::hardReinits(ekf), 1u);
    EXPECT_EQ(ekf.getDiagnostics().state_resets, 3u);
    EXPECT_TRUE(ekf.isYawAligned());
    expectProjectedBootQuaternionBlock(ekf, KEPT_QUAT_VARIANCE);
    auto ypr = ekf.getYawPitchRollDegrees();
    EXPECT_NEAR(ypr(0, 0), 60.0f, 1.0f);
    EXPECT_NEAR(ypr(2, 0), 10.0f, 0.5f);
  }
  {
    // both destroyed -> identity, every other state zeroed if unusable
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(60.0f * DEG, 0, 10.0f * DEG));
    rig.run(ekf, BOOT_S);
    for (int i = 0; i < (int)STATE_DIM; i++) {
      Access::x(ekf)(i, 0) = NaN;
      Access::xGood(ekf)(i, 0) = NaN;
    }
    ekf.predict(0, 0, 0, rig.accelBody(0, 0), rig.accelBody(1, 0), rig.accelBody(2, 0), IMU_DT);
    EXPECT_EQ(Access::hardReinits(ekf), 1u);
    EXPECT_EQ(ekf.getDiagnostics().state_resets, 1u);
    EXPECT_FALSE(ekf.isYawAligned());
    ASSERT_TRUE(gettersFinite(ekf));
    EXPECT_NEAR(ekf.getAttitudeQuaternion()(0, 0), 1.0f, 1e-6f);
    expectProjectedBootQuaternionBlock(ekf, config.initial_quat_uncertainty);
    for (int i : {BG_XIDX, BGY_IDX, BGZ_IDX}) EXPECT_EQ(ekf.getCovariance()(i, i), config.initial_gyro_bias_uncertainty);
    // (zeroed, then one predict step of this cycle: micrometres)
    EXPECT_NEAR(ekf.getAltitude(), 0.0f, 1e-5f);
    EXPECT_NEAR(ekf.getVerticalVelocity(), 0.0f, 1e-2f);
    EXPECT_EQ(ekf.getGyroBias()(2, 0), 0.0f);
    // and it recovers the real attitude from the sensors, yaw by a new direct alignment
    rig.run(ekf, 2.0f);
    auto ypr = ekf.getYawPitchRollDegrees();
    EXPECT_TRUE(ekf.isYawAligned());
    EXPECT_EQ(ekf.getDiagnostics().mag_realigns, 2u);
    EXPECT_NEAR(ypr(0, 0), 60.0f, 1.0f);
    EXPECT_NEAR(ypr(2, 0), 10.0f, 0.5f);
  }
}

// A hard re-initialisation rebuilds the covariance, but the STATE it continues
// from is the last good one - not whatever the failed operation left in the
// state vector - and a snapshot that was damaged is never restored.
TEST(EKFHealthNetTests, HardReinitContinuesFromTheLastGoodState)
{
  ExtendedKalmanFilter::Config config;
  {
    // Decided inside predict(): the state has already been propagated when the
    // covariance check fails, and the recovery re-applies the propagation. The
    // rotation of that cycle (here a 100 ms stall) must be applied exactly once.
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
    rig.run(ekf, BOOT_S);
    spin(ekf, 0, 0, 100.0f, 1000);  // a steady yaw rate before the stall, so the stall integrates it in full
    const float yawBefore = ekf.getYawPitchRollDegrees()(0, 0);
    for (int cycle = 1; cycle <= 3; cycle++) {
      Access::P(ekf)(ALT_IDX, VELZ_IDX) = NaN;
      ekf.predict(0, 0, 100.0f, 0, 0, G, cycle == 3 ? 0.1f : IMU_DT);
    }
    EXPECT_EQ(ekf.getDiagnostics().state_resets, 3u);
    EXPECT_EQ(Access::hardReinits(ekf), 1u);
    // 1 ms + 1 ms + 100 ms at 100 deg/s
    EXPECT_NEAR(wrapDeg(ekf.getYawPitchRollDegrees()(0, 0) - yawBefore), 10.2f, 0.1f);
    EXPECT_TRUE(gettersFinite(ekf));
  }
  {
    // Decided inside a measurement update: a negative altitude variance makes
    // the barometer update move the altitude (finite, but wrong) before its
    // result fails the variance check. The third such cycle escalates - and
    // must not keep the altitude the failed update wrote.
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
    rig.run(ekf, BOOT_S);
    const float altBefore = ekf.getAltitude();
    for (int cycle = 1; cycle <= 3; cycle++) {
      ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);
      // (negative, but small enough to leave the innovation variance positive,
      // at 0.1: otherwise the update is skipped before it writes anything)
      auto &P = Access::P(ekf);
      P(ALT_IDX, ALT_IDX) = 0.1f - config.baro_noise_variance - P(BBARO_IDX, BBARO_IDX) - 2.0f * P(ALT_IDX, BBARO_IDX);
      ASSERT_LT(P(ALT_IDX, ALT_IDX), -0.05f);
      EXPECT_FALSE(ekf.updateBarometer(rig.alt + 0.5f));
      EXPECT_EQ(ekf.getDiagnostics().state_resets, (uint32_t)cycle);
    }
    EXPECT_EQ(Access::hardReinits(ekf), 1u);
    EXPECT_NEAR(ekf.getAltitude(), altBefore, 1e-3f);
    EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), 30.0f, 1.0f);
  }
  {
    // Snapshot quaternion damaged (usable, but no longer of unit length: it
    // now says "level, yaw 0") while the current state is fine and only the
    // covariance is faulty. The snapshot must not be restored; the current
    // attitude is the one to keep.
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(60.0f * DEG, 0, 10.0f * DEG));
    rig.run(ekf, BOOT_S);
    Access::xGood(ekf)(Q0_IDX, 0) = 3.0f;
    Access::xGood(ekf)(Q1_IDX, 0) = 0.0f;
    Access::xGood(ekf)(Q2_IDX, 0) = 0.0f;
    Access::xGood(ekf)(Q3_IDX, 0) = 0.0f;
    Access::P(ekf)(ALT_IDX, VELZ_IDX) = NaN;
    ekf.predict(0, 0, 0, rig.accelBody(0, 0), rig.accelBody(1, 0), rig.accelBody(2, 0), IMU_DT);
    EXPECT_EQ(ekf.getDiagnostics().state_resets, 1u);
    EXPECT_EQ(Access::hardReinits(ekf), 1u);  // nothing to restore to
    EXPECT_TRUE(ekf.isYawAligned());           // (the flag of the current attitude, which is the one kept)
    auto ypr = ekf.getYawPitchRollDegrees();
    EXPECT_NEAR(ypr(0, 0), 60.0f, 1.0f);
    EXPECT_NEAR(ypr(2, 0), 10.0f, 0.5f);
    EXPECT_NEAR(ekf.getAltitude(), 1.0f, 0.05f);
    EXPECT_TRUE(gettersFinite(ekf));
  }
  {
    // Snapshot quaternion damaged the same way (three times too long, right
    // direction) and the current quaternion destroyed: a direction that can
    // still be normalised is better than identity
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(60.0f * DEG, 0, 10.0f * DEG));
    rig.run(ekf, BOOT_S);
    for (int i = 0; i < 4; i++) {
      Access::xGood(ekf)(i, 0) *= 3.0f;
      Access::x(ekf)(i, 0) = NaN;
    }
    ekf.predict(0, 0, 0, rig.accelBody(0, 0), rig.accelBody(1, 0), rig.accelBody(2, 0), IMU_DT);
    EXPECT_EQ(Access::hardReinits(ekf), 1u);
    auto ypr = ekf.getYawPitchRollDegrees();
    EXPECT_NEAR(ypr(0, 0), 60.0f, 1.0f);
    EXPECT_NEAR(ypr(2, 0), 10.0f, 0.5f);
    EXPECT_NEAR(Access::x(ekf)(Q0_IDX, 0) * Access::x(ekf)(Q0_IDX, 0) + Access::x(ekf)(Q1_IDX, 0) * Access::x(ekf)(Q1_IDX, 0) +
                    Access::x(ekf)(Q2_IDX, 0) * Access::x(ekf)(Q2_IDX, 0) + Access::x(ekf)(Q3_IDX, 0) * Access::x(ekf)(Q3_IDX, 0),
                1.0f, 1e-5f);
  }
  {
    // The hold-off after a hard re-initialisation must not keep a damaged
    // snapshot alive: restoring it would make every later predict fail on its
    // own quaternion check, freezing the attitude for as long as the hold-off
    // keeps being re-armed
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(60.0f * DEG, 0, 0));
    rig.run(ekf, BOOT_S);
    for (int cycle = 0; cycle < 3; cycle++) {
      Access::P(ekf)(ALT_IDX, VELZ_IDX) = NaN;
      ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);
    }
    ASSERT_EQ(Access::hardReinits(ekf), 1u);  // the hold-off is running now
    for (int i = 0; i < 4; i++) Access::xGood(ekf)(i, 0) *= 3.0f;
    Access::P(ekf)(ALT_IDX, VELZ_IDX) = NaN;
    ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);
    EXPECT_EQ(Access::hardReinits(ekf), 2u);
    const uint32_t resets = ekf.getDiagnostics().state_resets;
    EXPECT_EQ(resets, 4u);
    const float yaw1 = ekf.getYawPitchRollDegrees()(0, 0);
    EXPECT_NEAR(yaw1, 60.0f, 1.0f);
    for (int k = 0; k < 100; k++) ekf.predict(0, 0, 100.0f, 0, 0, G, IMU_DT);
    EXPECT_EQ(ekf.getDiagnostics().state_resets, resets);  // not stuck
    EXPECT_NEAR(wrapDeg(ekf.getYawPitchRollDegrees()(0, 0) - yaw1), 10.0f, 0.1f);
  }
  {
    // A single entry of the snapshot destroyed (altitude) while the current
    // state is fine: the snapshot cannot be restored as a whole, and for that
    // entry the current value is kept rather than zeroed
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(60.0f * DEG, 0, 10.0f * DEG));
    rig.run(ekf, BOOT_S);
    ASSERT_NEAR(ekf.getAltitude(), 1.0f, 0.05f);
    Access::xGood(ekf)(ALT_IDX, 0) = NaN;
    Access::P(ekf)(ALT_IDX, VELZ_IDX) = NaN;
    ekf.predict(0, 0, 0, rig.accelBody(0, 0), rig.accelBody(1, 0), rig.accelBody(2, 0), IMU_DT);
    EXPECT_EQ(Access::hardReinits(ekf), 1u);
    ASSERT_TRUE(gettersFinite(ekf));
    EXPECT_NEAR(ekf.getAltitude(), 1.0f, 0.05f);
    auto ypr = ekf.getYawPitchRollDegrees();
    EXPECT_NEAR(ypr(0, 0), 60.0f, 1.0f);
    EXPECT_NEAR(ypr(2, 0), 10.0f, 0.5f);
  }
  {
    // An off-diagonal entry of the snapshot COVARIANCE destroyed: restoring it
    // would hand a non-finite covariance back to the filter
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(60.0f * DEG, 0, 10.0f * DEG));
    rig.run(ekf, BOOT_S);
    Access::PGood(ekf)(ALT_IDX, VELZ_IDX) = NaN;
    Access::P(ekf)(Q0_IDX, Q0_IDX) = NaN;
    ekf.predict(0, 0, 0, rig.accelBody(0, 0), rig.accelBody(1, 0), rig.accelBody(2, 0), IMU_DT);
    EXPECT_EQ(Access::hardReinits(ekf), 1u);
    ASSERT_TRUE(gettersFinite(ekf));  // (every covariance entry included)
    expectProjectedBootQuaternionBlock(ekf, KEPT_QUAT_VARIANCE);
    auto ypr = ekf.getYawPitchRollDegrees();
    EXPECT_NEAR(ypr(0, 0), 60.0f, 1.0f);
    EXPECT_NEAR(ypr(2, 0), 10.0f, 0.5f);
  }
}

// The end-of-predict check covers EVERY covariance entry, not only the
// variances - otherwise a bad entry would be copied into the "last good"
// snapshot and every later restore would bring it back. Any non-finite entry
// present before a predict spreads to the variances in the dense F P F^T, so
// the only way to see the difference is an entry that goes non-finite during
// the predict itself: here one covariance pair overflows in the symmetrisation
// (2e38 + 2e38) while every variance stays finite.
TEST(EKFHealthNetTests, PredictChecksEveryCovarianceEntryBeforeTakingTheSnapshot)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
  rig.run(ekf, BOOT_S);
  const Matrix<float, STATE_DIM, STATE_DIM> goodP = Access::PGood(ekf);

  Access::P(ekf)(ALT_IDX, VELZ_IDX) = 2e38f;
  Access::P(ekf)(VELZ_IDX, ALT_IDX) = 2e38f;
  ekf.predict(0, 0, 0, rig.accelBody(0, 0), rig.accelBody(1, 0), rig.accelBody(2, 0), IMU_DT);

  EXPECT_EQ(ekf.getDiagnostics().state_resets, 1u);
  for (size_t k = 0; k < STATE_DIM * STATE_DIM; k++) {
    ASSERT_TRUE(std::isfinite(ekf.getCovariance()[k])) << "entry " << k;
    ASSERT_TRUE(std::isfinite(Access::PGood(ekf)[k])) << "snapshot entry " << k;
  }
  EXPECT_EQ(0, std::memcmp(&ekf.getCovariance()[0], &goodP[0], sizeof(float) * STATE_DIM * STATE_DIM));
  EXPECT_EQ(Access::hardReinits(ekf), 0u);
}

// A recovery inside predict() drops that cycle's covariance propagation, but
// the rotation the gyro measured during the cycle must still be applied -
// also when what is damaged is the gyro bias estimate, which the rule for a
// stall takes out of the rates
TEST(EKFHealthNetTests, PredictRecoveryDoesNotLoseTheRotationOfThatCycle)
{
  for (const bool biasLost : {false, true}) {
    SCOPED_TRACE(biasLost ? "gyro bias estimate not a number" : "covariance not a number");
    ExtendedKalmanFilter::Config config;
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
    rig.run(ekf, BOOT_S);
    // Yawing steadily at 100 deg/s for a second before the stall, so the
    // stall integrates the rate in full. (The compass was silent meanwhile,
    // and predict() holds the yaw variance itself then; its clock is set back
    // so that it does not do so on top of the restored covariance during the
    // 30 ms below.)
    spin(ekf, 0, 0, 100.0f, 1000);
    Access::usSinceMagSample(ekf) = 0;
    const float yawBefore = ekf.getYawPitchRollDegrees()(0, 0);
    const Matrix<float, STATE_DIM, STATE_DIM> goodP = Access::PGood(ekf);

    if (biasLost) {
      Access::x(ekf)(BGZ_IDX, 0) = NaN;
    } else {
      Access::P(ekf)(ALT_IDX, VELZ_IDX) = NaN;
    }
    ekf.predict(0, 0, 100.0f, 0, 0, G, 0.03f);  // a 30 ms stall while yawing at 100 deg/s

    EXPECT_EQ(ekf.getDiagnostics().state_resets, 1u);
    EXPECT_EQ(Access::hardReinits(ekf), 0u);
    EXPECT_EQ(ekf.getDiagnostics().long_dt_predicts, 1u);
    EXPECT_NEAR(wrapDeg(ekf.getYawPitchRollDegrees()(0, 0) - yawBefore), 3.0f, 0.1f);
    EXPECT_EQ(0, std::memcmp(&ekf.getCovariance()[0], &goodP[0], sizeof(float) * STATE_DIM * STATE_DIM));
    EXPECT_TRUE(gettersFinite(ekf));
  }
}

// An additive update can land the quaternion on (almost) zero. That is not a
// direction: it is a failed update, and must not be normalised into identity
// (or into whatever rounding noise is left)
TEST(EKFHealthNetTests, QuaternionCollapsedByAnUpdateIsAFailure)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(0, 0, 4.0f * DEG));
  rig.run(ekf, BOOT_S);
  const auto yprBefore = ekf.getYawPitchRollDegrees();
  ASSERT_NEAR(yprBefore(2, 0), 4.0f, 0.5f);

  // Exactly identity, with only q0 (absurdly) uncertain: an upside-down
  // gravity reading then has a gain that moves q0 by -1, to ~1e-8
  Access::x(ekf)(Q0_IDX, 0) = 1.0f;
  Access::x(ekf)(Q1_IDX, 0) = 0.0f;
  Access::x(ekf)(Q2_IDX, 0) = 0.0f;
  Access::x(ekf)(Q3_IDX, 0) = 0.0f;
  Access::P(ekf).zeros();
  Access::P(ekf)(Q0_IDX, Q0_IDX) = 1e6f;

  EXPECT_FALSE(ekf.updateAccelerometer(0.0f, 0.0f, -G));
  EXPECT_EQ(ekf.getDiagnostics().state_resets, 1u);
  // back on the last good state: the 4 degree roll, not identity
  const auto ypr = ekf.getYawPitchRollDegrees();
  EXPECT_NEAR(ypr(2, 0), yprBefore(2, 0), 0.05f);
  EXPECT_TRUE(gettersFinite(ekf));
}

// resetHorizontalStates() (GPS origin captured) must not be undone by a
// recovery that happens before the next predict; and it must cope with an
// invalid state itself
TEST(EKFHealthNetTests, HorizontalResetSurvivesALaterRecovery)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(0, 0, 0));
  rig.run(ekf, BOOT_S);
  ASSERT_TRUE(ekf.updateGPSPosition(5.0f, -3.0f, 1.0f));
  ASSERT_GT(ekf.getHorizontalPosition()(0, 0), 1.0f);

  ekf.resetHorizontalStates();
  EXPECT_EQ(ekf.getHorizontalPosition()(0, 0), 0.0f);

  Access::P(ekf)(ALT_IDX, ALT_IDX) = NaN;
  EXPECT_FALSE(ekf.updateBarometer(rig.alt));
  EXPECT_EQ(ekf.getDiagnostics().state_resets, 1u);
  EXPECT_EQ(ekf.getHorizontalPosition()(0, 0), 0.0f);
  EXPECT_EQ(ekf.getHorizontalPosition()(1, 0), 0.0f);
  EXPECT_EQ(ekf.getCovariance()(PN_IDX, PN_IDX), config.initial_horiz_pos_uncertainty);
  EXPECT_EQ(ekf.getCovariance()(PN_IDX, VN_IDX), 0.0f);

  // called while the state is invalid: recovers first, and still resets
  rig.run(ekf, 1.2f);
  ASSERT_TRUE(ekf.updateGPSPosition(5.0f, -3.0f, 1.0f));
  Access::x(ekf)(VELZ_IDX, 0) = NaN;
  ekf.resetHorizontalStates();
  EXPECT_EQ(ekf.getDiagnostics().state_resets, 2u);
  EXPECT_TRUE(gettersFinite(ekf));
  EXPECT_EQ(ekf.getHorizontalPosition()(0, 0), 0.0f);
  EXPECT_EQ(ekf.getCovariance()(PE_IDX, PE_IDX), config.initial_horiz_pos_uncertainty);
  EXPECT_EQ(Access::hardReinits(ekf), 0u);
}

// A non-finite auxiliary filter value must not survive a recovery (a NaN
// vibration tracker would otherwise disable the vibration gate for good)
TEST(EKFHealthNetTests, RecoveryRepairsAuxiliaryFilters)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(0, 0, 0));
  rig.run(ekf, BOOT_S);

  Access::accelVibration(ekf) = NaN;
  Access::accelLpf(ekf)[1] = Inf;
  Access::magBaseline(ekf) = NaN;
  Access::x(ekf)(VELZ_IDX, 0) = NaN;
  ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);

  EXPECT_EQ(ekf.getDiagnostics().state_resets, 1u);
  EXPECT_TRUE(std::isfinite(Access::accelVibration(ekf)));
  EXPECT_TRUE(std::isfinite(Access::accelLpf(ekf)[1]));
  EXPECT_TRUE(std::isfinite(Access::magBaseline(ekf)));
  EXPECT_EQ(Access::magSampleCount(ekf), 0);  // the compass baseline is learned again
  rig.run(ekf, 1.0f);
  EXPECT_TRUE(ekf.updateAccelerometer(0, 0, G));
  EXPECT_GT(Access::magBaseline(ekf), 0.5f);
  EXPECT_TRUE(gettersFinite(ekf));
}

// --- Item 1: direct yaw alignment ---------------------------------------------

// The filter starts at yaw 0 whichever way the vehicle faces. The first
// compass sample that would be fused must set yaw directly: within 0.5 s of it
// the error is below 2 degrees and the gyro bias estimate has not been dragged
// off (the linearised update needed up to 27 s and peaked above 100 deg/s of
// bias for a vehicle facing backwards).
TEST(EKFYawAlignmentTests, FirstCompassSampleSetsYawForEveryBootHeading)
{
  for (float headingDeg : {0.0f, 60.0f, -60.0f, 90.0f, -90.0f, 150.0f, -150.0f, 180.0f}) {
    ExtendedKalmanFilter::Config config;
    ExtendedKalmanFilter ekf(config);
    // 5.8 deg roll: the stance this vehicle rests in (battery connector)
    Rig rig(quatFromYawPitchRoll(headingDeg * DEG, 0, 5.8f * DEG), 0.0f);
    rig.accelNoise = 0.05f;
    rig.gyroNoiseDps = 0.1f;
    rig.magNoise = 0.003f;

    EXPECT_FALSE(ekf.isYawAligned());
    long alignedAt = -1;
    float peakBiasDps = 0.0f, worstAfter = 0.0f, worstTilt = 0.0f;
    rig.run(ekf, 2.0f, [&]() {
      if (alignedAt < 0 && ekf.isYawAligned()) alignedAt = rig.i;
      auto bg = ekf.getGyroBias();
      for (int a = 0; a < 3; a++) peakBiasDps = std::max(peakBiasDps, std::fabs(bg(a, 0)) / DEG);
      if (alignedAt >= 0) {
        auto ypr = ekf.getYawPitchRollDegrees();
        worstAfter = std::max(worstAfter, std::fabs(wrapDeg(ypr(0, 0) - headingDeg)));
        if (rig.i - alignedAt > 100) worstTilt = std::max(worstTilt, std::max(std::fabs(ypr(1, 0)), std::fabs(ypr(2, 0) - 5.8f)));
      }
    });

    // 50 samples to learn the field strength, the 51st aligns: 1.0 s after the
    // first sample at the compass's 50 Hz
    EXPECT_EQ(alignedAt, 50 * RIG_MAG_EVERY + 1) << "heading " << headingDeg;
    EXPECT_EQ(ekf.getDiagnostics().mag_realigns, 1u) << "heading " << headingDeg;
    // from the very first aligned sample on - not merely "within 0.5 s"
    EXPECT_LT(worstAfter, 2.0f) << "heading " << headingDeg;
    EXPECT_LT(peakBiasDps, 0.5f) << "heading " << headingDeg;
    EXPECT_LT(worstTilt, 0.5f) << "heading " << headingDeg;
    EXPECT_EQ(ekf.getDiagnostics().mag_innovation_rejects, 0u) << "heading " << headingDeg;
    EXPECT_EQ(ekf.getDiagnostics().state_resets, 0u);
  }
}

// The in-place covariance update of the alignment must be exactly
// P' = T P T^T + (R_mag/4) g g^T, with T the left-multiplication matrix of the
// world-z rotation on the quaternion block; nothing but yaw may move
TEST(EKFYawAlignmentTests, AlignmentIsAWorldZRotationWithTheExactCovarianceMap)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  const float headingDeg = 135.0f;
  Rig rig(quatFromYawPitchRoll(headingDeg * DEG, 12.0f * DEG, -20.0f * DEG));
  rig.fuseMag = false;
  // Populate cross-covariances first: rotate a little, fuse GPS, then settle
  for (int i = 0; i < 100; i++) ekf.predict(30.0f, -20.0f, 10.0f, 0.3f, -0.2f, G, IMU_DT);
  for (int i = 0; i < 100; i++) ekf.predict(-30.0f, 20.0f, -10.0f, 0.3f, -0.2f, G, IMU_DT);
  ekf.updateGPSPosition(1.0f, 2.0f, 1.0f);
  ekf.updateGPSVelocity(0.3f, -0.1f, 0.3f);
  rig.run(ekf, 0.3f);
  // 50 samples only teach the field strength
  for (int i = 0; i < 50; i++) ekf.updateMagnetometer(rig.magBody(0, 0), rig.magBody(1, 0), rig.magBody(2, 0));
  ASSERT_FALSE(ekf.isYawAligned());

  const Matrix<float, STATE_DIM, 1> x0 = ekf.getState();
  const Matrix<float, STATE_DIM, STATE_DIM> P0 = ekf.getCovariance();
  const auto ypr0 = ekf.getYawPitchRollDegrees();

  ekf.updateMagnetometer(rig.magBody(0, 0), rig.magBody(1, 0), rig.magBody(2, 0));
  ASSERT_TRUE(ekf.isYawAligned());

  const auto &x1 = ekf.getState();
  const auto &P1 = ekf.getCovariance();
  const auto ypr1 = ekf.getYawPitchRollDegrees();

  // Yaw is now the compass heading; roll/pitch and every other state are untouched
  EXPECT_NEAR(wrapDeg(ypr1(0, 0) - headingDeg), 0.0f, 0.3f);
  EXPECT_NEAR(ypr1(1, 0), ypr0(1, 0), 1e-3f);
  EXPECT_NEAR(ypr1(2, 0), ypr0(2, 0), 1e-3f);
  for (int i = ALT_IDX; i < (int)STATE_DIM; i++) EXPECT_EQ(x1(i, 0), x0(i, 0)) << "state index " << i;

  // The rotation that was applied: qz (x) q0 = q1  =>  qz = q1 (x) conj(q0)
  Matrix<float, 4, 1> q0c = {{x0(0, 0)}, {-x0(1, 0)}, {-x0(2, 0)}, {-x0(3, 0)}};
  Matrix<float, 4, 1> q1 = {{x1(0, 0)}, {x1(1, 0)}, {x1(2, 0)}, {x1(3, 0)}};
  Matrix<float, 4, 1> qz = quaternionMultiplyHamiltonProduct(q1, q0c);
  EXPECT_NEAR(qz(1, 0), 0.0f, 1e-5f);  // no x / y component: a pure world-z rotation
  EXPECT_NEAR(qz(2, 0), 0.0f, 1e-5f);
  const double c = qz(0, 0), s = qz(3, 0);

  double T[STATE_DIM][STATE_DIM] = {};
  for (size_t i = 0; i < STATE_DIM; i++) T[i][i] = 1.0;
  T[0][0] = c; T[0][3] = -s;
  T[1][1] = c; T[1][2] = -s;
  T[2][1] = s; T[2][2] = c;
  T[3][0] = s; T[3][3] = c;
  const double g[4] = {-x1(3, 0), -x1(2, 0), x1(1, 0), x1(0, 0)};
  for (size_t i = 0; i < STATE_DIM; i++) {
    for (size_t j = 0; j < STATE_DIM; j++) {
      double expected = 0.0;
      for (size_t a = 0; a < STATE_DIM; a++) {
        for (size_t b = 0; b < STATE_DIM; b++) expected += T[i][a] * (double)P0(a, b) * T[j][b];
      }
      if (i < 4 && j < 4) expected += 0.25 * (double)config.mag_noise_variance * g[i] * g[j];
      EXPECT_NEAR(P1(i, j), expected, 2e-6 * (1.0 + std::fabs(expected))) << "P(" << i << "," << j << ")";
      EXPECT_EQ(P1(i, j), P1(j, i)) << "P(" << i << "," << j << ") symmetry";
    }
  }
  expectCovarianceSane(ekf, "after alignment");
}

// --- Item 5: compass gates ----------------------------------------------------

// A field disturbed in DIRECTION keeps its magnitude and passes the strength
// gate. With the motors running it must be dropped for as long as it lasts:
// no re-learning, no re-alignment, and the baseline must not follow it.
TEST(EKFCompassGateTests, DirectionDisturbanceIsRejectedWhileMotorsRun)
{
  ExtendedKalmanFilter::Config config;
  config.mag_innovation_gate_chi2 = 6.63f;  // the direction gate is off by default
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
  rig.run(ekf, 1.5f);
  ASSERT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), 30.0f, 0.5f);
  const float baselineBefore = Access::magBaseline(ekf);

  // 45 deg heading shift with a 30 % stronger field (still inside the strength gate)
  const Matrix<float, 3, 1> clean = rig.magBody;
  rig.magBody = disturbedField(clean, 45.0f, 1.3f);
  rig.allowRealign = false;
  rig.run(ekf, 8.0f);  // 400 compass samples: inside the bound of 500 (what happens beyond it: see DirectionRejectionIsBounded...)

  const auto &d = ekf.getDiagnostics();
  EXPECT_EQ(d.mag_innovation_rejects, 400u);
  EXPECT_EQ(d.mag_strength_rejects, 0u);
  EXPECT_EQ(d.mag_reject_streak, 400u);
  EXPECT_EQ(d.mag_forced_fusions, 0u);
  EXPECT_EQ(d.yaw_holds, 400u);  // one per rejected sample, none from predict()
  EXPECT_FALSE(ekf.isMagGateForcedOpen());
  EXPECT_EQ(d.mag_realigns, 1u);
  EXPECT_EQ(Access::magRealignStreak(ekf), 0);
  EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), 30.0f, 0.5f);  // yaw coasted on the gyro
  EXPECT_EQ(Access::magBaseline(ekf), baselineBefore);            // only fused samples feed the baseline

  // The clean field is accepted again at once
  ekf.updateMagnetometer(clean(0, 0), clean(1, 0), clean(2, 0), false);
  EXPECT_EQ(ekf.getDiagnostics().mag_reject_streak, 0u);
  EXPECT_EQ(ekf.getDiagnostics().mag_innovation_rejects, 400u);
  EXPECT_EQ(d.yaw_holds, 400u);
}

// Re-alignment needs an unbroken streak of rejected samples that were all
// delivered with the motors stopped
TEST(EKFCompassGateTests, RealignNeedsUnbrokenStreakWithMotorsStopped)
{
  ExtendedKalmanFilter::Config config;
  config.mag_innovation_gate_chi2 = 6.63f;  // the direction gate is off by default
  // This test is about the re-alignment streak alone: the bound on direction
  // rejection (forced fusion, tested separately) is moved out of the way
  config.mag_gate_max_consecutive_rejects = 1000000;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
  rig.run(ekf, 1.5f);
  const Matrix<float, 3, 1> clean = rig.magBody;
  const Matrix<float, 3, 1> bad = disturbedField(clean, 45.0f);
  auto feed = [&](const Matrix<float, 3, 1> &m, int count, bool allow) {
    for (int k = 0; k < count; k++) ekf.updateMagnetometer(m(0, 0), m(1, 0), m(2, 0), allow);
  };

  // 499 with the motors stopped, one with them running, 499 stopped again
  feed(bad, 499, true);
  EXPECT_EQ(Access::magRealignStreak(ekf), 499);
  feed(bad, 1, false);
  EXPECT_EQ(Access::magRealignStreak(ekf), 0);
  feed(bad, 499, true);
  EXPECT_EQ(ekf.getDiagnostics().mag_realigns, 1u);
  EXPECT_EQ(ekf.getDiagnostics().mag_reject_streak, 999u);

  // one accepted sample also restarts the count
  feed(clean, 1, true);
  EXPECT_EQ(ekf.getDiagnostics().mag_reject_streak, 0u);
  EXPECT_EQ(Access::magRealignStreak(ekf), 0);

  // 500 consecutive rejections with the motors stopped ...
  feed(bad, 500, true);
  EXPECT_EQ(ekf.getDiagnostics().mag_realigns, 1u);
  EXPECT_EQ(ekf.getDiagnostics().mag_reject_streak, 500u);
  EXPECT_EQ(ekf.getDiagnostics().mag_innovation_rejects, 1499u);
  EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), 30.0f, 0.5f);
  // ... and the next disagreeing sample sets yaw from the compass
  feed(bad, 1, true);
  EXPECT_EQ(ekf.getDiagnostics().mag_realigns, 2u);
  EXPECT_EQ(ekf.getDiagnostics().mag_innovation_rejects, 1499u);
  EXPECT_EQ(ekf.getDiagnostics().mag_reject_streak, 0u);
  EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), 30.0f - 45.0f, 0.5f);
  EXPECT_NEAR(ekf.getYawPitchRollDegrees()(2, 0), 0.0f, 0.1f);
  // and it is then fused normally
  feed(bad, 10, true);
  EXPECT_EQ(ekf.getDiagnostics().mag_innovation_rejects, 1499u);

  // With the motors running the same streak NEVER re-aligns
  feed(clean, 3000, false);
  EXPECT_EQ(ekf.getDiagnostics().mag_realigns, 2u);
  EXPECT_EQ(ekf.getDiagnostics().mag_reject_streak, 3000u);
  EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), -15.0f, 0.5f);
}

// Field-strength gate. Its rejection is bounded, motors running or not: after
// mag_realign_reject_streak rejected samples in a row the baseline is
// re-learned and the samples that fit it are fused again. (With the rejection
// unbounded while the motors run, an uncompensated motor field that changed
// the strength by more than 40 % left yaw on the gyro for the whole flight.)
// What depends on the motors is only HOW the first sample is used: yaw is SET
// from it if the whole streak was delivered with the motors stopped, and
// PULLED by the ordinary linear update otherwise.
TEST(EKFCompassGateTests, StrengthRejectionIsBoundedAndYawIsSetOnlyAfterAMotorsStoppedStreak)
{
  ExtendedKalmanFilter::Config config;  // the configuration that flies: direction gate off
  ASSERT_EQ(config.mag_realign_reject_streak, 500);
  const float heading = -40.0f, shift = 25.0f;
  auto prepare = [&](ExtendedKalmanFilter &ekf, Matrix<float, 3, 1> &strong) {
    Rig rig(quatFromYawPitchRoll(heading * DEG, 0, 0));
    rig.run(ekf, 1.5f);
    strong = disturbedField(rig.magBody, shift, 3.0f);  // three times as strong and 25 deg off
    return Access::magBaseline(ekf);
  };
  auto feed = [](ExtendedKalmanFilter &ekf, const Matrix<float, 3, 1> &m, int count, bool allow) {
    for (int k = 0; k < count; k++) ekf.updateMagnetometer(m(0, 0), m(1, 0), m(2, 0), allow);
  };
  {
    // Motors running: 500 rejected and held, then re-learned and fused linearly
    ExtendedKalmanFilter ekf(config);
    Matrix<float, 3, 1> strong;
    const float baseline = prepare(ekf, strong);
    const auto &d = ekf.getDiagnostics();
    feed(ekf, strong, 500, false);
    EXPECT_EQ(d.mag_strength_rejects, 500u);
    EXPECT_EQ(d.mag_reject_streak, 500u);
    EXPECT_EQ(d.yaw_holds, 500u);
    EXPECT_EQ(Access::magBaseline(ekf), baseline);
    EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), heading, 0.5f);

    const float yawBefore = ekf.getYawPitchRollDegrees()(0, 0);
    const double varYaw = yawVariance(ekf);
    feed(ekf, strong, 1, false);  // the streak is complete: re-learn; this sample fits and is fused
    EXPECT_NEAR(Access::magBaseline(ekf), 3.0f * baseline, 0.02f * baseline);
    EXPECT_EQ(d.mag_strength_rejects, 500u);
    EXPECT_EQ(d.mag_reject_streak, 0u);
    EXPECT_EQ(d.yaw_holds, 500u);
    EXPECT_EQ(d.mag_realigns, 1u);  // not set directly ...
    // ... but pulled by one ordinary Kalman step towards the 25 deg the field is off
    const double stepDeg = varYaw / (varYaw + config.mag_noise_variance) * shift;
    EXPECT_NEAR(yawBefore - ekf.getYawPitchRollDegrees()(0, 0), stepDeg, 0.05 * stepDeg);
    EXPECT_LT(stepDeg, 5.0);
    feed(ekf, strong, 2000, false);
    EXPECT_EQ(d.mag_strength_rejects, 500u);
    EXPECT_EQ(d.mag_realigns, 1u);
    // (2000 updates with no predict in between: most of the way, never beyond)
    EXPECT_LT(ekf.getYawPitchRollDegrees()(0, 0), heading - 15.0f);
    EXPECT_GT(ekf.getYawPitchRollDegrees()(0, 0), heading - shift - 0.5f);
    EXPECT_EQ(d.state_resets, 0u);
  }
  {
    // Motors stopped for the whole streak: re-learned, and yaw is set from that sample
    ExtendedKalmanFilter ekf(config);
    Matrix<float, 3, 1> strong;
    const float baseline = prepare(ekf, strong);
    const auto &d = ekf.getDiagnostics();
    feed(ekf, strong, 500, true);
    EXPECT_EQ(d.mag_strength_rejects, 500u);
    EXPECT_EQ(Access::magBaseline(ekf), baseline);
    EXPECT_EQ(d.mag_realigns, 1u);
    EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), heading, 0.5f);
    feed(ekf, strong, 1, true);
    EXPECT_NEAR(Access::magBaseline(ekf), 3.0f * baseline, 0.02f * baseline);
    EXPECT_EQ(d.mag_realigns, 2u);
    EXPECT_EQ(d.mag_strength_rejects, 500u);
    EXPECT_EQ(d.mag_reject_streak, 0u);
    EXPECT_EQ(Access::magRealignStreak(ekf), 0);
    EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), heading - shift, 0.5f);
    EXPECT_NEAR(ekf.getYawPitchRollDegrees()(2, 0), 0.0f, 0.1f);
    feed(ekf, strong, 20, true);
    EXPECT_EQ(d.mag_reject_streak, 0u);
    EXPECT_EQ(d.mag_strength_rejects, 500u);
    EXPECT_EQ(d.mag_realigns, 2u);

    // A pure magnitude step (heading unchanged, e.g. a recalibration that only
    // rescales), motors stopped: re-learned and aligned again - by nothing
    const Matrix<float, 3, 1> weak = disturbedField(strong, 0.0f, 0.1f);  // 0.3x the original field
    feed(ekf, weak, 500, true);
    EXPECT_EQ(d.mag_strength_rejects, 1000u);
    feed(ekf, weak, 1, true);
    EXPECT_NEAR(Access::magBaseline(ekf), 0.3f * baseline, 0.02f * baseline);
    EXPECT_EQ(d.mag_realigns, 3u);
    EXPECT_EQ(d.mag_reject_streak, 0u);
    EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), heading - shift, 0.5f);
  }
  {
    // ONE sample of the streak delivered with the motors running: the baseline
    // is still re-learned after 500, but yaw is not set from the compass
    ExtendedKalmanFilter ekf(config);
    Matrix<float, 3, 1> strong;
    const float baseline = prepare(ekf, strong);
    const auto &d = ekf.getDiagnostics();
    feed(ekf, strong, 300, true);
    feed(ekf, strong, 1, false);
    feed(ekf, strong, 199, true);
    EXPECT_EQ(d.mag_reject_streak, 500u);
    EXPECT_EQ(Access::magRealignStreak(ekf), 199);
    EXPECT_EQ(Access::magBaseline(ekf), baseline);
    feed(ekf, strong, 1, true);
    EXPECT_NEAR(Access::magBaseline(ekf), 3.0f * baseline, 0.02f * baseline);
    EXPECT_EQ(d.mag_realigns, 1u);
    EXPECT_EQ(d.mag_reject_streak, 0u);
    EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), heading, 5.0f);  // one linear step, not the 25 deg
  }
  {
    // A streak that is broken by one accepted sample starts again
    ExtendedKalmanFilter ekf(config);
    Matrix<float, 3, 1> strong;
    const float baseline = prepare(ekf, strong);
    const Matrix<float, 3, 1> normal = disturbedField(strong, -shift, 1.0f / 3.0f);
    const auto &d = ekf.getDiagnostics();
    feed(ekf, strong, 499, false);
    feed(ekf, normal, 1, false);
    EXPECT_EQ(d.mag_reject_streak, 0u);
    feed(ekf, strong, 500, false);
    EXPECT_EQ(d.mag_strength_rejects, 999u);
    EXPECT_NEAR(Access::magBaseline(ekf), baseline, 0.002f * baseline);  // (one accepted sample moved it by 0.1 % at most)
    EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), heading, 0.5f);
  }
}

// The re-learned baseline is the MEAN magnitude of the last 50 rejected
// samples, not the magnitude of whichever sample completes the streak; and it
// is adopted at the end of the streak whether or not that sample then fits it
TEST(EKFCompassGateTests, StrengthBaselineIsRelearnedFromTheMeanOfTheLastFiftyRejectedSamples)
{
  ExtendedKalmanFilter::Config config;
  auto feedScaled = [](ExtendedKalmanFilter &ekf, const Matrix<float, 3, 1> &m, float scale) {
    ekf.updateMagnetometer(scale * m(0, 0), scale * m(1, 0), scale * m(2, 0), false);
  };
  {
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(20.0f * DEG, 0, 0));
    rig.run(ekf, 1.5f);
    const float baseline = Access::magBaseline(ekf);
    const auto &d = ekf.getDiagnostics();
    // 450 samples at 4x, which must NOT enter the mean, then 50 alternating 1.5x / 2.5x
    for (int k = 0; k < 450; k++) feedScaled(ekf, rig.magBody, 4.0f);
    for (int k = 0; k < 50; k++) feedScaled(ekf, rig.magBody, k % 2 == 0 ? 1.5f : 2.5f);
    ASSERT_EQ(d.mag_strength_rejects, 500u);
    ASSERT_EQ(Access::magBaseline(ekf), baseline);
    feedScaled(ekf, rig.magBody, 1.5f);  // completes the streak; fits 2.0x (ratio 0.75) and is fused
    EXPECT_NEAR(Access::magBaseline(ekf), 2.0f * baseline, 0.01f * baseline);
    EXPECT_EQ(d.mag_strength_rejects, 500u);
    EXPECT_EQ(d.mag_reject_streak, 0u);
    // Both magnitudes are inside the new gate (0.75 and 1.25)
    for (int k = 0; k < 20; k++) feedScaled(ekf, rig.magBody, k % 2 == 0 ? 2.5f : 1.5f);
    EXPECT_EQ(d.mag_strength_rejects, 500u);
  }
  {
    // The sample that completes the streak does not fit the mean: the baseline
    // is adopted all the same, the sample stays rejected, the next one that
    // fits is fused
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(20.0f * DEG, 0, 0));
    rig.run(ekf, 1.5f);
    const float baseline = Access::magBaseline(ekf);
    const auto &d = ekf.getDiagnostics();
    for (int k = 0; k < 500; k++) feedScaled(ekf, rig.magBody, 3.0f);
    feedScaled(ekf, rig.magBody, 5.0f);  // 1.67x the mean
    EXPECT_NEAR(Access::magBaseline(ekf), 3.0f * baseline, 0.01f * baseline);
    EXPECT_EQ(d.mag_strength_rejects, 501u);
    EXPECT_EQ(d.mag_reject_streak, 501u);
    feedScaled(ekf, rig.magBody, 3.0f);
    EXPECT_EQ(d.mag_strength_rejects, 501u);
    EXPECT_EQ(d.mag_reject_streak, 0u);
  }
  {
    // A streak setting shorter than the 50-sample window: the mean of the whole streak
    config.mag_realign_reject_streak = 4;
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(20.0f * DEG, 0, 0));
    rig.run(ekf, 1.5f);
    const float baseline = Access::magBaseline(ekf);
    for (float scale : {1.5f, 2.5f, 1.5f, 2.5f}) feedScaled(ekf, rig.magBody, scale);
    EXPECT_EQ(Access::magBaseline(ekf), baseline);
    feedScaled(ekf, rig.magBody, 2.2f);
    EXPECT_NEAR(Access::magBaseline(ekf), 2.0f * baseline, 0.01f * baseline);
    EXPECT_EQ(ekf.getDiagnostics().mag_strength_rejects, 4u);
  }
}

// The baseline follows ACCEPTED samples slowly (0.1 % per sample: temperature,
// ageing). A field that is 30 % stronger for 100 samples (2 s) must not have
// widened the gate enough to let a 75 % stronger one through.
TEST(EKFCompassGateTests, StrengthBaselineTracksAcceptedSamplesSlowly)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(20.0f * DEG, 0, 0));
  rig.run(ekf, 1.5f);
  const float baseline = Access::magBaseline(ekf);
  const auto &d = ekf.getDiagnostics();
  const Matrix<float, 3, 1> m = rig.magBody;

  for (int k = 0; k < 100; k++) ekf.updateMagnetometer(1.3f * m(0, 0), 1.3f * m(1, 0), 1.3f * m(2, 0), false);
  ASSERT_EQ(d.mag_strength_rejects, 0u);
  // 1 + 0.3 * (1 - 0.999^100) = 1.0286
  EXPECT_NEAR(Access::magBaseline(ekf), 1.0286f * baseline, 0.002f * baseline);

  ekf.updateMagnetometer(1.75f * m(0, 0), 1.75f * m(1, 0), 1.75f * m(2, 0), false);
  EXPECT_EQ(d.mag_strength_rejects, 1u);
  // A rejected sample does not move the baseline at all
  EXPECT_NEAR(Access::magBaseline(ekf), 1.0286f * baseline, 0.002f * baseline);
}

// The boot alignment (and the baseline learning before it) happens whatever
// allow_realign says - the filter is useless until it has a heading
TEST(EKFCompassGateTests, FirstAlignmentDoesNotDependOnAllowRealign)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(150.0f * DEG, 0, 0));
  rig.allowRealign = false;
  rig.run(ekf, BOOT_S);
  EXPECT_TRUE(ekf.isYawAligned());
  EXPECT_EQ(ekf.getDiagnostics().mag_realigns, 1u);
  EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), 150.0f, 0.5f);
}

// Legitimate fast yaw must not be mistaken for a disturbance: 360 deg/s for
// three turns with a 1 % gyro scale error and 10 ms of compass latency
TEST(EKFCompassGateTests, FastYawRotationIsNotRejected)
{
  for (float scale : {1.01f, 0.99f}) {
    ExtendedKalmanFilter::Config config;
    config.mag_innovation_gate_chi2 = 6.63f;  // the direction gate is off by default
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(0, 0, 0));
    rig.run(ekf, BOOT_S);

    const float rateDps = 360.0f;
    Matrix<float, 3, 1> magRef = MAGNETIC_REFERENCE_VECTOR;
    float worst = 0.0f;
    const int steps = 3000;  // 3 s = 3 turns
    for (int k = 0; k < steps; k++) {
      const float yawTrue = rateDps * (k + 1) * IMU_DT;
      ekf.predict(0, 0, rateDps * scale, 0, 0, G, IMU_DT);
      if (k % RIG_MAG_EVERY == 0) {
        const float yawSeen = (yawTrue - rateDps * 0.010f) * DEG;  // the compass sample is 10 ms old
        Matrix<float, 3, 3> R_wb = quaternionToRotationMatrix(quatFromYawPitchRoll(yawSeen, 0, 0)).transpose();
        Matrix<float, 3, 1> m = R_wb * magRef;
        ekf.updateMagnetometer(m(0, 0), m(1, 0), m(2, 0), false);
      }
      ekf.updateAccelerometer(0, 0, G);
      worst = std::max(worst, std::fabs(wrapDeg(ekf.getYawPitchRollDegrees()(0, 0) - yawTrue)));
    }
    EXPECT_EQ(ekf.getDiagnostics().mag_innovation_rejects, 0u) << "gyro scale " << scale;
    EXPECT_EQ(ekf.getDiagnostics().mag_strength_rejects, 0u) << "gyro scale " << scale;
    EXPECT_LT(worst, 12.0f) << "gyro scale " << scale;
  }
}

TEST(EKFCompassGateTests, InnovationGateCanBeDisabled)
{
  ExtendedKalmanFilter::Config config;
  config.mag_innovation_gate_chi2 = 0.0f;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
  rig.run(ekf, 1.5f);
  rig.magBody = disturbedField(rig.magBody, 45.0f);
  rig.allowRealign = false;
  rig.run(ekf, 1.0f);
  EXPECT_EQ(ekf.getDiagnostics().mag_innovation_rejects, 0u);
  EXPECT_LT(ekf.getYawPitchRollDegrees()(0, 0), 25.0f);  // the disturbed heading is being fused, as before
}

// --- Rangefinder / barometer gates (a jump out of a quiet reading) -----
//
// The rule is in ExtendedKalmanFilter.h (Config, "RANGEFINDER and BAROMETER"),
// and the numbers below are the ones given there: "the same place" is within
// 2.6 sigma (chi^2 = 6.63); a jump has stayed after 0.09 s (rangefinder) or
// 0.18 s (barometer); samples are held back for at most 0.28 s or 0.5 s, so
// that the rangefinder sample 0.30 s after the first one held back is fused;
// rangefinder samples more than 0.275 s apart are not judged against each
// other; no valid sample for more than 0.5 s is a dropout; a rangefinder
// sample fused within the last 0.5 s holds the altitude; a reading is quiet
// while the mean square of its moves from one fused sample to the next (a
// running mean over 16 samples, each move in units of the innovation variance
// of its sample and counting for at most four gates) is below a quarter of
// the gate; it starts at twice that after a dropout and at four gates when
// the gate has given up.
//
// What a gate did with a sample is checked exactly, by give().

namespace
{
constexpr float SAME_PLACE = 6.63f;      // chi^2 of "the same place"
constexpr int DROPOUT_MS = 500;          // no valid sample for longer than this: the sensor had dropped out
constexpr int RANGE_HOLDS_MS = 500;      // a rangefinder sample fused no longer ago than this holds the altitude
// How quiet a reading is, is measured in the units of the gate: the square of
// each move from one fused sample to the next divided by the innovation
// variance S of that sample (JumpGate::move_chi2 in the header)
constexpr float QUIET_FRACTION = 0.25f;  // quiet: the mean square move is below this fraction of the gate
constexpr double QUIET_SAMPLES = 16.0;   // the running mean is over this many samples
constexpr float MOVE_CAP = 4.0f;         // one move counts for at most this many gates; the measure after a give-up
constexpr float AFTER_DROPOUT = 2.0f;    // the measure after a dropout, in quiet limits

// One of the two sensors behind a jump gate, so that every rule is tested for both
struct Gated
{
  const char *name;
  bool baro;
  int periodMs;   // its sample period on the vehicle
  int persistMs;  // a jump has stayed once the reading has been in the same place for this long
  int giveUpMs;   // samples are held back for at most this long
  int staleMs;    // a sample is judged against the one before it only if they are no further apart than this
  float far;      // m: a jump far outside the gate of a hover, and further than "the same place"

  float chi2(ExtendedKalmanFilter &ekf) const
  {
    return baro ? Access::config(ekf).baro_innovation_gate_chi2 : Access::config(ekf).range_innovation_gate_chi2;
  }
  float noise(ExtendedKalmanFilter &ekf) const
  {
    return baro ? Access::config(ekf).baro_noise_variance : Access::config(ekf).range_noise_variance;
  }
  // What the sensor is predicted to read, and the variance of the innovation of a sample that comes now
  float prediction(ExtendedKalmanFilter &ekf) const
  {
    return baro ? ekf.getAltitude() + ekf.getBarometerBias() : ekf.getAltitude();
  }
  float S(ExtendedKalmanFilter &ekf) const
  {
    const auto &P = ekf.getCovariance();
    if (!baro) return P(ALT_IDX, ALT_IDX) + noise(ekf);
    const float hph = (P(ALT_IDX, ALT_IDX) + P(BBARO_IDX, ALT_IDX)) + (P(ALT_IDX, BBARO_IDX) + P(BBARO_IDX, BBARO_IDX));
    return hph + noise(ekf);
  }
  // The gate (in units of the innovation squared), its half-width, and the half-width of "the same place"
  float limit(ExtendedKalmanFilter &ekf) const { return chi2(ekf) * S(ekf); }
  float width(ExtendedKalmanFilter &ekf) const { return std::sqrt(limit(ekf)); }
  float samePlace(ExtendedKalmanFilter &ekf) const { return std::sqrt(SAME_PLACE * S(ekf)); }
  // The reading is quiet while its measure (in units of S, like the gate itself) is below this
  float quietLimit(ExtendedKalmanFilter &ekf) const { return QUIET_FRACTION * chi2(ekf); }

  bool update(ExtendedKalmanFilter &ekf, float z) const
  {
    return baro ? ekf.updateBarometer(z) : ekf.updateRangefinder(z);
  }
  Access::Gate &gate(ExtendedKalmanFilter &ekf) const { return baro ? Access::baroGate(ekf) : Access::rangeGate(ekf); }
  uint32_t rejects(ExtendedKalmanFilter &ekf) const
  {
    return baro ? ekf.getDiagnostics().baro_rejects : ekf.getDiagnostics().range_rejects;
  }
  uint32_t streak(ExtendedKalmanFilter &ekf) const
  {
    return baro ? ekf.getDiagnostics().baro_reject_streak : ekf.getDiagnostics().range_reject_streak;
  }
  uint32_t reanchors(ExtendedKalmanFilter &ekf) const
  {
    return baro ? ekf.getDiagnostics().baro_reanchors : ekf.getDiagnostics().range_reanchors;
  }
};
const Gated RANGE = {"rangefinder", false, RIG_RANGE_EVERY, 90, 280, 275, 1.0f};
const Gated BARO = {"barometer", true, RIG_BARO_EVERY, 180, 500, 500, 4.0f};

// An ordinary measurement update in double precision (Joseph form), for the
// measurement row H and the noise R:
//   y = z - H x,  K = P H^T / (H P H^T + R),  x' = x + K y,
//   P' = (I - K H) P (I - K H)^T + K R K^T
void expectKalmanUpdate(
    const Matrix<float, STATE_DIM, 1> &x0,
    const Matrix<float, STATE_DIM, STATE_DIM> &P0,
    const Matrix<float, STATE_DIM, 1> &x1,
    const Matrix<float, STATE_DIM, STATE_DIM> &P1,
    const double H[STATE_DIM],
    double R,
    double z)
{
  const int N = (int)STATE_DIM;
  double y = z, S = R, PHt[STATE_DIM] = {};
  for (int i = 0; i < N; i++) {
    y -= H[i] * (double)x0(i, 0);
    for (int j = 0; j < N; j++) PHt[i] += (double)P0(i, j) * H[j];
  }
  for (int i = 0; i < N; i++) S += H[i] * PHt[i];
  double K[STATE_DIM], A[STATE_DIM][STATE_DIM], AP[STATE_DIM][STATE_DIM] = {};
  for (int i = 0; i < N; i++) K[i] = PHt[i] / S;
  for (int i = 0; i < N; i++) {
    for (int j = 0; j < N; j++) A[i][j] = (i == j ? 1.0 : 0.0) - K[i] * H[j];
  }
  for (int i = 0; i < N; i++) {
    for (int j = 0; j < N; j++) {
      for (int k = 0; k < N; k++) AP[i][j] += A[i][k] * (double)P0(k, j);
    }
  }
  for (int i = 0; i < N; i++) {
    const double x = (double)x0(i, 0) + K[i] * y;
    EXPECT_NEAR(x1(i, 0), x, 2e-6 * (1.0 + std::fabs(x))) << "state index " << i;
    for (int j = 0; j < N; j++) {
      double expected = K[i] * R * K[j];
      for (int k = 0; k < N; k++) expected += AP[i][k] * A[j][k];
      EXPECT_NEAR(P1(i, j), expected, 2e-6 * (1.0 + std::fabs(expected))) << "P(" << i << "," << j << ")";
      EXPECT_EQ(P1(i, j), P1(j, i)) << "P(" << i << "," << j << ") symmetry";
    }
  }
}

// What SETTING a state from a reading does to the covariance, in double
// precision. The header promises that the state is set "in one step, without
// a Kalman update". With the reading z = truth + v, v ~ N(0, R), the errors
// (estimate - truth) afterwards are then a linear map of the errors before
// plus the noise of that one reading, e' = T e + u v, and so
// P' = T P T^T + R u u^T.
void expectErrorMap(
    const Matrix<float, STATE_DIM, STATE_DIM> &P0,
    const Matrix<float, STATE_DIM, STATE_DIM> &P1,
    const double T[STATE_DIM][STATE_DIM],
    const double u[STATE_DIM],
    double R)
{
  for (size_t i = 0; i < STATE_DIM; i++) {
    for (size_t j = 0; j < STATE_DIM; j++) {
      double expected = R * u[i] * u[j];
      for (size_t a = 0; a < STATE_DIM; a++) {
        for (size_t b = 0; b < STATE_DIM; b++) expected += T[i][a] * (double)P0(a, b) * T[j][b];
      }
      EXPECT_NEAR(P1(i, j), expected, 1e-6 * (1.0 + std::fabs(expected))) << "P(" << i << "," << j << ")";
      EXPECT_EQ(P1(i, j), P1(j, i)) << "P(" << i << "," << j << ") symmetry";
    }
  }
}

// What setting a state leaves alone: every state but the ones that were set
// (bit for bit; the quaternion to within its renormalisation), and with them
// the vertical velocity, its variance and its covariance with every state
// that was not set (bit for bit) - "no kick to the vertical velocity"
void expectTheRestUntouched(
    const Matrix<float, STATE_DIM, 1> &x0,
    const Matrix<float, STATE_DIM, STATE_DIM> &P0,
    const Matrix<float, STATE_DIM, 1> &x1,
    const Matrix<float, STATE_DIM, STATE_DIM> &P1,
    std::initializer_list<int> set)
{
  for (int i = 0; i < (int)STATE_DIM; i++) {
    if (std::find(set.begin(), set.end(), i) != set.end()) continue;
    if (i <= Q3_IDX) {
      EXPECT_NEAR(x1(i, 0), x0(i, 0), 1e-6f) << "state index " << i;
    } else {
      EXPECT_EQ(x1(i, 0), x0(i, 0)) << "state index " << i;
      EXPECT_EQ(P1(VELZ_IDX, i), P0(VELZ_IDX, i)) << "covariance of the vertical velocity with state " << i;
      EXPECT_EQ(P1(i, VELZ_IDX), P0(i, VELZ_IDX)) << "covariance of the vertical velocity with state " << i;
    }
  }
}

// Rangefinder: "the altitude moves to the reading and the barometer bias the
// opposite way (the surface under the vehicle has changed)"
//   alt'  = z                   e_alt'  = v
//   bias' = bias + alt - z      e_bias' = e_bias + e_alt - v
void expectAltitudeSetFromRange(
    const Matrix<float, STATE_DIM, 1> &x0,
    const Matrix<float, STATE_DIM, STATE_DIM> &P0,
    const Matrix<float, STATE_DIM, 1> &x1,
    const Matrix<float, STATE_DIM, STATE_DIM> &P1,
    float z,
    double R)
{
  EXPECT_EQ(x1(ALT_IDX, 0), z);
  EXPECT_NEAR(x1(BBARO_IDX, 0), (double)x0(BBARO_IDX, 0) + (double)x0(ALT_IDX, 0) - (double)z, 1e-6);
  expectTheRestUntouched(x0, P0, x1, P1, {ALT_IDX, BBARO_IDX});
  // (What the barometer is predicted to read, altitude + bias, has not
  // changed, and neither has its covariance with the vertical velocity: the
  // part that belonged to the altitude is the bias's now)
  EXPECT_EQ(P1(VELZ_IDX, ALT_IDX), 0.0f);
  EXPECT_EQ(P1(VELZ_IDX, BBARO_IDX), P0(VELZ_IDX, BBARO_IDX) + P0(VELZ_IDX, ALT_IDX));
  double T[STATE_DIM][STATE_DIM] = {}, u[STATE_DIM] = {};
  for (size_t i = 0; i < STATE_DIM; i++) T[i][i] = 1.0;
  T[ALT_IDX][ALT_IDX] = 0.0;
  T[BBARO_IDX][ALT_IDX] = 1.0;
  u[ALT_IDX] = 1.0;
  u[BBARO_IDX] = -1.0;
  expectErrorMap(P0, P1, T, u, R);
}

// Barometer: "its bias takes the step (the pressure has changed, the altitude
// has not)"
//   bias' = z - alt             e_bias' = v - e_alt
void expectBiasSetFromBaro(
    const Matrix<float, STATE_DIM, 1> &x0,
    const Matrix<float, STATE_DIM, STATE_DIM> &P0,
    const Matrix<float, STATE_DIM, 1> &x1,
    const Matrix<float, STATE_DIM, STATE_DIM> &P1,
    float z,
    double R)
{
  EXPECT_EQ(x1(BBARO_IDX, 0), z - x0(ALT_IDX, 0));
  expectTheRestUntouched(x0, P0, x1, P1, {BBARO_IDX});  // the altitude among it
  double T[STATE_DIM][STATE_DIM] = {}, u[STATE_DIM] = {};
  for (size_t i = 0; i < STATE_DIM; i++) T[i][i] = 1.0;
  T[BBARO_IDX][BBARO_IDX] = 0.0;
  T[BBARO_IDX][ALT_IDX] = -1.0;
  u[BBARO_IDX] = 1.0;
  expectErrorMap(P0, P1, T, u, R);
  // (the filter now knows altitude + bias as well as one reading tells it)
  EXPECT_NEAR(P1(ALT_IDX, ALT_IDX) + P1(BBARO_IDX, BBARO_IDX) + 2.0f * P1(ALT_IDX, BBARO_IDX), (float)R, 1e-5f);
}

// Hands one reading to a gate and says what the gate did with it, checking
// that it did exactly one of the three things a gate can do:
//   'F'  fused: state and covariance are, bit for bit, those of the same
//        filter with both gates switched off after the same call - "fused
//        exactly as without a gate". Returns true, the streak ends.
//   'W'  withheld (held back): the call returned false and changed nothing,
//        bit for bit; rejects and the streak count it.
//   'S'  the state was set from the reading, by the exact map of
//        expectAltitudeSetFromRange / expectBiasSetFromBaro - no Kalman
//        update. Returns true, the re-anchor is counted, the streak ends.
// and with it what the gate notes for the samples to come (JumpGate in the
// header): the innovation of the last fused sample, the sample that is being
// held back, the measure of how quiet the reading is.
char give(ExtendedKalmanFilter &ekf, const Gated &s, float z)
{
  ExtendedKalmanFilter ungated = ekf;  // the twin: the same filter, without gates
  Access::config(ungated).range_innovation_gate_chi2 = 0.0f;
  Access::config(ungated).baro_innovation_gate_chi2 = 0.0f;

  const FilterImage before = imageOf(ekf);
  const Matrix<float, STATE_DIM, 1> x0 = ekf.getState();
  const Matrix<float, STATE_DIM, STATE_DIM> P0 = ekf.getCovariance();
  const Access::Gate gate0 = s.gate(ekf);
  const uint32_t rejects = s.rejects(ekf), streak = s.streak(ekf), reanchors = s.reanchors(ekf);
  const uint32_t sinceRangeFused = Access::usSinceRangeFused(ekf);
  const float y = z - s.prediction(ekf);

  const bool used = s.update(ekf, z);
  const Access::Gate &gate = s.gate(ekf);
  EXPECT_EQ(gate.us_since_sample, 0u);  // a valid sample, whatever became of it
  if (!used) {
    expectSameImage(before, imageOf(ekf), "a sample that is held back");
    EXPECT_EQ(s.rejects(ekf), rejects + 1);
    EXPECT_EQ(s.streak(ekf), streak + 1);
    EXPECT_EQ(s.reanchors(ekf), reanchors);
    EXPECT_TRUE(gate.pending);
    EXPECT_EQ(gate.y_pending, y);
    EXPECT_EQ(gate.y_ref, gate0.y_ref);
    EXPECT_EQ(gate.move_chi2, gate0.move_chi2);
    // (a rangefinder sample that is held back is not a fused one)
    EXPECT_EQ(Access::usSinceRangeFused(ekf), sinceRangeFused);
    return 'W';
  }
  EXPECT_EQ(s.rejects(ekf), rejects);
  EXPECT_EQ(s.streak(ekf), 0u);
  EXPECT_FALSE(gate.pending);
  EXPECT_EQ(Access::usSinceRangeFused(ekf), s.baro ? sinceRangeFused : 0u);
  if (s.reanchors(ekf) != reanchors) {
    EXPECT_EQ(s.reanchors(ekf), reanchors + 1);
    EXPECT_EQ(gate.y_ref, 0.0f);  // (the prediction is the reading now)
    if (s.baro) {
      expectBiasSetFromBaro(x0, P0, ekf.getState(), ekf.getCovariance(), z, s.noise(ekf));
    } else {
      expectAltitudeSetFromRange(x0, P0, ekf.getState(), ekf.getCovariance(), z, s.noise(ekf));
    }
    return 'S';
  }
  EXPECT_TRUE(s.update(ungated, z));
  expectSameImage(imageOf(ungated), imageOf(ekf), "a sample that is fused");
  EXPECT_EQ(gate.y_ref, y);
  return 'F';
}

// A hover at 1 m that has settled for 10 s with altitude sensors that read
// the same every time, so that both readings are quiet and both gates act;
// tilted and with GPS fixes, so that no covariance is zero. (Built once, with
// and without a rangefinder; the tests copy it.) A test can build one with
// another configuration, or one that has run for another time: with none at
// all it is the vehicle as it is switched on.
struct Settled
{
  ExtendedKalmanFilter ekf;
  Rig rig{quatFromYawPitchRoll(20.0f * DEG, 5.0f * DEG, -3.0f * DEG), 1.0f};

  explicit Settled(bool rangefinder, const ExtendedKalmanFilter::Config &config = {}, float seconds = 10.0f)
      : ekf(config)
  {
    rig.baroBias = 0.4f;
    rig.rangeValid = rangefinder;
    rig.run(ekf, seconds, [&]() {
      if (rig.i % 100 == 0) ekf.updateGPSPosition(1.0f, 2.0f, 1.0f);
    });
  }
};

const Settled &settled(bool rangefinder)
{
  static const Settled with(true), without(false);
  return rangefinder ? with : without;
}

// The settled hover with one of the two sensors handed to the test, which
// feeds it at times of its choosing while everything else keeps its rate
struct Hover
{
  const Gated *s;
  ExtendedKalmanFilter ekf;
  Rig rig;
  float level;  // what the sensor has been reading all along

  explicit Hover(const Gated &sensor, bool rangefinder = true) : Hover(sensor, settled(rangefinder), true) {}

  // The same from another vehicle; `hasSettled` false: one that has not had a
  // sample of this sensor yet, the first one is the test's to give
  Hover(const Gated &sensor, const Settled &from, bool hasSettled) : s(&sensor), ekf(from.ekf), rig(from.rig)
  {
    (s->baro ? rig.baroValid : rig.rangeValid) = false;
    level = s->baro ? rig.alt + rig.baroBias : rig.range;
    if (!hasSettled) return;
    // Its next sample at its own rate comes from here: ordinary, and the
    // reading is as quiet as can be
    EXPECT_EQ(reads(s->periodMs - (int)(gate().us_since_sample / 1000u), level), 'F');
    EXPECT_LT(gate().move_chi2, 0.01f * s->quietLimit(ekf));
  }

  Access::Gate &gate() { return s->gate(ekf); }

  void wait(int ms)
  {
    for (int k = 0; k < ms; k++) rig.step(ekf);
  }

  // The same time without a reading - with `rubbish`, the sensor delivers
  // something that is refused every 25 ms of it
  void silent(int ms, bool rubbish)
  {
    for (int k = 1; k <= ms; k++) {
      rig.step(ekf);
      if (rubbish && k % 25 == 0) EXPECT_FALSE(s->update(ekf, k % 50 == 0 ? NaN : Inf));
    }
  }

  // What the gate does with a reading z that comes `ms` after the sample
  // before it, and with one whose innovation is y
  char reads(int ms, float z)
  {
    wait(ms);
    return give(ekf, *s, z);
  }
  char innovation(int ms, float y)
  {
    wait(ms);
    return give(ekf, *s, s->prediction(ekf) + y);
  }

  // One letter per sample for the readings level + offsets[k]: the first one
  // sample period after the sample before it, each of the others gapsMs[k - 1]
  // after the one before (one sample period where no gap is given)
  std::string series(const std::vector<float> &offsets, const std::vector<int> &gapsMs = {})
  {
    std::string did;
    for (size_t k = 0; k < offsets.size(); k++) {
      did += reads(k == 0 || k > gapsMs.size() ? s->periodMs : gapsMs[k - 1], level + offsets[k]);
    }
    return did;
  }
};

// Gives the hover quiet samples, `everyMs` apart (at the sensor's rate if that
// is not given), until a jump would be held back again, and returns how many
// it took. Quiet samples: their innovation is zero, or - if a `reading` is
// given - the sensor reads that every time, as far as it is from the
// prediction. Before each of them the gate has to do with a jump what the
// header's measure says: the running mean over 16 samples of the squared
// moves between fused samples, each in units of the innovation variance of
// its sample and four gates at most, kept here independently, is below a
// quarter of the gate or it is not.
int quietSamplesUntilTheGateActs(Hover &hover, int everyMs = 0, float reading = NaN)
{
  const Gated &s = *hover.s;
  const double gate = s.chi2(hover.ekf);
  double mean = hover.gate().move_chi2, last = hover.gate().y_ref;
  for (int n = 0; n < 200; n++) {
    hover.wait(everyMs > 0 ? everyMs : s.periodMs);
    const double S = s.S(hover.ekf);
    Hover probe = hover;
    const char did = probe.innovation(0, (last > 0.0 ? -3.0f : 3.0f) * s.far);
    if (std::fabs(mean - QUIET_FRACTION * gate) > 1e-3 * gate) {
      EXPECT_EQ(did, mean < QUIET_FRACTION * gate ? 'W' : 'F') << "after " << n << " quiet samples";
    }
    if (did == 'W') return n;
    EXPECT_EQ(std::isfinite(reading) ? hover.reads(0, reading) : hover.innovation(0, 0.0f), 'F');
    const double moved = hover.gate().y_ref - last;
    mean += (std::min(moved * moved / S, MOVE_CAP * gate) - mean) / QUIET_SAMPLES;
    last = hover.gate().y_ref;
    EXPECT_NEAR(hover.gate().move_chi2, mean, 1e-4 * mean) << "after " << n << " quiet samples";
  }
  ADD_FAILURE() << "the gate never acted again";
  return -1;
}

// Which of its paths a gate took with a sample, told from its own notes before
// the call and from what the call did. For the tests of invariants further
// down, whose scenarios have to reach every one of them. (The first sample
// after boot is not counted as one after a dropout.)
struct GatePaths
{
  int first = 0, fused = 0, heldBack = 0, levelChanged = 0, gaveUp = 0, setAfterDropout = 0, fusedAfterDropout = 0,
      fusedStale = 0;

  bool give(ExtendedKalmanFilter &ekf, const Gated &s, float z)
  {
    const Access::Gate before = s.gate(ekf);
    const uint32_t reanchors = s.reanchors(ekf), rejects = s.rejects(ekf), resets = ekf.getDiagnostics().state_resets;
    const bool used = s.update(ekf, z);
    if (ekf.getDiagnostics().state_resets != resets) return used;  // (the health net stepped in)
    const bool dropout = before.us_since_sample > (uint32_t)DROPOUT_MS * 1000u;
    if (!used) {
      heldBack += s.rejects(ekf) != rejects ? 1 : 0;
    } else if (before.us_since_sample > 3599000000u) {
      first++;  // (none before it: the clock is at the hour at which it saturates)
    } else if (s.reanchors(ekf) != reanchors) {
      (dropout ? setAfterDropout : levelChanged)++;
    } else if (dropout) {
      fusedAfterDropout++;
    } else if (before.us_since_sample > (uint32_t)s.staleMs * 1000u) {
      fusedStale++;
    } else if (before.pending && s.gate(ekf).move_chi2 >= 0.999f * MOVE_CAP * s.chi2(ekf)) {
      gaveUp++;
    } else {
      fused++;
    }
    return used;
  }

  void expectEveryPath(const Gated &s) const
  {
    EXPECT_GT(fused, 0) << s.name;
    EXPECT_GT(heldBack, 0) << s.name;
    EXPECT_GT(levelChanged, 0) << s.name;
    EXPECT_GT(gaveUp, 0) << s.name;
    EXPECT_GT(setAfterDropout, 0) << s.name;
    EXPECT_GT(fusedAfterDropout, 0) << s.name;
    if (!s.baro) EXPECT_GT(fusedStale, 0) << s.name;
  }
};

// Everything a gate can meet, as a schedule for those tests: what the sensor
// reads `ms` into a stretch of 16 s, as an offset from the truth in metres
// (NaN: it delivers nothing). Steps and jumps are 2 m for the rangefinder and
// 8 m for the barometer, the outlier is 10 m and 40 m.
//   rangefinder: an outlier at 4.0 s; a step from 4.5 to 5.5 s; jumping to
//     and fro from 6.0 to 6.8 s; silent from 9.5 to 10.1 s and back somewhere
//     else until 11.0 s; silent from 12.0 to 12.6 s and back where it was;
//     silent from 13.0 to 13.3 s
//   barometer: an outlier at 4.2 s; a step from 4.8 to 5.8 s; jumping to and
//     fro from 7.0 to 7.8 s; silent from 9.4 to 10.05 s (the rangefinder is
//     silent too by then) and back somewhere else until 11.0 s - below, where
//     the rangefinder comes back above, so that the Kalman update with it
//     does not happen to take the altitude to where the rangefinder then
//     reads; silent from 12.7 to 13.3 s (the rangefinder holds the altitude)
//     and back somewhere else until 14.5 s
constexpr int GAUNTLET_MS = 16000;

float gauntlet(const Gated &s, int ms)
{
  const float far = 2.0f * s.far;
  const auto within = [ms](int from, int to) { return ms >= from && ms < to; };
  const float toAndFro = (ms / s.periodMs) % 2 == 0 ? far : -far;
  if (s.baro) {
    if (within(9400, 10050) || within(12700, 13300)) return NaN;
    if (within(4200, 4200 + s.periodMs)) return 5.0f * far;
    if (within(4800, 5800) || within(13300, 14500)) return far;
    if (within(10050, 11000)) return -far;
    if (within(7000, 7800)) return toAndFro;
    return 0.0f;
  }
  if (within(9500, 10100) || within(12000, 12600) || within(13000, 13300)) return NaN;
  if (within(4000, 4000 + s.periodMs)) return 5.0f * far;
  if (within(4500, 5500) || within(10100, 11000)) return far;
  if (within(6000, 6800)) return toAndFro;
  return 0.0f;
}
}  // namespace

// What flies: the rangefinder gate at 5 sigma, the barometer gate at 2.6
// sigma, and the barometer noise that goes with ONE fusion per reading. In a
// hover that is "about 0.56 m for the rangefinder" and for the barometer
// "+/-1.20 m wide with the rangefinder holding the altitude and +/-1.26 m on
// the barometer alone". A step inside the gate is fused as it always was.
TEST(EKFAltitudeGateTests, DefaultGatesAreFiveSigmaForTheRangefinderAnd2p6SigmaForTheBarometer)
{
  ExtendedKalmanFilter::Config config;
  EXPECT_EQ(config.range_innovation_gate_chi2, 25.0f);
  EXPECT_EQ(config.baro_innovation_gate_chi2, 6.63f);
  EXPECT_EQ(config.range_noise_variance, 0.01f);
  EXPECT_EQ(config.baro_noise_variance, 0.21f);

  struct Case
  {
    const Gated *s;
    bool rangefinder;
    float width;  // m
  };
  for (const Case &c : {Case{&RANGE, true, 0.56f}, Case{&BARO, true, 1.20f}, Case{&BARO, false, 1.26f}}) {
    SCOPED_TRACE(std::string(c.s->name) + (c.rangefinder ? "" : " alone"));
    Hover hover(*c.s, c.rangefinder);
    hover.wait(c.s->periodMs);
    const float width = c.s->width(hover.ekf);
    EXPECT_NEAR(width, c.width, 0.02f);
    for (const float side : {1.0f, -1.0f}) {
      Hover inside = hover, outside = hover;
      EXPECT_EQ(inside.innovation(0, side * 0.999f * width), 'F');
      EXPECT_EQ(outside.innovation(0, side * 1.001f * width), 'W');
    }
  }

  // An innovation of exactly the gate is within it. With numbers that a float
  // holds exactly: the altitude 2 m and the innovation variance 1/16 m^2, so
  // that five sigma are 1.25 m
  for (const float side : {1.0f, -1.0f}) {
    Hover hover(RANGE);
    auto &ekf = hover.ekf;
    hover.wait(RANGE.periodMs);
    Access::x(ekf)(ALT_IDX, 0) = 2.0f;
    Access::P(ekf)(ALT_IDX, ALT_IDX) = 0.0625f - RANGE.noise(ekf);
    hover.gate().y_ref = 0.0f;
    ASSERT_EQ(RANGE.S(ekf), 0.0625f);
    ASSERT_EQ(RANGE.limit(ekf), 1.25f * 1.25f);
    Hover beyond = hover;
    EXPECT_EQ(give(ekf, RANGE, 2.0f + side * 1.25f), 'F');
    // (two steps of a float further it is a jump: one step of what 3.25 m resolves)
    const float justOutside = std::nextafter(std::nextafter(1.25f, 2.0f), 2.0f);
    EXPECT_EQ(give(beyond.ekf, RANGE, 2.0f + side * justOutside), 'W');
    EXPECT_EQ(beyond.gate().y_pending, side * justOutside);
  }
}

// A jump out of a quiet reading that is gone again with the next sample or
// the one after it - an outlier - never reaches the state: one sample, two in
// a row that are not in the same place, two in a row that are. The ordinary
// sample after them is fused, and the filter is then, bit for bit, the filter
// that was never given the outliers.
TEST(EKFAltitudeGateTests, OutliersOutOfAQuietReadingNeverReachTheState)
{
  for (const Gated *s : {&RANGE, &BARO}) {
    SCOPED_TRACE(s->name);
    Hover hover(*s), control(*s);
    auto &ekf = hover.ekf;
    const float far = s->far;
    const std::vector<float> offsets = {far,     0, -far, 0, 0,   far, -far, 0,    -far,
                                        3 * far, 0, 0,    far, far, 0,   -far, -far, 0};
    const std::string expected = "WFWFFWWFWWFFWWFWWF";
    uint32_t rejects = 0, streak = 0;
    for (size_t k = 0; k < offsets.size(); k++) {
      const char did = hover.reads(s->periodMs, hover.level + offsets[k]);
      EXPECT_EQ(did, expected[k]) << "sample " << k;
      control.wait(s->periodMs);
      if (offsets[k] == 0.0f) EXPECT_EQ(give(control.ekf, *s, control.level), 'F');
      streak = did == 'W' ? streak + 1 : 0;
      rejects += did == 'W' ? 1 : 0;
      EXPECT_EQ(s->streak(ekf), streak) << "sample " << k;
      EXPECT_EQ(s->rejects(ekf), rejects) << "sample " << k;
    }
    EXPECT_EQ(rejects, 10u);
    EXPECT_EQ(s->reanchors(ekf), 0u);
    expectSameImage(imageOf(control.ekf), imageOf(ekf), "after ten outliers");
  }
}

// A jump that STAYS - the reading is in the same place for 0.09 s
// (rangefinder) or 0.18 s (barometer) - is a change of level. The state is
// set from the sample that completes that time, in one step and without a
// Kalman update (give() checks the exact map): the altitude from the
// rangefinder, with the barometer bias moved the opposite way; the BIAS from
// the barometer, with a rangefinder and without one, the altitude never.
// The vertical velocity is not touched either way.
TEST(EKFAltitudeGateTests, AJumpThatStaysIsTakenUpAsANewLevelWithoutAKalmanUpdate)
{
  struct Case
  {
    const Gated *s;
    std::vector<int> gapsMs;  // between the samples of the jump
    const char *expected;
  };
  const Case cases[] = {
      {&RANGE, {}, "WWS"},                       // at its 20 Hz: the third sample of the jump
      {&RANGE, {100}, "WS"},                     // 100 ms apart: the second
      {&RANGE, {90}, "WS"},                      // 0.09 s in the same place is enough ...
      {&RANGE, {89, 50}, "WWS"},                 // ... and 1 ms less is not
      {&RANGE, {45, 44, 50}, "WWWS"},            //
      {&BARO, {}, "WWWWS"},                      // at its 21 per second: the fifth reading
      {&BARO, {45, 45, 45, 45}, "WWWWS"},        // 0.18 s in the same place is enough ...
      {&BARO, {45, 45, 45, 44, 48}, "WWWWWS"},   // ... and 1 ms less is not
      {&BARO, {180}, "WS"},                      //
      {&BARO, {179, 48}, "WWS"},                 //
  };
  for (const Case &c : cases) {
    const Gated &s = *c.s;
    for (const bool rangefinder : {true, false}) {
      if (!rangefinder && !s.baro) continue;
      for (const float step : {s.far, -s.far}) {
        SCOPED_TRACE(
            std::string(s.name) + (rangefinder ? ", " : " alone, ") + c.expected + ", step " + std::to_string(step));
        Hover hover(s, rangefinder);
        auto &ekf = hover.ekf;
        const float measure = hover.gate().move_chi2, altitude = ekf.getAltitude(), bias = ekf.getBarometerBias();
        const size_t samples = std::strlen(c.expected);

        EXPECT_EQ(hover.series(std::vector<float>(samples, step), c.gapsMs), c.expected);
        EXPECT_EQ(s.rejects(ekf), samples - 1);
        EXPECT_EQ(s.reanchors(ekf), 1u);
        EXPECT_EQ((s.baro ? RANGE : BARO).reanchors(ekf), 0u);
        if (s.baro) {
          EXPECT_NEAR(ekf.getBarometerBias(), bias + step, 0.01f);
          EXPECT_NEAR(ekf.getAltitude(), altitude, 0.005f);  // from the first sample of the jump to the last
        } else {
          EXPECT_EQ(ekf.getAltitude(), hover.level + step);
          EXPECT_NEAR(ekf.getBarometerBias(), bias - step, 0.01f);
        }
        EXPECT_NEAR(ekf.getVerticalVelocity(), 0.0f, 0.005f);
        EXPECT_EQ(ekf.getDiagnostics().state_resets, 0u);

        // The reading is as quiet as it was, at a new level: that level is
        // ordinary now, and a jump away from it - back to the old level, for
        // one - is held back
        EXPECT_EQ(hover.gate().move_chi2, measure);
        EXPECT_EQ(hover.series({step, step + s.far, step, 0.0f, step}), "FWFWF");
      }
    }
  }

  // The state that is set passes the same health net as one that is updated.
  // With a covariance that is damaged where the innovation does not show it
  // (a variance gone negative) nothing is set: the filter recovers to its last
  // good state, and the level is taken up once the reading has stayed for its
  // time again
  for (const Gated *s : {&RANGE, &BARO}) {
    SCOPED_TRACE(s->name);
    Hover hover(*s);
    auto &ekf = hover.ekf;
    const std::string heldBack(s->baro ? 4 : 2, 'W');
    ASSERT_EQ(hover.series(std::vector<float>(heldBack.size(), s->far)), heldBack);
    hover.wait(s->periodMs);
    const Matrix<float, STATE_DIM, 1> goodX = Access::xGood(ekf);
    const Matrix<float, STATE_DIM, STATE_DIM> goodP = Access::PGood(ekf);

    const uint32_t sinceRangeFused = Access::usSinceRangeFused(ekf);
    Access::P(ekf)(VELZ_IDX, VELZ_IDX) = -1.0f;
    EXPECT_FALSE(s->update(ekf, hover.level + s->far));
    EXPECT_EQ(s->reanchors(ekf), 0u);
    EXPECT_EQ(ekf.getDiagnostics().state_resets, 1u);
    EXPECT_EQ(Access::hardReinits(ekf), 0u);
    // (and a rangefinder sample that set nothing does not hold the altitude)
    EXPECT_EQ(Access::usSinceRangeFused(ekf), sinceRangeFused);
    EXPECT_EQ(0, std::memcmp(&ekf.getState()[0], &goodX[0], sizeof(float) * STATE_DIM));
    EXPECT_EQ(0, std::memcmp(&ekf.getCovariance()[0], &goodP[0], sizeof(float) * STATE_DIM * STATE_DIM));

    EXPECT_EQ(hover.series(std::vector<float>(heldBack.size() + 1, s->far)), heldBack + "S");
    EXPECT_EQ(s->reanchors(ekf), 1u);
    expectCovarianceSane(ekf, "after the level was taken up");
  }
}

// "In the same place" is within 2.6 sigma of the sample before: on this side
// of it the time for which the jump has stayed goes on, beyond it that time
// starts again and the level is confirmed one sample later
TEST(EKFAltitudeGateTests, TheSamePlaceIsWithin2p6SigmaOfTheSampleBefore)
{
  for (const Gated *s : {&RANGE, &BARO}) {
    for (const float side : {1.0f, -1.0f}) {
      SCOPED_TRACE(std::string(s->name) + (side > 0.0f ? ", further out" : ", further in"));
      Hover hover(*s);
      ASSERT_EQ(hover.reads(s->periodMs, hover.level + s->far), 'W');
      hover.wait(s->periodMs);
      const float reach = s->samePlace(hover.ekf), first = hover.gate().y_pending;
      const uint32_t periodUs = (uint32_t)s->periodMs * 1000u;

      Hover within = hover, beyond = hover;
      const float zWithin = s->prediction(hover.ekf) + first + side * 0.999f * reach;
      const float zBeyond = s->prediction(hover.ekf) + first + side * 1.001f * reach;
      EXPECT_EQ(within.reads(0, zWithin), 'W');
      EXPECT_EQ(within.gate().us_in_place, periodUs);
      EXPECT_EQ(within.gate().us_withheld, periodUs);
      EXPECT_EQ(beyond.reads(0, zBeyond), 'W');
      EXPECT_EQ(beyond.gate().us_in_place, 0u);
      EXPECT_EQ(beyond.gate().us_withheld, periodUs);

      // The reading stays where its second sample was
      const auto untilSet = [&](Hover &h, float z) {
        std::string did;
        while (did.size() < 8 && (did.empty() || did.back() != 'S')) did += h.reads(s->periodMs, z);
        return did;
      };
      EXPECT_EQ(untilSet(within, zWithin), s->baro ? "WWS" : "S");
      EXPECT_EQ(untilSet(beyond, zBeyond), s->baro ? "WWWS" : "WS");
    }
  }
}

// A sample is ORDINARY, and fused, if its innovation lies between zero and
// the innovation of the last fused sample, or within the gate of either end
// of that span. An innovation that stays large or grows from sample to sample
// because the STATE is wrong is the correction the filter needs most: it is
// fused exactly as without a gate, however far outside the gate it is. (And
// not because such a reading would not be quiet: growing by 0.45 of the gate
// per sample its mean square move stays below a quarter of the gate.)
TEST(EKFAltitudeGateTests, AnInnovationThatGrowsOrStaysLargeIsOrdinary)
{
  for (const Gated *s : {&RANGE, &BARO}) {
    for (const float side : {1.0f, -1.0f}) {
      SCOPED_TRACE(std::string(s->name) + (side > 0.0f ? ", above" : ", below"));
      Hover hover(*s);
      auto &ekf = hover.ekf;
      // Up to four and a half gate widths, and then staying there
      for (int n = 1; n <= 13; n++) {
        hover.wait(s->periodMs);
        ASSERT_LT(hover.gate().move_chi2, s->quietLimit(ekf)) << "sample " << n;
        EXPECT_EQ(hover.innovation(0, side * 0.45f * (float)std::min(n, 10) * s->width(ekf)), 'F') << "sample " << n;
      }
      EXPECT_EQ(s->rejects(ekf) + s->reanchors(ekf), 0u);

      // Both ends of the span, on both sides of the gate
      hover.wait(s->periodMs);
      ASSERT_LT(hover.gate().move_chi2, s->quietLimit(ekf));
      const float width = s->width(ekf), last = hover.gate().y_ref;
      ASSERT_GT(side * last, 4.0f * width);
      struct Probe
      {
        float y;
        char expected;
      };
      const Probe probes[] = {
          {0.0f, 'F'},
          {0.5f * last, 'F'},
          {last, 'F'},
          {last + side * 0.999f * width, 'F'},
          {last + side * 1.001f * width, 'W'},
          {-side * 0.999f * width, 'F'},
          {-side * 1.001f * width, 'W'},
      };
      for (const Probe &p : probes) {
        Hover probe = hover;
        EXPECT_EQ(probe.innovation(0, p.y), p.expected) << "innovation " << p.y << " after " << last;
      }
    }
  }
}

// The gate acts only on a QUIET reading. In a reading that scatters, a jump
// means nothing, and holding back the samples that happen to lie far out
// would only bias the rest: every sample is fused exactly as the filter
// without a gate fuses it. Here the sensor comes back from a dropout over
// something that scatters by as much as the jumps that are held back in a
// quiet reading (sigma 1 m for the rangefinder, 4 m for the barometer).
TEST(EKFAltitudeGateTests, AReadingThatScattersIsFusedExactlyAsWithoutAGate)
{
  for (const Gated *s : {&RANGE, &BARO}) {
    SCOPED_TRACE(s->name);
    Hover hover(*s);
    auto &ekf = hover.ekf;
    std::mt19937 rng(s->baro ? 52 : 51);
    std::normal_distribution<float> scatter(0.0f, s->far);
    ASSERT_EQ(hover.innovation(DROPOUT_MS + 100, 0.0f), 'F');

    const int samples = 300;
    int fused = 0, jumps = 0;
    for (int n = 0; n < samples; n++) {
      hover.wait(s->periodMs);
      const float z = hover.level + scatter(rng), y = z - s->prediction(ekf);
      const float last = hover.gate().y_ref, width = s->width(ekf);
      // (a jump by the header's rule: beyond the gate of both ends of the
      // span from zero to the last fused innovation)
      if (y > std::max(last, 0.0f) + width || y < std::min(last, 0.0f) - width) jumps++;
      fused += give(ekf, *s, z) == 'F' ? 1 : 0;
    }
    EXPECT_EQ(fused, samples);
    EXPECT_GT(jumps, samples / 4);  // (each of them held back if the reading were quiet)
    EXPECT_EQ(s->rejects(ekf) + s->reanchors(ekf), 0u);
    EXPECT_EQ(ekf.getDiagnostics().state_resets, 0u);
  }
}

// How quiet a reading is: "the mean square of its moves from one fused sample
// to the next (a running mean over about 16 samples, each move in units of
// the innovation variance of its sample)", one move counting for at most four
// gates. Quiet is below a quarter of the gate. After a dropout the measure
// starts at twice that, and the reading has to show that it is quiet before
// the gate acts on it again.
TEST(EKFAltitudeGateTests, QuietIsARunningMeanSquareOfTheMovesBetweenFusedSamples)
{
  for (const Gated *s : {&RANGE, &BARO}) {
    SCOPED_TRACE(s->name);
    // Both sides of a quarter of the gate, with the measure set by hand: a
    // jump is held back below it and fused above it - and at it: quiet is
    // BELOW a quarter of the gate (which a float holds exactly)
    for (const float fraction : {0.999f, 1.0f, 1.001f}) {
      Hover hover(*s);
      hover.wait(s->periodMs);
      hover.gate().move_chi2 = fraction * s->quietLimit(hover.ekf);
      EXPECT_EQ(hover.innovation(0, s->far), fraction < 1.0f ? 'W' : 'F') << fraction;
    }

    // The first sample after a dropout sets the measure to twice the limit
    Hover hover(*s);
    auto &ekf = hover.ekf;
    const double gate = s->chi2(ekf);
    hover.wait(DROPOUT_MS + 1);
    ASSERT_EQ(hover.innovation(0, 0.02f), 'F');
    EXPECT_FLOAT_EQ(hover.gate().move_chi2, AFTER_DROPOUT * s->quietLimit(ekf));

    // From there, sample by sample against the rule kept here. Innovations in
    // gate widths: moves of nothing, of less than two gate widths, and of
    // more, which count as two. (Every one of them is fused: ordinary, or a
    // jump in a reading that is not quiet.) The innovation variance is not
    // the same from one of these samples to the next - right after the
    // dropout it comes down, and the gaps between the samples differ - and
    // each move counts in units of the variance of ITS sample.
    double mean = hover.gate().move_chi2, uncapped = mean, last = hover.gate().y_ref, smallestS = 1e9, largestS = 0.0;
    const float widths[] = {0.0f, 3.0f, 3.0f, -0.5f, 1.2f, 1.0f, -2.9f, 2.0f, 0.3f, 0.0f, 0.0f, 1.5f};
    for (size_t k = 0; k < sizeof(widths) / sizeof(widths[0]); k++) {
      hover.wait(k % 3 == 2 ? 5 * s->periodMs : s->periodMs);
      const double S = s->S(ekf);
      smallestS = std::min(smallestS, S);
      largestS = std::max(largestS, S);
      ASSERT_EQ(hover.innovation(0, widths[k] * s->width(ekf)), 'F') << widths[k];
      const double moved = hover.gate().y_ref - last;
      mean += (std::min(moved * moved / S, MOVE_CAP * gate) - mean) / QUIET_SAMPLES;
      uncapped += (moved * moved / S - uncapped) / QUIET_SAMPLES;
      last = hover.gate().y_ref;
      EXPECT_NEAR(hover.gate().move_chi2, mean, 1e-5 * mean) << widths[k];
    }
    // (the moves of more than two gate widths did count as two, and it shows)
    EXPECT_GT(uncapped, 1.5 * mean);
    EXPECT_GT(mean, gate);
    // (and the rangefinder's variance did differ, by a quarter; the
    // barometer's hardly does while the rangefinder holds the altitude)
    if (!s->baro) EXPECT_GT(largestS, 1.2 * smallestS);
  }
}

// The measure of quiet is in units of the innovation variance, like the gate
// itself. The same moves in gate widths are therefore as quiet, or as
// restless, whatever the noise of the sensor is set to - in metres they are
// three times as long with nine times the noise - and whether or not the
// variance is the same from one sample to the next.
TEST(EKFAltitudeGateTests, TheSameMovesInGateWidthsAreAsQuietWhateverTheInnovationVariance)
{
  // Moves in gate widths, each one back towards zero from where the one
  // before it went. Six of 0.9 take the measure from nothing to 0.26 gates
  // (quiet is below 0.25). Out and back by 2.5 then - jumps, which are fused
  // because the reading is not quiet, and which count as two gate widths
  // each - take it to 0.71, and seventeen samples that do not move bring it
  // down to 0.24.
  std::vector<float> moves(6, 0.9f);
  moves.insert(moves.end(), 2, 2.5f);
  moves.insert(moves.end(), 17, 0.0f);
  // What a jump meets before each of them and after the last: it is held back
  // (W) while the reading is quiet and fused (F) while it is not
  const std::string expected = std::string(6, 'W') + std::string(19, 'F') + "W";

  ExtendedKalmanFilter::Config ninefold;
  ninefold.range_noise_variance *= 9.0f;
  ninefold.baro_noise_variance *= 9.0f;
  const Settled noisy(true, ninefold);
  enum Noise { AS_CONFIGURED, NINEFOLD, BY_TURNS };

  for (const Gated *s : {&RANGE, &BARO}) {
    for (const Noise noise : {AS_CONFIGURED, NINEFOLD, BY_TURNS}) {
      SCOPED_TRACE(std::string(s->name) + (noise == AS_CONFIGURED ? "" : noise == NINEFOLD ? ", nine times the noise"
                                                                                           : ", noise by turns"));
      Hover hover = noise == NINEFOLD ? Hover(*s, noisy, true) : Hover(*s);
      auto &ekf = hover.ekf;
      const float gate = s->chi2(ekf), configured = s->noise(ekf);
      // By turns: the noise that the filter uses (it takes it from its
      // configuration when it is constructed) is changed between the samples,
      // so that the innovation variance of one sample is several times that
      // of another - for each pair of moves out and back, then from each
      // sample to the next
      const auto setNoise = [&](float variance) {
        (s->baro ? Access::config(ekf).baro_noise_variance : Access::config(ekf).range_noise_variance) = variance;
        (s->baro ? Access::baroNoise(ekf) : Access::rangeNoise(ekf)) = variance;
      };

      double q = hover.gate().move_chi2 / gate;  // the measure in gates, by the rule
      float narrowest = 1e9f, widest = 0.0f;
      std::string did;
      for (size_t k = 0; k <= moves.size(); k++) {
        hover.wait(s->periodMs);
        if (noise == BY_TURNS) setNoise((k < 8 ? (k / 2) % 2 == 1 : k % 2 == 1) ? 9.0f * configured : configured);
        const float width = s->width(ekf), last = hover.gate().y_ref;
        narrowest = std::min(narrowest, width);
        widest = std::max(widest, width);

        // A jump, ten gate widths beyond zero
        Hover probe = hover;
        did += probe.innovation(0, (last > 0.0f ? -10.0f : 10.0f) * width);
        if (k == moves.size()) break;

        const float y = last == 0.0f ? moves[k] * width : last - std::copysign(moves[k] * width, last);
        ASSERT_EQ(hover.innovation(0, y), 'F') << "move " << k;
        q += (std::min((double)moves[k] * moves[k], (double)MOVE_CAP) - q) / QUIET_SAMPLES;
        EXPECT_NEAR(hover.gate().move_chi2, q * gate, 1e-5 * q * gate) << "move " << k;
      }
      EXPECT_EQ(did, expected);
      EXPECT_NEAR(q, 0.238, 0.001);
      EXPECT_EQ(s->rejects(ekf) + s->reanchors(ekf), 0u);
      // (The gate in metres: as wide as in any hover, 2.8 to 3 times as wide,
      // or both in one run)
      const float hoverWidth = s->baro ? 1.20f : 0.57f;
      if (noise != NINEFOLD) EXPECT_NEAR(narrowest, hoverWidth, 0.02f);
      if (noise == AS_CONFIGURED) EXPECT_NEAR(widest, hoverWidth, 0.02f);
      if (noise == NINEFOLD) EXPECT_GT(narrowest, 2.7f * hoverWidth);
      if (noise == BY_TURNS) EXPECT_GT(widest, 2.6f * hoverWidth);
    }
  }
}

// A reading that keeps jumping without staying anywhere is no outlier,
// whatever else it is. Samples are held back for 0.28 s (rangefinder) or
// 0.5 s (barometer) at most; the sample that comes then is fused, and so are
// the jumps after it, until the reading has been quiet again for about 2 s.
TEST(EKFAltitudeGateTests, AReadingThatKeepsJumpingIsFusedOnceItHasBeenHeldBackLongEnough)
{
  struct Case
  {
    const Gated *s;
    std::vector<int> gapsMs;  // between the samples (none: at the sensor's rate)
    const char *expected;
  };
  const Case cases[] = {
      {&RANGE, {}, "WWWWWWF"},                   // at 20 Hz: six in 0.25 s, the seventh comes at 0.3 s
      {&RANGE, {100, 100, 80}, "WWWF"},          // 0.28 s exactly ...
      {&RANGE, {100, 100, 79, 50}, "WWWWF"},     // ... and 1 ms less
      {&BARO, {}, "WWWWWWWWWWWF"},               // at 21 per second: eleven in 0.48 s, the twelfth comes at 0.528 s
      {&BARO, {125, 125, 125, 125}, "WWWWF"},    // 0.5 s exactly ...
      {&BARO, {125, 125, 125, 124, 48}, "WWWWWF"},  // ... and 1 ms less
  };
  for (const Case &c : cases) {
    const Gated &s = *c.s;
    SCOPED_TRACE(std::string(s.name) + ", " + c.expected);
    Hover hover(s);
    auto &ekf = hover.ekf;
    const size_t samples = std::strlen(c.expected);

    // To and fro by twice the size of a jump: it stays nowhere
    std::string did;
    for (size_t k = 0; k < samples; k++) {
      hover.wait(k == 0 || k > c.gapsMs.size() ? s.periodMs : c.gapsMs[k - 1]);
      did += give(ekf, s, hover.level + (k % 2 == 0 ? s.far : -s.far));
    }
    EXPECT_EQ(did, c.expected);
    EXPECT_EQ(s.rejects(ekf), samples - 1);
    EXPECT_EQ(s.reanchors(ekf), 0u);

    // From here on the reading counts as not quiet (the measure of that is
    // set to four gates), and the jumps that follow are fused as they come
    EXPECT_FLOAT_EQ(hover.gate().move_chi2, MOVE_CAP * s.chi2(ekf));
    EXPECT_EQ(hover.series({s.far, -s.far, 2 * s.far, 0, -s.far, s.far, 0, 3 * s.far}), "FFFFFFFF");
    EXPECT_EQ(s.rejects(ekf), samples - 1);

    if (c.gapsMs.empty()) {
      // ... until it has been quiet for about 2 s: 44 samples, 2.2 s of the
      // rangefinder's and 2.1 s of the barometer's (four gates are sixteen
      // quiet limits, and the mean over 16 samples takes 43 to come down by
      // that much)
      const int quiet = quietSamplesUntilTheGateActs(hover);
      EXPECT_NEAR(quiet, 44, 1);
    }
    EXPECT_EQ(s.reanchors(ekf), 0u);
    EXPECT_EQ(ekf.getDiagnostics().state_resets, 0u);
  }

  // A reading that jumps about and then does stay somewhere is a new level
  // after all - also when the sample that completes its time in the same
  // place is the one with which the time for holding back is up
  for (const Gated *s : {&RANGE, &BARO}) {
    SCOPED_TRACE(s->name);
    Hover hover(*s);
    const float far = s->far;
    const std::vector<float> offsets =
        s->baro ? std::vector<float>{far, -far, far, -far, far, -far, far, -far, -far, -far, -far, -far}
                : std::vector<float>{far, -far, far, -far, far, far, far};
    EXPECT_EQ(hover.series(offsets), s->baro ? "WWWWWWWWWWWS" : "WWWWWWS");
    EXPECT_EQ(s->reanchors(hover.ekf), 1u);
  }
}

// At the rangefinder's 20 Hz it is the sample that comes 0.30 s after the
// first one held back that is fused: "six samples ... held back at most, and
// a state that has then been without the rangefinder for 0.35 s". That does
// not hang on the jitter of the sample times. (It would with a limit of
// 0.30 s itself: six intervals of 49.9 ms fall short of that, and the eighth
// sample would be the one.) With the limit at 0.28 s any sample period from
// 46.7 to 55.9 ms gives the same; beyond that it is one sample more or less.
TEST(EKFAltitudeGateTests, SeventhRangeSampleOfAReadingThatKeepsJumpingIsFusedWhateverTheJitter)
{
  const Gated &s = RANGE;
  struct Case
  {
    int periodUs;
    const char *expected;
  };
  const Case cases[] = {{49900, "WWWWWWF"}, {50000, "WWWWWWF"},  {50100, "WWWWWWF"}, {46700, "WWWWWWF"},
                        {55900, "WWWWWWF"}, {46600, "WWWWWWWF"}, {56100, "WWWWWF"}};
  for (const Case &c : cases) {
    SCOPED_TRACE("samples " + std::to_string(c.periodUs) + " us apart");
    Hover hover(s);
    auto &ekf = hover.ekf;
    // The loop runs that much faster or slower: 50 cycles from one sample to
    // the next as before, and the filter's clocks count what predict() is
    // given
    hover.rig.dt = (float)c.periodUs * 1e-6f / RIG_RANGE_EVERY;
    const size_t samples = std::strlen(c.expected);
    std::string did;
    for (size_t k = 0; k < samples; k++) {
      hover.wait(RIG_RANGE_EVERY);
      ASSERT_EQ(hover.gate().us_since_sample, (uint32_t)c.periodUs);
      if (k + 1 == samples) EXPECT_EQ(Access::usSinceRangeFused(ekf), (uint32_t)(samples * c.periodUs));
      did += give(ekf, s, hover.level + (k % 2 == 0 ? s.far : -s.far));  // to and fro: it stays nowhere
      if (did.back() == 'W') EXPECT_EQ(hover.gate().us_withheld, (uint32_t)(k * c.periodUs));
    }
    EXPECT_EQ(did, c.expected);
    EXPECT_EQ(s.rejects(ekf), samples - 1);
    EXPECT_EQ(s.reanchors(ekf), 0u);
    EXPECT_FLOAT_EQ(hover.gate().move_chi2, MOVE_CAP * s.chi2(ekf));
  }
}

// Rangefinder samples more than 0.275 s apart say nothing about each other:
// the later one is fused as it is - a Kalman update, however far it is from
// the prediction - and whatever was being held back before the gap is void.
// Nothing is learnt from it about how quiet the reading is.
TEST(EKFAltitudeGateTests, RangeSamplesMoreThan275msApartAreNotJudgedAgainstEachOther)
{
  const Gated &s = RANGE;
  struct Case
  {
    int gapMs;
    char expected;
  };
  for (const Case &c : {Case{275, 'W'}, Case{276, 'F'}, Case{DROPOUT_MS, 'F'}}) {
    SCOPED_TRACE("gap " + std::to_string(c.gapMs) + " ms");
    for (const float side : {1.0f, -1.0f}) {
      Hover hover(s);
      hover.wait(c.gapMs);
      const float measure = hover.gate().move_chi2;
      EXPECT_EQ(hover.innovation(0, side * s.far), c.expected);  // 1 m off: a jump, if it is judged
      EXPECT_EQ(hover.gate().move_chi2, measure);
      EXPECT_EQ(s.reanchors(hover.ekf), 0u);
    }
  }

  // Two samples of a jump are being held back when the gap comes
  Hover hover(s);
  ASSERT_EQ(hover.series({s.far, -s.far}), "WW");
  ASSERT_EQ(hover.gate().us_withheld, 50000u);
  // 0.276 s later the reading is still where the second one was. Judged, that
  // would be a jump that has stayed; it is fused as it is
  EXPECT_EQ(hover.reads(276, hover.level - s.far), 'F');
  EXPECT_EQ(s.rejects(hover.ekf), 2u);
  EXPECT_EQ(s.reanchors(hover.ekf), 0u);
  {
    // Its innovation is the reference from here (give() checks that), so the
    // samples that follow in the same place are ordinary: their innovations
    // lie between that one and zero
    Hover staying = hover;
    EXPECT_EQ(staying.series({-s.far, -s.far, -s.far}), "FFF");
    EXPECT_EQ(s.rejects(staying.ekf), 2u);
  }
  // A new jump is a new one. It is held back from its own first sample, for
  // its own six samples (the two from before the gap are forgotten)
  std::string did;
  for (int k = 0; k < 7; k++) did += hover.innovation(s.periodMs, (k % 2 == 0 ? 3.0f : -3.0f) * s.far);
  EXPECT_EQ(did, "WWWWWWF");
}

// After a dropout (no valid sample for more than 0.5 s) the state has run
// without the rangefinder. A first sample that is more than 2.6 sigma from
// the prediction sets the altitude at once, without a Kalman update and so
// without a kick to the vertical velocity (give() checks the exact map); a
// nearer one is an ordinary update. Either way the reading then has to show
// that it is quiet before the gate acts on it. (What the sensor delivers
// meanwhile and the filter refuses is no sample: the dropout goes on.)
TEST(EKFAltitudeGateTests, FirstRangeSampleAfterADropoutSetsTheAltitudeIfItIsAwayFromThePrediction)
{
  const Gated &s = RANGE;
  struct Case
  {
    int silentMs;
    float reaches;  // innovation of the sample, in units of 2.6 sigma
    char expected;
  };
  const Case cases[] = {
      {DROPOUT_MS, 3.0f, 'F'},  // 0.5 s is not a dropout yet (but more than 0.275 s: fused as it is)
      {DROPOUT_MS + 1, 3.0f, 'S'},
      {DROPOUT_MS + 1, -3.0f, 'S'},
      {DROPOUT_MS + 1, 1.001f, 'S'},
      {DROPOUT_MS + 1, 0.999f, 'F'},
      {DROPOUT_MS + 1, -1.001f, 'S'},
      {DROPOUT_MS + 1, -0.999f, 'F'},
      {3000, 1.001f, 'S'},
      {3000, 0.999f, 'F'},
  };
  for (const Case &c : cases) {
    for (const bool rubbish : {false, true}) {
      SCOPED_TRACE(
          std::string(rubbish ? "refused samples only" : "silent") + " for " + std::to_string(c.silentMs) +
          " ms, then " + std::to_string(c.reaches) + " x 2.6 sigma");
      Hover hover(s);
      auto &ekf = hover.ekf;
      hover.silent(c.silentMs, rubbish);
      const float measure = hover.gate().move_chi2;
      const float z = s.prediction(ekf) + c.reaches * s.samePlace(ekf);

      EXPECT_EQ(give(ekf, s, z), c.expected);
      if (c.expected == 'S') EXPECT_EQ(ekf.getAltitude(), z);
      EXPECT_EQ(s.rejects(ekf), 0u);
      if (c.silentMs > DROPOUT_MS) {
        EXPECT_FLOAT_EQ(hover.gate().move_chi2, AFTER_DROPOUT * s.quietLimit(ekf));
        // The first sample is believed as it is. If it was an outlier, the
        // samples after it bring the altitude back by ordinary updates: a
        // jump right after a dropout is not held back
        EXPECT_EQ(hover.series({0.0f, s.far, -s.far, 0.0f}), "FFFF");
        EXPECT_EQ(s.rejects(ekf), 0u);
      } else {
        EXPECT_EQ(hover.gate().move_chi2, measure);
      }
      EXPECT_EQ(s.reanchors(ekf), c.expected == 'S' ? 1u : 0u);
      EXPECT_EQ(BARO.reanchors(ekf), 0u);
    }
  }
}

// The barometer after a dropout. If a rangefinder sample was fused within the
// last 0.5 s the rangefinder holds the altitude, and a first reading that is
// more than 2.6 sigma from the prediction sets the barometer BIAS (the
// altitude and the vertical velocity are not touched: give() checks the exact
// map). Otherwise nothing says whether the altitude or the pressure moved
// meanwhile, and the reading is fused as an ordinary Kalman update - bit for
// bit what the filter without a gate does. The altitude is never SET from a
// barometer reading.
TEST(EKFAltitudeGateTests, FirstBaroSampleAfterADropoutSetsTheBiasOnlyWhileTheRangefinderHoldsTheAltitude)
{
  const Gated &s = BARO;
  struct Case
  {
    bool rangefinder;
    int silentMs;
    float reaches;  // innovation of the sample, in units of 2.6 sigma
    char expected;
  };
  const Case cases[] = {
      {true, DROPOUT_MS, 3.0f, 'W'},  // 0.5 s is not a dropout yet: a jump out of a quiet reading
      {true, DROPOUT_MS + 1, 3.0f, 'S'},
      {true, DROPOUT_MS + 1, -3.0f, 'S'},
      {true, DROPOUT_MS + 1, 1.001f, 'S'},
      {true, DROPOUT_MS + 1, 0.999f, 'F'},
      {true, DROPOUT_MS + 1, -1.001f, 'S'},
      {true, DROPOUT_MS + 1, -0.999f, 'F'},
      {true, 3000, 3.0f, 'S'},
      {false, DROPOUT_MS, 3.0f, 'W'},
      {false, DROPOUT_MS + 1, 3.0f, 'F'},
      {false, DROPOUT_MS + 1, -3.0f, 'F'},
      {false, DROPOUT_MS + 1, 1.001f, 'F'},
      {false, DROPOUT_MS + 1, 0.999f, 'F'},
      {false, 3000, 20.0f, 'F'},
  };
  for (const Case &c : cases) {
    for (const bool rubbish : {false, true}) {  // (readings that are refused meanwhile are no samples)
      SCOPED_TRACE(
          std::string(c.rangefinder ? "with the rangefinder, " : "barometer alone, ") +
          (rubbish ? "refused readings only" : "silent") + " for " + std::to_string(c.silentMs) + " ms, then " +
          std::to_string(c.reaches) + " x 2.6 sigma");
      Hover hover(s, c.rangefinder);
      auto &ekf = hover.ekf;
      hover.silent(c.silentMs, rubbish);
      const float measure = hover.gate().move_chi2, altitude = ekf.getAltitude();
      const float z = s.prediction(ekf) + c.reaches * s.samePlace(ekf);

      EXPECT_EQ(give(ekf, s, z), c.expected);
      if (c.expected == 'S') EXPECT_EQ(ekf.getAltitude(), altitude);
      if (c.silentMs > DROPOUT_MS) {
        EXPECT_FLOAT_EQ(hover.gate().move_chi2, AFTER_DROPOUT * s.quietLimit(ekf));
        EXPECT_EQ(hover.series({0.0f, s.far, -s.far, 0.0f}), "FFFF");  // (not quiet yet: nothing is held back)
        EXPECT_EQ(s.rejects(ekf), 0u);
      } else {
        EXPECT_EQ(hover.gate().move_chi2, measure);
      }
      EXPECT_EQ(s.reanchors(ekf), c.expected == 'S' ? 1u : 0u);
      EXPECT_EQ(RANGE.reanchors(ekf), 0u);
    }
  }

  // Both sides of "the rangefinder holds the altitude": its last sample was
  // fused 0.5 s before the barometer reading, or 1 ms more than that
  for (const int agoMs : {RANGE_HOLDS_MS, RANGE_HOLDS_MS + 1}) {
    for (const bool heldBackSince : {false, true}) {
      SCOPED_TRACE(
          "rangefinder fused " + std::to_string(agoMs) + " ms ago" +
          (heldBackSince ? ", two of its samples held back since" : ""));
      Hover hover(s);
      auto &ekf = hover.ekf;
      hover.rig.rangeValid = false;  // the rangefinder is fed by hand as well from here
      hover.wait(10);
      ASSERT_EQ(give(ekf, RANGE, hover.rig.range), 'F');
      if (heldBackSince) {
        // A sample that is held back is not a fused one: it does not hold
        // the altitude
        hover.wait(250);
        ASSERT_EQ(give(ekf, RANGE, hover.rig.range + RANGE.far), 'W');
        hover.wait(249);
        ASSERT_EQ(give(ekf, RANGE, hover.rig.range - RANGE.far), 'W');
        hover.wait(agoMs - 499);
      } else {
        hover.wait(agoMs);
      }
      ASSERT_EQ(Access::usSinceRangeFused(ekf), (uint32_t)agoMs * 1000u);
      EXPECT_EQ(hover.innovation(0, 3.0f * s.samePlace(ekf)), agoMs <= RANGE_HOLDS_MS ? 'S' : 'F');
    }
  }
}

// The very first sample of each sensor after boot is a first sample after a
// dropout. Rangefinder: 2.6 sigma of the boot covariance are 2.59 m; nearer
// than that it is an ordinary update, beyond it the altitude is set.
// Barometer: its bias is set only if the rangefinder has been fused before
// it; in the firmware's first cycle (barometer first) and without a
// rangefinder it is an ordinary update however far the reading is.
TEST(EKFAltitudeGateTests, FirstSampleAfterBootIsAFirstSampleAfterADropout)
{
  ExtendedKalmanFilter::Config config;
  for (const float reaches : {0.999f, 1.001f, -0.999f, -1.001f}) {
    SCOPED_TRACE(std::to_string(reaches) + " x 2.6 sigma");
    const char expected = std::fabs(reaches) > 1.0f ? 'S' : 'F';
    ExtendedKalmanFilter ekf(config);
    ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);
    const float reach = RANGE.samePlace(ekf);
    EXPECT_NEAR(reach, 2.59f, 0.01f);
    EXPECT_EQ(give(ekf, RANGE, reaches * reach), expected);
    EXPECT_FLOAT_EQ(Access::rangeGate(ekf).move_chi2, AFTER_DROPOUT * RANGE.quietLimit(ekf));
    EXPECT_EQ(RANGE.reanchors(ekf), expected == 'S' ? 1u : 0u);

    // ... and now the rangefinder holds the altitude
    EXPECT_EQ(give(ekf, BARO, BARO.prediction(ekf) + reaches * BARO.samePlace(ekf)), expected);
    EXPECT_FLOAT_EQ(Access::baroGate(ekf).move_chi2, AFTER_DROPOUT * BARO.quietLimit(ekf));
    EXPECT_EQ(BARO.reanchors(ekf), expected == 'S' ? 1u : 0u);
    EXPECT_EQ(RANGE.rejects(ekf) + BARO.rejects(ekf), 0u);
    expectCovarianceSane(ekf, "after the first two samples");
  }
  for (const float z : {0.5f, 50.0f, -50.0f}) {
    SCOPED_TRACE("barometer first, reading " + std::to_string(z));
    ExtendedKalmanFilter ekf(config);
    ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);
    EXPECT_EQ(give(ekf, BARO, z), 'F');
    EXPECT_FLOAT_EQ(Access::baroGate(ekf).move_chi2, AFTER_DROPOUT * BARO.quietLimit(ekf));
    EXPECT_EQ(BARO.reanchors(ekf) + BARO.rejects(ekf), 0u);
  }
}

// After a dropout, and after boot, the reading has to show that it is quiet
// before the gate acts on it again: "11 to 13 samples, 0.55 to 0.65 s at the
// rangefinder's 20 Hz". The measure starts at two quiet limits, and the mean
// over 16 samples halves in 11 - however uncertain the state had become by
// the first sample back. The innovation variance of that sample is up to 16
// times (after boot 19 times) that of the samples after it, and the measure
// is in units of the variance of each sample, not in metres.
TEST(EKFAltitudeGateTests, GateActsAgainElevenQuietSamplesAfterADropoutOrBoot)
{
  struct Case
  {
    const Gated *s;
    bool rangefinder;
    int silentMs;
    float variance;  // of the first sample back: at least this many times that of the next one
  };
  const Case cases[] = {
      {&RANGE, true, DROPOUT_MS + 1, 1.4f}, {&RANGE, true, 1000, 2.0f}, {&RANGE, true, 5000, 2.6f},
      {&BARO, true, DROPOUT_MS + 1, 1.0f},  {&BARO, true, 5000, 1.0f},  {&BARO, false, DROPOUT_MS + 1, 1.0f},
      {&BARO, false, 2000, 2.2f},           {&BARO, false, 5000, 12.0f},
  };
  for (const Case &c : cases) {
    const Gated &s = *c.s;
    SCOPED_TRACE(std::string(s.name) + (c.rangefinder ? "" : " alone") + ", silent for " +
                 std::to_string(c.silentMs) + " ms");
    // The first sample back is where the state expects it ...
    {
      Hover hover(s, c.rangefinder);
      hover.wait(c.silentMs);
      const float firstS = s.S(hover.ekf);
      ASSERT_EQ(hover.innovation(0, 0.0f), 'F');
      EXPECT_FLOAT_EQ(hover.gate().move_chi2, AFTER_DROPOUT * s.quietLimit(hover.ekf));
      Hover next = hover;
      next.wait(s.periodMs);
      EXPECT_GT(firstS, c.variance * s.S(next.ekf));
      EXPECT_EQ(quietSamplesUntilTheGateActs(hover), 11);
    }
    // ... or the sensor reads something else from then on, just less than 2.6
    // sigma away: the sample is fused, and the correction that it makes is
    // one move from it to the next sample. That counts for four gates at
    // most, like any move: 18 samples then, and fewer where the state had
    // not become that uncertain.
    for (const float side : {1.0f, -1.0f}) {
      Hover hover(s, c.rangefinder);
      hover.wait(c.silentMs);
      const float reading = s.prediction(hover.ekf) + side * 0.99f * s.samePlace(hover.ekf);
      ASSERT_EQ(hover.reads(0, reading), 'F');
      const int samples = quietSamplesUntilTheGateActs(hover, 0, reading);
      EXPECT_GE(samples, 11);
      EXPECT_LE(samples, 18);
      if (!c.rangefinder && c.silentMs == 5000) EXPECT_EQ(samples, 18);
    }
  }

  // After boot, in a hover at 1 m with the reading the same every time: at
  // the sensor's rate, and with its samples 0.15 s apart (in samples that is
  // the same; it is three times as long)
  for (const Gated *s : {&RANGE, &BARO}) {
    for (const bool rangefinder : {true, false}) {
      if (!s->baro && !rangefinder) continue;
      for (const int everyMs : {s->periodMs, 150}) {
        SCOPED_TRACE(std::string(s->name) + (rangefinder ? "" : " alone") + " after boot, every " +
                     std::to_string(everyMs) + " ms");
        const Settled boot(rangefinder, ExtendedKalmanFilter::Config(), 0.0f);
        Hover hover(*s, boot, false);
        hover.wait(everyMs);
        const float firstS = s->S(hover.ekf);
        ASSERT_EQ(hover.reads(0, hover.level), 'F');
        EXPECT_FLOAT_EQ(hover.gate().move_chi2, AFTER_DROPOUT * s->quietLimit(hover.ekf));
        Hover next = hover;
        next.wait(everyMs);
        EXPECT_GT(firstS, (s->baro ? rangefinder ? 1.8f : 4.0f : 15.0f) * s->S(next.ekf));
        const int samples = quietSamplesUntilTheGateActs(hover, everyMs, hover.level);
        EXPECT_GE(samples, 11);
        EXPECT_LE(samples, 13);
      }
    }
  }

  // Switched on where the rangefinder reads 2.5 m, which is just less than
  // 2.6 sigma of the boot covariance from the altitude that the filter starts
  // with: the one move of the correction again, 18 samples (0.9 s)
  {
    const Settled boot(true, ExtendedKalmanFilter::Config(), 0.0f);
    Hover hover(RANGE, boot, false);
    hover.rig.baroValid = false;
    hover.wait(1);
    ASSERT_EQ(hover.reads(0, 2.5f), 'F');
    EXPECT_EQ(quietSamplesUntilTheGateActs(hover, 0, 2.5f), 18);
  }
}

// What a gate remembers belongs to the state it was measured against. A hard
// re-initialisation replaces that state, and a recovery that finds a gate's
// own values damaged starts the gate over: the next sample of the sensor is a
// first sample again, taken up at once if it is away from the prediction.
TEST(EKFAltitudeGateTests, HardReinitAndARepairedGateMakeTheNextSampleAFirstSample)
{
  const auto expectStartedOver = [](ExtendedKalmanFilter &ekf, const Gated &s) {
    const Access::Gate &gate = s.gate(ekf);
    EXPECT_EQ(gate.y_ref, 0.0f) << s.name;
    EXPECT_EQ(gate.y_pending, 0.0f) << s.name;
    EXPECT_FALSE(gate.pending) << s.name;
    EXPECT_EQ(gate.us_in_place, 0u) << s.name;
    EXPECT_EQ(gate.us_withheld, 0u) << s.name;
    EXPECT_EQ(gate.move_chi2, 0.0f) << s.name;
    EXPECT_GT(gate.us_since_sample, 3599000000u) << s.name;  // "none yet" (the hour at which the clocks saturate)
    EXPECT_EQ(s.streak(ekf), 0u) << s.name;
  };
  {
    // Hard re-initialisation, with a jump of either sensor being held back:
    // the altitude is lost in the state and in the last good state
    Hover hover(RANGE);
    auto &ekf = hover.ekf;
    ASSERT_EQ(hover.series({RANGE.far, RANGE.far}), "WW");
    ASSERT_EQ(give(ekf, BARO, BARO.prediction(ekf) + BARO.far), 'W');
    ASSERT_EQ(BARO.streak(ekf), 1u);
    Access::xGood(ekf)(ALT_IDX, 0) = NaN;
    Access::P(ekf)(ALT_IDX, ALT_IDX) = NaN;
    EXPECT_FALSE(ekf.updateBarometer(hover.rig.alt + hover.rig.baroBias));
    ASSERT_EQ(Access::hardReinits(ekf), 1u);
    expectStartedOver(ekf, RANGE);
    expectStartedOver(ekf, BARO);
    // Nor does anything hold the altitude any more (a rangefinder sample was
    // fused 0.1 s ago, into a state that is gone): a first barometer reading
    // far away is fused, which moves the altitude as well. It is not put into
    // the barometer bias alone.
    EXPECT_GT(Access::usSinceRangeFused(ekf), 3599000000u);
    {
      ExtendedKalmanFilter baroFirst = ekf;
      EXPECT_EQ(give(baroFirst, BARO, BARO.prediction(baroFirst) + 20.0f), 'F');
      EXPECT_GT(baroFirst.getAltitude(), ekf.getAltitude() + 1.0f);
    }

    // The third sample of the jump is not that any more. It is a first
    // sample, 1 m from an altitude that is known to 1 m (boot variance): an
    // ordinary update. One that is 3 m away sets the altitude.
    ASSERT_NEAR(RANGE.samePlace(ekf), 2.59f, 0.01f);
    {
      ExtendedKalmanFilter third = ekf;
      EXPECT_EQ(give(third, RANGE, hover.level + RANGE.far), 'F');
    }
    EXPECT_EQ(give(ekf, RANGE, hover.level + 3.0f), 'S');
    EXPECT_EQ(RANGE.rejects(ekf), 2u);
    // Barometer: the rangefinder holds the altitude now, so the bias takes a
    // reading that is 20 m off
    EXPECT_EQ(give(ekf, BARO, BARO.prediction(ekf) + 20.0f), 'S');
    EXPECT_EQ(ekf.getAltitude(), hover.level + 3.0f);
    expectCovarianceSane(ekf, "after both re-anchors");
  }

  // An ordinary recovery (not a hard one) that finds a gate's own values
  // damaged, a jump being held back at the time
  struct Damage
  {
    const char *what;
    std::function<void(Access::Gate &)> apply;
    bool startsOver;
  };
  const Damage damages[] = {
      {"nothing", [](Access::Gate &) {}, false},
      {"reference not finite", [](Access::Gate &g) { g.y_ref = NaN; }, true},
      {"held-back innovation not finite", [](Access::Gate &g) { g.y_pending = Inf; }, true},
      {"measure of quiet not finite", [](Access::Gate &g) { g.move_chi2 = NaN; }, true},
      {"measure of quiet negative", [](Access::Gate &g) { g.move_chi2 = -1e-6f; }, true},
  };
  for (const Gated *s : {&RANGE, &BARO}) {
    for (const Damage &damage : damages) {
      SCOPED_TRACE(std::string(s->name) + ": " + damage.what);
      Hover hover(*s);
      auto &ekf = hover.ekf;
      const Gated &other = s->baro ? RANGE : BARO;
      ASSERT_EQ(hover.reads(s->periodMs, hover.level + s->far), 'W');
      damage.apply(hover.gate());
      const Access::Gate damaged = hover.gate(), otherBefore = other.gate(ekf);

      Access::P(ekf)(ALT_IDX, VELZ_IDX) = NaN;  // found by the next predict
      ekf.predict(0, 0, 0, hover.rig.accelBody(0, 0), hover.rig.accelBody(1, 0), hover.rig.accelBody(2, 0), IMU_DT);
      ASSERT_EQ(ekf.getDiagnostics().state_resets, 1u);
      ASSERT_EQ(Access::hardReinits(ekf), 0u);

      // The other sensor's gate is not touched (its clock has moved on by the cycle)
      EXPECT_EQ(other.gate(ekf).move_chi2, otherBefore.move_chi2);
      EXPECT_EQ(other.gate(ekf).y_ref, otherBefore.y_ref);
      EXPECT_EQ(other.gate(ekf).us_since_sample, otherBefore.us_since_sample + 1000u);
      if (!damage.startsOver) {
        // Values that are valid are kept: the jump goes on being held back
        EXPECT_TRUE(hover.gate().pending);
        EXPECT_EQ(hover.gate().y_pending, damaged.y_pending);
        EXPECT_EQ(hover.gate().y_ref, damaged.y_ref);
        EXPECT_EQ(hover.gate().move_chi2, damaged.move_chi2);
        EXPECT_EQ(hover.gate().us_since_sample, 1000u);
        EXPECT_EQ(s->streak(ekf), 1u);
        continue;
      }
      expectStartedOver(ekf, *s);
      // A first sample: 3 x 2.6 sigma from the prediction it sets the state
      // at once (for the barometer: the rangefinder holds the altitude)
      EXPECT_EQ(hover.innovation(0, 3.0f * s->samePlace(ekf)), 'S');
      EXPECT_EQ(s->rejects(ekf), 1u);
    }
  }
}

// "The rangefinder holds the altitude" (for 0.5 s) is said of a rangefinder
// update that was ACCEPTED. One that left the state invalid, so that the
// filter went back to its last good state, has not been fused.
TEST(EKFAltitudeGateTests, OnlyARangeUpdateThatWasAcceptedHoldsTheAltitude)
{
  // Rangefinder and barometer silent for 0.7 s
  Hover hover(BARO);
  auto &ekf = hover.ekf;
  hover.rig.rangeValid = false;
  hover.wait(700);
  const uint32_t sinceRangeFused = Access::usSinceRangeFused(ekf);
  ASSERT_GT(sinceRangeFused, 650000u);

  // A rangefinder sample comes, and the state it leaves behind is not valid
  // (a variance gone negative, which the innovation does not show)
  Access::P(ekf)(VELZ_IDX, VELZ_IDX) = -1.0f;
  EXPECT_FALSE(ekf.updateRangefinder(hover.rig.range));
  ASSERT_EQ(ekf.getDiagnostics().state_resets, 1u);
  ASSERT_EQ(Access::hardReinits(ekf), 0u);
  EXPECT_EQ(Access::usSinceRangeFused(ekf), sinceRangeFused);

  // So the first barometer reading after its dropout, far away, is fused
  // (altitude and bias share it) and not put into the bias alone
  EXPECT_EQ(give(ekf, BARO, BARO.prediction(ekf) + 20.0f), 'F');

  // The same sample accepted: the rangefinder holds the altitude, and the
  // bias takes the barometer reading
  Hover accepted(BARO);
  accepted.rig.rangeValid = false;
  accepted.wait(700);
  EXPECT_TRUE(accepted.ekf.updateRangefinder(accepted.rig.range));
  EXPECT_EQ(Access::usSinceRangeFused(accepted.ekf), 0u);
  EXPECT_EQ(give(accepted.ekf, BARO, BARO.prediction(accepted.ekf) + 20.0f), 'S');
}

// chi^2 <= 0 switches a gate off, and so does a value that is not a finite
// number: every sample is fused, and nothing else
// happens. This is the filter that 'F' compares with, so here each update is
// checked on its own: an ordinary Kalman update of the altitude (rangefinder)
// or of altitude + bias (barometer) with that sensor's noise.
TEST(EKFAltitudeGateTests, GateSwitchedOffFusesEverySampleAsAKalmanUpdate)
{
  for (const Gated *s : {&RANGE, &BARO}) {
    for (const float chi2 : {0.0f, -1.0f, NaN, Inf, -Inf}) {
      SCOPED_TRACE(std::string(s->name) + " gate " + std::to_string(chi2));
      ExtendedKalmanFilter::Config config;
      (s->baro ? config.baro_innovation_gate_chi2 : config.range_innovation_gate_chi2) = chi2;
      ExtendedKalmanFilter ekf(config);
      Rig rig(quatFromYawPitchRoll(20.0f * DEG, 5.0f * DEG, -3.0f * DEG), 1.0f);
      rig.baroBias = 0.4f;
      rig.run(ekf, 3.0f);
      (s->baro ? rig.baroValid : rig.rangeValid) = false;
      const float level = s->baro ? rig.alt + rig.baroBias : rig.range;
      double H[STATE_DIM] = {};
      H[ALT_IDX] = 1.0;
      if (s->baro) H[BBARO_IDX] = 1.0;

      // Outliers, a step, a reading that jumps to and fro, a dropout and a
      // first sample far away after it
      struct Sample
      {
        int afterMs;
        float offset;
      };
      const float far = s->far;
      const Sample samples[] = {{s->periodMs, far},  {s->periodMs, 0.0f}, {s->periodMs, -far}, {s->periodMs, -far},
                                {s->periodMs, -far}, {s->periodMs, far},  {s->periodMs, -far}, {300, 3 * far},
                                {700, -2 * far},     {s->periodMs, 0.0f}};
      for (const Sample &sample : samples) {
        for (int k = 0; k < sample.afterMs; k++) rig.step(ekf);
        const Matrix<float, STATE_DIM, 1> x0 = ekf.getState();
        const Matrix<float, STATE_DIM, STATE_DIM> P0 = ekf.getCovariance();
        const float z = level + sample.offset;
        EXPECT_TRUE(s->update(ekf, z));
        expectKalmanUpdate(x0, P0, ekf.getState(), ekf.getCovariance(), H, s->noise(ekf), z);
        EXPECT_EQ(s->gate(ekf).move_chi2, 0.0f);
        EXPECT_FALSE(s->gate(ekf).pending);
      }
      EXPECT_EQ(s->rejects(ekf) + s->streak(ekf) + s->reanchors(ekf), 0u);
      // (the other gate is not switched off with it)
      const Gated &other = s->baro ? RANGE : BARO;
      EXPECT_GT(other.chi2(ekf), 0.0f);
      EXPECT_EQ(ekf.getDiagnostics().state_resets, 0u);
    }
  }
}

// Take-off, a 2 m/s climb and a 2 m/s descent are real motion: nothing may be
// rejected (the rangefinder reading is 50 ms old, as on the vehicle)
TEST(EKFAltitudeGateTests, ClimbAndDescentAreNotRejected)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(0, 0, 0), 0.05f);
  rig.run(ekf, 3.0f);

  float alt = 0.05f, vel = 0.0f, worstAlt = 0.0f;
  std::vector<float> history(64, alt);
  long k = 0;
  auto fly = [&](float accel, int steps) {
    for (int i = 0; i < steps; i++, k++) {
      vel += accel * IMU_DT;
      alt += vel * IMU_DT;
      history[k % 64] = alt;
      ekf.predict(0, 0, 0, 0, 0, G + accel, IMU_DT);
      if (k % RIG_BARO_EVERY == 0) ekf.updateBarometer(alt);
      if (k % RIG_RANGE_EVERY == 0 && alt < 4.0f) ekf.updateRangefinder(history[(k + 64 - 50) % 64]);
      ekf.updateAccelerometer(0, 0, G + accel);
      worstAlt = std::max(worstAlt, std::fabs(ekf.getAltitude() - alt));
    }
  };
  fly(4.0f, 500);    // take off: 0 -> 2 m/s in 0.5 s
  fly(0.0f, 1000);   // climb at 2 m/s
  fly(-4.0f, 1000);  // 2 -> -2 m/s
  fly(0.0f, 1000);   // descend at 2 m/s
  fly(4.0f, 500);    // stop
  ASSERT_NEAR(vel, 0.0f, 1e-3f);

  const auto &d = ekf.getDiagnostics();
  EXPECT_EQ(d.range_rejects, 0u);
  EXPECT_EQ(d.range_reanchors, 0u);
  EXPECT_EQ(d.baro_rejects, 0u);
  EXPECT_LT(worstAlt, 0.15f);
  EXPECT_NEAR(ekf.getAltitude(), alt, 0.05f);
  EXPECT_NEAR(ekf.getVerticalVelocity(), 0.0f, 0.15f);
}

// --- Diagnostics --------------------------------------------------------------

TEST(EKFDiagnosticsTests, AccelGateSkipsAreCountedAndReported)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);

  EXPECT_TRUE(ekf.updateAccelerometer(0.0f, 0.0f, G));
  EXPECT_FALSE(ekf.updateAccelerometer(0.0f, 0.0f, 12.5f));  // |a| - g beyond the gate
  EXPECT_EQ(ekf.getDiagnostics().accel_norm_skips, 1u);
  EXPECT_EQ(ekf.getDiagnostics().accel_vibration_skips, 0u);

  // Strong alternating vibration closes the vibration gate
  uint32_t fused = 0;
  for (int i = 0; i < 400; i++) fused += ekf.updateAccelerometer((i % 2 == 0) ? 9.0f : -9.0f, 0.0f, G) ? 1 : 0;
  const auto &d = ekf.getDiagnostics();
  EXPECT_GT(d.accel_vibration_skips, 300u);
  EXPECT_EQ(d.accel_vibration_skips + d.accel_norm_skips + fused, 401u);
  EXPECT_EQ(d.rejected_inputs, 0u);
  EXPECT_EQ(d.state_resets, 0u);
}

// A longer run that exercises everything at once: stalls, bad samples, compass
// events, GPS and ZUPT, two recoveries, and altitude sensors that take both
// gates through everything they can do (the gauntlet above: outliers held
// back, steps taken up as a level, readings that keep jumping until the gate
// gives up, dropouts that end near the prediction and far from it, with and
// without the rangefinder holding the altitude). The covariance must stay
// finite, symmetric, with non-negative variances and no |correlation| above
// 1, and a consumer must never see a non-finite value.
TEST(EKFDiagnosticsTests, CovarianceStaysSaneAndGettersFiniteThroughEverything)
{
  ExtendedKalmanFilter::Config config;
  config.mag_innovation_gate_chi2 = 6.63f;  // the direction gate is off by default
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(75.0f * DEG, 3.0f * DEG, -8.0f * DEG), 1.2f);
  rig.accelNoise = 0.3f;
  rig.gyroNoiseDps = 0.1f;
  rig.magNoise = 0.003f;
  rig.baroValid = false;  // the altitude sensors are fed from the gauntlet
  rig.rangeValid = false;
  const Matrix<float, 3, 1> cleanMag = rig.magBody;
  GatePaths baro, range;

  for (int k = 0; k < GAUNTLET_MS; k++) {
    rig.allowRealign = (k / 3000) % 2 == 0;
    rig.magBody = (k % 4000 > 3000) ? disturbedField(cleanMag, 50.0f, 1.2f) : cleanMag;
    rig.step(ekf);
    const float baroOff = gauntlet(BARO, k), rangeOff = gauntlet(RANGE, k);
    if (k % RIG_BARO_EVERY == 0 && std::isfinite(baroOff)) baro.give(ekf, BARO, rig.alt + rig.baroBias + baroOff);
    if (k % RIG_RANGE_EVERY == 0 && std::isfinite(rangeOff)) range.give(ekf, RANGE, rig.alt + rangeOff);
    if (k % 100 == 0) ekf.updateGPSPosition(3.0f, -1.0f, 1.2f);
    if (k % 100 == 50) ekf.updateZeroHorizontalVelocity();
    if (k % 499 == 0) ekf.predict(5.0f, -3.0f, 40.0f, 0.1f, 0.0f, G, 0.07f);  // a 70 ms stall
    if (k % 701 == 0) {
      ekf.predict(NaN, 0, 0, 0, 0, G, IMU_DT);
      ekf.updateBarometer(Inf);
      ekf.updateRangefinder(NaN);
    }
    if (k == 5000) Access::x(ekf)(Q1_IDX, 0) = NaN;
    if (k == 9000) Access::P(ekf)(VELZ_IDX, ALT_IDX) = NaN;
    if (k != 5000 && k != 9000) ASSERT_TRUE(gettersFinite(ekf)) << "cycle " << k;
    if (k % 500 == 499 || k % RIG_BARO_EVERY == 0 || k % RIG_RANGE_EVERY == 0) {
      if (k != 5000 && k != 9000) expectCovarianceSane(ekf, "cycle " + std::to_string(k));
    }
  }
  const auto &d = ekf.getDiagnostics();
  EXPECT_EQ(d.state_resets, 2u);
  EXPECT_EQ(Access::hardReinits(ekf), 0u);
  EXPECT_GT(d.long_dt_predicts, 15u);
  EXPECT_GT(d.rejected_inputs, 20u);
  EXPECT_GT(d.mag_innovation_rejects, 0u);
  // ... and both gates really went through all of it
  baro.expectEveryPath(BARO);
  range.expectEveryPath(RANGE);
  EXPECT_GT(d.range_rejects, 0u);
  EXPECT_GT(d.range_reanchors, 0u);
  EXPECT_GT(d.baro_rejects, 0u);
  EXPECT_GT(d.baro_reanchors, 0u);
}

// --- Round 2: covariance projection ---------------------------------------------

// The state quaternion is renormalised after every operation, so the
// covariance must not carry anything along it. Checked after EVERY call of a
// long sequence: random rotation up to 600 deg/s through all attitudes,
// scheduler stalls, noisy sensors, one phase of 3 s for every kind of compass
// event (rejected, held, forced, re-learned, re-aligned, silent and
// re-acquired), altitude sensors that take both gates through everything
// they can do (the gauntlet above, nearly twice: held back, set from a level
// that stays, given up, set and fused after a dropout), GPS, ZUPT and
// horizontal resets.
TEST(EKFCovarianceProjectionTests, NormDirectionCarriesNoCovarianceAfterAnyOperation)
{
  ExtendedKalmanFilter::Config config;
  config.mag_innovation_gate_chi2 = 6.63f;       // the direction gate is off by default
  config.mag_realign_reject_streak = 60;         // so that the 3 s phases below (150 compass
  config.mag_gate_max_consecutive_rejects = 60;  // samples) reach re-alignment and forced fusion
  ExtendedKalmanFilter ekf(config);
  // (the constructor does not project: P0 is exactly what was configured)
  EXPECT_EQ(ekf.getCovariance()(Q0_IDX, Q0_IDX), config.initial_quat_uncertainty);

  std::mt19937 rng(20261206);
  std::normal_distribution<float> unit(0.0f, 1.0f);
  std::uniform_real_distribution<float> uni(0.0f, 1.0f);
  const Matrix<float, 3, 1> magRef = MAGNETIC_REFERENCE_VECTOR;
  const Matrix<float, 3, 1> gravityWorld = {{0.0f}, {0.0f}, {G}};
  Matrix<float, 4, 1> qTrue = quatFromYawPitchRoll(110.0f * DEG, -12.0f * DEG, 20.0f * DEG);
  float rate[3] = {0.0f, 0.0f, 0.0f};  // body rates, deg/s

  // Compass: 0 clean, 1 direction disturbed, 2 too strong, 3 silent
  struct Phase
  {
    int magMode;
    bool motorsStopped;
  };
  const Phase phases[] = {
      {0, true},   // boot: learning, alignment
      {1, false},  // direction rejected, then forced
      {0, false},  // clean again
      {2, true},   // too strong, motors stopped: rejected, re-learned, yaw set from it
      {3, false},  // silent: held from predict
      {0, false},  // back, and now too WEAK for the baseline: re-acquired, rejected, re-learned, fused
      {1, true},   // direction rejected with the motors stopped: yaw set from it
      {3, true},   // silent again
      {2, false},  // too strong with the motors running: re-learned, fused
      {0, true},   //
  };
  const int phaseCycles = 3000;
  const int totalCycles = phaseCycles * (int)(sizeof phases / sizeof phases[0]);
  GatePaths baroPaths, rangePaths;

  double worst = 0.0, worstNorm = 0.0, largestQuatVariance = 0.0;
  std::string worstWhere;
  long asymmetric = 0, checks = 0;
  auto check = [&](const char *what, int cycle) {
    const NormLeak leak = normDirectionLeak(ekf);
    checks++;
    if (!leak.symmetric) asymmetric++;
    if (leak.worstRelative > worst) {
      worst = leak.worstRelative;
      worstWhere = std::string(what) + ", cycle " + std::to_string(cycle) + ", row " + std::to_string(leak.worstRow);
    }
    worstNorm = std::max(worstNorm, std::fabs(leak.qPq));
    for (int a = 0; a < 4; a++) largestQuatVariance = std::max(largestQuatVariance, (double)ekf.getCovariance()(a, a));
  };

  for (int i = 0; i < totalCycles; i++) {
    if (i % 250 == 0) {  // new body rates: still, slow, or up to +/-600 deg/s
      const float u = uni(rng);
      const float scale = u < 0.3f ? 0.0f : (u < 0.7f ? 40.0f : 600.0f);
      for (float &r : rate) r = scale * (2.0f * uni(rng) - 1.0f);
    }
    const Phase &phase = phases[i / phaseCycles];
    float dt = IMU_DT;
    if (i % 997 == 996) dt = 0.035f;  // scheduler stalls
    if (i % 4999 == 4998) dt = 0.3f;

    // Truth attitude and the sensors that follow from it
    const float wx = rate[0] * DEG, wy = rate[1] * DEG, wz = rate[2] * DEG;
    const float w = std::sqrt(wx * wx + wy * wy + wz * wz);
    if (w > 0.0f) {
      qTrue = quaternionMultiplyHamiltonProduct(qTrue, quatFromAxisAngle(wx / w, wy / w, wz / w, w * dt));
      qTrue = normalizeQuaternion(qTrue);
    }
    const Matrix<float, 3, 3> R_wb = quaternionToRotationMatrix(qTrue).transpose();
    const Matrix<float, 3, 1> accel = R_wb * gravityWorld;
    const Matrix<float, 3, 1> mag = R_wb * magRef;
    const float ax = accel(0, 0) + 0.5f * unit(rng), ay = accel(1, 0) + 0.5f * unit(rng), az = accel(2, 0) + 0.5f * unit(rng);

    ekf.predict(rate[0] + 0.2f * unit(rng), rate[1] + 0.2f * unit(rng), rate[2] + 0.2f * unit(rng), ax, ay, az, dt);
    check("predict", i);
    if (i % RIG_BARO_EVERY == 0) {
      const float z = 1.0f + 0.1f * unit(rng) + gauntlet(BARO, i % GAUNTLET_MS);
      if (std::isfinite(z)) baroPaths.give(ekf, BARO, z);
      check("barometer", i);
    }
    if (i % RIG_RANGE_EVERY == 0) {
      const float z = 1.0f + 0.01f * unit(rng) + gauntlet(RANGE, i % GAUNTLET_MS);
      if (std::isfinite(z)) rangePaths.give(ekf, RANGE, z);
      check("rangefinder", i);
    }
    if (i % RIG_MAG_EVERY == 0 && phase.magMode != 3) {
      Matrix<float, 3, 1> m = mag;
      if (phase.magMode == 1) m = disturbedField(mag, 60.0f, 1.2f);
      if (phase.magMode == 2) m = mag * 2.0f;
      ekf.updateMagnetometer(
          m(0, 0) + 0.01f * unit(rng), m(1, 0) + 0.01f * unit(rng), m(2, 0) + 0.01f * unit(rng), phase.motorsStopped);
      check("compass", i);
    }
    ekf.updateAccelerometer(ax, ay, az);
    check("accelerometer", i);
    if (i % 100 == 0) {
      ekf.updateGPSPosition(2.0f + unit(rng), -1.0f + unit(rng), 1.2f);
      check("GPS position", i);
      ekf.updateGPSVelocity(0.2f * unit(rng), 0.2f * unit(rng), 0.3f);
      check("GPS velocity", i);
    }
    if (i % 100 == 50 && phase.magMode == 0) {
      ekf.updateZeroHorizontalVelocity();
      check("ZUPT", i);
    }
    if (i % 7001 == 7000) {
      ekf.resetHorizontalStates();
      check("horizontal reset", i);
    }
  }

  // Rounding only: some float32 ulp of the row it is measured against, and
  // how many depends on the compiler. Measured 2026-12-08 with this sequence:
  // 1.2e-6 without optimisation and at -O1, 8.2e-7 at -O2, 1.9e-6 at -O2
  // without fused multiply-add. A projection that is missing after predict or
  // after an update, or that is applied to rows or columns only, leaves 0.26
  // or more.
  EXPECT_LT(worst, 1e-5) << worstWhere;
  EXPECT_LT(worstNorm, 1e-7 * largestQuatVariance);
  EXPECT_EQ(asymmetric, 0) << "of " << checks << " checks";

  // ... and the sequence really went through all of it, without a recovery
  const auto &d = ekf.getDiagnostics();
  EXPECT_EQ(d.state_resets, 0u);
  EXPECT_GT(d.yaw_holds, 400u);
  EXPECT_GT(d.mag_forced_fusions, 0u);
  EXPECT_GT(d.mag_strength_rejects, 100u);
  EXPECT_GE(d.mag_realigns, 3u);
  baroPaths.expectEveryPath(BARO);
  rangePaths.expectEveryPath(RANGE);
  EXPECT_GT(d.range_rejects, 0u);
  EXPECT_GT(d.range_reanchors, 0u);
  EXPECT_GT(d.baro_rejects, 0u);
  EXPECT_GT(d.baro_reanchors, 0u);
  EXPECT_GT(d.long_dt_predicts, 30u);
  EXPECT_TRUE(gettersFinite(ekf));
}

// Finding B of round 1: a static, tilted vehicle whose compass is not fused.
// Without the projection the variance along the quaternion turned negative
// after 80-320 s (rounding, then amplified by every accelerometer update),
// after which single accelerometer samples moved yaw by tens of degrees and
// the health net had to rebuild the covariance in flight. Real sensor noise
// and rates; five minutes with a compass that says nothing at all (yaw held
// from predict), then it comes back.
TEST(EKFCovarianceProjectionTests, FiveMinutesWithoutCompassKeepTheCovarianceHealthy)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  const float yawTrue = 40.0f, pitchTrue = 14.0f, rollTrue = -9.0f;
  Rig rig(quatFromYawPitchRoll(yawTrue * DEG, pitchTrue * DEG, rollTrue * DEG));
  std::mt19937 rng(7);
  std::normal_distribution<float> unit(0.0f, 1.0f);
  const float gyroBiasDps[3] = {0.3f, -0.2f, 0.25f};

  double minVariance = 1e9, worstNorm = 0.0;
  float worstTilt = 0.0f, worstVelz = 0.0f, worstYawStep = 0.0f, worstYawError = 0.0f;
  const int startCycles = 10000, lostCycles = 300000, backCycles = 3000;
  uint32_t holdsWhenLost = 0, holdsWhenBack = 0;
  float yawWhenBack = 0.0f;
  for (int i = 0; i < startCycles + lostCycles + backCycles; i++) {
    const bool lost = i >= startCycles && i < startCycles + lostCycles;
    const bool back = i >= startCycles + lostCycles;
    if (i == startCycles) holdsWhenLost = ekf.getDiagnostics().yaw_holds;
    if (i == startCycles + lostCycles) {
      holdsWhenBack = ekf.getDiagnostics().yaw_holds;
      yawWhenBack = ekf.getYawPitchRollDegrees()(0, 0);
    }
    const float yawBefore = ekf.getYawPitchRollDegrees()(0, 0);
    const float ax = rig.accelBody(0, 0) + unit(rng), ay = rig.accelBody(1, 0) + unit(rng), az = rig.accelBody(2, 0) + unit(rng);
    ekf.predict(
        gyroBiasDps[0] + 0.1f * unit(rng), gyroBiasDps[1] + 0.1f * unit(rng), gyroBiasDps[2] + 0.1f * unit(rng), ax, ay, az, IMU_DT);
    if (i % RIG_BARO_EVERY == 0) ekf.updateBarometer(rig.alt + 0.10f * unit(rng));
    if (i % RIG_RANGE_EVERY == 0) ekf.updateRangefinder(rig.alt + 0.01f * unit(rng));
    if (i % RIG_MAG_EVERY == 0 && !lost) {
      ekf.updateMagnetometer(
          rig.magBody(0, 0) + 0.01f * unit(rng), rig.magBody(1, 0) + 0.01f * unit(rng), rig.magBody(2, 0) + 0.01f * unit(rng), false);
    }
    ekf.updateAccelerometer(ax, ay, az);

    const auto ypr = ekf.getYawPitchRollDegrees();
    if (back && i > startCycles + lostCycles + 1000) worstYawError = std::max(worstYawError, std::fabs(wrapDeg(ypr(0, 0) - yawTrue)));
    if (!lost) continue;
    worstYawStep = std::max(worstYawStep, std::fabs(wrapDeg(ypr(0, 0) - yawBefore)));
    worstTilt = std::max(worstTilt, std::max(std::fabs(ypr(1, 0) - pitchTrue), std::fabs(ypr(2, 0) - rollTrue)));
    worstVelz = std::max(worstVelz, std::fabs(ekf.getVerticalVelocity()));
    const auto &P = ekf.getCovariance();
    for (size_t k = 0; k < STATE_DIM; k++) minVariance = std::min(minVariance, (double)P(k, k));
    worstNorm = std::max(worstNorm, std::fabs(normDirectionLeak(ekf).qPq));
  }

  const auto &d = ekf.getDiagnostics();
  EXPECT_EQ(d.state_resets, 0u);
  EXPECT_EQ(Access::hardReinits(ekf), 0u);
  EXPECT_GE(minVariance, 0.0);    // not one variance below zero, at any time
  EXPECT_LT(worstNorm, 1e-10);    // 8e-13 measured (it reached -1e-5 ... -1e-3 before the fix)
  EXPECT_LT(worstYawStep, 0.01f); // deg per IMU cycle, everything included (2 ... 158 from single accelerometer samples before)
  EXPECT_LT(worstTilt, 1.5f);     // deg: 0.5 measured
  EXPECT_LT(worstVelz, 0.3f);     // m/s: 0.08 measured
  // Held from predict: the first time 0.1 s after the last sample (which came
  // 20 cycles before the loss), then every 20 ms
  EXPECT_EQ(holdsWhenLost, 0u);
  EXPECT_EQ(holdsWhenBack, (uint32_t)((lostCycles - 80) / 20));
  EXPECT_EQ(d.yaw_holds, holdsWhenBack + 1u);  // (the predict of the cycle in which the first sample arrives)
  EXPECT_EQ(d.mag_strength_rejects, 0u);
  EXPECT_EQ(d.mag_forced_fusions, 0u);
  EXPECT_EQ(d.mag_realigns, 1u);
  // When it comes back, the drift of five minutes is corrected within a second
  EXPECT_GT(std::fabs(wrapDeg(yawWhenBack - yawTrue)), 3.0f) << "(the test needs yaw to have drifted)";
  EXPECT_LT(worstYawError, 3.0f);
  EXPECT_TRUE(gettersFinite(ekf));
}

// --- Round 2: yaw hold ----------------------------------------------------------

// A compass sample that is not fused still holds the yaw variance: the
// covariance half of a zero-innovation update. The state is never touched,
// and the covariance is the one of a filter that kept fusing. One hold per
// rejected sample - predict() adds none while samples arrive.
TEST(EKFYawHoldTests, RejectedCompassSamplesHoldTheYawVarianceWithoutTouchingTheState)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter held(config), fused(config);
  Rig rig(quatFromYawPitchRoll(30.0f * DEG, 6.0f * DEG, -4.0f * DEG));
  Rig twin = rig;
  rig.run(held, 2.0f);
  twin.run(fused, 2.0f);
  ASSERT_TRUE(held.isYawAligned());
  // every sample so far was learned from, aligned to or fused
  EXPECT_EQ(held.getDiagnostics().yaw_holds, 0u);

  const Matrix<float, 3, 1> strong = rig.magBody * 2.0f;  // fails the strength gate
  const float ax = rig.accelBody(0, 0), ay = rig.accelBody(1, 0), az = rig.accelBody(2, 0);
  // 9.9 s: 495 compass samples, short of the 500 after which the field
  // strength is taken for the new normal
  const int cycles = 9900;
  for (int i = 0; i < cycles; i++) {
    for (ExtendedKalmanFilter *f : {&held, &fused}) {
      f->predict(0, 0, 0, ax, ay, az, IMU_DT);
      if (i % RIG_BARO_EVERY == 0) f->updateBarometer(rig.alt);
      if (i % RIG_RANGE_EVERY == 0) f->updateRangefinder(rig.alt);
    }
    if (i % RIG_MAG_EVERY == 0) {
      const FilterImage before = imageOf(held);
      const double varianceBefore = yawVariance(held);
      held.updateMagnetometer(strong(0, 0), strong(1, 0), strong(2, 0), false);
      const FilterImage after = imageOf(held);
      ASSERT_EQ(0, std::memcmp(before.x, after.x, sizeof before.x)) << "a hold changed the state, cycle " << i;
      ASSERT_LT(yawVariance(held), varianceBefore) << "cycle " << i;
      ASSERT_EQ(before.magBaseline, after.magBaseline);
      fused.updateMagnetometer(rig.magBody(0, 0), rig.magBody(1, 0), rig.magBody(2, 0), false);
    }
    for (ExtendedKalmanFilter *f : {&held, &fused}) f->updateAccelerometer(ax, ay, az);
  }

  const uint32_t samples = (uint32_t)(cycles / RIG_MAG_EVERY);
  ASSERT_EQ(samples, 495u);
  const auto &d = held.getDiagnostics();
  EXPECT_EQ(d.yaw_holds, samples);
  EXPECT_EQ(d.mag_strength_rejects, samples);
  EXPECT_EQ(d.mag_reject_streak, samples);
  EXPECT_EQ(d.mag_forced_fusions, 0u);
  EXPECT_FALSE(held.isMagGateForcedOpen());
  EXPECT_EQ(d.mag_realigns, 1u);
  EXPECT_EQ(d.state_resets, 0u);
  EXPECT_EQ(fused.getDiagnostics().yaw_holds, 0u);

  // Same covariance as the filter whose compass was fused all along ...
  EXPECT_NEAR(yawVariance(held), yawVariance(fused), 1e-3 * yawVariance(fused));
  EXPECT_NEAR(
      held.getCovariance()(BGZ_IDX, BGZ_IDX), fused.getCovariance()(BGZ_IDX, BGZ_IDX), 1e-3f * fused.getCovariance()(BGZ_IDX, BGZ_IDX));
  // ... a small fraction of what 9.9 s of gyro noise alone adds when nothing holds it
  EXPECT_LT(yawVariance(held), 0.1 * config.gyro_noise_density * 9.9);
  // and yaw has not moved
  EXPECT_NEAR(held.getYawPitchRollDegrees()(0, 0), 30.0f, 0.05f);
  expectCovarianceSane(held, "after 495 holds");
}

// Every valid sample that ends without a fusion or an alignment holds:
// direction reject, strength reject, unusable geometry - except where yaw
// cannot be observed at all
TEST(EKFYawHoldTests, EveryUnfusedSampleHoldsExceptWhereYawIsUnobservable)
{
  ExtendedKalmanFilter::Config config;
  config.mag_innovation_gate_chi2 = 6.63f;
  config.mag_gate_max_consecutive_rejects = 1000000;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
  rig.run(ekf, 1.5f);
  const auto &d = ekf.getDiagnostics();
  ASSERT_EQ(d.yaw_holds, 0u);
  auto feed = [&](const Matrix<float, 3, 1> &m) { ekf.updateMagnetometer(m(0, 0), m(1, 0), m(2, 0), false); };
  const FilterImage start = imageOf(ekf);
  auto stateUntouched = [&] { return std::memcmp(start.x, imageOf(ekf).x, sizeof start.x) == 0; };

  feed(disturbedField(rig.magBody, 45.0f));  // direction
  EXPECT_EQ(d.yaw_holds, 1u);
  EXPECT_EQ(d.mag_innovation_rejects, 1u);

  feed(rig.magBody * 0.5f);  // strength
  EXPECT_EQ(d.yaw_holds, 2u);
  EXPECT_EQ(d.mag_strength_rejects, 1u);
  EXPECT_EQ(d.mag_reject_streak, 2u);

  // A field of normal strength that is vertical in the world frame has no
  // heading: neither fused nor rejected (no reject counter moves), but held
  const Matrix<float, 3, 1> magRef = MAGNETIC_REFERENCE_VECTOR;
  const Matrix<float, 3, 1> vertical = {{0.0f}, {0.0f}, {std::sqrt(magRef.dot(magRef))}};
  feed(vertical);
  EXPECT_EQ(d.yaw_holds, 3u);
  EXPECT_EQ(d.mag_innovation_rejects, 1u);
  EXPECT_EQ(d.mag_strength_rejects, 1u);
  EXPECT_EQ(d.mag_reject_streak, 2u);
  EXPECT_TRUE(stateUntouched());
  EXPECT_EQ(d.mag_realigns, 1u);

  // Within about 0.6 deg of pitch +/-90 deg yaw has no Jacobian: nothing to hold
  auto setAttitude = [&](float pitchDeg) {
    const Matrix<float, 4, 1> q = quatFromYawPitchRoll(30.0f * DEG, pitchDeg * DEG, 0);
    for (int a = 0; a < 4; a++) Access::x(ekf)(a, 0) = q(a, 0);
  };
  setAttitude(89.7f);
  feed(rig.magBody * 0.5f);
  EXPECT_EQ(d.mag_strength_rejects, 2u);
  EXPECT_EQ(d.yaw_holds, 3u);
  setAttitude(-89.7f);
  feed(rig.magBody * 0.5f);
  EXPECT_EQ(d.yaw_holds, 3u);
  // ... just outside that band there is
  setAttitude(88.0f);
  feed(rig.magBody * 0.5f);
  EXPECT_EQ(d.mag_strength_rejects, 4u);
  EXPECT_EQ(d.yaw_holds, 4u);
  EXPECT_EQ(d.state_resets, 0u);
  EXPECT_TRUE(gettersFinite(ekf));
}

// A hold is a covariance update like any other: it checks what it is given
// and what it produced, and recovers instead of passing damage on
TEST(EKFYawHoldTests, HoldThatFindsOrProducesABrokenFilterRecovers)
{
  for (int fault = 0; fault < 3; fault++) {
    SCOPED_TRACE("fault " + std::to_string(fault));
    ExtendedKalmanFilter::Config config;
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
    rig.run(ekf, 1.5f);
    ekf.predict(0, 0, 0, rig.accelBody(0, 0), rig.accelBody(1, 0), rig.accelBody(2, 0), IMU_DT);
    if (fault == 0) {
      for (int a = 0; a < 4; a++) Access::x(ekf)(a, 0) *= 2.0f;  // not a unit quaternion
    } else if (fault == 1) {
      Access::P(ekf)(Q3_IDX, Q3_IDX) = NaN;  // innovation variance not finite
    } else {
      // finite, so the update runs - and its result is not a covariance
      Access::P(ekf)(ALT_IDX, ALT_IDX) = -1.0f;
    }
    const Matrix<float, 3, 1> strong = rig.magBody * 2.0f;
    ekf.updateMagnetometer(strong(0, 0), strong(1, 0), strong(2, 0), false);
    const auto &d = ekf.getDiagnostics();
    EXPECT_EQ(d.state_resets, 1u);
    EXPECT_EQ(d.yaw_holds, 0u);
    EXPECT_EQ(d.mag_strength_rejects, 1u);
    EXPECT_EQ(Access::hardReinits(ekf), 0u);
    ASSERT_TRUE(gettersFinite(ekf));
    EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), 30.0f, 0.5f);
    expectCovarianceSane(ekf, "after the recovery");
    // and the next one holds normally
    ekf.updateMagnetometer(strong(0, 0), strong(1, 0), strong(2, 0), false);
    EXPECT_EQ(d.yaw_holds, 1u);
    EXPECT_EQ(d.state_resets, 1u);
  }
}

// predict() holds the yaw variance itself only while the compass is SILENT.
// At the compass's 50 Hz - 20 predicts between two samples - it must never do
// so: every sample that arrives is already either fused or held, and a second
// hold per sample counts it twice in the covariance. (That is what the
// cycle-counting rule of the previous round did at 50 Hz: the filter claimed
// a yaw sigma of 0.42 deg instead of 0.55 deg and answered a gyro bias step
// accordingly slowly.)
TEST(EKFYawHoldTests, PredictNeverHoldsWhileTheCompassDeliversAt50Hz)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config), doubled(config);
  Rig rig(quatFromYawPitchRoll(30.0f * DEG, 6.0f * DEG, -4.0f * DEG));
  rig.accelNoise = 0.3f;
  rig.gyroNoiseDps = 0.1f;
  rig.magNoise = 0.003f;
  rig.allowRealign = false;
  Rig twin = rig;
  ASSERT_EQ(RIG_MAG_EVERY, 20);
  const auto &d = ekf.getDiagnostics();
  rig.run(ekf, 6.0f);  // from boot: 1 s of learning, the alignment, 5 s of fusion
  EXPECT_TRUE(ekf.isYawAligned());
  EXPECT_EQ(d.yaw_holds, 0u);
  EXPECT_EQ(d.mag_reject_streak, 0u);

  // What one more hold per sample would do, made visible with a filter that
  // gets the same data plus a sample that is rejected (and therefore held)
  // after every one that is fused: its yaw variance is clearly smaller. The
  // filter's own variance must be that of ONE use per sample.
  const Matrix<float, 3, 1> strong = twin.magBody * 2.0f;
  twin.run(doubled, 6.0f, [&] {
    if (doubled.isYawAligned() && (twin.i - 1) % RIG_MAG_EVERY == 0) {
      doubled.updateMagnetometer(strong(0, 0), strong(1, 0), strong(2, 0), false);
    }
  });
  EXPECT_EQ(doubled.getDiagnostics().yaw_holds, 250u);  // one after the alignment and after each of the 249 fused samples
  EXPECT_GT(yawVariance(ekf), 1.3 * yawVariance(doubled));

  // A sample that comes late does not start it either, up to 99 ms ...
  const Matrix<float, 3, 1> m = rig.magBody;
  auto cycles = [&](int count) {
    for (int k = 0; k < count; k++) ekf.predict(0, 0, 0, rig.accelBody(0, 0), rig.accelBody(1, 0), rig.accelBody(2, 0), IMU_DT);
  };
  ekf.updateMagnetometer(m(0, 0), m(1, 0), m(2, 0), false);
  for (int gap : {20, 21, 35, 60, 99, 20, 99}) {
    cycles(gap);
    ekf.updateMagnetometer(m(0, 0), m(1, 0), m(2, 0), false);
  }
  EXPECT_EQ(d.yaw_holds, 0u);
  // ... 100 ms is silence
  cycles(99);
  EXPECT_EQ(d.yaw_holds, 0u);
  cycles(1);
  EXPECT_EQ(d.yaw_holds, 1u);
  EXPECT_EQ(d.state_resets, 0u);
}

// A compass that delivers nothing is held from predict(): the first time when
// 0.1 s of filter time have passed without a valid sample, then once per
// compass period (0.02 s) - in TIME, whatever the IMU rate. Samples that only
// feed the learning of the field strength count as "alive": nothing is held
// then.
TEST(EKFYawHoldTests, SilentCompassIsHeldFromPredictAfter100msThenEvery20ms)
{
  ExtendedKalmanFilter::Config config;
  Rig rig(quatFromYawPitchRoll(50.0f * DEG, 5.0f * DEG, -3.0f * DEG));
  const float ax = rig.accelBody(0, 0), ay = rig.accelBody(1, 0), az = rig.accelBody(2, 0);

  struct Case
  {
    float dt;
    int cyclesToFirstHold, cyclesBetweenHolds;
  };
  for (const Case &c : {Case{0.001f, 100, 20}, Case{0.002f, 50, 10}, Case{0.0005f, 200, 40}, Case{0.004f, 25, 5}}) {
    ExtendedKalmanFilter silent(config);
    for (int i = 1; i <= c.cyclesToFirstHold + 12 * c.cyclesBetweenHolds; i++) {
      silent.predict(8.0f, -5.0f, 20.0f, ax, ay, az, c.dt);
      const uint32_t expected = i < c.cyclesToFirstHold ? 0u : (uint32_t)(1 + (i - c.cyclesToFirstHold) / c.cyclesBetweenHolds);
      ASSERT_EQ(silent.getDiagnostics().yaw_holds, expected) << "dt " << c.dt << ", cycle " << i;
    }
    EXPECT_EQ(silent.getDiagnostics().yaw_holds, 13u);
    EXPECT_EQ(silent.getDiagnostics().state_resets, 0u);
  }

  // 999 cycles from boot. `learning` gets a compass sample every 20th cycle
  // (49 of the 50 it needs), `silent` gets none.
  ExtendedKalmanFilter silent(config), learning(config);
  for (int i = 1; i <= 999; i++) {
    silent.predict(8.0f, -5.0f, 20.0f, ax, ay, az, IMU_DT);
    learning.predict(8.0f, -5.0f, 20.0f, ax, ay, az, IMU_DT);
    if (i % RIG_MAG_EVERY == 0) learning.updateMagnetometer(rig.magBody(0, 0), rig.magBody(1, 0), rig.magBody(2, 0), true);
  }
  EXPECT_EQ(silent.getDiagnostics().yaw_holds, 45u);  // at cycles 100, 120, ... 980
  EXPECT_EQ(learning.getDiagnostics().yaw_holds, 0u);
  EXPECT_EQ(Access::magSampleCount(learning), 49);
  EXPECT_FALSE(silent.isYawAligned());

  // The hold changes no state bit: both filters carry the same state ...
  EXPECT_EQ(0, std::memcmp(&Access::x(silent)[0], &Access::x(learning)[0], sizeof(float) * STATE_DIM));
  // ... and only one of them the held yaw variance (boot value 0.4 rad^2
  // against less than the compass noise)
  EXPECT_GT(yawVariance(learning), 0.39);
  EXPECT_LT(yawVariance(silent), config.mag_noise_variance);
  EXPECT_EQ(silent.getDiagnostics().state_resets, 0u);

  // The 50th sample completes the learning, the 51st aligns: still no hold
  for (int k = 0; k < 2; k++) learning.updateMagnetometer(rig.magBody(0, 0), rig.magBody(1, 0), rig.magBody(2, 0), true);
  EXPECT_TRUE(learning.isYawAligned());
  EXPECT_EQ(learning.getDiagnostics().yaw_holds, 0u);
}

// Only a sample with usable values ends the silence; only time that predict()
// really integrated counts
TEST(EKFYawHoldTests, OnlyValidCompassSamplesCountAsAlive)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
  rig.run(ekf, 1.5f);
  const auto &d = ekf.getDiagnostics();
  auto cycles = [&](int count) {
    for (int k = 0; k < count; k++) ekf.predict(0, 0, 0, rig.accelBody(0, 0), rig.accelBody(1, 0), rig.accelBody(2, 0), IMU_DT);
  };
  auto feed = [&](const Matrix<float, 3, 1> &m) { ekf.updateMagnetometer(m(0, 0), m(1, 0), m(2, 0), false); };

  feed(rig.magBody);  // (fused) the silence starts here
  ASSERT_EQ(d.yaw_holds, 0u);
  cycles(99);
  EXPECT_EQ(d.yaw_holds, 0u);
  cycles(1);
  EXPECT_EQ(d.yaw_holds, 1u);  // 0.1 s
  cycles(19);
  EXPECT_EQ(d.yaw_holds, 1u);
  cycles(1);
  EXPECT_EQ(d.yaw_holds, 2u);  // and every 0.02 s from there

  // a fused sample ends the silence ...
  cycles(19);
  feed(rig.magBody);
  cycles(99);
  EXPECT_EQ(d.yaw_holds, 2u);
  cycles(1);
  EXPECT_EQ(d.yaw_holds, 3u);

  // ... a refused one does not: a driver that delivers NaN or zeros is a
  // silent compass
  for (int k = 0; k < 19; k++) {
    cycles(1);
    ekf.updateMagnetometer(NaN, 0.0f, 0.2f, false);
    ekf.updateMagnetometer(0.0f, 0.0f, 0.0f, false);
  }
  EXPECT_EQ(d.yaw_holds, 3u);
  cycles(1);
  EXPECT_EQ(d.yaw_holds, 4u);
  EXPECT_EQ(d.rejected_inputs, 38u);

  // a refused predict is no time, and neither is one with dt == 0
  cycles(19);
  for (int k = 0; k < 5; k++) ekf.predict(NaN, 0, 0, 0, 0, G, IMU_DT);
  for (int k = 0; k < 5; k++) ekf.predict(0, 0, 0, 0, 0, G, 0.0f);
  EXPECT_EQ(d.yaw_holds, 4u);
  cycles(1);
  EXPECT_EQ(d.yaw_holds, 5u);

  // a rejected sample holds by itself and ends the silence as well
  cycles(19);
  feed(rig.magBody * 2.0f);
  EXPECT_EQ(d.yaw_holds, 6u);
  cycles(99);
  EXPECT_EQ(d.yaw_holds, 6u);
  cycles(1);
  EXPECT_EQ(d.yaw_holds, 7u);

  // a stalled loop is silence for the time it covered: 5 x 10 ms are not
  // enough, 5 x 30 ms are (one hold per predict at most)
  feed(rig.magBody);
  for (int k = 0; k < 5; k++) ekf.predict(0, 0, 0, rig.accelBody(0, 0), rig.accelBody(1, 0), rig.accelBody(2, 0), 0.010f);
  EXPECT_EQ(d.yaw_holds, 7u);
  feed(rig.magBody);
  for (int k = 0; k < 3; k++) ekf.predict(0, 0, 0, rig.accelBody(0, 0), rig.accelBody(1, 0), rig.accelBody(2, 0), 0.030f);
  EXPECT_EQ(d.yaw_holds, 7u);  // 90 ms
  for (int k = 0; k < 2; k++) ekf.predict(0, 0, 0, rig.accelBody(0, 0), rig.accelBody(1, 0), rig.accelBody(2, 0), 0.030f);
  EXPECT_EQ(d.yaw_holds, 9u);  // at 120 ms and at 150 ms
  EXPECT_EQ(d.state_resets, 0u);
}

// --- Round 3: yaw variance at re-acquisition --------------------------------------

namespace
{
// The yaw sigma (deg) that was added before a compass sample was fused,
// recovered from the yaw variance before and after that update: a scalar
// update leaves  after = prior * R / (prior + R)  with  prior = before + sigma^2
double addedYawSigmaDeg(double before, double after, double R)
{
  const double prior = after * R / (R - after);
  return std::sqrt(std::max(0.0, prior - before)) / DEG;
}

// Compass silence: predict() only, in steps of 20 ms (the longest step that is
// not a stall), the vehicle at rest
void silence(ExtendedKalmanFilter &ekf, const Rig &rig, float seconds)
{
  const int calls = (int)std::lround(seconds / 0.02f);
  for (int k = 0; k < calls; k++) ekf.predict(0, 0, 0, rig.accelBody(0, 0), rig.accelBody(1, 0), rig.accelBody(2, 0), 0.02f);
}
}  // namespace

// While the compass is silent the hold keeps the yaw variance at its fused
// level, so P knows nothing of the gyro drift that accumulates. The first
// sample that is fused afterwards gets that variance first: sigma =
// mag_outage_yaw_drift_deg_s * silence, at most 90 deg, nothing up to 0.5 s.
TEST(EKFReacquisitionTests, FirstFusedSampleAfterSilenceGetsTheDriftVariance)
{
  struct Case
  {
    float silenceS, rateDegS;
    double sigmaDeg;
  };
  const Case cases[] = {
      {0.30f, 0.5f, 0.0},   // short gaps are not an outage
      {0.50f, 0.5f, 0.0},   // "more than 0.5 s"
      {0.52f, 0.5f, 0.26},  //
      {4.0f, 0.5f, 2.0},    //
      {30.0f, 0.5f, 15.0},  // the default rate
      {4.0f, 3.0f, 12.0},   // the rate is a setting
      {40.0f, 3.0f, 90.0},  // 120 deg: capped
      {30.0f, 0.0f, 0.0},   // off
      {30.0f, -1.0f, 0.0},  // off
  };
  ExtendedKalmanFilter::Config defaults;
  EXPECT_EQ(defaults.mag_outage_yaw_drift_deg_s, 0.5f);

  for (const Case &c : cases) {
    SCOPED_TRACE("silence " + std::to_string(c.silenceS) + " s at " + std::to_string(c.rateDegS) + " deg/s");
    ExtendedKalmanFilter::Config config;
    config.mag_outage_yaw_drift_deg_s = c.rateDegS;
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(30.0f * DEG, 6.0f * DEG, -4.0f * DEG));
    rig.allowRealign = false;
    rig.run(ekf, 2.0f);
    const Matrix<float, 3, 1> m = rig.magBody;
    const auto &d = ekf.getDiagnostics();
    const double R = config.mag_noise_variance;

    ekf.updateMagnetometer(m(0, 0), m(1, 0), m(2, 0), false);  // the silence starts here
    silence(ekf, rig, c.silenceS);
    const float yawBefore = ekf.getYawPitchRollDegrees()(0, 0);
    const double before = yawVariance(ekf);
    ekf.updateMagnetometer(m(0, 0), m(1, 0), m(2, 0), false);
    const double after = yawVariance(ekf);
    EXPECT_NEAR(addedYawSigmaDeg(before, after, R), c.sigmaDeg, 0.02 * c.sigmaDeg + 0.02);
    // (the sample agrees with the estimate to about 0.01 deg, so nothing moves)
    EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), yawBefore, 0.05f);

    // Once: the account is settled, the next sample is an ordinary one
    for (int k = 0; k < 20; k++) ekf.predict(0, 0, 0, rig.accelBody(0, 0), rig.accelBody(1, 0), rig.accelBody(2, 0), IMU_DT);
    const double beforeNext = yawVariance(ekf);
    ekf.updateMagnetometer(m(0, 0), m(1, 0), m(2, 0), false);
    EXPECT_NEAR(addedYawSigmaDeg(beforeNext, yawVariance(ekf), R), 0.0, 0.02);

    EXPECT_EQ(d.state_resets, 0u);
    EXPECT_EQ(d.mag_realigns, 1u);
    expectCovarianceSane(ekf, "after the re-acquisition");
    EXPECT_LT(std::fabs(normDirectionLeak(ekf).qPq), 1e-7 * 4.0);
  }
}

// What the variance is for: after 30 s of silence the estimate may be 15 deg
// off, and the first sample must be allowed to say so - the correction goes
// to YAW. It is added uncorrelated with the gyro bias on purpose: the bias
// estimate must not be dragged by it.
TEST(EKFReacquisitionTests, CorrectionAfterSilenceGoesToYawAndNotToTheGyroBias)
{
  float yawStepDeg[2], biasStepDps[2];
  double gain = 0.0;
  for (int variant = 0; variant < 2; variant++) {
    ExtendedKalmanFilter::Config config;
    if (variant == 1) config.mag_outage_yaw_drift_deg_s = 0.0f;  // as it was without this
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
    rig.allowRealign = false;
    rig.run(ekf, 3.0f);
    ekf.updateMagnetometer(rig.magBody(0, 0), rig.magBody(1, 0), rig.magBody(2, 0), false);
    silence(ekf, rig, 30.0f);

    // The compass comes back reading 10 deg less than the estimate
    const Matrix<float, 3, 1> m = disturbedField(rig.magBody, 10.0f);
    const float yawBefore = ekf.getYawPitchRollDegrees()(0, 0);
    const float biasBefore = ekf.getGyroBias()(2, 0);
    if (variant == 0) {
      const double prior = yawVariance(ekf) + (15.0 * DEG) * (15.0 * DEG);
      gain = prior / (prior + config.mag_noise_variance);
    }
    ekf.updateMagnetometer(m(0, 0), m(1, 0), m(2, 0), false);
    yawStepDeg[variant] = wrapDeg(ekf.getYawPitchRollDegrees()(0, 0) - yawBefore);
    biasStepDps[variant] = (ekf.getGyroBias()(2, 0) - biasBefore) / DEG;
    EXPECT_EQ(ekf.getDiagnostics().mag_realigns, 1u);  // a Kalman step, not an alignment
    EXPECT_EQ(ekf.getDiagnostics().state_resets, 0u);
  }
  // sigma 15 deg against a compass sigma of 8.1 deg: 77 % of the 10 deg at once
  EXPECT_GT(gain, 0.75);
  EXPECT_LT(gain, 0.80);
  EXPECT_NEAR(yawStepDeg[0], -10.0 * gain, 0.2);
  // without it: the held variance, 0.5 % of it
  EXPECT_GT(yawStepDeg[1], -0.2f);
  EXPECT_LT(yawStepDeg[1], 0.0f);
  // and the gyro-z bias moves LESS for the larger correction, not more
  EXPECT_LE(std::fabs(biasStepDps[0]), std::fabs(biasStepDps[1]));
  EXPECT_LT(std::fabs(biasStepDps[0]), 0.02f);
}

// Only silence goes on that account. Time during which samples arrived and
// were rejected does not (a field that was refused for a reason is not given
// a large gain when it is let in), but silence is kept on the account until a
// sample is FUSED.
TEST(EKFReacquisitionTests, OnlySilenceCountsAndItIsKeptUntilASampleIsFused)
{
  ExtendedKalmanFilter::Config config;
  const double R = config.mag_noise_variance;
  auto boot = [&](ExtendedKalmanFilter &ekf, Rig &rig) {
    rig.allowRealign = false;
    rig.run(ekf, 2.0f);
    ekf.updateMagnetometer(rig.magBody(0, 0), rig.magBody(1, 0), rig.magBody(2, 0), false);
  };
  auto cycles = [](ExtendedKalmanFilter &ekf, const Rig &rig, int count) {
    for (int k = 0; k < count; k++) ekf.predict(0, 0, 0, rig.accelBody(0, 0), rig.accelBody(1, 0), rig.accelBody(2, 0), IMU_DT);
  };
  // Feeds one sample and returns the yaw sigma that was added before it was fused
  auto fuse = [&](ExtendedKalmanFilter &ekf, const Matrix<float, 3, 1> &m, bool allow = false) {
    const double before = yawVariance(ekf);
    ekf.updateMagnetometer(m(0, 0), m(1, 0), m(2, 0), allow);
    return addedYawSigmaDeg(before, yawVariance(ekf), R);
  };
  {
    // 9 s of samples that fail the strength gate (450 at 50 Hz), then a good one: nothing
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
    boot(ekf, rig);
    const Matrix<float, 3, 1> strong = rig.magBody * 2.0f;
    for (int k = 0; k < 450; k++) {
      cycles(ekf, rig, RIG_MAG_EVERY);
      ekf.updateMagnetometer(strong(0, 0), strong(1, 0), strong(2, 0), false);
    }
    ASSERT_EQ(ekf.getDiagnostics().mag_strength_rejects, 450u);
    cycles(ekf, rig, RIG_MAG_EVERY);
    EXPECT_NEAR(fuse(ekf, rig.magBody), 0.0, 0.02);
    EXPECT_EQ(ekf.getDiagnostics().mag_reject_streak, 0u);
  }
  {
    // 4 s of silence, then 3 s of rejected samples, then a good one: the 4 s
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
    boot(ekf, rig);
    silence(ekf, rig, 4.0f);
    const Matrix<float, 3, 1> strong = rig.magBody * 2.0f;
    for (int k = 0; k < 150; k++) {
      ekf.updateMagnetometer(strong(0, 0), strong(1, 0), strong(2, 0), false);
      cycles(ekf, rig, RIG_MAG_EVERY);
    }
    EXPECT_EQ(Access::usMagSilentUnfused(ekf), 4000000u);
    EXPECT_NEAR(fuse(ekf, rig.magBody), 0.5 * 4.0, 0.05);
    EXPECT_EQ(Access::usMagSilentUnfused(ekf), 0u);
  }
  {
    // Two silences of 0.4 s with one rejected sample in between: 0.8 s
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
    boot(ekf, rig);
    const Matrix<float, 3, 1> strong = rig.magBody * 2.0f;
    cycles(ekf, rig, 400);
    ekf.updateMagnetometer(strong(0, 0), strong(1, 0), strong(2, 0), false);
    cycles(ekf, rig, 400);
    EXPECT_NEAR(fuse(ekf, rig.magBody), 0.5 * 0.8, 0.02);
  }
  {
    // A compass that delivers every 99 ms is slow, not silent: 10 s of it add nothing
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
    boot(ekf, rig);
    for (int k = 0; k < 100; k++) {
      cycles(ekf, rig, 99);
      EXPECT_NEAR(fuse(ekf, rig.magBody), 0.0, 0.02) << "sample " << k;
    }
    EXPECT_EQ(ekf.getDiagnostics().yaw_holds, 0u);
  }
  {
    // Silence that ends with a direct re-alignment is settled by the alignment
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
    boot(ekf, rig);
    silence(ekf, rig, 4.0f);
    const Matrix<float, 3, 1> strong = rig.magBody * 2.0f;
    for (int k = 0; k < 501; k++) ekf.updateMagnetometer(strong(0, 0), strong(1, 0), strong(2, 0), true);
    ASSERT_EQ(ekf.getDiagnostics().mag_realigns, 2u);
    EXPECT_EQ(Access::usMagSilentUnfused(ekf), 0u);
    EXPECT_NEAR(fuse(ekf, strong, true), 0.0, 0.02);
  }
  {
    // A sample that is fused settles the account: gaps of 0.3 s that each end
    // with a fused sample never add up to an outage
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
    boot(ekf, rig);
    for (int gap = 1; gap <= 4; gap++) {
      cycles(ekf, rig, 300);
      EXPECT_NEAR(fuse(ekf, rig.magBody), 0.0, 0.02) << "gap " << gap;
      EXPECT_EQ(Access::usMagSilentUnfused(ekf), 0u) << "gap " << gap;
    }
  }
  {
    // With the direction gate on, a sample can be given the variance and then
    // be rejected. The variance is in P by then (and is held there), so the
    // account is settled all the same: the samples rejected after it add
    // nothing more.
    ExtendedKalmanFilter::Config gated;
    gated.mag_innovation_gate_chi2 = 6.63f;
    ExtendedKalmanFilter ekf(gated);
    Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
    boot(ekf, rig);
    silence(ekf, rig, 4.0f);
    const Matrix<float, 3, 1> turned = disturbedField(rig.magBody, 60.0f);
    const double before = yawVariance(ekf);
    ekf.updateMagnetometer(turned(0, 0), turned(1, 0), turned(2, 0), false);
    ASSERT_EQ(ekf.getDiagnostics().mag_innovation_rejects, 1u);
    const double afterFirst = yawVariance(ekf);
    // (2 deg)^2 was added; the hold that follows the rejection takes about 6 % off again
    EXPECT_GT(afterFirst - before, 0.85 * (2.0 * DEG) * (2.0 * DEG));
    EXPECT_LT(afterFirst - before, (2.0 * DEG) * (2.0 * DEG));
    EXPECT_EQ(Access::usMagSilentUnfused(ekf), 0u);
    for (int k = 0; k < 10; k++) {
      cycles(ekf, rig, RIG_MAG_EVERY);
      ekf.updateMagnetometer(turned(0, 0), turned(1, 0), turned(2, 0), false);
    }
    EXPECT_EQ(ekf.getDiagnostics().mag_innovation_rejects, 11u);
    EXPECT_LT(yawVariance(ekf), afterFirst);
    EXPECT_EQ(ekf.getDiagnostics().state_resets, 0u);
  }
}

// The clocks are microseconds in 32 bits: they stop at one hour instead of
// wrapping after 71 minutes (a wrapped clock would call a compass that has
// been dead for an hour "just seen")
TEST(EKFReacquisitionTests, FilterTimeClocksSaturateAtOneHour)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
  rig.allowRealign = false;
  rig.run(ekf, 3.0f);
  const uint32_t hour = 3600000000u;
  const auto &d = ekf.getDiagnostics();

  Access::usSinceMagSample(ekf) = hour - 30000u;
  Access::usSinceRangeFused(ekf) = hour - 30000u;
  const uint32_t holdsBefore = d.yaw_holds;
  silence(ekf, rig, 0.1f);  // 5 x 20 ms
  EXPECT_EQ(Access::usSinceMagSample(ekf), hour);
  EXPECT_EQ(Access::usSinceRangeFused(ekf), hour);
  EXPECT_EQ(d.yaw_holds, holdsBefore + 5u);  // still silent, still held
  ekf.predict(0, 0, 0, rig.accelBody(0, 0), rig.accelBody(1, 0), rig.accelBody(2, 0), 0.2f);  // a stall on top
  EXPECT_EQ(Access::usSinceMagSample(ekf), hour);

  // The account of unfused silence: an hour that was already there plus this hour
  Access::usMagSilentUnfused(ekf) = hour - 1000u;
  const Matrix<float, 3, 1> strong = rig.magBody * 2.0f;
  ekf.updateMagnetometer(strong(0, 0), strong(1, 0), strong(2, 0), false);  // rejected: the account stays open
  EXPECT_EQ(Access::usMagSilentUnfused(ekf), hour);
  EXPECT_EQ(Access::usSinceMagSample(ekf), 0u);

  // ... and the sample that is fused after it gets the cap of 90 deg
  const double before = yawVariance(ekf);
  ekf.updateMagnetometer(rig.magBody(0, 0), rig.magBody(1, 0), rig.magBody(2, 0), false);
  EXPECT_NEAR(addedYawSigmaDeg(before, yawVariance(ekf), config.mag_noise_variance), 90.0, 2.0);
  EXPECT_EQ(Access::usMagSilentUnfused(ekf), 0u);
  EXPECT_EQ(d.state_resets, 0u);
}

// What the clocks count is the time predict() integrated: all of dt up to
// 200 ms, 200 ms of a longer stall (ten sub-steps of 20 ms is all that is
// integrated of it), and nothing for a call that was refused or had dt == 0.
// The times of the rangefinder and barometer gates are times on these clocks.
TEST(EKFReacquisitionTests, FilterTimeIsTheTimeThatPredictIntegrated)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
  rig.allowRealign = false;
  rig.run(ekf, 2.0f);
  auto predict = [&](float dt) { ekf.predict(0, 0, 0, rig.accelBody(0, 0), rig.accelBody(1, 0), rig.accelBody(2, 0), dt); };

  ASSERT_TRUE(ekf.updateRangefinder(1.0f));
  ekf.updateMagnetometer(rig.magBody(0, 0), rig.magBody(1, 0), rig.magBody(2, 0), false);
  ASSERT_EQ(Access::usSinceRangeFused(ekf), 0u);
  ASSERT_EQ(Access::usSinceMagSample(ekf), 0u);
  ASSERT_EQ(Access::rangeGate(ekf).us_since_sample, 0u);
  const uint32_t sinceBaroSample = Access::baroGate(ekf).us_since_sample;  // (its last one came from the rig)

  struct Step
  {
    float dt;
    uint32_t us;
  };
  uint32_t expected = 0;
  for (const Step &s : {Step{0.001f, 1000u}, Step{0.020f, 20000u}, Step{0.150f, 150000u}, Step{0.200f, 200000u},
                        Step{0.300f, 200000u}, Step{5.0f, 200000u}, Step{0.0f, 0u}, Step{-0.001f, 0u}, Step{NaN, 0u}}) {
    predict(s.dt);
    expected += s.us;
    EXPECT_EQ(Access::usSinceRangeFused(ekf), expected) << "after dt = " << s.dt;
    EXPECT_EQ(Access::usSinceMagSample(ekf), expected) << "after dt = " << s.dt;
    EXPECT_EQ(Access::rangeGate(ekf).us_since_sample, expected) << "after dt = " << s.dt;
    EXPECT_EQ(Access::baroGate(ekf).us_since_sample, sinceBaroSample + expected) << "after dt = " << s.dt;
  }
  ekf.predict(NaN, 0, 0, rig.accelBody(0, 0), rig.accelBody(1, 0), rig.accelBody(2, 0), 0.3f);  // refused: no time
  EXPECT_EQ(Access::usSinceRangeFused(ekf), 771000u);
  EXPECT_EQ(ekf.getDiagnostics().rejected_inputs, 3u);
  EXPECT_EQ(ekf.getDiagnostics().state_resets, 0u);
}

// Holding the variance of a heading that has not been set yet must not get in
// the way of setting it
TEST(EKFYawHoldTests, HoldBeforeTheFirstAlignmentDoesNotDelayIt)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(130.0f * DEG, 0, 0));
  auto feed = [&](const Matrix<float, 3, 1> &m) { ekf.updateMagnetometer(m(0, 0), m(1, 0), m(2, 0), false); };
  for (int k = 0; k < 50; k++) feed(rig.magBody);  // the field strength is learned
  const auto &d = ekf.getDiagnostics();
  EXPECT_EQ(d.yaw_holds, 0u);
  for (int k = 0; k < 100; k++) feed(rig.magBody * 2.0f);
  EXPECT_EQ(d.yaw_holds, 100u);
  EXPECT_FALSE(ekf.isYawAligned());
  EXPECT_EQ(ekf.getYawPitchRollDegrees()(0, 0), 0.0f);
  feed(rig.magBody);
  EXPECT_TRUE(ekf.isYawAligned());
  EXPECT_EQ(d.mag_realigns, 1u);
  EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), 130.0f, 0.5f);
}

// --- Round 2: bounded direction gate ---------------------------------------------

// A sample of normal strength that fails the direction gate is ambiguous (the
// yaw estimate may be the wrong one), so that rejection is bounded: after
// mag_gate_max_consecutive_rejects in a row the samples are fused with the
// innovation clipped to the gate width, until one passes on its own.
TEST(EKFCompassGateTests, DirectionRejectionIsBoundedThenFusedWithAClippedInnovation)
{
  ExtendedKalmanFilter::Config config;
  config.mag_innovation_gate_chi2 = 6.63f;
  config.mag_gate_max_consecutive_rejects = 20;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
  rig.run(ekf, 1.5f);
  const Matrix<float, 3, 1> clean = rig.magBody;
  const Matrix<float, 3, 1> bad = disturbedField(clean, 45.0f, 1.3f);  // reads 45 deg less; 30 % stronger, inside the strength gate
  const float baseline = Access::magBaseline(ekf);
  const auto &d = ekf.getDiagnostics();
  auto yaw = [&] { return ekf.getYawPitchRollDegrees()(0, 0); };
  // five IMU cycles, then one compass sample (so the covariance stays at its working level)
  auto advance = [&] {
    for (int k = 0; k < 5; k++) {
      ekf.predict(0, 0, 0, 0, 0, G, IMU_DT);
      ekf.updateAccelerometer(0, 0, G);
    }
  };
  auto feed = [&](const Matrix<float, 3, 1> &m) { ekf.updateMagnetometer(m(0, 0), m(1, 0), m(2, 0), false); };

  // The first 20: rejected and held
  for (int k = 1; k <= 20; k++) {
    EXPECT_FALSE(ekf.isMagGateForcedOpen()) << "before sample " << k;
    advance();
    feed(bad);
    EXPECT_EQ(d.mag_innovation_rejects, (uint32_t)k);
  }
  EXPECT_TRUE(ekf.isMagGateForcedOpen());  // the bound is reached ...
  EXPECT_EQ(d.mag_forced_fusions, 0u);     // ... and nothing has been fused yet
  EXPECT_EQ(d.yaw_holds, 20u);
  EXPECT_EQ(d.mag_reject_streak, 20u);
  EXPECT_NEAR(yaw(), 30.0f, 0.01f);

  // The 21st is fused - pulling by one gate width, not by the 45 deg it reads
  advance();
  const double varYaw = yawVariance(ekf);
  const double S = varYaw + config.mag_noise_variance;
  const double gateWidthDeg = std::sqrt(config.mag_innovation_gate_chi2 * S) / DEG;
  const double clippedStepDeg = varYaw / S * gateWidthDeg;  // H K y
  ASSERT_LT(gateWidthDeg, 30.0);
  const float yawBefore = yaw();
  feed(bad);
  EXPECT_EQ(d.mag_forced_fusions, 1u);
  EXPECT_EQ(d.mag_innovation_rejects, 21u);
  EXPECT_EQ(d.mag_reject_streak, 21u);
  EXPECT_EQ(d.yaw_holds, 20u);
  EXPECT_TRUE(ekf.isMagGateForcedOpen());
  EXPECT_NEAR(yawBefore - yaw(), clippedStepDeg, 0.02 * clippedStepDeg);
  EXPECT_EQ(Access::magBaseline(ekf), baseline);

  // It stays that way - streaks running on, baseline not fed - until a sample
  // passes the gate on its own
  uint32_t forced = 1;
  float largestStep = 0.0f;
  bool passed = false;
  for (int k = 0; k < 2000 && !passed; k++) {
    advance();
    const float y0 = yaw();
    const uint32_t streak = d.mag_reject_streak;
    feed(bad);
    if (d.mag_reject_streak == 0) {
      passed = true;
      EXPECT_NE(Access::magBaseline(ekf), baseline);  // the first sample to feed the baseline again
    } else {
      forced++;
      ASSERT_EQ(d.mag_reject_streak, streak + 1);
      ASSERT_EQ(d.mag_forced_fusions, forced);
      ASSERT_TRUE(ekf.isMagGateForcedOpen());
      ASSERT_EQ(Access::magBaseline(ekf), baseline);
      largestStep = std::max(largestStep, y0 - yaw());
    }
  }
  ASSERT_TRUE(passed);
  EXPECT_FALSE(ekf.isMagGateForcedOpen());
  EXPECT_EQ(d.mag_forced_fusions, forced);
  EXPECT_EQ(d.mag_innovation_rejects, 20u + forced);
  EXPECT_EQ(d.yaw_holds, 20u);
  EXPECT_EQ(d.mag_realigns, 1u);  // yaw was never set directly
  EXPECT_LT(largestStep, 1.05 * clippedStepDeg);
  // it passed as soon as the remaining disagreement was inside the gate
  EXPECT_GT(yaw(), -15.0f + (float)gateWidthDeg - 1.0f);
  EXPECT_LT(yaw(), -15.0f + (float)gateWidthDeg + 0.1f);

  // From here the field is fused normally: no further reject, no further
  // forced fusion. (Yaw overshoots the compass heading on the way - the
  // one-sided innovations have moved the gyro-z bias estimate, as any large
  // yaw correction through the Kalman update does - but stays inside the gate.)
  float farthest = 0.0f;
  for (int k = 0; k < 1200; k++) {
    advance();
    feed(bad);
    farthest = std::max(farthest, std::fabs(yaw() + 15.0f));
  }
  EXPECT_LT(farthest, (float)gateWidthDeg);
  EXPECT_EQ(d.mag_forced_fusions, forced);
  EXPECT_EQ(d.mag_innovation_rejects, 20u + forced);
  EXPECT_EQ(d.mag_reject_streak, 0u);

  // ... and the count for the next disagreement starts from zero
  for (int k = 1; k <= 20; k++) {
    advance();
    feed(clean);
  }
  EXPECT_EQ(d.mag_forced_fusions, forced);
  EXPECT_EQ(d.mag_innovation_rejects, 40u + forced);
  advance();
  feed(clean);
  EXPECT_EQ(d.mag_forced_fusions, forced + 1);
  EXPECT_EQ(d.state_resets, 0u);
}

// A sample that fails the strength gate is corrupted, not ambiguous: the
// direction gate's forced path never fuses it, it does not count towards that
// bound, and it does not clear the count either. (What bounds the strength
// rejection is the reject streak of 500: see StrengthRejectionIsBounded...)
TEST(EKFCompassGateTests, StrengthRejectedSamplesAreNeverForcedAndDoNotTouchTheDirectionCount)
{
  ExtendedKalmanFilter::Config config;
  config.mag_innovation_gate_chi2 = 6.63f;
  config.mag_gate_max_consecutive_rejects = 20;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
  rig.run(ekf, 1.5f);
  const Matrix<float, 3, 1> bad = disturbedField(rig.magBody, 45.0f);            // direction only
  const Matrix<float, 3, 1> corrupt = disturbedField(rig.magBody, 45.0f, 2.0f);  // 45 deg off AND twice the strength
  const auto &d = ekf.getDiagnostics();
  auto feed = [&](const Matrix<float, 3, 1> &m, int count) {
    for (int k = 0; k < count; k++) ekf.updateMagnetometer(m(0, 0), m(1, 0), m(2, 0), false);
  };
  const FilterImage start = imageOf(ekf);
  auto stateUntouched = [&] { return std::memcmp(start.x, imageOf(ekf).x, sizeof start.x) == 0; };

  feed(bad, 10);
  feed(corrupt, 200);  // ten times the bound
  EXPECT_EQ(d.mag_strength_rejects, 200u);
  EXPECT_EQ(d.mag_forced_fusions, 0u);
  EXPECT_FALSE(ekf.isMagGateForcedOpen());
  feed(bad, 9);  // 19 direction rejects, the strength rejects in between did not clear them ...
  EXPECT_FALSE(ekf.isMagGateForcedOpen());
  feed(bad, 1);  // ... nor count: this is the 20th
  EXPECT_TRUE(ekf.isMagGateForcedOpen());
  EXPECT_EQ(d.mag_innovation_rejects, 20u);
  EXPECT_EQ(d.mag_reject_streak, 220u);
  EXPECT_EQ(d.yaw_holds, 220u);
  EXPECT_TRUE(stateUntouched());

  // Not even with the direction gate forced open is a corrupted sample fused
  // (270 more: the reject streak stands at 490, short of the 500 that would
  // re-learn the strength baseline)
  feed(corrupt, 270);
  EXPECT_EQ(d.mag_forced_fusions, 0u);
  EXPECT_EQ(d.mag_reject_streak, 490u);
  EXPECT_EQ(d.yaw_holds, 490u);
  EXPECT_TRUE(stateUntouched());
  EXPECT_TRUE(ekf.isMagGateForcedOpen());
  feed(bad, 1);
  EXPECT_EQ(d.mag_forced_fusions, 1u);
  EXPECT_FALSE(stateUntouched());
  EXPECT_EQ(d.mag_realigns, 1u);
  EXPECT_EQ(d.state_resets, 0u);
}

TEST(EKFCompassGateTests, BoundBelowOneIsTreatedAsOneAndADisabledGateNeverForces)
{
  for (int limit : {1, 0, -7}) {
    SCOPED_TRACE("limit " + std::to_string(limit));
    ExtendedKalmanFilter::Config config;
    config.mag_innovation_gate_chi2 = 6.63f;
    config.mag_gate_max_consecutive_rejects = limit;
    ExtendedKalmanFilter ekf(config);
    Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
    rig.run(ekf, 1.5f);
    const Matrix<float, 3, 1> bad = disturbedField(rig.magBody, 45.0f);
    const auto &d = ekf.getDiagnostics();
    EXPECT_FALSE(ekf.isMagGateForcedOpen());
    ekf.updateMagnetometer(bad(0, 0), bad(1, 0), bad(2, 0), false);  // rejected
    EXPECT_EQ(d.mag_forced_fusions, 0u);
    EXPECT_EQ(d.yaw_holds, 1u);
    EXPECT_TRUE(ekf.isMagGateForcedOpen());
    ekf.updateMagnetometer(bad(0, 0), bad(1, 0), bad(2, 0), false);  // forced
    EXPECT_EQ(d.mag_forced_fusions, 1u);
    EXPECT_EQ(d.mag_innovation_rejects, 2u);
    EXPECT_EQ(d.yaw_holds, 1u);
  }

  // Gate off: nothing is rejected, nothing clipped, nothing forced, nothing held
  ExtendedKalmanFilter::Config config;
  config.mag_innovation_gate_chi2 = 0.0f;
  config.mag_gate_max_consecutive_rejects = 1;
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
  rig.run(ekf, 1.5f);
  const Matrix<float, 3, 1> bad = disturbedField(rig.magBody, 45.0f);
  const double varYaw = yawVariance(ekf);
  const double fullStepDeg = varYaw / (varYaw + config.mag_noise_variance) * 45.0;
  const float yawBefore = ekf.getYawPitchRollDegrees()(0, 0);
  for (int k = 0; k < 3; k++) {
    ekf.updateMagnetometer(bad(0, 0), bad(1, 0), bad(2, 0), false);
    if (k == 0) EXPECT_NEAR(yawBefore - ekf.getYawPitchRollDegrees()(0, 0), fullStepDeg, 0.03 * fullStepDeg);
    EXPECT_FALSE(ekf.isMagGateForcedOpen());
  }
  const auto &d = ekf.getDiagnostics();
  EXPECT_EQ(d.mag_innovation_rejects, 0u);
  EXPECT_EQ(d.mag_forced_fusions, 0u);
  EXPECT_EQ(d.yaw_holds, 0u);
  EXPECT_EQ(d.mag_reject_streak, 0u);
}

// What flies is the default-constructed Config (main.cpp): the direction gate
// is OFF there, so a compass sample of normal strength is fused whatever its
// heading - while the strength gate keeps a field of the wrong strength out
// for 500 samples (10 s at the compass's 50 Hz) and then takes it for the new
// normal. (Changing a default means changing this test.)
TEST(EKFCompassGateTests, DefaultConfigHasTheDirectionGateOffAndTheStrengthGateOn)
{
  ExtendedKalmanFilter::Config config;
  EXPECT_EQ(config.mag_innovation_gate_chi2, 0.0f);
  EXPECT_EQ(config.mag_gate_max_consecutive_rejects, 500);
  EXPECT_EQ(config.mag_realign_reject_streak, 500);
  EXPECT_EQ(config.mag_outage_yaw_drift_deg_s, 0.5f);
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
  rig.run(ekf, 1.5f);
  const auto &d = ekf.getDiagnostics();

  // 60 deg off in direction, normal strength, motors running: fused at once
  const Matrix<float, 3, 1> turned = disturbedField(rig.magBody, 60.0f);
  const float yawBefore = ekf.getYawPitchRollDegrees()(0, 0);
  for (int k = 0; k < 600; k++) {
    ekf.updateMagnetometer(turned(0, 0), turned(1, 0), turned(2, 0), false);
    ASSERT_FALSE(ekf.isMagGateForcedOpen());
  }
  EXPECT_EQ(d.mag_innovation_rejects, 0u);
  EXPECT_EQ(d.mag_forced_fusions, 0u);
  EXPECT_EQ(d.mag_strength_rejects, 0u);
  EXPECT_EQ(d.yaw_holds, 0u);
  EXPECT_EQ(d.mag_realigns, 1u);  // the boot alignment only: pulled, never set
  EXPECT_GT(std::fabs(yawBefore - ekf.getYawPitchRollDegrees()(0, 0)), 30.0f);

  // twice the field strength, motors running: not fused for 500 samples, only held ...
  const float yawHeld = ekf.getYawPitchRollDegrees()(0, 0);
  const float baseline = Access::magBaseline(ekf);
  const Matrix<float, 3, 1> strong = rig.magBody * 2.0f;
  for (int k = 0; k < 500; k++) ekf.updateMagnetometer(strong(0, 0), strong(1, 0), strong(2, 0), false);
  EXPECT_EQ(d.mag_strength_rejects, 500u);
  EXPECT_EQ(d.yaw_holds, 500u);
  EXPECT_EQ(d.mag_realigns, 1u);
  EXPECT_EQ(ekf.getYawPitchRollDegrees()(0, 0), yawHeld);
  EXPECT_EQ(Access::magBaseline(ekf), baseline);
  // ... then it is the field the vehicle has: fused again, yaw pulled, never set
  float previous = yawHeld, largestStep = 0.0f;
  for (int k = 0; k < 100; k++) {
    ekf.updateMagnetometer(strong(0, 0), strong(1, 0), strong(2, 0), false);
    const float now = ekf.getYawPitchRollDegrees()(0, 0);
    largestStep = std::max(largestStep, std::fabs(wrapDeg(now - previous)));
    previous = now;
  }
  EXPECT_EQ(d.mag_strength_rejects, 500u);
  EXPECT_EQ(d.yaw_holds, 500u);
  EXPECT_EQ(d.mag_reject_streak, 0u);
  EXPECT_EQ(d.mag_realigns, 1u);
  EXPECT_NEAR(Access::magBaseline(ekf), 2.0f * baseline, 0.02f * baseline);
  EXPECT_GT(std::fabs(wrapDeg(previous - yawHeld)), 1.0f);  // moving back towards the undisturbed heading
  EXPECT_LT(largestStep, 5.0f);                              // in Kalman steps (the estimate is some 50 deg off)
  EXPECT_EQ(d.state_resets, 0u);
}

// With the motors running yaw is never SET from the compass, however long the
// two disagree: it is pulled there in clipped steps. The one exception is the
// first usable sample after a hard re-initialisation that could not keep the
// attitude, when the heading is unknown again.
TEST(EKFCompassGateTests, YawIsNeverSetDirectlyWhileMotorsRunExceptAfterAHardReinit)
{
  ExtendedKalmanFilter::Config config;
  config.mag_innovation_gate_chi2 = 6.63f;
  config.mag_gate_max_consecutive_rejects = 100;  // (2 s at 50 Hz instead of 10 s: keeps this test short)
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
  rig.run(ekf, 1.5f);
  const Matrix<float, 3, 1> clean = rig.magBody;
  const auto &d = ekf.getDiagnostics();
  auto yaw = [&] { return ekf.getYawPitchRollDegrees()(0, 0); };

  rig.magBody = disturbedField(clean, 45.0f);
  rig.allowRealign = false;
  float previous = yaw(), largestStep = 0.0f;
  rig.run(ekf, 20.0f, [&] {  // 1000 samples that read 45 deg less
    const float now = yaw();
    largestStep = std::max(largestStep, std::fabs(wrapDeg(now - previous)));
    previous = now;
  });
  EXPECT_EQ(d.mag_realigns, 1u);
  EXPECT_EQ(d.mag_innovation_rejects - d.mag_forced_fusions, 100u);  // rejected for the bound, then forced
  EXPECT_GT(d.mag_forced_fusions, 20u);  // (35 measured)
  EXPECT_EQ(d.mag_reject_streak, 0u);    // ... until the samples passed on their own again
  EXPECT_LT(largestStep, 1.0f);          // deg per IMU cycle: 0.65 measured (a direct re-alignment is one 45 deg step)
  EXPECT_LT(yaw(), 30.0f - 45.0f + 21.0f);  // within one gate width of what the compass reads
  EXPECT_GT(yaw(), 30.0f - 45.0f - 21.0f);
  EXPECT_EQ(d.state_resets, 0u);

  // The clean field is now the one that disagrees: rejected for the bound,
  // then forced again
  rig.magBody = clean;
  rig.run(ekf, 2.4f);  // 120 samples
  EXPECT_TRUE(ekf.isMagGateForcedOpen());
  EXPECT_EQ(d.mag_realigns, 1u);

  // Hard re-initialisation that has to give up the attitude (the quaternion
  // is unusable in the state and in the snapshot): the gate bookkeeping starts
  // over, yaw is flagged as not aligned, and the next sample sets it - motors
  // running or not
  for (int a = 0; a < 4; a++) {
    Access::x(ekf)(a, 0) = NaN;
    Access::xGood(ekf)(a, 0) = NaN;
  }
  ekf.predict(0, 0, 0, rig.accelBody(0, 0), rig.accelBody(1, 0), rig.accelBody(2, 0), IMU_DT);
  ASSERT_EQ(Access::hardReinits(ekf), 1u);
  ASSERT_FALSE(ekf.isYawAligned());
  EXPECT_FALSE(ekf.isMagGateForcedOpen());
  ekf.updateMagnetometer(clean(0, 0), clean(1, 0), clean(2, 0), false);
  EXPECT_TRUE(ekf.isYawAligned());
  EXPECT_EQ(d.mag_realigns, 2u);
  EXPECT_NEAR(yaw(), 30.0f, 0.5f);
}

// With the motors stopped nothing changes: after mag_realign_reject_streak
// disagreeing samples the compass heading is adopted directly. That takes
// precedence over the forced fusion, whose bound is reached at the same sample.
TEST(EKFCompassGateTests, RealignmentTakesPrecedenceOverForcedFusionWithMotorsStopped)
{
  ExtendedKalmanFilter::Config config;
  config.mag_innovation_gate_chi2 = 6.63f;
  ASSERT_EQ(config.mag_realign_reject_streak, config.mag_gate_max_consecutive_rejects);
  ExtendedKalmanFilter ekf(config);
  Rig rig(quatFromYawPitchRoll(30.0f * DEG, 0, 0));
  rig.run(ekf, 1.5f);
  const Matrix<float, 3, 1> bad = disturbedField(rig.magBody, 45.0f);
  const auto &d = ekf.getDiagnostics();
  for (int k = 0; k < 500; k++) ekf.updateMagnetometer(bad(0, 0), bad(1, 0), bad(2, 0), true);
  EXPECT_EQ(d.mag_innovation_rejects, 500u);
  EXPECT_EQ(d.mag_realigns, 1u);
  EXPECT_TRUE(ekf.isMagGateForcedOpen());
  EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), 30.0f, 0.5f);

  ekf.updateMagnetometer(bad(0, 0), bad(1, 0), bad(2, 0), true);
  EXPECT_EQ(d.mag_realigns, 2u);
  EXPECT_EQ(d.mag_forced_fusions, 0u);
  EXPECT_EQ(d.mag_innovation_rejects, 500u);
  EXPECT_FALSE(ekf.isMagGateForcedOpen());
  EXPECT_EQ(d.mag_reject_streak, 0u);
  EXPECT_NEAR(ekf.getYawPitchRollDegrees()(0, 0), 30.0f - 45.0f, 0.5f);
}

// --- Round 3: flights at the sensor rates of the vehicle ---------------------------

namespace
{
// A small flight simulation at the rates the filter really gets - IMU 1 kHz,
// compass 50 Hz, one barometer reading every 48 cycles, rangefinder 20 Hz
// (silent above 4 m) - with sensor noise, gyro biases and a 2 % gyro scale
// error, in the call order of main.cpp: predict, barometer, rangefinder,
// compass, accelerometer. Truth: attitude from body rates, height from a
// vertical acceleration. The accelerometer measures gravity plus that
// acceleration in the body frame (no horizontal acceleration: the vehicle
// turns on the spot). Every flight starts on the ground, where the filter
// boots.
struct Flight
{
  // truth
  Matrix<float, 4, 1> q;
  float alt = 0.05f, velz = 0.0f;
  float rateDps[3] = {0.0f, 0.0f, 0.0f};  // body rates
  float accelUp = 0.0f;                   // m/s^2
  // sensors
  float gyroBiasDps[3] = {0.3f, -0.2f, 0.25f};
  float gyroScale = 1.02f;
  float accelZError = 0.0f;   // m/s^2 on the body-z accelerometer reading
  float baroOffset = 0.0f;    // m
  float rangeOffset = 0.0f;   // m: a step in the ground
  float rangeCeiling = 4.0f;  // m
  bool compassOn = true;
  float magScale = 1.0f;
  bool motorsStopped = true;
  float accelNoise = 0.05f, gyroNoiseDps = 0.1f, magNoise = 0.005f, baroNoise = 0.10f, rangeNoise = 0.01f;
  std::mt19937 rng;
  std::normal_distribution<float> unit{0.0f, 1.0f};
  long i = 0;
  // the samples of the current cycle
  float gyro[3], accel[3], baro, range, mag[3];
  bool hasBaro = false, hasRange = false, hasMag = false;

  Flight(float yawDeg, float pitchDeg, float rollDeg, unsigned seed)
      : q(quatFromYawPitchRoll(yawDeg * DEG, pitchDeg * DEG, rollDeg * DEG)), rng(seed)
  {
  }

  float yawTrueDeg() const
  {
    const float q0 = q(0, 0), q1 = q(1, 0), q2 = q(2, 0), q3 = q(3, 0);
    return std::atan2(2.0f * (q0 * q3 + q1 * q2), q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3) / DEG;
  }

  // One IMU cycle: moves the truth and draws this cycle's sensor samples
  void advance()
  {
    const float wx = rateDps[0] * DEG, wy = rateDps[1] * DEG, wz = rateDps[2] * DEG;
    const float w = std::sqrt(wx * wx + wy * wy + wz * wz);
    if (w > 0.0f) {
      q = quaternionMultiplyHamiltonProduct(q, quatFromAxisAngle(wx / w, wy / w, wz / w, w * IMU_DT));
      q = normalizeQuaternion(q);
    }
    velz += accelUp * IMU_DT;
    alt += velz * IMU_DT;

    const Matrix<float, 3, 3> R_wb = quaternionToRotationMatrix(q).transpose();
    const Matrix<float, 3, 1> forceWorld = {{0.0f}, {0.0f}, {G + accelUp}};
    const Matrix<float, 3, 1> forceBody = R_wb * forceWorld;
    for (int a = 0; a < 3; a++) {
      gyro[a] = gyroScale * rateDps[a] + gyroBiasDps[a] + gyroNoiseDps * unit(rng);
      accel[a] = forceBody(a, 0) + accelNoise * unit(rng);
    }
    accel[2] += accelZError;

    hasBaro = i % RIG_BARO_EVERY == 0;
    if (hasBaro) baro = alt + baroOffset + baroNoise * unit(rng);
    hasRange = i % RIG_RANGE_EVERY == 0 && alt + rangeOffset < rangeCeiling;
    if (hasRange) range = alt + rangeOffset + rangeNoise * unit(rng);
    hasMag = compassOn && i % RIG_MAG_EVERY == 0;
    if (hasMag) {
      const Matrix<float, 3, 1> magRef = MAGNETIC_REFERENCE_VECTOR;
      const Matrix<float, 3, 1> m = R_wb * magRef;
      for (int a = 0; a < 3; a++) mag[a] = magScale * m(a, 0) + magNoise * unit(rng);
    }
    i++;
  }

  // Hands this cycle's samples to a filter
  void feed(ExtendedKalmanFilter &ekf) const
  {
    ekf.predict(gyro[0], gyro[1], gyro[2], accel[0], accel[1], accel[2], IMU_DT);
    if (hasBaro) ekf.updateBarometer(baro);
    if (hasRange) ekf.updateRangefinder(range);
    if (hasMag) ekf.updateMagnetometer(mag[0], mag[1], mag[2], motorsStopped);
    ekf.updateAccelerometer(accel[0], accel[1], accel[2]);
  }
};

// Worst estimation errors of one filter against the truth of a Flight
struct Errors
{
  float tilt = 0.0f, yaw = 0.0f, alt = 0.0f, velz = 0.0f;  // deg, deg, m, m/s
  float lastYaw = 0.0f;                                    // deg, signed: the error at the last cycle

  void note(ExtendedKalmanFilter &ekf, const Flight &flight)
  {
    // tilt: the angle between "up" as the estimate and as the truth see it from the body
    const Matrix<float, 3, 3> R_est = quaternionToRotationMatrix(ekf.getAttitudeQuaternion());
    const Matrix<float, 3, 3> R_true = quaternionToRotationMatrix(flight.q);
    float dot = 0.0f;
    for (int a = 0; a < 3; a++) dot += R_est(2, a) * R_true(2, a);
    tilt = std::max(tilt, std::acos(std::min(1.0f, std::max(-1.0f, dot))) / DEG);
    lastYaw = wrapDeg(ekf.getYawPitchRollDegrees()(0, 0) - flight.yawTrueDeg());
    yaw = std::max(yaw, std::fabs(lastYaw));
    alt = std::max(alt, std::fabs(ekf.getAltitude() - flight.alt));
    velz = std::max(velz, std::fabs(ekf.getVerticalVelocity() - flight.velz));
  }
};

// Flies `seconds` with one or two filters on the same data
void fly(
    Flight &flight,
    float seconds,
    ExtendedKalmanFilter &ekf,
    Errors *errors = nullptr,
    ExtendedKalmanFilter *other = nullptr,
    Errors *otherErrors = nullptr)
{
  const long cycles = std::lround(seconds / IMU_DT);
  for (long k = 0; k < cycles; k++) {
    flight.advance();
    flight.feed(ekf);
    if (errors) errors->note(ekf, flight);
    if (other) {
      flight.feed(*other);
      if (otherErrors) otherErrors->note(*other, flight);
    }
  }
}

// 2 s on the ground with the motors stopped (the filter boots and aligns),
// then up to `altitude` at 3 m/s^2 and 2 s of hover
void bootAndClimbTo(Flight &flight, float altitude, ExtendedKalmanFilter &ekf, ExtendedKalmanFilter *other = nullptr)
{
  fly(flight, 2.0f, ekf, nullptr, other);
  flight.motorsStopped = false;
  flight.accelNoise = 0.5f;  // motors running
  const float half = std::sqrt((altitude - flight.alt) / 3.0f);
  flight.accelUp = 3.0f;
  fly(flight, half, ekf, nullptr, other);
  flight.accelUp = -3.0f;
  fly(flight, half, ekf, nullptr, other);
  flight.accelUp = 0.0f;
  flight.velz = 0.0f;
  fly(flight, 2.0f, ekf, nullptr, other);
}

ExtendedKalmanFilter::Config configWithoutAltitudeGates()
{
  ExtendedKalmanFilter::Config config;
  config.range_innovation_gate_chi2 = 0.0f;
  config.baro_innovation_gate_chi2 = 0.0f;
  return config;
}

}  // namespace

// Boot on the ground in the stance the vehicle rests in, take off, hover,
// turn and climb. (The numbers in the comments: host simulation, 2026-12-07.)
TEST(EKFRealRatesTests, BootAlignmentHoverAndManoeuvre)
{
  ASSERT_EQ(RIG_MAG_EVERY, 20);
  ASSERT_EQ(RIG_BARO_EVERY, 48);
  ASSERT_EQ(RIG_RANGE_EVERY, 50);
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);
  Flight flight(135.0f, 0.0f, 5.8f, 11);
  const auto &d = ekf.getDiagnostics();

  // 50 samples (1.0 s) teach the field strength, the 51st sets yaw
  fly(flight, 1.0f, ekf);
  EXPECT_FALSE(ekf.isYawAligned());
  Errors boot;
  fly(flight, 0.001f, ekf, &boot);
  EXPECT_TRUE(ekf.isYawAligned());
  EXPECT_EQ(d.mag_realigns, 1u);
  fly(flight, 1.0f, ekf, &boot);
  EXPECT_LT(boot.yaw, 2.0f);   // deg, from the first aligned sample on: 0.92
  EXPECT_LT(boot.tilt, 0.3f);  // deg: 0.05
  EXPECT_LT(boot.alt, 0.05f);  // m: 0.013
  EXPECT_LT(boot.velz, 0.1f);  // m/s: 0.031

  // Take off to 1.5 m and hover
  Errors climb, hover;
  flight.motorsStopped = false;
  flight.accelNoise = 0.5f;
  flight.accelUp = 3.0f;
  fly(flight, 0.695f, ekf, &climb);
  flight.accelUp = -3.0f;
  fly(flight, 0.695f, ekf, &climb);
  flight.accelUp = 0.0f;
  flight.velz = 0.0f;
  ASSERT_NEAR(flight.alt, 1.5f, 0.01f);
  fly(flight, 10.0f, ekf, &hover);
  EXPECT_LT(climb.yaw, 1.0f);    // 0.23
  EXPECT_LT(climb.tilt, 0.5f);   // 0.09
  EXPECT_LT(climb.alt, 0.06f);   // 0.020
  EXPECT_LT(climb.velz, 0.15f);  // 0.055
  EXPECT_LT(hover.yaw, 1.0f);    // 0.25
  EXPECT_LT(hover.tilt, 0.6f);   // 0.20
  EXPECT_LT(hover.alt, 0.05f);   // 0.015
  EXPECT_LT(hover.velz, 0.1f);   // 0.037

  // Roll 30 deg and back, pitch -25 deg and back, yaw 90 deg, climbing 1 m
  // meanwhile (the gyro reads 2 % too much)
  Errors manoeuvre;
  auto turn = [&](int axis, float rate, float seconds) {
    flight.rateDps[axis] = rate;
    fly(flight, seconds, ekf, &manoeuvre);
    flight.rateDps[axis] = 0.0f;
  };
  flight.accelUp = 1.0f;
  turn(0, 150.0f, 0.2f);
  fly(flight, 0.8f, ekf, &manoeuvre);
  flight.accelUp = -1.0f;
  turn(0, -150.0f, 0.2f);
  turn(1, -125.0f, 0.2f);
  fly(flight, 0.4f, ekf, &manoeuvre);
  turn(1, 125.0f, 0.2f);
  flight.accelUp = 0.0f;
  flight.velz = 0.0f;
  turn(2, 90.0f, 1.0f);
  fly(flight, 2.0f, ekf, &manoeuvre);
  ASSERT_NEAR(flight.alt, 2.5f, 0.01f);
  ASSERT_NEAR(flight.yawTrueDeg(), -135.0f, 0.01f);
  EXPECT_LT(manoeuvre.yaw, 3.0f);    // 1.44
  EXPECT_LT(manoeuvre.tilt, 1.5f);   // 0.60
  EXPECT_LT(manoeuvre.alt, 0.05f);   // 0.013
  EXPECT_LT(manoeuvre.velz, 0.15f);  // 0.043

  // Nothing was held, rejected, withheld or recovered on the way
  EXPECT_EQ(d.yaw_holds, 0u);
  EXPECT_EQ(d.mag_strength_rejects, 0u);
  EXPECT_EQ(d.mag_realigns, 1u);
  EXPECT_EQ(d.range_rejects + d.range_reanchors, 0u);
  EXPECT_EQ(d.baro_rejects + d.baro_reanchors, 0u);
  EXPECT_EQ(d.state_resets, 0u);
  EXPECT_EQ(d.rejected_inputs, 0u);
  EXPECT_TRUE(gettersFinite(ekf));
}

// The compass stops in flight for 20 s while the gyro-z bias changes, and
// comes back: the drift is corrected by Kalman steps, most of it by the first
// one. Then, with the motors stopped, it stops again and comes back with a
// field 1.6 times as strong (a recalibration): refused for 500 samples (10 s),
// then taken for the new normal, and yaw is SET from it - with the
// configuration that flies, in which the direction gate is off.
TEST(EKFRealRatesTests, CompassOutageAndReturn)
{
  ExtendedKalmanFilter::Config config;
  ASSERT_EQ(config.mag_innovation_gate_chi2, 0.0f);
  ExtendedKalmanFilter ekf(config);
  Flight flight(-70.0f, 3.0f, -4.0f, 12);
  const auto &d = ekf.getDiagnostics();
  bootAndClimbTo(flight, 1.5f, ekf);
  ASSERT_TRUE(ekf.isYawAligned());
  ASSERT_EQ(d.yaw_holds, 0u);

  // In flight: silent for 20 s, and the gyro-z bias is 0.4 deg/s off meanwhile
  flight.compassOn = false;
  flight.gyroBiasDps[2] += 0.4f;
  Errors silent;
  fly(flight, 20.0f, ekf, &silent);
  EXPECT_GT(silent.yaw, 6.0f);  // deg: 7.9 (the test needs the drift)
  // held from predict: 0.1 s after the last sample, then every 0.02 s
  EXPECT_GE(d.yaw_holds, 995u);
  EXPECT_LE(d.yaw_holds, 996u);
  flight.compassOn = true;
  Errors firstSample, after;
  fly(flight, 0.02f, ekf, &firstSample);
  // sigma 0.5 deg/s x 20 s = 10 deg against the compass's 8.1 deg: 60 % at once
  EXPECT_LT(std::fabs(firstSample.lastYaw), 0.5f * silent.yaw);  // 3.0 of 7.9
  EXPECT_GT(std::fabs(firstSample.lastYaw), 0.2f * silent.yaw);
  fly(flight, 0.98f, ekf);
  fly(flight, 4.0f, ekf, &after);
  EXPECT_LT(after.yaw, 3.0f);  // from 1 s after the return on: 1.03
  EXPECT_EQ(d.mag_realigns, 1u);
  EXPECT_EQ(d.mag_strength_rejects, 0u);

  // Motors stopped: silent for 5 s with the bias off again, then back 1.6 times as strong
  flight.motorsStopped = true;
  flight.accelNoise = 0.05f;
  flight.compassOn = false;
  flight.gyroBiasDps[2] += 0.4f;
  fly(flight, 5.0f, ekf);
  flight.compassOn = true;
  flight.magScale = 1.6f;
  Errors rejected;
  fly(flight, 10.0f, ekf, &rejected);
  EXPECT_EQ(d.mag_strength_rejects, 500u);
  EXPECT_EQ(d.mag_realigns, 1u);
  EXPECT_GT(std::fabs(rejected.lastYaw), 8.0f);  // deg (yaw has been coasting for 15 s)
  fly(flight, 0.02f, ekf);  // the 501st
  EXPECT_EQ(d.mag_realigns, 2u);
  EXPECT_EQ(d.mag_strength_rejects, 500u);
  EXPECT_EQ(d.mag_reject_streak, 0u);
  Errors relearned;
  fly(flight, 3.0f, ekf, &relearned);
  EXPECT_LT(relearned.yaw, 2.0f);  // 0.23 right after it
  EXPECT_EQ(d.mag_strength_rejects, 500u);
  EXPECT_EQ(d.state_resets, 0u);
  EXPECT_TRUE(gettersFinite(ekf));
}

// The surface under a hovering vehicle is 1 m lower from one rangefinder
// sample to the next (the edge of a table), and 3 s later it is back. Without
// the gate each step is taken for motion (1.7 m/s of vertical velocity that
// is not there). With it the first two samples of a new level are held back
// and the third sets the altitude: the height is the height above what is
// underneath now, and the velocity estimate stays where it was.
// A step of 0.5 m is inside the 5 sigma gate (0.56 m) and is fused as it
// always was (KNOWN LIMITATIONS in the header): the filter with the gate is
// the filter without it, kick and all.
TEST(EKFRealRatesTests, RangefinderStep)
{
  for (const float step : {1.0f, -1.0f, 0.5f}) {
    SCOPED_TRACE("surface " + std::to_string(step) + " m lower");
    ExtendedKalmanFilter gated{ExtendedKalmanFilter::Config()}, ungated{configWithoutAltitudeGates()};
    Flight flight(20.0f, 2.0f, -3.0f, 13);
    bootAndClimbTo(flight, 1.5f, gated, &ungated);
    const auto &d = gated.getDiagnostics();
    // the take-off is no jump
    ASSERT_EQ(d.range_rejects + d.range_reanchors + d.baro_rejects + d.baro_reanchors, 0u);

    Errors g, u;
    flight.rangeOffset = step;
    fly(flight, 3.0f, gated, &g, &ungated, &u);
    EXPECT_NEAR(gated.getAltitude(), flight.alt + step, 0.05f);  // height above what is underneath now
    flight.rangeOffset = 0.0f;
    fly(flight, 3.0f, gated, &g, &ungated, &u);
    EXPECT_NEAR(gated.getAltitude(), flight.alt, 0.05f);

    if (std::fabs(step) > 0.56f) {
      EXPECT_LT(g.velz, 0.2f);  // m/s: 0.065
      EXPECT_GT(u.velz, 1.4f);  // 1.67
      EXPECT_EQ(d.range_rejects, 4u);
      EXPECT_EQ(d.range_reanchors, 2u);
    } else {
      EXPECT_GT(g.velz, 0.7f);  // 0.84
      EXPECT_EQ(g.velz, u.velz);
      EXPECT_EQ(gated.getAltitude(), ungated.getAltitude());
      EXPECT_EQ(gated.getVerticalVelocity(), ungated.getVerticalVelocity());
      EXPECT_EQ(d.range_rejects + d.range_reanchors, 0u);
    }
    // the baro bias moved with the altitude: nothing for the barometer to object to
    EXPECT_EQ(d.baro_rejects + d.baro_reanchors, 0u);
    EXPECT_EQ(d.state_resets, 0u);
  }
}

// The body-z accelerometer reads 5 m/s^2 too much for 5 s: the estimate is
// pushed away, and the altitude sensors are all that holds it. Their
// innovations grow far beyond the gate - and not one sample may be withheld
// for that: the gated filter IS the filter without gates here. (The gate of
// the previous round shut at 3.5 m/s^2 and let the velocity error run to
// 4 to 25 m/s.)
TEST(EKFRealRatesTests, AccelerometerErrorIsBoundedLikeTheUngatedFilter)
{
  for (const bool rangefinder : {true, false}) {
    SCOPED_TRACE(rangefinder ? "hover at 1.5 m with the rangefinder" : "hover at 6 m, barometer only");
    ExtendedKalmanFilter gated{ExtendedKalmanFilter::Config()}, ungated{configWithoutAltitudeGates()};
    Flight flight(20.0f, 2.0f, -3.0f, 14);
    bootAndClimbTo(flight, rangefinder ? 1.5f : 6.0f, gated, &ungated);
    const auto &d = gated.getDiagnostics();

    Errors g, u;
    flight.accelZError = 5.0f;
    fly(flight, 5.0f, gated, &g, &ungated, &u);
    flight.accelZError = 0.0f;
    fly(flight, 3.0f, gated, &g, &ungated, &u);

    EXPECT_EQ(d.range_rejects + d.range_reanchors + d.baro_rejects + d.baro_reanchors, 0u);
    EXPECT_LE(g.velz, 1.15f * u.velz);
    EXPECT_LE(g.alt, 1.15f * u.alt);
    // ... bit for bit, in fact
    EXPECT_EQ(gated.getAltitude(), ungated.getAltitude());
    EXPECT_EQ(gated.getVerticalVelocity(), ungated.getVerticalVelocity());
    // What "bounded" means here (2.12 m/s and 0.41 m with the rangefinder,
    // 4.42 m/s and 1.77 m without), and that it is over 3 s later
    EXPECT_GT(u.velz, 1.5f);
    EXPECT_LT(g.velz, rangefinder ? 2.6f : 5.3f);
    EXPECT_LT(g.alt, rangefinder ? 0.5f : 2.2f);
    EXPECT_LT(std::fabs(gated.getVerticalVelocity()), rangefinder ? 0.1f : 0.5f);
    EXPECT_EQ(d.state_resets, 0u);
  }
}

// The barometer reads 3 m more for 4 s (a pressure step) and then returns.
// Each change is held back for four readings and taken up by the BIAS with
// the fifth, 0.19 s after it began - while the rangefinder holds the
// altitude, when the barometer is all there is, and when the rangefinder is
// lost 0.3 s after the step. The pressure has changed, the altitude has not:
// neither the altitude nor the vertical velocity follows the step. (Without
// the gate the barometer-only filter climbs the whole step, and so does the
// one that loses its rangefinder.)
TEST(EKFRealRatesTests, BarometerStep)
{
  struct Case
  {
    const char *what;
    float altitude;       // m: the hover
    bool losesRangeAfterTheStep;
    float altError, velError, ungatedAltError;  // limits on the largest errors, m and m/s
  };
  const Case cases[] = {
      // (measured: 0.010 m and 0.035 m/s, 0.165 m without the gate)
      {"hover at 1.5 m with the rangefinder", 1.5f, false, 0.05f, 0.1f, 0.1f},
      // (0.20 m and 0.13 m/s, 3.62 m without the gate)
      {"hover at 6 m, barometer only", 6.0f, false, 0.5f, 0.3f, 2.5f},
      // (0.085 m and 0.082 m/s, 2.82 m without the gate)
      {"hover at 1.5 m, the rangefinder is lost 0.3 s after the step", 1.5f, true, 0.3f, 0.3f, 2.5f},
  };
  for (const Case &c : cases) {
    SCOPED_TRACE(c.what);
    ExtendedKalmanFilter gated{ExtendedKalmanFilter::Config()}, ungated{configWithoutAltitudeGates()};
    Flight flight(20.0f, 2.0f, -3.0f, 15);
    bootAndClimbTo(flight, c.altitude, gated, &ungated);
    const auto &d = gated.getDiagnostics();
    ASSERT_EQ(d.baro_rejects + d.baro_reanchors + d.range_rejects + d.range_reanchors, 0u);
    const float bias = gated.getBarometerBias();

    Errors g, u;
    flight.baroOffset += 3.0f;
    fly(flight, 0.3f, gated, &g, &ungated, &u);
    if (c.losesRangeAfterTheStep) flight.rangeCeiling = 0.0f;
    fly(flight, 3.7f, gated, &g, &ungated, &u);
    EXPECT_NEAR(gated.getBarometerBias(), bias + 3.0f, c.altError);
    EXPECT_EQ(d.baro_rejects, 4u);
    EXPECT_EQ(d.baro_reanchors, 1u);
    flight.baroOffset -= 3.0f;
    fly(flight, 4.0f, gated, &g, &ungated, &u);
    EXPECT_NEAR(gated.getBarometerBias(), bias, c.altError);

    EXPECT_EQ(d.baro_rejects, 8u);
    EXPECT_EQ(d.baro_reanchors, 2u);
    EXPECT_EQ(d.range_rejects + d.range_reanchors, 0u);
    EXPECT_LT(g.alt, c.altError);
    EXPECT_LT(g.velz, c.velError);
    EXPECT_GT(u.alt, c.ungatedAltError);
    EXPECT_LT(g.alt, u.alt);
    EXPECT_LT(g.velz, u.velz);
    EXPECT_NEAR(gated.getAltitude(), flight.alt, c.altError);  // and at the end
    EXPECT_EQ(d.state_resets, 0u);
  }
}
