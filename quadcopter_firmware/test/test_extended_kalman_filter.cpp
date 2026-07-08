// ExtendedKalmanFilter unit tests
//
// These are functional tests of the sensor fusion behavior, not just the
// matrix algebra: a static (or climbing) vehicle at a known attitude is
// simulated, physically consistent sensor data is fed at realistic rates
// (IMU 1 kHz, mag 200 Hz, baro 100 Hz, rangefinder 20 Hz), and the filter
// state is checked against the simulated truth.
//
// Conventions (matching the firmware):
//  - Accelerometer reads body z = +9.81 m/s^2 when sitting level
//  - Altitude and vertical velocity are positive-up
//  - Barometer measures altitude + a slowly drifting bias
//  - Rangefinder measures altitude directly (valid below ~4m)

#include <gtest/gtest.h>

#include <cmath>

#include "ExtendedKalmanFilter.h"

namespace
{

constexpr float G = 9.81f;
constexpr float DEG = (float)M_PI / 180.0f;
constexpr float IMU_DT = 0.001f;  // 1 kHz IMU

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
    if (i % 5 == 0) {  // 200 Hz mag
      ekf.updateMagnetometer(magBody(0, 0), magBody(1, 0), magBody(2, 0));
    }
    if (i % 10 == 0) {  // 100 Hz baro
      ekf.updateBarometer(altTrue + baroBiasTrue);
    }
    if (rangeValid && i % 50 == 0) {  // 20 Hz rangefinder
      ekf.updateRangefinder(altTrue);
    }
  }

  auto ypr = ekf.getYawPitchRollDegrees();
  return {ypr(0, 0), ypr(1, 0), ypr(2, 0), ekf.getAltitude(), ekf.getVerticalVelocity(), ekf.getBarometerBias()};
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
    if (i % 10 == 0) ekf.updateBarometer(altTrue + 0.8f);
    if (altTrue < 4.0f && i % 50 == 0) ekf.updateRangefinder(altTrue);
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
// step: predict clamps dt to 20ms.
TEST(EKFRobustnessTests, PredictClampsLargeDt)
{
  ExtendedKalmanFilter::Config config;
  ExtendedKalmanFilter ekf(config);

  // 100 deg/s pitch rate with a preposterous 10s dt: with the 20ms clamp the
  // attitude should advance by ~2 degrees, not spin 1000 degrees
  ekf.predict(0, 100.0f, 0, 0, 0, G, 10.0f);

  auto ypr = ekf.getYawPitchRollDegrees();
  EXPECT_NEAR(ypr(1, 0), 2.0f, 0.5f);
  EXPECT_NEAR(ekf.getAltitude(), 0.0f, 0.01f);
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
