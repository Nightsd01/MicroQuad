#include "ExtendedKalmanFilter.h"

#include <Logger.h>

#include <cmath>
#include <cstdint>
#include <stdexcept>  // For potential errors

#include "Constants.h"

// Small value to prevent division by zero
constexpr float EPSILON = 1e-9f;

namespace
{
// ---- Input validation --------------------------------------------------------
// IMU: just above the largest ranges the chip has (2000 deg/s, 16 g =
// 157 m/s^2), whatever range the firmware selects - a sample beyond them
// cannot be a measurement. (One 9000 deg/s sample moved tilt by 9 deg.)
constexpr float MAX_GYRO_INPUT_DEG_S = 2200.0f;
constexpr float MAX_ACCEL_INPUT_M_S2 = 200.0f;
// The others are generous physical limits. Their job is not plausibility
// checking but to guarantee that no intermediate product inside the filter
// can overflow float32, so a finite input can never turn into Inf/NaN on its
// own.
constexpr float MAX_MAG_INPUT = 1.0e6f;  // any calibrated unit
constexpr float MAX_BARO_ALT_INPUT_M = 1.0e5f;
constexpr float MAX_RANGE_INPUT_M = 1.0e3f;
constexpr float MAX_GPS_POS_INPUT_M = 1.0e6f;
constexpr float MAX_GPS_HDOP_INPUT = 1.0e4f;
constexpr float MAX_GPS_VEL_INPUT_M_S = 1.0e4f;
constexpr float MAX_GPS_VEL_SIGMA_INPUT_M_S = 1.0e4f;

// False for NaN and +/-Inf as well as for out-of-range values
inline bool finiteWithin(float value, float bound) { return std::fabs(value) <= bound; }

// ---- predict() time step -----------------------------------------------------
constexpr float MAX_DT_S = 0.02f;           // longest single integration step
constexpr int MAX_PREDICT_SUB_STEPS = 10;   // => at most 0.2 s integrated per call
constexpr float GYRO_LPF_TIME_CONSTANT_S = 0.100f;  // "the rate before a stall"
// The rate before a stall counts as a steady turn only if its mean is larger
// than this many times the mean deviation of the samples from it
constexpr float STEADY_TURN_FACTOR = 2.0f;

// Rotation rate (one axis) that both the rate before a stall and the sample
// after it vouch for: zero if they disagree in sign (or either is zero),
// otherwise the one of smaller magnitude.
inline float corroboratedRate(float before, float now)
{
  if (before > 0.0f && now > 0.0f) return before < now ? before : now;
  if (before < 0.0f && now < 0.0f) return before > now ? before : now;
  return 0.0f;
}

// ---- Filter time -------------------------------------------------------------
inline uint32_t addFilterTime(uint32_t clock_us, uint32_t elapsed_us, uint32_t limit_us)
{
  return (clock_us >= limit_us || elapsed_us >= limit_us - clock_us) ? limit_us : clock_us + elapsed_us;
}

// ---- State health ------------------------------------------------------------
// Numerical validity only (finite and far from float32 overflow), not
// plausibility: these never trigger on any physically reachable state.
constexpr float MAX_ATTITUDE_STATE_ABS = 1.0e3f;     // quaternion components (pre-normalisation), gyro bias (rad/s)
constexpr float MAX_TRANSLATION_STATE_ABS = 1.0e9f;  // altitude, positions (m), velocities (m/s), baro bias (m)
// Below |q| = 1e-4 the direction of the quaternion is dominated by float32
// cancellation error (~6e-8 absolute), so normalising it would produce an
// essentially arbitrary attitude; normalizeQuaternion()'s own fallback to
// identity (|q| <= 1e-9) lies inside this band. A legitimate additive update
// through a 180 degree error lands near |q| = 0.02 with the default tuning.
constexpr float MIN_QUAT_NORM_SQ = 1.0e-8f;

inline float stateBound(int idx)
{
  return (idx <= Q3_IDX || (idx >= BG_XIDX && idx <= BGZ_IDX)) ? MAX_ATTITUDE_STATE_ABS : MAX_TRANSLATION_STATE_ABS;
}

inline bool quaternionIsUsable(const Matrix<float, STATE_DIM, 1> &x)
{
  float norm_sq = 0.0f;
  for (int i = Q0_IDX; i <= Q3_IDX; ++i) {
    if (!finiteWithin(x(i, 0), MAX_ATTITUDE_STATE_ABS)) return false;
    norm_sq += x(i, 0) * x(i, 0);
  }
  return norm_sq >= MIN_QUAT_NORM_SQ;
}

// Every mutator leaves the attitude quaternion normalised, so on entry to the
// next one its squared norm is 1 to within rounding. Anything else means the
// state was corrupted in between, and it has to be caught HERE: an additive
// update applied to a zeroed quaternion yields a tiny but non-zero one whose
// direction is just the Kalman gain, and normalising that would pass off an
// arbitrary attitude as valid.
constexpr float QUAT_UNIT_NORM_SQ_TOLERANCE = 1.0e-3f;

inline bool quaternionIsUnit(const Matrix<float, STATE_DIM, 1> &x)
{
  const float norm_sq = x(Q0_IDX, 0) * x(Q0_IDX, 0) + x(Q1_IDX, 0) * x(Q1_IDX, 0) + x(Q2_IDX, 0) * x(Q2_IDX, 0) +
                        x(Q3_IDX, 0) * x(Q3_IDX, 0);
  return std::fabs(norm_sq - 1.0f) <= QUAT_UNIT_NORM_SQ_TOLERANCE;  // false for NaN/Inf
}

// All 14 entries finite and far from float32 overflow, quaternion long enough
// to be normalised without amplifying rounding error
inline bool stateVectorIsHealthy(const Matrix<float, STATE_DIM, 1> &x)
{
  if (!quaternionIsUsable(x)) return false;
  for (int i = ALT_IDX; i < (int)STATE_DIM; ++i) {
    if (!finiteWithin(x(i, 0), stateBound(i))) return false;
  }
  return true;
}

// A variance that is negative by less than this is float32 rounding noise and
// is set to exactly zero; anything more negative means the covariance is no
// longer valid. Each value is far below anything that could change the sign of
// an innovation variance (R is 3+ orders larger).
constexpr float NEGATIVE_VARIANCE_TOLERANCE[STATE_DIM] = {
    1e-7f, 1e-7f, 1e-7f, 1e-7f,  // quaternion components: (0.04 deg)^2
    1e-6f,                        // altitude: (1 mm)^2
    1e-7f,                        // vertical velocity: (0.3 mm/s)^2
    1e-8f, 1e-8f, 1e-8f,          // gyro bias: (0.006 deg/s)^2
    1e-6f,                        // baro bias: (1 mm)^2
    1e-4f, 1e-4f,                 // horizontal position: (1 cm)^2
    1e-6f, 1e-6f,                 // horizontal velocity: (1 mm/s)^2
};

// The four quaternion variances are different: every rotation mixes them (the
// direction of small variance turns through the components), so each one is a
// difference of terms as large as the LARGEST of the four and its rounding
// noise scales with that one. With yaw unobserved the largest reaches 0.1-0.3
// and a component that should be zero comes out at -1e-7..-6e-7 (measured: up
// to 3e-6 of the largest) - noise, not a broken covariance. The first sign of
// a covariance that really is turning indefinite was 1.7e-3 of the largest.
constexpr float QUATERNION_VARIANCE_RELATIVE_TOLERANCE = 1e-4f;

// How negative variance i may be and still count as rounding noise
inline float negativeVarianceTolerance(const Matrix<float, STATE_DIM, STATE_DIM> &P, int i)
{
  float tolerance = NEGATIVE_VARIANCE_TOLERANCE[i];
  if (i <= Q3_IDX) {
    for (int j = Q0_IDX; j <= Q3_IDX; ++j) {
      const float relative = QUATERNION_VARIANCE_RELATIVE_TOLERANCE * P(j, j);
      if (relative > tolerance) tolerance = relative;
    }
  }
  return tolerance;
}

// Escalation of the health net (see _recoverFromInvalidState)
constexpr uint32_t RECOVERY_SCORE_PER_CYCLE = 1000;
constexpr uint32_t HARD_REINIT_SCORE = 2500;
constexpr uint32_t HARD_REINIT_HOLDOFF_CYCLES = 5000;  // 5 s at the 1 kHz IMU rate

// Compass field-strength baseline
constexpr int MAG_NORM_LEARN_SAMPLES = 50;

// Filter time without a valid compass sample before predict() holds the yaw
// variance itself (0.1 s: five missed samples of the 50 Hz compass, so the
// hold never fires while the compass delivers), and the period of that hold
// while the silence lasts (the compass period). A hold once per compass
// period WHILE the compass delivers counts every sample twice: the yaw
// variance then claims 0.42 deg where 0.55 deg is right, and after a 1 deg/s
// step of the gyro-z bias the yaw error peaked at 4.4 to 4.5 deg instead of
// 3.1 to 3.2 deg (host simulation 2026-12-07, 4 seeds).
constexpr uint32_t MAG_SILENCE_HOLD_START_US = 100000;
constexpr uint32_t MAG_SILENCE_HOLD_PERIOD_US = 20000;

// A compass sample fused after more than this much compass silence first adds
// the yaw drift assumed for that time (Config::mag_outage_yaw_drift_deg_s),
// up to this much
constexpr uint32_t MAG_REACQUIRE_AFTER_US = 500000;
constexpr float MAG_REACQUIRE_MAX_SIGMA_RAD = 1.5707963f;  // 90 deg

// The rangefinder "holds the altitude" if one of its samples was fused (or
// re-anchored to) no longer ago than this. Only then does the first barometer
// reading after a barometer dropout set the baro bias: without a rangefinder
// nothing says whether the altitude or the pressure moved meanwhile, and the
// reading is fused as an ordinary update.
constexpr uint32_t RANGE_HOLDS_ALTITUDE_US = 500000;

// A rangefinder or barometer that delivered no valid sample for longer than
// this has dropped out (see _judgeJump)
constexpr uint32_t BARO_DROPOUT_US = 500000;
constexpr uint32_t RANGE_DROPOUT_US = 500000;
// The gate judges a sample against the one before it. Rangefinder samples
// further apart than this (more than five sample periods) say nothing about
// each other: the surface underneath can be another one by then, and a change
// of level must not wait for a second sample that may be as long in coming.
// The later sample is fused as it is. (The barometer delivers at a steady
// rate or not at all: its dropout time serves for both.)
constexpr uint32_t RANGE_REFERENCE_STALE_US = 275000;

// The reading of the rangefinder or barometer "is in the same place" as a
// sample if it is within this gate of it (the 99 % point of chi-square with
// one degree of freedom, 2.6 sigma). Used to decide whether a jump has stayed
// where it jumped to, and whether the first sample after a dropout agrees
// with the prediction.
constexpr float SAME_PLACE_CHI2 = 6.63f;

// A jump of the rangefinder or barometer reading has STAYED once the reading
// has been in the same place for this long.
//  - Rangefinder: three samples at its 20 Hz, two if they come further apart.
//    The altitude follows the surface, and a landing must not wait.
//  - Barometer: five samples at its 21 per second. Nothing is urgent about a
//    step of the pressure, and it goes into the barometer bias, which the
//    barometer alone cannot find again (it measures altitude plus bias): it
//    has to be certain.
constexpr uint32_t RANGE_JUMP_PERSIST_US = 90000;
constexpr uint32_t BARO_JUMP_PERSIST_US = 180000;

// Samples are held back for this long at most, counted from the first one
// held back; the first sample that comes later than that is fused. A reading
// that keeps jumping for longer without staying anywhere is no outlier,
// whatever else it is, and from then on the filter decides as it would
// without a gate.
//  - Rangefinder: the sample that comes 0.30 s after the first one held back
//    is fused, so six samples are held back at most and the state is without
//    the rangefinder for 0.35 s. (The time is set between two samples, not on
//    one: at exactly 0.30 s the jitter of the sample times would decide
//    whether it is that sample or the next.)
//  - Barometer: the reading that comes 0.53 s after the first one held back
//    is fused; eleven readings held back at most, 0.58 s without the
//    barometer.
constexpr uint32_t RANGE_JUMP_GIVE_UP_US = 280000;
constexpr uint32_t BARO_JUMP_GIVE_UP_US = 500000;

// The gate acts only on a QUIET reading. A jump out of a quiet reading means
// something: an outlier, or a change of level. A jump in a reading that is
// noisy anyway (an uneven surface, mixed returns, gusts, prop wash) does not,
// and holding back the samples that happen to lie far out would only bias the
// rest; such a reading is fused exactly as the filter without a gate fuses
// it.
// How quiet the reading is, is measured: the mean (over about 16 samples,
// 0.8 s) of the square of how far the innovation moves from one fused sample
// to the next, each in units of the innovation variance S of its sample -
// the units of the gate itself, so that the measure means the same while S
// changes (S is many times larger for the first sample after boot or after a
// dropout than for those that follow). Quiet means below
// QUIET_GATE_FRACTION_SQ of the gate, that is the reading moves by less than
// half the gate, rms, from sample to sample. White noise of 0.35 of the gate
// (about 0.2 m for the rangefinder and 0.4 m for the barometer with the
// default tuning) sits ON that limit and counts as quiet about half of the
// time; the gate acts reliably up to about 0.25 of the gate (measured
// 2026-12-08, see KNOWN LIMITATIONS in the header).
constexpr float QUIET_GATE_FRACTION_SQ = 0.25f;
constexpr float QUIET_ALPHA = 0.0625f;
// One sample counts for at most this many gates (squared), so that the gate
// acts again within about 2 s of quiet readings whatever came before
constexpr float QUIET_MOVE_CAP = 4.0f;
// After a dropout the reading has to show that it is quiet: it starts at
// this many times the limit, which takes 11 quiet samples to come down from
// (0.55 s at the rangefinder's 20 Hz) - more when the samples scatter, and 18
// when the first one was fused away from the prediction (see the header)
constexpr float QUIET_AFTER_DROPOUT = 2.0f;

// Hard re-initialisation that keeps the attitude (see _hardReinitialize):
// (6 deg)^2 of attitude error per axis is (3 deg in rad)^2 per quaternion
// component; (0.6 deg/s)^2 for a gyro bias whose value was kept
constexpr float REINIT_KEPT_QUAT_VARIANCE = 0.0523599f * 0.0523599f;
constexpr float REINIT_KEPT_GYRO_BIAS_VARIANCE = 0.0104720f * 0.0104720f;

// Jacobian of yaw = atan2(t1, t2) with respect to the (unit) quaternion.
// False where yaw is unobservable: cos^2(pitch) < 1e-4, i.e. within about
// 0.6 deg of pitch +/-90 deg.
inline bool yawJacobian(const Matrix<float, 4, 1> &q, Matrix<float, 1, STATE_DIM> &H)
{
  const float q0 = q(0, 0), q1 = q(1, 0), q2 = q(2, 0), q3 = q(3, 0);
  const float t1 = 2.0f * (q0 * q3 + q1 * q2);
  const float t2 = q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3;
  const float denom = t1 * t1 + t2 * t2;  // = cos^2(pitch)
  if (denom < 1e-4f) return false;
  H(0, Q0_IDX) = 2.0f * (t2 * q3 - t1 * q0) / denom;
  H(0, Q1_IDX) = 2.0f * (t2 * q2 - t1 * q1) / denom;
  H(0, Q2_IDX) = 2.0f * (t2 * q1 + t1 * q2) / denom;
  H(0, Q3_IDX) = 2.0f * (t2 * q0 + t1 * q3) / denom;
  return true;
}

inline uint32_t atLeastOne(int configured) { return configured < 1 ? 1u : (uint32_t)configured; }
}  // namespace

// Quaternion Helper Function Implementations
Matrix<float, 4, 1> quaternionMultiplyHamiltonProduct(const Matrix<float, 4, 1> &q1, const Matrix<float, 4, 1> &q2)
{
  Matrix<float, 4, 1> q_out;
  q_out(0, 0) = q1(0, 0) * q2(0, 0) - q1(1, 0) * q2(1, 0) - q1(2, 0) * q2(2, 0) - q1(3, 0) * q2(3, 0);  // w
  q_out(1, 0) = q1(0, 0) * q2(1, 0) + q1(1, 0) * q2(0, 0) + q1(2, 0) * q2(3, 0) - q1(3, 0) * q2(2, 0);  // x
  q_out(2, 0) = q1(0, 0) * q2(2, 0) - q1(1, 0) * q2(3, 0) + q1(2, 0) * q2(0, 0) + q1(3, 0) * q2(1, 0);  // y
  q_out(3, 0) = q1(0, 0) * q2(3, 0) + q1(1, 0) * q2(2, 0) - q1(2, 0) * q2(1, 0) + q1(3, 0) * q2(0, 0);  // z
  return q_out;
}

Matrix<float, 4, 1> normalizeQuaternion(Matrix<float, 4, 1> &q)
{
  float norm = sqrt(q(0, 0) * q(0, 0) + q(1, 0) * q(1, 0) + q(2, 0) * q(2, 0) + q(3, 0) * q(3, 0));
  if (norm > EPSILON) {
    q /= norm;
  } else {
    // Avoid division by zero, reset to identity
    q(0, 0) = 1.0f;
    q(1, 0) = 0.0f;
    q(2, 0) = 0.0f;
    q(3, 0) = 0.0f;
  }
  return q;
}

Matrix<float, 3, 3> quaternionToRotationMatrix(const Matrix<float, 4, 1> &q)
{
  float q0 = q(0, 0), q1 = q(1, 0), q2 = q(2, 0), q3 = q(3, 0);
  float q0q0 = q0 * q0, q1q1 = q1 * q1, q2q2 = q2 * q2, q3q3 = q3 * q3;
  float q0q1 = q0 * q1, q0q2 = q0 * q2, q0q3 = q0 * q3;
  float q1q2 = q1 * q2, q1q3 = q1 * q3;
  float q2q3 = q2 * q3;

  Matrix<float, 3, 3> R;
  R(0, 0) = q0q0 + q1q1 - q2q2 - q3q3;
  R(0, 1) = 2.0f * (q1q2 - q0q3);
  R(0, 2) = 2.0f * (q1q3 + q0q2);
  R(1, 0) = 2.0f * (q1q2 + q0q3);
  R(1, 1) = q0q0 - q1q1 + q2q2 - q3q3;
  R(1, 2) = 2.0f * (q2q3 - q0q1);
  R(2, 0) = 2.0f * (q1q3 - q0q2);
  R(2, 1) = 2.0f * (q2q3 + q0q1);
  R(2, 2) = q0q0 - q1q1 - q2q2 + q3q3;
  return R;  // This is rotation from Body to World. World to Body is transpose.
}

Matrix<float, 3, 1> getYawPitchRollDegreesFromQuaternion(const Matrix<float, 4, 1> &q)
{
  Matrix<float, 4, 1> q_norm = q;
  q_norm = normalizeQuaternion(q_norm);

  // Extract quaternion components
  // Assuming q = [q0, q1, q2, q3] where q0 is scalar (qw), q1=qx, q2=qy, q3=qz
  const float q0 = q_norm(0, 0);  // qw
  const float q1 = q_norm(1, 0);  // qx
  const float q2 = q_norm(2, 0);  // qy
  const float q3 = q_norm(3, 0);  // qz

  Matrix<float, 3, 1> ypr_deg;         // Output matrix [Yaw, Pitch, Roll] in degrees
  float yaw_rad, pitch_rad, roll_rad;  // Angles in radians

  // Pre-calculate intermediate values for efficiency
  const float q0q0 = q0 * q0;
  const float q1q1 = q1 * q1;
  const float q2q2 = q2 * q2;
  const float q3q3 = q3 * q3;

  const float q0q1 = q0 * q1;
  const float q0q2 = q0 * q2;
  const float q0q3 = q0 * q3;
  const float q1q2 = q1 * q2;
  const float q1q3 = q1 * q3;
  const float q2q3 = q2 * q3;

  // Pitch (y-axis rotation) calculation and gimbal lock check
  // sin(pitch) = 2 * (q0*q2 - q3*q1)
  float sinp_arg = 2.0f * (q0q2 - q1q3);

  // Use a small epsilon for floating point comparison to avoid issues near +/-1
  const float epsilon = 1e-6f;  // Adjust if necessary

  if (fabsf(sinp_arg) >= (1.0f - epsilon)) {
    // Gimbal lock: Pitch is +/- 90 degrees
    pitch_rad = copysignf(M_PI_2, sinp_arg);  // +/- pi/2 radians

    // In gimbal lock, yaw and roll are coupled.
    // Conventionally, set roll to 0 and calculate yaw.
    roll_rad = 0.0f;
    yaw_rad = copysignf(2.0f * atan2f(q1, q0), sinp_arg);  // Radians
  } else {
    // Normal case: Calculate pitch, roll, yaw in radians
    pitch_rad = asinf(sinp_arg);

    // Roll (x-axis rotation) = atan2(2*(q0*q1 + q2*q3), 1 - 2*(q1*q1 + q2*q2))
    roll_rad = atan2f(2.0f * (q0q1 + q2q3), q0q0 - q1q1 - q2q2 + q3q3);

    // Yaw (z-axis rotation) = atan2(2*(q0*q3 + q1*q2), 1 - 2*(q2*q2 + q3*q3))
    yaw_rad = atan2f(2.0f * (q0q3 + q1q2), q0q0 + q1q1 - q2q2 - q3q3);
  }

  // Convert radians to degrees before storing
  ypr_deg(0, 0) = RAD_TO_DEGS(yaw_rad);
  ypr_deg(1, 0) = RAD_TO_DEGS(pitch_rad);
  ypr_deg(2, 0) = RAD_TO_DEGS(roll_rad);

  return ypr_deg;
}

Matrix<float, 3, 1> rotateVectorByQuaternion(const Matrix<float, 3, 1> &v, const Matrix<float, 4, 1> &q)
{
  Matrix<float, 3, 3> R = quaternionToRotationMatrix(q);
  // We need world to body rotation for accel/mag prediction
  // Or body to world for rotating accel measurements
  // Let's assume quaternionToRotationMatrix gives Body->World
  // For predicting accel/mag (gravity/mag_ref in world -> body), use transpose
  // For prediction of vel_z from body accel, use R
  // Here, let's assume we rotate world vector v into body frame: use R^T
  return R.transpose() * v;
}

// EKF Implementation

ExtendedKalmanFilter::ExtendedKalmanFilter(const Config &config) : _config(config)
{
  // Initialize state vector _x
  _x.zeros();
  _x(Q0_IDX, 0) = 1.0f;   // Identity quaternion (w=1, x=0, y=0, z=0)
  _x(ALT_IDX, 0) = 0.0f;  // Start at relative altitude 0
  _x(VELZ_IDX, 0) = 0.0f;
  // Biases are initialized to zero

  // Initialize covariance matrix _PCovariance
  _setInitialCovariance();

  // Initialize base process noise Q_base (variances per second)
  _Q_base.zeros();
  // Simplified: Assume process noise affects quaternion attitude directly (tune
  // this)
  float quat_PCovariancerocess_noise = config.gyro_noise_density;  // Simplified link
  _Q_base(Q0_IDX, Q0_IDX) = quat_PCovariancerocess_noise;
  _Q_base(Q1_IDX, Q1_IDX) = quat_PCovariancerocess_noise;
  _Q_base(Q2_IDX, Q2_IDX) = quat_PCovariancerocess_noise;
  _Q_base(Q3_IDX, Q3_IDX) = quat_PCovariancerocess_noise;
  _Q_base(ALT_IDX, ALT_IDX) = 0.0f;                         // Altitude process noise comes via velocity state
  _Q_base(VELZ_IDX, VELZ_IDX) = config.velz_Process_noise;  // Uncertainty in vertical velocity prediction
                                                            // model
  _Q_base(BG_XIDX, BG_XIDX) = config.gyro_bias_random_walk;
  _Q_base(BGY_IDX, BGY_IDX) = config.gyro_bias_random_walk;
  _Q_base(BGZ_IDX, BGZ_IDX) = config.gyro_bias_random_walk;
  _Q_base(BBARO_IDX, BBARO_IDX) = config.baro_bias_random_walk;
  _Q_base(VN_IDX, VN_IDX) = config.horiz_accel_process_noise;
  _Q_base(VE_IDX, VE_IDX) = config.horiz_accel_process_noise;

  // Store measurement noise variances
  _R_accel = _config.accel_noise_variance;
  _R_mag = _config.mag_noise_variance;
  _R_baro = _config.baro_noise_variance;
  _R_range_finder = _config.range_noise_variance;

  // Set gravity vector based on config
  _gravity_world(2, 0) = _config.gravity_magnitude;

  // Set magnetic reference vector (NED frame, unit vector)
  // Assuming declination 0, inclination ~60 degrees (typical mid-latitude)
  // Set magnetic reference vector from config and normalize
  _mag_ref_world = _config.mag_reference_vector;
  float mag_norm = std::sqrt(_mag_ref_world.dot(_mag_ref_world));
  if (mag_norm > EPSILON) {
    _mag_ref_world /= mag_norm;
  } else {
    LOG_ERROR("Mag reference vector is zero, setting to horizontal north");
    _mag_ref_world(0, 0) = 1.0f;  // Horizontal north as fallback
    _mag_ref_world(1, 0) = 0.0f;
    _mag_ref_world(2, 0) = 0.0f;
  }

  // The freshly constructed filter is the first "last known good" state
  _takeGoodSnapshot();
}

void ExtendedKalmanFilter::_setInitialCovariance()
{
  _PCovariance.zeros();
  _PCovariance(Q0_IDX, Q0_IDX) = _config.initial_quat_uncertainty;  // Simplified: Treat quat uncertainty
                                                                    // element-wise
  _PCovariance(Q1_IDX, Q1_IDX) = _config.initial_quat_uncertainty;
  _PCovariance(Q2_IDX, Q2_IDX) = _config.initial_quat_uncertainty;
  _PCovariance(Q3_IDX, Q3_IDX) = _config.initial_quat_uncertainty;
  _PCovariance(ALT_IDX, ALT_IDX) = _config.initial_alt_uncertainty;
  _PCovariance(VELZ_IDX, VELZ_IDX) = _config.initial_velz_uncertainty;
  _PCovariance(BG_XIDX, BG_XIDX) = _config.initial_gyro_bias_uncertainty;
  _PCovariance(BGY_IDX, BGY_IDX) = _config.initial_gyro_bias_uncertainty;
  _PCovariance(BGZ_IDX, BGZ_IDX) = _config.initial_gyro_bias_uncertainty;
  _PCovariance(BBARO_IDX, BBARO_IDX) = _config.initial_baro_bias_uncertainty;
  _PCovariance(PN_IDX, PN_IDX) = _config.initial_horiz_pos_uncertainty;
  _PCovariance(PE_IDX, PE_IDX) = _config.initial_horiz_pos_uncertainty;
  _PCovariance(VN_IDX, VN_IDX) = _config.initial_horiz_vel_uncertainty;
  _PCovariance(VE_IDX, VE_IDX) = _config.initial_horiz_vel_uncertainty;
}

void ExtendedKalmanFilter::predict(
    float gyro_x_deg_s,
    float gyro_y_deg_s,
    float gyro_z_deg_s,
    float accel_x_m_s2,
    float accel_y_m_s2,
    float accel_z_m_s2,
    float dt)
{
  // Refuse the whole call on any non-finite or absurd argument: nothing in the
  // filter is touched
  if (!finiteWithin(gyro_x_deg_s, MAX_GYRO_INPUT_DEG_S) || !finiteWithin(gyro_y_deg_s, MAX_GYRO_INPUT_DEG_S) ||
      !finiteWithin(gyro_z_deg_s, MAX_GYRO_INPUT_DEG_S) || !finiteWithin(accel_x_m_s2, MAX_ACCEL_INPUT_M_S2) ||
      !finiteWithin(accel_y_m_s2, MAX_ACCEL_INPUT_M_S2) || !finiteWithin(accel_z_m_s2, MAX_ACCEL_INPUT_M_S2) ||
      !std::isfinite(dt) || dt < 0.0f) {
    _diag.rejected_inputs++;
    return;
  }
  if (dt == 0.0f) return;  // no time has passed

  // A new cycle (this predict plus the measurement updates that follow it)
  // starts here: a cycle that needed no recovery slowly forgives older ones.
  // The hold-off after a hard re-initialisation runs out either way.
  if (!_recovered_this_cycle && _recovery_score > 0) _recovery_score--;
  if (_hard_reinit_holdoff > 0) _hard_reinit_holdoff--;
  _recovered_this_cycle = false;

  // A single integration step longer than MAX_DT_S is not trusted (the
  // linearisation in F degrades), so a long dt (scheduler stall) is
  // integrated over the real elapsed time in equal sub-steps.
  //
  // What to integrate is the question: there is ONE gyro sample for the whole
  // gap, taken at its end. Clamping dt to MAX_DT_S loses the rotation of a
  // turn that went on through the stall. Holding the new sample over the
  // whole gap multiplies whatever that one sample contains by the stall
  // length: a rotation that only started at the end of the gap, or plain
  // noise. So, per axis, the new sample is integrated over MAX_DT_S - what a
  // clamped step does - and over the rest of the gap only a STEADY TURN that
  // was going on before the stall and still is:
  //  - the rate before the stall is the mean of the raw samples over about
  //    0.1 s (_gyro_lpf);
  //  - it is a steady turn only if that mean is larger than STEADY_TURN_FACTOR
  //    times the mean deviation of the samples from it (_gyro_dev). A vehicle
  //    that rocks or vibrates has rates of either sign around a small mean,
  //    and the rate it happened to have when the loop stalled says nothing
  //    about the gap: nothing is added, exactly as in a clamped step;
  //  - of a steady turn, the rate that the mean before and the sample after
  //    both vouch for is integrated (see corroboratedRate).
  // All of them are taken after subtracting the gyro bias estimate, so that a
  // bias does not count as a turn.
  // (Host simulation 2026-12-08, tilt error, median / worst seed, dt clamped
  // to 20 ms as it was before -> this rule. A 150 deg/s roll that has been
  // going on for 1 s, 200 ms stall: 27.3 / 27.6 deg -> 0.5 / 0.8. The same
  // roll 0.15 s old, 100 ms stall: 12.0 / 12.4 -> 2.6 / 3.0. Only 0.1 s old,
  // 200 ms stall: 26.9 / 27.4 -> 26.9 / 27.4 - too young to count as steady,
  // nothing gained and nothing lost. Rocking by +-3 deg at 5 Hz with a 200 ms
  // stall every second: 2.5 / 2.8 -> 2.5 / 2.8. Integrating whatever a 10 ms
  // low-pass showed before the stall, which this rule replaced, gave 24.8 /
  // 25.4 there.)
  //
  // The accelerometer sample is one noisy, vibration-laden reading as well:
  // it is integrated into velocity over MAX_DT_S in total, spread evenly over
  // the sub-steps, while velocity -> position uses the real time. The
  // velocity change that was not integrated is covered by the velocity
  // process noise, which is computed over the real time of every sub-step.
  int steps = 1;
  float dt_step = dt;
  float dt_vel_step = dt;
  float covered = dt;
  float gyro_deg_s[3] = {gyro_x_deg_s, gyro_y_deg_s, gyro_z_deg_s};
  if (dt > MAX_DT_S) {
    _diag.long_dt_predicts++;
    while (steps < MAX_PREDICT_SUB_STEPS && dt > (float)steps * MAX_DT_S) steps++;
    covered = dt < MAX_PREDICT_SUB_STEPS * MAX_DT_S ? dt : MAX_PREDICT_SUB_STEPS * MAX_DT_S;
    dt_step = covered / (float)steps;
    dt_vel_step = MAX_DT_S / (float)steps;

    // Effective rate for every sub-step: (new sample over MAX_DT_S + steady
    // turn over the rest) / covered, with the bias estimate added back because
    // _predictStep subtracts it
    for (int axis = 0; axis < 3; ++axis) {
      float bias_deg_s = RAD_TO_DEGS(_x(BG_XIDX + axis, 0));
      if (!std::isfinite(bias_deg_s)) bias_deg_s = 0.0f;  // (_predictStep fails on it and the cycle recovers)
      const float now = gyro_deg_s[axis] - bias_deg_s;
      const float before = _gyro_lpf[axis] - bias_deg_s;
      const bool steady_turn = std::fabs(before) > STEADY_TURN_FACTOR * _gyro_dev[axis];
      const float rest = steady_turn ? corroboratedRate(before, now) : 0.0f;
      gyro_deg_s[axis] = bias_deg_s + (now * MAX_DT_S + rest * (covered - MAX_DT_S)) / covered;
    }
  }

  bool ok = true;
  for (int k = 0; k < steps && ok; ++k) {
    ok = _predictStep(
        gyro_deg_s[0],
        gyro_deg_s[1],
        gyro_deg_s[2],
        accel_x_m_s2,
        accel_y_m_s2,
        accel_z_m_s2,
        dt_step,
        dt_vel_step,
        true);
  }

  _finishPredictCycle(
      ok,
      gyro_deg_s[0],
      gyro_deg_s[1],
      gyro_deg_s[2],
      accel_x_m_s2,
      accel_y_m_s2,
      accel_z_m_s2,
      dt_step,
      dt_vel_step,
      steps);

  // The rate before the NEXT stall: mean and mean deviation of the raw
  // samples over about 0.1 s
  {
    const float alpha = dt / (GYRO_LPF_TIME_CONSTANT_S + dt);
    const float raw[3] = {gyro_x_deg_s, gyro_y_deg_s, gyro_z_deg_s};
    for (int axis = 0; axis < 3; ++axis) {
      const float deviation = std::fabs(raw[axis] - _gyro_lpf[axis]);
      _gyro_dev[axis] += alpha * (deviation - _gyro_dev[axis]);
      _gyro_lpf[axis] += alpha * (raw[axis] - _gyro_lpf[axis]);
    }
  }

  // Filter time: what was really integrated
  const uint32_t elapsed_us = (uint32_t)(covered * 1.0e6f + 0.5f);
  _us_since_mag_sample = addFilterTime(_us_since_mag_sample, elapsed_us, FILTER_TIME_LIMIT_US);
  _us_since_silence_hold = addFilterTime(_us_since_silence_hold, elapsed_us, FILTER_TIME_LIMIT_US);
  _us_since_range_fused = addFilterTime(_us_since_range_fused, elapsed_us, FILTER_TIME_LIMIT_US);
  _range_gate.us_since_sample = addFilterTime(_range_gate.us_since_sample, elapsed_us, FILTER_TIME_LIMIT_US);
  _baro_gate.us_since_sample = addFilterTime(_baro_gate.us_since_sample, elapsed_us, FILTER_TIME_LIMIT_US);

  // Compass silent (not started yet, unplugged, driver stalled): the yaw
  // variance is held from here instead - see _holdYaw - once per compass
  // period. Never while the compass delivers: every sample it delivers is
  // already either fused or held, and a second hold per sample would count it
  // twice in the covariance. Runs after the cycle has been checked and its
  // snapshot taken, never on top of _predictStep.
  if (_us_since_mag_sample >= MAG_SILENCE_HOLD_START_US && _us_since_silence_hold >= MAG_SILENCE_HOLD_PERIOD_US) {
    _us_since_silence_hold = 0;
    _holdYaw();
  }
}

// One integration step. Kept out of line (and never nested) so a stalled loop
// does not grow the stack: predict() calls it in a loop, and the several
// 14x14 temporaries below exist once.
__attribute__((noinline)) bool ExtendedKalmanFilter::_predictStep(
    float gyro_x_deg_s,
    float gyro_y_deg_s,
    float gyro_z_deg_s,
    float accel_x_m_s2,
    float accel_y_m_s2,
    float accel_z_m_s2,
    float dt,
    float dt_vel,
    bool propagate_covariance)
{
  // Convert gyro to rad/s
  float gx = DEG_TO_RADS(gyro_x_deg_s);
  float gy = DEG_TO_RADS(gyro_y_deg_s);
  float gz = DEG_TO_RADS(gyro_z_deg_s);

  // Copy old state
  Matrix<float, STATE_DIM, 1> x_prev = _x;

  // Extract some sub-states
  Matrix<float, 4, 1> q_prev = x_prev.slice<4, 1>(Q0_IDX, 0);
  Matrix<float, 3, 1> b_g = x_prev.slice<3, 1>(BG_XIDX, 0);

  // Body-frame acceleration vector
  Matrix<float, 3, 1> a_body = {{accel_x_m_s2}, {accel_y_m_s2}, {accel_z_m_s2}};

  // Bias-corrected angular rates
  Matrix<float, 3, 1> omega = {{gx - b_g(0, 0)}, {gy - b_g(1, 0)}, {gz - b_g(2, 0)}};

  // --- 1) Attitude propagation ---
  Matrix<float, 3, 1> dtheta = omega * dt;
  float dtheta_norm_sq = dtheta.dot(dtheta);
  // The inputs were validated, so this can only be a non-finite gyro bias
  // state. (Without this check NaN falls into the small-angle branch below,
  // where normalizeQuaternion turns it into "no rotation".)
  if (!std::isfinite(dtheta_norm_sq)) return false;

  Matrix<float, 4, 1> delta_q;
  constexpr float ANGLE_TOL_SQ = 1e-12f;
  if (dtheta_norm_sq > ANGLE_TOL_SQ) {
    float dtheta_norm = std::sqrt(dtheta_norm_sq);
    float half_ang = 0.5f * dtheta_norm;
    float s = std::sin(half_ang);
    float c = std::cos(half_ang);

    Matrix<float, 3, 1> axis = dtheta * (1.0f / dtheta_norm);
    delta_q(0, 0) = c;
    delta_q(1, 0) = axis(0, 0) * s;
    delta_q(2, 0) = axis(1, 0) * s;
    delta_q(3, 0) = axis(2, 0) * s;
  } else {
    // small-angle approximation
    delta_q(0, 0) = 1.0f;
    delta_q(1, 0) = 0.5f * dtheta(0, 0);
    delta_q(2, 0) = 0.5f * dtheta(1, 0);
    delta_q(3, 0) = 0.5f * dtheta(2, 0);
    normalizeQuaternion(delta_q);
  }

  Matrix<float, 4, 1> q_new = quaternionMultiplyHamiltonProduct(q_prev, delta_q);
  // Health check BEFORE normalising: normalizeQuaternion would silently turn a
  // NaN or zero quaternion into identity ("level, yaw 0"). delta_q is a unit
  // quaternion, so q_new has the norm of q_prev, which must be 1.
  const float q_new_norm_sq = q_new.dot(q_new);
  if (!(std::fabs(q_new_norm_sq - 1.0f) <= QUAT_UNIT_NORM_SQ_TOLERANCE)) return false;
  q_new = normalizeQuaternion(q_new);

  // --- 2) Specific force in the world frame ---
  // Gravity only appears on world-z in the model, so the horizontal
  // components of R_bw * a_body are directly the horizontal acceleration
  // (attitude error leaks g*sin(theta) here - that is what GPS corrects,
  // and what sizes horiz_accel_process_noise)
  Matrix<float, 3, 3> R_bw = quaternionToRotationMatrix(q_new);
  Matrix<float, 3, 1> a_world = R_bw * a_body;
  float a_z = a_world(2, 0) - _config.gravity_magnitude;
  float a_wx = a_world(0, 0);
  float a_wy = a_world(1, 0);

  // --- 3) Integrate positions & velocities (trapezoidal, same scheme per axis) ---
  // dt_vel == dt except while predict() is splitting a long stall
  float velz_prev = x_prev(VELZ_IDX, 0);
  float alt_prev = x_prev(ALT_IDX, 0);
  float vn_prev = x_prev(VN_IDX, 0);
  float ve_prev = x_prev(VE_IDX, 0);

  float velz_new = velz_prev + a_z * dt_vel;
  float alt_new = alt_prev + velz_prev * dt + 0.5f * a_z * dt_vel * dt;

  // Write back to state
  _x.setSlice<4, 1>(Q0_IDX, 0, q_new);
  _x(VELZ_IDX, 0) = velz_new;
  _x(ALT_IDX, 0) = alt_new;
  _x(VN_IDX, 0) = vn_prev + a_wx * dt_vel;
  _x(PN_IDX, 0) = x_prev(PN_IDX, 0) + vn_prev * dt + 0.5f * a_wx * dt_vel * dt;
  _x(VE_IDX, 0) = ve_prev + a_wy * dt_vel;
  _x(PE_IDX, 0) = x_prev(PE_IDX, 0) + ve_prev * dt + 0.5f * a_wy * dt_vel * dt;

  // State-only mode (used once, right after a recovery, so the rotation of
  // that cycle is not lost)
  if (!propagate_covariance) return true;

  // --- 4) Build F with new partial derivatives ---
  Matrix<float, STATE_DIM, STATE_DIM> F =
      _calculateF(q_prev, omega(0, 0), omega(1, 0), omega(2, 0), a_body, dt, dt_vel);  // <-- CHANGED

  // --- 5) Build Q (always over the real time covered by this step) ---
  Matrix<float, STATE_DIM, STATE_DIM> Q = _calculateQ(q_prev, dt);

  // --- 6) Covariance propagation ---
  // Sequenced into separate statements to bound simultaneous expression-
  // template temporaries: at 14 states each NxN matrix is ~784B of stack
  {
    Matrix<float, STATE_DIM, STATE_DIM> FP = F * _PCovariance;
    _PCovariance = FP * F.transpose();
  }
  _PCovariance = _PCovariance + Q;
  _PCovariance = (_PCovariance + _PCovariance.transpose()) * 0.5f;  // enforce symmetry
  _projectQuaternionCovariance();  // (q_new is normalised)
  return true;
}

// Runs once per predict(), after the integration steps have returned (so its
// frame is never stacked on top of theirs).
__attribute__((noinline)) void ExtendedKalmanFilter::_finishPredictCycle(
    bool steps_ok,
    float gyro_x_deg_s,
    float gyro_y_deg_s,
    float gyro_z_deg_s,
    float accel_x_m_s2,
    float accel_y_m_s2,
    float accel_z_m_s2,
    float dt,
    float dt_vel,
    int steps)
{
  // Full check, once per IMU cycle: every state entry, every covariance entry
  if (steps_ok && _stateIsHealthy() && _checkCovariance(true)) {
    _takeGoodSnapshot();
    return;
  }

  // Rare path. Go back to the last state/covariance that passed this check
  // (or hard re-initialise if that keeps failing) ...
  _recoverFromInvalidState("predict");

  // ... and re-apply only the state part of this cycle's propagation, so the
  // rotation measured by the gyro during this cycle is not lost. The restored
  // covariance is left as it is (one cycle of growth is immaterial).
  bool ok = true;
  for (int k = 0; k < steps && ok; ++k) {
    ok = _predictStep(
        gyro_x_deg_s,
        gyro_y_deg_s,
        gyro_z_deg_s,
        accel_x_m_s2,
        accel_y_m_s2,
        accel_z_m_s2,
        dt,
        dt_vel,
        false);
  }
  if (ok && _stateIsHealthy()) {
    _x_good = _x;  // covariance still equals _P_good
  } else {
    _x = _x_good;
  }
}

// --- State health net ---------------------------------------------------------

bool ExtendedKalmanFilter::_stateIsHealthy() const { return stateVectorIsHealthy(_x); }

bool ExtendedKalmanFilter::_checkCovariance(bool all_entries)
{
  for (int i = 0; i < (int)STATE_DIM; ++i) {
    const float variance = _PCovariance(i, i);
    if (!(variance >= 0.0f)) {
      // NaN, or negative: rounding noise is floored, anything else is a failure
      if (!(variance >= -negativeVarianceTolerance(_PCovariance, i))) return false;
      _PCovariance(i, i) = 0.0f;
    } else if (!std::isfinite(variance)) {
      return false;
    }
  }
  if (all_entries) {
    for (size_t k = 0; k < STATE_DIM * STATE_DIM; ++k) {
      if (!std::isfinite(_PCovariance[k])) return false;
    }
  }
  return true;
}

bool ExtendedKalmanFilter::_acceptUpdatedState(const char *source)
{
  if (!_stateIsHealthy() || !_checkCovariance(false)) {
    _recoverFromInvalidState(source);
    return false;
  }

  // Only now is it safe to renormalise the quaternion
  Matrix<float, 4, 1> q = _x.slice<4, 1>(Q0_IDX, 0);
  q = normalizeQuaternion(q);
  _x.setSlice<4, 1>(Q0_IDX, 0, q);
  // ... and the covariance has to follow that normalisation
  _projectQuaternionCovariance();
  return true;
}

// Applies the quaternion normalisation to the covariance: P <- J P J^T with
// J = I - q q^T on the quaternion block (identity elsewhere), q the unit state
// quaternion.
//
// The state is renormalised after every operation, which removes any error
// along q - but the covariance was never told. Its variance along q, q^T P q,
// has no process noise (Q is built orthogonal to q) and is squeezed to ~5e-8
// by the accelerometer update, which "observes" that direction (H q = 2 h).
// Next to a large yaw variance (no compass fused) float32 rounding takes it
// slightly negative, and a negative variance is unstable under that update:
// p' = p R'/(p + R') with R' = R_accel/(2g)^2 grows in magnitude until the
// innovation variance reaches zero (roughly 20 s from -1e-7), after which
// single accelerometer samples moved yaw by tens of degrees and the vertical
// states diverged (host simulation, 2026-12-06; in every run the one negative
// eigenvalue of the quaternion block was q^T P q). Projecting pins q^T P q,
// and the covariance between the norm direction and every other state, at
// zero.
//
// In place - 4 rows, then the 4 columns of the 4x4 block - because there is
// no stack for a 14x14 temporary in these call chains. The lower cross block
// is then copied from the upper one (it is its transpose) and the 4x4 block
// averaged, so the result is exactly symmetric.
__attribute__((noinline)) void ExtendedKalmanFilter::_projectQuaternionCovariance()
{
  const float q[4] = {_x(Q0_IDX, 0), _x(Q1_IDX, 0), _x(Q2_IDX, 0), _x(Q3_IDX, 0)};

  // Rows: P <- J P
  for (int j = 0; j < (int)STATE_DIM; ++j) {
    float w = 0.0f;
    for (int a = 0; a < 4; ++a) w += q[a] * _PCovariance(Q0_IDX + a, j);
    for (int a = 0; a < 4; ++a) _PCovariance(Q0_IDX + a, j) -= q[a] * w;
  }
  // Columns of the quaternion block: (J P) J^T
  for (int i = 0; i < 4; ++i) {
    float w = 0.0f;
    for (int a = 0; a < 4; ++a) w += _PCovariance(Q0_IDX + i, Q0_IDX + a) * q[a];
    for (int a = 0; a < 4; ++a) _PCovariance(Q0_IDX + i, Q0_IDX + a) -= w * q[a];
  }
  for (int a = 0; a < 4; ++a) {
    for (int b = a + 1; b < 4; ++b) {
      const float mean = 0.5f * (_PCovariance(Q0_IDX + a, Q0_IDX + b) + _PCovariance(Q0_IDX + b, Q0_IDX + a));
      _PCovariance(Q0_IDX + a, Q0_IDX + b) = mean;
      _PCovariance(Q0_IDX + b, Q0_IDX + a) = mean;
    }
  }
  // Cross blocks: the lower one is the transpose of the upper one
  for (int a = 0; a < 4; ++a) {
    for (int j = Q3_IDX + 1; j < (int)STATE_DIM; ++j) {
      _PCovariance(j, Q0_IDX + a) = _PCovariance(Q0_IDX + a, j);
    }
  }
}

void ExtendedKalmanFilter::_takeGoodSnapshot()
{
  _x_good = _x;
  _P_good = _PCovariance;
  _yaw_aligned_good = _yaw_aligned;
}

// The state or covariance is not usable (non-finite, absurd, zero quaternion,
// negative variance). Re-initialising to identity / boot covariance in flight
// would be far worse than the fault: the attitude would read "level, yaw 0"
// and the boot covariance gives the next accelerometer sample a gain near 1.
// So the first response is to go back to the last state AND covariance that
// passed the full check (at most one IMU cycle old), which drops the offending
// operation and nothing else.
//
// Escalation: if that does not stick, the snapshot itself reproduces the
// fault, and only then is the covariance rebuilt (the state still continues
// from the last good one, see _hardReinitialize). "Does not stick" is the
// score below: every cycle that needed a recovery adds 1000, every cycle that
// follows a clean one takes 1 off, and the third recovery escalates if the
// score then exceeds 2500 - i.e. three recovery cycles in a row, or three
// with fewer than 500 taken off between the first and the third IN TOTAL.
// Evenly spaced faults escalate at the third if they are at most 250 cycles
// apart (a sensor update at >= 4 Hz that fails every time), at the fourth if
// they are 251 to 500 cycles apart, later and later beyond that, and never
// if they are more than 1000 cycles apart. One recovery handles a transient;
// a second can be the same transient met again; a third after two restores
// is deterministic.
//
// A hard re-initialisation is rate-limited: repeating it at the fault rate
// would hold the covariance at its rebuilt values - exactly the in-flight
// condition this net exists to avoid. So after one hard re-initialisation
// every further recovery is a plain restore for HARD_REINIT_HOLDOFF_CYCLES
// predict cycles. The hold-off runs out even if the recoveries never stop: a
// failure that persists costs the measurement updates of every cycle it is
// answered with a restore (the filter coasts on gyro and accelerometer), and
// if the covariance is what keeps failing only another rebuild ends that.
__attribute__((noinline)) void ExtendedKalmanFilter::_recoverFromInvalidState(const char *source)
{
  (void)source;
  _diag.state_resets++;
  if (!_recovered_this_cycle) {
    _recovered_this_cycle = true;
    // (saturates one step above the threshold: cannot overflow, and is
    // forgiven within 3500 clean cycles)
    if (_recovery_score <= HARD_REINIT_SCORE) _recovery_score += RECOVERY_SCORE_PER_CYCLE;
  }
  // The auxiliary filters are not part of the snapshot
  _sanitizeAuxiliaryFilters();

  // A snapshot that does not pass the check itself cannot be restored. Every
  // snapshot is taken with a normalised quaternion, so one that is not of unit
  // length was damaged afterwards - and restoring it would make every later
  // predict fail on its own quaternion check (attitude frozen).
  const bool snapshot_state_ok = stateVectorIsHealthy(_x_good) && quaternionIsUnit(_x_good);
  bool hard = !snapshot_state_ok || (_recovery_score > HARD_REINIT_SCORE && _hard_reinit_holdoff == 0);
  if (!hard) {
    _x = _x_good;
    _PCovariance = _P_good;
    _yaw_aligned = _yaw_aligned_good;
    if (!_checkCovariance(true)) hard = true;  // (the snapshot's covariance)
  }
  if (hard) _hardReinitialize();

  // Event-driven and bounded: the first three, then every power of two
  const uint32_t n = _diag.state_resets;
  if (n <= 3 || (n & (n - 1)) == 0) {
    LOG_ERROR(
        "EKF: invalid state/covariance after %s - %s (recovery #%u)",
        source,
        !hard ? "restored last good state" : _yaw_aligned ? "HARD RE-INIT, attitude kept" : "HARD RE-INIT, yaw not aligned",
        (unsigned)n);
  }
}

// Last resort (see _recoverFromInvalidState): rebuilds the covariance and
// keeps as much of the state as is still usable - above all the attitude.
//
// The state to continue from is the LAST GOOD one, not the current one: what
// is in _x now is the output of the operation that just failed (finite does
// not mean right), and inside predict() it may already contain this cycle's
// propagation, which _finishPredictCycle applies again after the recovery.
// The current value is used only where the snapshot is not usable, identity /
// 0 only where neither is. (A current value used inside predict() - possible
// only with a damaged snapshot - can therefore carry one cycle of propagation
// twice; the alternative would be to throw it away.)
__attribute__((noinline)) void ExtendedKalmanFilter::_hardReinitialize()
{
  // Attitude, as a block. A snapshot quaternion that is not of unit length was
  // damaged after it was taken, so a usable current one is preferred to it.
  // The yaw-aligned flag is the one that belongs to the quaternion kept.
  const bool current_usable = quaternionIsUsable(_x);
  bool attitude_kept = true;
  bool yaw_aligned = _yaw_aligned;
  if (quaternionIsUnit(_x_good) || (!current_usable && quaternionIsUsable(_x_good))) {
    for (int i = Q0_IDX; i <= Q3_IDX; ++i) _x(i, 0) = _x_good(i, 0);
    yaw_aligned = _yaw_aligned_good;
  } else if (!current_usable) {
    _x(Q0_IDX, 0) = 1.0f;
    _x(Q1_IDX, 0) = 0.0f;
    _x(Q2_IDX, 0) = 0.0f;
    _x(Q3_IDX, 0) = 0.0f;
    attitude_kept = false;
    yaw_aligned = false;
  }
  Matrix<float, 4, 1> q = _x.slice<4, 1>(Q0_IDX, 0);
  q = normalizeQuaternion(q);
  _x.setSlice<4, 1>(Q0_IDX, 0, q);

  // Everything else, entry by entry: the last good value, else the current
  // one, else 0
  bool gyro_bias_kept[3] = {true, true, true};
  for (int i = ALT_IDX; i < (int)STATE_DIM; ++i) {
    if (finiteWithin(_x_good(i, 0), stateBound(i))) {
      _x(i, 0) = _x_good(i, 0);
    } else if (!finiteWithin(_x(i, 0), stateBound(i))) {
      _x(i, 0) = 0.0f;
      if (i >= BG_XIDX && i <= BGZ_IDX) gyro_bias_kept[i - BG_XIDX] = false;
    }
  }

  _setInitialCovariance();
  if (attitude_kept) {
    // The attitude that is kept is a good estimate, a few degrees off at
    // worst - not the unknown attitude the boot covariance stands for. With
    // the boot values the accelerometer gain is near 1, and in a banked turn
    // (where the accelerometer does not point along gravity) the very next
    // sample wrenched the kept attitude towards the thrust axis. So: 6 deg of
    // attitude error per axis, and 0.6 deg/s for every gyro bias whose value
    // was kept. Everything else gets its boot variance.
    // (Host simulation 2026-12-07, hard re-initialisation in a 20 deg bank,
    // 4 seeds each, against the boot values with a compass re-alignment as
    // it was before. Accelerometer noise 1.0 m/s^2: largest single-cycle
    // attitude change 4.7 to 15.1 deg, before 12.4 to 62.1 deg. 2.0 m/s^2:
    // tilt error 6.2 to 14.6 deg at most in the next 3 s, before beyond
    // 100 deg in all four runs.)
    for (int i = Q0_IDX; i <= Q3_IDX; ++i) _PCovariance(i, i) = REINIT_KEPT_QUAT_VARIANCE;
    for (int axis = 0; axis < 3; ++axis) {
      if (gyro_bias_kept[axis]) _PCovariance(BG_XIDX + axis, BG_XIDX + axis) = REINIT_KEPT_GYRO_BIAS_VARIANCE;
    }
  }
  _projectQuaternionCovariance();  // nothing is uncertain along q: it has just been normalised

  // A kept attitude keeps its heading (re-aligning it from ONE compass sample
  // in flight would be a step in yaw for nothing). Only the identity fallback
  // has no heading: the next usable compass sample then sets it directly
  // again (see updateMagnetometer).
  _yaw_aligned = yaw_aligned;

  _resetGateBookkeeping();
  _sanitizeAuxiliaryFilters();

  _recovery_score = 0;
  _hard_reinit_holdoff = HARD_REINIT_HOLDOFF_CYCLES;
  _hard_reinit_count++;
  _takeGoodSnapshot();
}

// Gate streaks restart together with the covariance they were measured
// against. And nothing holds the altitude any more: it is the last good value
// or zero with its boot variance, so the first barometer sample has to be
// fused, not put into the barometer bias (see updateBarometer).
void ExtendedKalmanFilter::_resetGateBookkeeping()
{
  _us_since_range_fused = FILTER_TIME_LIMIT_US;
  _diag.mag_reject_streak = 0;
  _diag.baro_reject_streak = 0;
  _diag.range_reject_streak = 0;
  _mag_realign_streak = 0;
  _mag_relearn_count = 0;
  _mag_relearn_mean = 0.0f;
  _mag_direction_rejects = 0;
  _range_gate = JumpGate();
  _baro_gate = JumpGate();
}

// Resets auxiliary filter state that is not usable. Values that are still
// valid are deliberately KEPT, also on a hard re-initialisation: clearing the
// vibration tracker would open the vibration gate for ~20 samples exactly when
// the accelerometer gain is near 1, and re-learning the compass baseline in
// flight would learn the motor-disturbed field strength.
void ExtendedKalmanFilter::_sanitizeAuxiliaryFilters()
{
  if (!std::isfinite(_accel_lpf[0]) || !std::isfinite(_accel_lpf[1]) || !std::isfinite(_accel_lpf[2]) ||
      !std::isfinite(_accel_vibration) || _accel_vibration < 0.0f) {
    _accel_filter_initialized = false;  // re-seeded from the next sample
    _accel_lpf[0] = 0.0f;
    _accel_lpf[1] = 0.0f;
    _accel_lpf[2] = 0.0f;
    _accel_vibration = 0.0f;
  }

  const bool baseline_learned = _mag_norm_sample_count >= MAG_NORM_LEARN_SAMPLES;
  if (_mag_norm_sample_count < 0 || !std::isfinite(_mag_norm_baseline) || _mag_norm_baseline < 0.0f ||
      (baseline_learned && !(_mag_norm_baseline > 0.0f))) {
    _mag_norm_sample_count = 0;  // learn it again
    _mag_norm_baseline = 0.0f;
  }

  if (!std::isfinite(_mag_relearn_mean) || _mag_relearn_mean < 0.0f || _mag_relearn_count < 0 ||
      _mag_realign_streak < 0) {
    _diag.mag_reject_streak = 0;  // (the mean belongs to this streak)
    _mag_realign_streak = 0;
    _mag_relearn_count = 0;
    _mag_relearn_mean = 0.0f;
  }

  if (!std::isfinite(_range_gate.y_ref) || !std::isfinite(_range_gate.y_pending) || !std::isfinite(_range_gate.move_chi2) ||
      _range_gate.move_chi2 < 0.0f) {
    _range_gate = JumpGate();
    _diag.range_reject_streak = 0;
  }
  if (!std::isfinite(_baro_gate.y_ref) || !std::isfinite(_baro_gate.y_pending) || !std::isfinite(_baro_gate.move_chi2) ||
      _baro_gate.move_chi2 < 0.0f) {
    _baro_gate = JumpGate();
    _diag.baro_reject_streak = 0;
  }

  for (int axis = 0; axis < 3; ++axis) {
    // "No rotation before a stall"
    if (!finiteWithin(_gyro_lpf[axis], MAX_GYRO_INPUT_DEG_S) || !finiteWithin(_gyro_dev[axis], MAX_GYRO_INPUT_DEG_S) ||
        _gyro_dev[axis] < 0.0f) {
      _gyro_lpf[axis] = 0.0f;
      _gyro_dev[axis] = 0.0f;
    }
  }
}

// Partial derivatives of a_world = R_bw(q) * abody with respect to the
// quaternion: row i is d(a_world_i)/d[q0..q3]. Row 2 is the original
// partialAzWrtQuaternion; rows 0 and 1 are the same derivation applied to
// rows 0/1 of the coded quaternionToRotationMatrix. Verified against central
// finite differences in test_extended_kalman_filter.cpp.
Matrix<float, 3, 4> partialAWorldWrtQuaternion(const Matrix<float, 4, 1> &q, const Matrix<float, 3, 1> &abody)
{
  float q0 = q(0, 0), q1 = q(1, 0), q2 = q(2, 0), q3 = q(3, 0);
  float ax = abody(0, 0), ay = abody(1, 0), az = abody(2, 0);

  Matrix<float, 3, 4> d;
  d.zeros();

  // Row 0: a_wx = R(0,0)ax + R(0,1)ay + R(0,2)az
  //   R(0,0)=q0^2+q1^2-q2^2-q3^2, R(0,1)=2(q1q2-q0q3), R(0,2)=2(q1q3+q0q2)
  d(0, 0) = 2.f * q0 * ax - 2.f * q3 * ay + 2.f * q2 * az;
  d(0, 1) = 2.f * q1 * ax + 2.f * q2 * ay + 2.f * q3 * az;
  d(0, 2) = -2.f * q2 * ax + 2.f * q1 * ay + 2.f * q0 * az;
  d(0, 3) = -2.f * q3 * ax - 2.f * q0 * ay + 2.f * q1 * az;

  // Row 1: a_wy = R(1,0)ax + R(1,1)ay + R(1,2)az
  //   R(1,0)=2(q1q2+q0q3), R(1,1)=q0^2-q1^2+q2^2-q3^2, R(1,2)=2(q2q3-q0q1)
  d(1, 0) = 2.f * q3 * ax + 2.f * q0 * ay - 2.f * q1 * az;
  d(1, 1) = 2.f * q2 * ax - 2.f * q1 * ay - 2.f * q0 * az;
  d(1, 2) = 2.f * q1 * ax + 2.f * q2 * ay + 2.f * q3 * az;
  d(1, 3) = 2.f * q0 * ax - 2.f * q3 * ay + 2.f * q2 * az;

  // Row 2: a_wz = R(2,0)ax + R(2,1)ay + R(2,2)az (the constant -g drops out)
  //   R(2,0)=2(q1q3-q0q2), R(2,1)=2(q2q3+q0q1), R(2,2)=q0^2-q1^2-q2^2+q3^2
  d(2, 0) = -2.f * q2 * ax + 2.f * q1 * ay + 2.f * q0 * az;
  d(2, 1) = 2.f * q3 * ax + 2.f * q0 * ay - 2.f * q1 * az;
  d(2, 2) = -2.f * q0 * ax + 2.f * q3 * ay - 2.f * q2 * az;
  d(2, 3) = 2.f * q1 * ax + 2.f * q2 * ay + 2.f * q3 * az;

  return d;
}

Matrix<float, STATE_DIM, STATE_DIM> ExtendedKalmanFilter::_calculateF(
    const Matrix<float, 4, 1> &q,
    float omega_x,
    float omega_y,
    float omega_z,
    const Matrix<float, 3, 1> &a_body,  // <-- ADDED
    float dt,
    float dt_vel)
{
  Matrix<float, STATE_DIM, STATE_DIM> F_term = Matrix<float, STATE_DIM, STATE_DIM>::identity();

  // --- Fqq block (attitude) ---
  Matrix<float, 4, 4> Omega = {
      {0.0f,    -omega_x, -omega_y, -omega_z},
      {omega_x, 0.0f,     omega_z,  -omega_y},
      {omega_y, -omega_z, 0.0f,     omega_x },
      {omega_z, omega_y,  -omega_x, 0.0f    }
  };

  Matrix<float, 4, 4> Fqq = Matrix<float, 4, 4>::identity() + Omega * (0.5f * dt);
  F_term.setSlice<4, 4>(Q0_IDX, Q0_IDX, Fqq);

  // --- Fqbg: derivative of quaternion wrt gyro biases ---
  float q0 = q(0, 0), q1 = q(1, 0), q2 = q(2, 0), q3 = q(3, 0);
  Matrix<float, 4, 3> Xi = {
      {-q1, -q2, -q3},
      {q0,  -q3, q2 },
      {q3,  q0,  -q1},
      {-q2, q1,  q0 }
  };
  Matrix<float, 4, 3> Fqbg = Xi * (-0.5f * dt);
  F_term.setSlice<4, 3>(Q0_IDX, BG_XIDX, Fqbg);

  // --- F for position wrt velocity (all three axes share the scheme) ---
  F_term(ALT_IDX, VELZ_IDX) = dt;  // d(alt) / d(velz) = dt
  F_term(PN_IDX, VN_IDX) = dt;
  F_term(PE_IDX, VE_IDX) = dt;

  // --- Partial derivatives of (vel, pos) wrt quaternion, per axis ---
  // Exactly the transition applied in _predictStep (dt_vel == dt except while
  // a long stall is being split):
  //    vel_new = vel_old + a_w(q)*dt_vel      => d/dq = dt_vel * d(a_w)/dq
  //    pos_new = pos_old + vel_old*dt + 0.5*a_w(q)*dt_vel*dt
  //                                           => d/dq = 0.5*dt_vel*dt * d(a_w)/dq
  Matrix<float, 3, 4> dA_dq = partialAWorldWrtQuaternion(q, a_body);

  for (int i = 0; i < 4; ++i) {
    F_term(VELZ_IDX, Q0_IDX + i) = dt_vel * dA_dq(2, i);             // d(velz)/dq
    F_term(ALT_IDX, Q0_IDX + i) = 0.5f * dt_vel * dt * dA_dq(2, i);  // d(alt)/dq
    F_term(VN_IDX, Q0_IDX + i) = dt_vel * dA_dq(0, i);
    F_term(PN_IDX, Q0_IDX + i) = 0.5f * dt_vel * dt * dA_dq(0, i);
    F_term(VE_IDX, Q0_IDX + i) = dt_vel * dA_dq(1, i);
    F_term(PE_IDX, Q0_IDX + i) = 0.5f * dt_vel * dt * dA_dq(1, i);
  }

  return F_term;
}

Matrix<float, STATE_DIM, STATE_DIM> ExtendedKalmanFilter::_calculateQ(
    const Matrix<float, 4, 1> &q,  // Current quaternion estimate needed for Qqq
    float dt)
{
  // Initialize Q matrix (STATE_DIM x STATE_DIM).
  // Assumes default constructor zeros it, or we use zeros().
  Matrix<float, STATE_DIM, STATE_DIM> Q;

  // --- Calculate Noise Variances for the interval dt ---

  // Gyro noise affecting attitude state (variance = density^2 * dt)
  float var_gyro = std::pow(_config.gyro_noise_density, 2) * dt;

  // Vertical velocity process noise (from continuous white noise accel model)
  float Pn_accel = _config.velz_Process_noise;

  // Gyro bias random walk variance (variance = density^2 * dt)
  float var_gyro_bias = std::pow(_config.gyro_bias_random_walk, 2) * dt;

  // Barometer bias random walk variance (variance = density^2 * dt)
  float var_baro_bias = std::pow(_config.baro_bias_random_walk, 2) * dt;

  // --- Populate Diagonal Blocks of Q ---
  // No magnitude threshold on the three dt-scaled variances: a threshold on a
  // per-step variance silently switches a perfectly valid process noise off
  // (at dt = 1 ms, "var > 1e-12" disabled any gyro_bias_random_walk below
  // 3.2e-5). They are applied unconditionally. The two PSD values further down
  // are compared un-scaled, so their guards are unaffected by dt and unchanged.

  // 1. Qqq: Attitude noise block (4x4)
  {
    float q0 = q(0, 0);
    float q1 = q(1, 0);
    float q2 = q(2, 0);
    float q3 = q(3, 0);

    Matrix<float, 4, 3> Xi = {
        {-q1, -q2, -q3},
        {q0,  -q3, q2 },
        {q3,  q0,  -q1},
        {-q2, q1,  q0 }
    };

    Matrix<float, 3, 3> GyroNoiseCov = Matrix<float, 3, 3>::identity() * var_gyro;

    Matrix<float, 4, 4> Qqq = Xi * GyroNoiseCov * Xi.transpose() * 0.25f;

    Q.setSlice<4, 4>(Q0_IDX, Q0_IDX, Qqq);
  }

  // 2. Altitude/Velocity Noise Block (2x2)
  if (Pn_accel > 1e-12f) {
    float dt2 = dt * dt;
    float dt3 = dt2 * dt;

    Q(ALT_IDX, ALT_IDX) = (dt3 / 3.0f) * Pn_accel;
    Q(ALT_IDX, VELZ_IDX) = (dt2 / 2.0f) * Pn_accel;
    Q(VELZ_IDX, ALT_IDX) = (dt2 / 2.0f) * Pn_accel;  // Symmetric
    Q(VELZ_IDX, VELZ_IDX) = dt * Pn_accel;
  }

  // 2b. Horizontal position/velocity blocks: the same continuous-white-noise-
  // acceleration model per axis, with the (larger) horizontal accel PSD
  float Pn_h = _config.horiz_accel_process_noise;
  if (Pn_h > 1e-12f) {
    float dt2 = dt * dt;
    float dt3 = dt2 * dt;

    Q(PN_IDX, PN_IDX) = (dt3 / 3.0f) * Pn_h;
    Q(PN_IDX, VN_IDX) = (dt2 / 2.0f) * Pn_h;
    Q(VN_IDX, PN_IDX) = (dt2 / 2.0f) * Pn_h;
    Q(VN_IDX, VN_IDX) = dt * Pn_h;

    Q(PE_IDX, PE_IDX) = (dt3 / 3.0f) * Pn_h;
    Q(PE_IDX, VE_IDX) = (dt2 / 2.0f) * Pn_h;
    Q(VE_IDX, PE_IDX) = (dt2 / 2.0f) * Pn_h;
    Q(VE_IDX, VE_IDX) = dt * Pn_h;
  }

  // 3. Gyro Bias Noise Block (Diagonal 3x3)
  Q(BG_XIDX, BG_XIDX) = var_gyro_bias;
  Q(BGY_IDX, BGY_IDX) = var_gyro_bias;
  Q(BGZ_IDX, BGZ_IDX) = var_gyro_bias;

  // 4. Barometer Bias Noise (Scalar)
  Q(BBARO_IDX, BBARO_IDX) = var_baro_bias;

  return Q;
}

bool ExtendedKalmanFilter::updateAccelerometer(float accel_x, float accel_y, float accel_z)
{
  // --- EKF Update Step using Accelerometer ---

  // Refuse a non-finite or absurd sample before it reaches the vibration
  // tracker below (one NaN there would latch the tracker at NaN)
  if (!finiteWithin(accel_x, MAX_ACCEL_INPUT_M_S2) || !finiteWithin(accel_y, MAX_ACCEL_INPUT_M_S2) ||
      !finiteWithin(accel_z, MAX_ACCEL_INPUT_M_S2)) {
    _diag.rejected_inputs++;
    return false;
  }

  // Vibration gate. Attitude information lives in the low-frequency accel;
  // strong high-frequency energy (prop vibration, especially during motor
  // spool-up on the ground) shifts the apparent gravity direction while the
  // norm can stay near g — fusing it drags the attitude estimate off level.
  // Track a ~20ms low-pass of the accel vector and an EMA of the residual
  // magnitude, and pause fusion while the residual is large.
  constexpr float VIBRATION_FILTER_ALPHA = 0.05f;
  if (!_accel_filter_initialized) {
    _accel_filter_initialized = true;
    _accel_lpf[0] = accel_x;
    _accel_lpf[1] = accel_y;
    _accel_lpf[2] = accel_z;
    _accel_vibration = 0.0f;
  }
  _accel_lpf[0] += VIBRATION_FILTER_ALPHA * (accel_x - _accel_lpf[0]);
  _accel_lpf[1] += VIBRATION_FILTER_ALPHA * (accel_y - _accel_lpf[1]);
  _accel_lpf[2] += VIBRATION_FILTER_ALPHA * (accel_z - _accel_lpf[2]);
  const float hf_x = accel_x - _accel_lpf[0];
  const float hf_y = accel_y - _accel_lpf[1];
  const float hf_z = accel_z - _accel_lpf[2];
  const float hf_mag = std::sqrt(hf_x * hf_x + hf_y * hf_y + hf_z * hf_z);
  _accel_vibration += VIBRATION_FILTER_ALPHA * (hf_mag - _accel_vibration);
  if (_accel_vibration > _config.accel_vibration_gate_m_s2) {
    _diag.accel_vibration_skips++;
    LOG_DEBUG_PERIODIC_MILLIS(1000, "Skipping accel update, vibration level: %.2f m/s^2", _accel_vibration);
    return false;
  }

  float accel_norm = std::sqrt(accel_x * accel_x + accel_y * accel_y + accel_z * accel_z);
  float expected_gravity = _config.gravity_magnitude;
  float accel_error = std::fabs(accel_norm - expected_gravity);
  if (accel_error > 2.0f) {
    // The gravity-direction model only holds in (near-)unaccelerated flight,
    // so skipping during maneuvers is expected behavior, not an error
    _diag.accel_norm_skips++;
    LOG_DEBUG_PERIODIC_MILLIS(1000, "Skipping accel update due to high acceleration: %.2f", accel_error);
    return false;
  }

  if (!quaternionIsUnit(_x)) {
    _recoverFromInvalidState("accel update (entry)");
    return false;
  }

  // 1. Get predicted state (current _x) and predicted covariance (_PCovariance)
  Matrix<float, STATE_DIM, 1> x_pred = _x;
  Matrix<float, STATE_DIM, STATE_DIM> P_pred = _PCovariance;

  // 2. Extract current attitude quaternion using slice (creates a copy)
  Matrix<float, 4, 1> q = x_pred.slice<4, 1>(Q0_IDX, 0);
  // Note: It might be prudent to normalize q here before using it in
  // calculations, although the state update *should* keep it near-normalized.
  // Matrix<float, 4, 1> q_normalized_temp = normalizeQuaternion(q); // Assuming
  // normalizeQuaternion takes non-const ref but returns the value we need q =
  // q_normalized_temp; // Use the normalized version for calculations if
  // desired

  // 3. Define the measurement vector z
  Matrix<float, 3, 1> z = {{accel_x}, {accel_y}, {accel_z}};

  // 4. Calculate the predicted measurement h(x)
  Matrix<float, 3, 3> R_bw = quaternionToRotationMatrix(q);  // Body-to-World
  Matrix<float, 3, 3> R_wb = R_bw.transpose();               // World-to-Body
  Matrix<float, 3, 1> h = R_wb * _gravity_world;

  // 5. Calculate the measurement residual (innovation) y = z - h(x)
  Matrix<float, 3, 1> y = z - h;

  // 6. Calculate the measurement Jacobian H = dh/dx | x = x_pred
  Matrix<float, 3, STATE_DIM> H;  // zeros

  float q0 = q(0, 0);
  float q1 = q(1, 0);
  float q2 = q(2, 0);
  float q3 = q(3, 0);
  float g = _config.gravity_magnitude;

  H(0, Q0_IDX) = -2.0f * g * q2;
  H(1, Q0_IDX) = 2.0f * g * q1;
  H(2, Q0_IDX) = 2.0f * g * q0;
  H(0, Q1_IDX) = 2.0f * g * q3;
  H(1, Q1_IDX) = 2.0f * g * q0;
  H(2, Q1_IDX) = -2.0f * g * q1;
  H(0, Q2_IDX) = -2.0f * g * q0;
  H(1, Q2_IDX) = 2.0f * g * q3;
  H(2, Q2_IDX) = -2.0f * g * q2;
  H(0, Q3_IDX) = 2.0f * g * q1;
  H(1, Q3_IDX) = 2.0f * g * q2;
  H(2, Q3_IDX) = 2.0f * g * q3;

  // 7. Measurement noise R
  Matrix<float, 3, 3> R_mat;
  R_mat(0, 0) = _R_accel;
  R_mat(1, 1) = _R_accel;
  R_mat(2, 2) = _R_accel;

  // 8. Innovation covariance S
  Matrix<float, 3, 3> S = H * P_pred * H.transpose() + R_mat;

  // 9. Kalman Gain K
  // invert() throws when S is singular. With R on the diagonal that can only
  // happen if the covariance has stopped being positive semi-definite, i.e.
  // it is invalid - which must lead to a recovery, not to an uncaught
  // exception (= abort) in flight.
  Matrix<float, 3, 3> S_inv;
  try {
    S_inv = S.invert();
  } catch (const std::exception &) {
    _recoverFromInvalidState("accel update (singular S)");
    return false;
  }
  Matrix<float, STATE_DIM, 3> K = P_pred * H.transpose() * S_inv;

  // 10. Update state
  _x = x_pred + K * y;

  // 11. Update covariance (Joseph form)
  Matrix<float, STATE_DIM, STATE_DIM> I = Matrix<float, STATE_DIM, STATE_DIM>::identity();
  Matrix<float, STATE_DIM, STATE_DIM> I_KH = I - K * H;
  _PCovariance = I_KH * P_pred * I_KH.transpose() + K * R_mat * K.transpose();

  // Enforce symmetry
  _PCovariance = (_PCovariance + _PCovariance.transpose()) * 0.5f;

  // 12. Health check, then renormalize quaternion
  return _acceptUpdatedState("accel update");
}

void ExtendedKalmanFilter::updateMagnetometer(float mag_x, float mag_y, float mag_z, bool allow_realign)
{
  // Yaw-only compass update. The measured field is rotated into the world
  // frame using the current attitude estimate; if the attitude (including
  // yaw) were perfect, its horizontal direction would match the reference
  // field's horizontal direction. The angle between the two is therefore the
  // yaw error, and is fused as a scalar yaw measurement. Unlike a 3-axis
  // vector update, this cannot corrupt roll/pitch (which the accelerometer
  // already observes) no matter how tilted the vehicle is.

  if (!finiteWithin(mag_x, MAX_MAG_INPUT) || !finiteWithin(mag_y, MAX_MAG_INPUT) ||
      !finiteWithin(mag_z, MAX_MAG_INPUT)) {
    _diag.rejected_inputs++;
    return;
  }

  Matrix<float, 3, 1> m_body = {{mag_x}, {mag_y}, {mag_z}};
  float m_norm_sq = m_body.dot(m_body);
  if (m_norm_sq < EPSILON) {
    _diag.rejected_inputs++;  // an (almost) all-zero reading has no direction
    return;
  }
  // The compass is alive (see predict). If it was silent before this sample,
  // that time goes on the account that _addYawDriftVariance settles when a
  // sample is fused.
  if (_us_since_mag_sample >= MAG_SILENCE_HOLD_START_US) {
    _us_mag_silent_unfused = addFilterTime(_us_mag_silent_unfused, _us_since_mag_sample, FILTER_TIME_LIMIT_US);
  }
  _us_since_mag_sample = 0;

  // Setting yaw directly needs an unbroken run of rejected samples that were
  // ALL taken with the motors known to be stopped
  if (!allow_realign) _mag_realign_streak = 0;

  // Learn the typical calibrated field magnitude from the first samples
  // (motors are off at startup, so the field is clean), then reject samples
  // that deviate far from it: motor current, nearby ferrous objects, or a
  // stale calibration. Better to coast on gyro yaw than fuse a distorted
  // field. The absolute scale doesn't matter — heading only uses direction.
  float m_norm = std::sqrt(m_norm_sq);
  if (_mag_norm_sample_count < MAG_NORM_LEARN_SAMPLES) {
    _mag_norm_sample_count++;
    _mag_norm_baseline += (m_norm - _mag_norm_baseline) / (float)_mag_norm_sample_count;
    return;  // don't fuse while the baseline is being learned
  }

  // --- Gate 1: field strength ---
  // (written so that a non-finite ratio fails the gate instead of passing it)
  float magnitude_ratio = m_norm / _mag_norm_baseline;
  bool strength_ok = magnitude_ratio >= 0.6f && magnitude_ratio <= 1.4f;
  if (!strength_ok && _diag.mag_reject_streak >= atLeastOne(_config.mag_realign_reject_streak) &&
      _mag_relearn_count > 0) {
    // Rejected for a whole streak: this IS the field strength now (a
    // recalibration changed the scale; or, with the motors running, a motor
    // field that nothing compensates). Coasting on the gyro for as long as it
    // lasts is worse than fusing it (host simulation, 2026-12-07, 300 s hover
    // with such a field: see the header), so the rejection is bounded
    // whatever allow_realign is: adopt the mean magnitude of the most recent
    // rejected samples as the new baseline. If this sample fits it, it goes
    // on - to the direct re-alignment if the whole streak was delivered with
    // the motors stopped, to the linear update otherwise.
    LOG_WARN_PERIODIC_MILLIS(
        1000,
        "Mag field magnitude stepped (ratio %.2f), re-learned baseline %.3f",
        magnitude_ratio,
        _mag_relearn_mean);
    _mag_norm_baseline = _mag_relearn_mean;
    magnitude_ratio = m_norm / _mag_norm_baseline;
    strength_ok = magnitude_ratio >= 0.6f && magnitude_ratio <= 1.4f;
  }
  if (!strength_ok) {
    _diag.mag_strength_rejects++;
    _noteMagReject(m_norm, allow_realign);
    LOG_DEBUG_PERIODIC_MILLIS(1000, "Skipping mag update, field magnitude ratio: %.2f", magnitude_ratio);
    // Yaw coasts on the gyro; the hold keeps P healthy
    _holdYaw();
    return;
  }

  // (the normalisation below must not hide a corrupted state quaternion)
  if (!quaternionIsUnit(_x)) {
    _recoverFromInvalidState("mag update (entry)");
    return;
  }
  Matrix<float, 4, 1> q = _x.slice<4, 1>(Q0_IDX, 0);
  q = normalizeQuaternion(q);

  // Measured field as seen in the world frame implied by the current attitude
  Matrix<float, 3, 3> R_bw = quaternionToRotationMatrix(q);  // body→world
  Matrix<float, 3, 1> m_world = R_bw * m_body;

  // A usable heading needs a meaningful horizontal component. (Unusable
  // geometry is neither an accepted nor a rejected sample: no counter moves.)
  float m_world_h_sq = m_world(0, 0) * m_world(0, 0) + m_world(1, 0) * m_world(1, 0);
  if (m_world_h_sq < 0.01f * _mag_norm_baseline * _mag_norm_baseline) {
    _holdYaw();
    return;
  }

  // Yaw error: angle from the reference horizontal field direction to the
  // measured horizontal field direction. Positive means our yaw estimate is
  // too large.
  float phi_meas = std::atan2(m_world(1, 0), m_world(0, 0));
  float phi_ref = std::atan2(_mag_ref_world(1, 0), _mag_ref_world(0, 0));
  float delta_psi = phi_meas - phi_ref;
  while (delta_psi > (float)M_PI) delta_psi -= 2.0f * (float)M_PI;
  while (delta_psi < -(float)M_PI) delta_psi += 2.0f * (float)M_PI;

  // Scalar measurement model: z = psi_measured, h(x) = psi(q), so the
  // innovation is y = z - h = -delta_psi (wrap already applied above)
  float y = -delta_psi;

  // Jacobian of yaw wrt the quaternion. Yaw is unobservable at pitch ±90°
  // (nothing to hold there either: the hold needs the same Jacobian).
  Matrix<float, 1, STATE_DIM> H;  // zero-initialized
  if (!yawJacobian(q, H)) return;

  // --- Direct alignment ---
  // The filter starts at yaw 0 whichever way the vehicle faces. A linearised
  // update cannot remove a large yaw error cleanly (it takes many seconds and
  // drives the gyro bias estimate far off on the way), so the first sample
  // that would otherwise be fused sets yaw directly instead.
  //
  // The same after a complete streak of rejected samples that were all
  // delivered with the motors stopped (whichever gate rejected them, and
  // whether or not the direction gate is enabled): the compass has disagreed
  // for the whole streak, nothing disturbs it, so the yaw estimate is TAKEN
  // to be the wrong one (gyro drift while the compass was out) and the
  // compass heading is adopted. A field disturbance that is still present is
  // adopted the same way.
  if (!_yaw_aligned || _magRealignDue(allow_realign)) {
    _alignYawToCompass(delta_psi, m_norm);
    return;
  }

  // --- Re-acquisition after silence ---
  // The compass delivered nothing for a while: the yaw hold kept the variance
  // at its fused level meanwhile, so P knows nothing of the drift that has
  // accumulated. Tell it now, before the gain is computed - otherwise the
  // correction is far too small, and what does get corrected is charged to
  // the gyro-z bias (see _addYawDriftVariance).
  //
  // Only silence counts, not the time during which samples arrived and were
  // rejected. Rejection is bounded by the streak, and it ends with a field
  // that had been refused for a reason: with the motors running that is the
  // motor field, disturbed in direction as well, and giving its first samples
  // a large gain made yaw follow it. (Host simulation 2026-12-07, 300 s of
  // aggressive flight with a vertical motor field as strong as the earth's,
  // largest yaw error, median / worst of 20 seeds: 78 / 180 deg with the
  // rejection time counted as well, 43 / 55 deg with silence only.)
  if (_us_mag_silent_unfused > MAG_REACQUIRE_AFTER_US) {
    _addYawDriftVariance(_us_mag_silent_unfused);
    _us_mag_silent_unfused = 0;
  }

  Matrix<float, 1, 1> S = H * _PCovariance * H.transpose();
  S(0, 0) += _R_mag;

  if (!std::isfinite(S(0, 0))) {
    _recoverFromInvalidState("mag update");
    return;
  }
  if (S(0, 0) <= 1e-9f) {
    return;  // Skip update if S is near zero
  }

  // --- Gate 2: yaw innovation (NIS, 1 dof; off unless the gate is > 0) ---
  // A field that is disturbed in DIRECTION can keep its magnitude and slip
  // through gate 1, so a sample whose heading disagrees by much more than
  // sqrt(S) is dropped. Such a sample is ambiguous, though - the yaw estimate
  // may be the one that is wrong - so the rejection is bounded: after
  // mag_gate_max_consecutive_rejects of them in a row the samples are fused
  // again, with the innovation clipped to the gate, until one passes on its
  // own (Config: compass gates).
  const float gate = _config.mag_innovation_gate_chi2;
  bool forced = false;
  if (gate > 0.0f && y * y > gate * S(0, 0)) {
    // (a complete motors-stopped streak never gets here: see the alignment)
    _diag.mag_innovation_rejects++;
    _noteMagReject(m_norm, allow_realign);
    if (_mag_direction_rejects < atLeastOne(_config.mag_gate_max_consecutive_rejects)) {
      // Drop the sample; yaw coasts on the gyro
      _mag_direction_rejects++;
      LOG_DEBUG_PERIODIC_MILLIS(1000, "Skipping mag update, yaw innovation %.1f deg is outside the gate", RAD_TO_DEGS(y));
      _holdYaw();
      return;
    }
    // Forced fusion: the sample is used after all, but pulls with no more
    // than one gate width. Counted as a reject too; none of the streaks ends.
    _diag.mag_forced_fusions++;
    const float clipped = std::sqrt(gate * S(0, 0));
    y = y > 0.0f ? clipped : -clipped;
    forced = true;
  }

  _applyYawMeasurement(H, S(0, 0), y, true);
  _us_mag_silent_unfused = 0;

  // Health check, then normalize quaternion. Only a sample that passed both
  // gates on its own resets the streaks and feeds the slow baseline tracking.
  if (_acceptUpdatedState(forced ? "mag update (forced)" : "mag update") && !forced) {
    _noteMagAccepted(m_norm);
  }
}

// True while direction-gate rejection has run into its bound and compass
// samples are being fused with a clipped innovation
bool ExtendedKalmanFilter::isMagGateForcedOpen() const
{
  return _mag_direction_rejects >= atLeastOne(_config.mag_gate_max_consecutive_rejects);
}

// Scalar yaw measurement with Jacobian H and innovation variance S: Kalman
// gain, state correction K*y (not for a hold) and the Joseph-form covariance
// update. Out of line so that the fused path and the hold share one frame for
// the 14x14 temporaries. The caller runs the health check.
__attribute__((noinline)) void ExtendedKalmanFilter::_applyYawMeasurement(
    const Matrix<float, 1, STATE_DIM> &H,
    float S,
    float y,
    bool update_state)
{
  Matrix<float, STATE_DIM, 1> K = _PCovariance * H.transpose() * (1.0f / S);
  if (update_state) _x = _x + K * y;

  // Joseph form covariance update (same arithmetic as one expression;
  // sequenced to bound the simultaneous 14x14 temporaries on the stack)
  Matrix<float, STATE_DIM, STATE_DIM> I = Matrix<float, STATE_DIM, STATE_DIM>::identity();
  Matrix<float, STATE_DIM, STATE_DIM> I_KH = I - K * H;
  {
    Matrix<float, STATE_DIM, STATE_DIM> IKH_P = I_KH * _PCovariance;
    _PCovariance = IKH_P * I_KH.transpose();
  }
  Matrix<float, 1, 1> R_mag_mat = {{_R_mag}};
  _PCovariance = _PCovariance + K * R_mag_mat * K.transpose();

  // Enforce symmetry
  _PCovariance = (_PCovariance + _PCovariance.transpose()) * 0.5f;
}

// Yaw hold: the covariance half of a compass update whose innovation is zero
// (same H, same R_mag, Joseph form) - the state is not touched. Used whenever
// a compass sample arrives but is not fused, and from predict() while no
// sample arrives at all.
//
// Without it the yaw variance grows without limit while the compass is out.
// The accelerometer update does not observe yaw, but with a large yaw variance
// next to it every bit of tilt jitter leaks into the yaw ESTIMATE (the
// large-variance direction of P and the current yaw direction disagree by that
// jitter): a random walk of the yaw estimate on top of the gyro drift.
//
// The price: while the compass is out the yaw variance no longer shows the
// accumulating gyro drift - yaw is then worse than its variance says. The
// counters (mag_reject_streak, yaw_holds) are the health signal, not P; and
// the drift is added back in one go when the compass is fused again (see
// _addYawDriftVariance).
__attribute__((noinline)) void ExtendedKalmanFilter::_holdYaw()
{
  // (the normalisation below must not hide a corrupted state quaternion)
  if (!quaternionIsUnit(_x)) {
    _recoverFromInvalidState("yaw hold (entry)");
    return;
  }
  Matrix<float, 4, 1> q = _x.slice<4, 1>(Q0_IDX, 0);
  q = normalizeQuaternion(q);

  Matrix<float, 1, STATE_DIM> H;  // zero-initialized
  if (!yawJacobian(q, H)) return;

  Matrix<float, 1, 1> S = H * _PCovariance * H.transpose();
  S(0, 0) += _R_mag;
  if (!std::isfinite(S(0, 0))) {
    _recoverFromInvalidState("yaw hold");
    return;
  }
  if (S(0, 0) <= 1e-9f) return;

  _applyYawMeasurement(H, S(0, 0), 0.0f, false);

  // The state was not touched, so only the covariance is checked (and the
  // quaternion is not renormalised: a hold changes no state bit)
  if (!_checkCovariance(false)) {
    _recoverFromInvalidState("yaw hold");
    return;
  }
  _projectQuaternionCovariance();
  _diag.yaw_holds++;
}

// Yaw variance for the gyro drift that may have accumulated while the compass
// was silent for elapsed_us: sigma = mag_outage_yaw_drift_deg_s * time,
// at most 90 deg, added along the yaw direction of the current quaternion (a
// yaw error e changes q by (e/2) g, g = (-q3, -q2, q1, q0), see
// _alignYawToCompass): P_qq += (sigma^2 / 4) g g^T.
//
// Deliberately NOT correlated with the gyro-z bias, although a wrong bias is
// what makes yaw drift: with the correlation the first sample after an outage
// would move the bias estimate by (yaw error / outage time), and it is the
// bias being dragged that made re-acquisition slow (host simulation,
// 2026-12-07: see the header). The correction is to go to yaw.
//
// g is orthogonal to q, so nothing is added along the quaternion norm, and
// g[a] * g[b] is evaluated first so that the addition is exactly symmetric.
void ExtendedKalmanFilter::_addYawDriftVariance(uint32_t elapsed_us)
{
  const float rate_deg_s = _config.mag_outage_yaw_drift_deg_s;
  if (!(rate_deg_s > 0.0f)) return;  // off (also for NaN)

  float sigma = DEG_TO_RADS(rate_deg_s) * ((float)elapsed_us * 1.0e-6f);
  if (!(sigma <= MAG_REACQUIRE_MAX_SIGMA_RAD)) sigma = MAG_REACQUIRE_MAX_SIGMA_RAD;  // (also for Inf/NaN)

  const float g[4] = {-_x(Q3_IDX, 0), -_x(Q2_IDX, 0), _x(Q1_IDX, 0), _x(Q0_IDX, 0)};
  const float quarter_variance = 0.25f * sigma * sigma;
  for (int a = 0; a < 4; ++a) {
    for (int b = 0; b < 4; ++b) {
      _PCovariance(Q0_IDX + a, Q0_IDX + b) += quarter_variance * (g[a] * g[b]);
    }
  }
}

bool ExtendedKalmanFilter::_magRealignDue(bool allow_realign) const
{
  return allow_realign && (uint32_t)_mag_realign_streak >= atLeastOne(_config.mag_realign_reject_streak);
}

void ExtendedKalmanFilter::_noteMagReject(float m_norm, bool allow_realign)
{
  if (_diag.mag_reject_streak < UINT32_MAX) _diag.mag_reject_streak++;

  const uint32_t needed = atLeastOne(_config.mag_realign_reject_streak);
  // (a call with allow_realign == false has already restarted this one)
  if (allow_realign && (uint32_t)_mag_realign_streak < needed) _mag_realign_streak++;

  // Mean field magnitude over the last MAG_NORM_LEARN_SAMPLES rejected
  // samples of the streak (a moving average once that many were seen): the
  // candidate for a re-learned baseline
  if (needed <= (uint32_t)MAG_NORM_LEARN_SAMPLES || _diag.mag_reject_streak > needed - MAG_NORM_LEARN_SAMPLES) {
    if (_mag_relearn_count < MAG_NORM_LEARN_SAMPLES) _mag_relearn_count++;
    _mag_relearn_mean += (m_norm - _mag_relearn_mean) / (float)_mag_relearn_count;
  }
}

void ExtendedKalmanFilter::_noteMagAccepted(float m_norm)
{
  _diag.mag_reject_streak = 0;
  _mag_realign_streak = 0;
  _mag_relearn_count = 0;
  _mag_relearn_mean = 0.0f;
  _mag_direction_rejects = 0;
  // Slow EMA so the baseline tracks gradual drift (temperature, aging)
  _mag_norm_baseline += 0.001f * (m_norm - _mag_norm_baseline);
}

// Sets yaw from the compass: q <- qz (x) q with qz = (cos(-dpsi/2), 0, 0,
// sin(-dpsi/2)), a rotation about WORLD z by -dpsi, which leaves roll/pitch
// untouched. (Sign: if the yaw estimate is too large by e, the measured field
// appears rotated by +e in the estimated world frame, so delta_psi = +e and
// the estimate must be rotated by -e.)
//
// Left-multiplication by qz is linear in q: q' = T q, where T rotates the
// (q0,q3) pair and the (q1,q2) pair by the same 2x2 rotation [c -s; s c]. The
// covariance therefore maps exactly as P <- T P T^T (T is the identity outside
// the quaternion block). Done in place - 4 rows, then 4 columns - because
// there is no stack for another 14x14 temporary in this call chain.
//
// T P T^T keeps whatever yaw variance the filter had, but the new yaw is one
// compass sample, whose error variance is R_mag. So R_mag is added along the
// yaw direction of the new quaternion (a yaw error e changes q by (e/2) g,
// g = (-q3, -q2, q1, q0)): P_qq += (R_mag/4) g g^T. At boot this is
// immaterial (the prior yaw variance is ~20x R_mag); on a later re-alignment
// it stops the filter from claiming its steady-state yaw confidence for a
// heading that is really a single sample.
__attribute__((noinline)) bool ExtendedKalmanFilter::_alignYawToCompass(float delta_psi, float m_norm)
{
  const float half_angle = -0.5f * delta_psi;
  const float c = std::cos(half_angle);
  const float s = std::sin(half_angle);

  // State
  {
    const float q0 = _x(Q0_IDX, 0), q1 = _x(Q1_IDX, 0), q2 = _x(Q2_IDX, 0), q3 = _x(Q3_IDX, 0);
    _x(Q0_IDX, 0) = c * q0 - s * q3;
    _x(Q1_IDX, 0) = c * q1 - s * q2;
    _x(Q2_IDX, 0) = s * q1 + c * q2;
    _x(Q3_IDX, 0) = s * q0 + c * q3;
  }

  // Covariance rows: P <- T P
  for (int j = 0; j < (int)STATE_DIM; ++j) {
    const float p0 = _PCovariance(Q0_IDX, j), p1 = _PCovariance(Q1_IDX, j);
    const float p2 = _PCovariance(Q2_IDX, j), p3 = _PCovariance(Q3_IDX, j);
    _PCovariance(Q0_IDX, j) = c * p0 - s * p3;
    _PCovariance(Q1_IDX, j) = c * p1 - s * p2;
    _PCovariance(Q2_IDX, j) = s * p1 + c * p2;
    _PCovariance(Q3_IDX, j) = s * p0 + c * p3;
  }
  // Covariance columns: P <- P T^T
  for (int i = 0; i < (int)STATE_DIM; ++i) {
    const float p0 = _PCovariance(i, Q0_IDX), p1 = _PCovariance(i, Q1_IDX);
    const float p2 = _PCovariance(i, Q2_IDX), p3 = _PCovariance(i, Q3_IDX);
    _PCovariance(i, Q0_IDX) = c * p0 - s * p3;
    _PCovariance(i, Q1_IDX) = c * p1 - s * p2;
    _PCovariance(i, Q2_IDX) = s * p1 + c * p2;
    _PCovariance(i, Q3_IDX) = s * p0 + c * p3;
  }

  // Compass noise along the new yaw direction
  {
    const float g[4] = {-_x(Q3_IDX, 0), -_x(Q2_IDX, 0), _x(Q1_IDX, 0), _x(Q0_IDX, 0)};
    const float quarter_r = 0.25f * _R_mag;
    for (int a = 0; a < 4; ++a) {
      for (int b = 0; b < 4; ++b) {
        _PCovariance(Q0_IDX + a, Q0_IDX + b) += quarter_r * g[a] * g[b];
      }
    }
  }

  // The rows-then-columns order leaves 1-ulp asymmetry inside the 4x4 block
  for (int a = 0; a < 4; ++a) {
    for (int b = a + 1; b < 4; ++b) {
      const float mean = 0.5f * (_PCovariance(Q0_IDX + a, Q0_IDX + b) + _PCovariance(Q0_IDX + b, Q0_IDX + a));
      _PCovariance(Q0_IDX + a, Q0_IDX + b) = mean;
      _PCovariance(Q0_IDX + b, Q0_IDX + a) = mean;
    }
  }

  if (!_acceptUpdatedState("yaw alignment")) return false;

  _yaw_aligned = true;
  _diag.mag_realigns++;
  _us_mag_silent_unfused = 0;
  _noteMagAccepted(m_norm);
  if (_diag.mag_realigns > 1) {
    LOG_WARN(
        "EKF yaw re-aligned to the compass: %.1f deg correction (alignment #%u)",
        RAD_TO_DEGS(-delta_psi),
        (unsigned)_diag.mag_realigns);
  }
  return true;
}

// The gate of the rangefinder and of the barometer. y is the innovation of a
// new sample and S its variance; gate_chi2 * S is the gate (Config: 5 sigma
// for the rangefinder, 2.6 sigma for the barometer); streak and rejects are
// that sensor's counters.
//
//  - An ORDINARY sample is fused as it is (FUSE): its innovation lies between
//    zero and the innovation of the last sample that was fused (y_ref), or
//    within the gate of either end of that span. That is also an innovation
//    that stays large or keeps growing from sample to sample because the
//    STATE is wrong (accelerometer error, tilt error in a banked turn, a
//    level that is still being converged to): the correction the filter needs
//    most.
//  - Anything else is a JUMP of the reading. In a reading that is not QUIET
//    (see QUIET_GATE_FRACTION_SQ) it means nothing and is fused as well.
//  - A jump out of a quiet reading is held back (WITHHOLD). If the next
//    sample is ordinary again it was an outlier and never reaches the state;
//    so do two in a row.
//  - A jump that has STAYED - the reading has been in the same place (within
//    SAME_PLACE_CHI2 of the sample before) for timing.persist_us - is a
//    change of LEVEL: the surface under the rangefinder, the pressure at the
//    barometer. LEVEL_CHANGED, and the caller sets its state from the reading
//    without a Kalman update and so without a kick to the vertical velocity.
//  - Samples are held back for timing.give_up_us at most. A reading that
//    keeps jumping for longer without staying anywhere is not quiet any
//    more: it is fused from then on, so the state is never cut off from its
//    sensor.
//  - A sample that comes more than timing.stale_us after the one before it
//    has nothing to be judged against: FUSE, and whatever was being held back
//    is forgotten.
//  - After a dropout (no valid sample for more than timing.dropout_us) the
//    state has been running without this sensor. If the first sample back is
//    not in the same place as the prediction, and reanchor_after_dropout
//    says so: BACK_AFTER_DROPOUT, and the caller sets its state from the
//    reading at once. Otherwise: FUSE. Either way the reading has to show
//    again that it is quiet before the gate acts on it.
//
// Every sample with the verdict FUSE is fused exactly as the filter without a
// gate fuses it. All the gate can do is leave a sample out, or have the state
// set from a reading instead of updated with it.
ExtendedKalmanFilter::JumpVerdict ExtendedKalmanFilter::_judgeJump(
    JumpGate &gate,
    const JumpGateTiming &timing,
    float gate_chi2,
    bool reanchor_after_dropout,
    float S,
    float y,
    uint32_t &streak,
    uint32_t &rejects)
{
  const uint32_t since_last_sample_us = gate.us_since_sample;
  const bool stale = since_last_sample_us > timing.stale_us;
  const bool after_dropout = since_last_sample_us > timing.dropout_us;
  gate.us_since_sample = 0;

  // Off: zero, negative, or not a finite number (which would otherwise make
  // every comparison below false and the measure of quiet not a number)
  if (!(gate_chi2 > 0.0f) || !std::isfinite(gate_chi2)) {
    streak = 0;
    gate.pending = false;
    gate.move_chi2 = 0.0f;
    gate.y_ref = y;
    return JumpVerdict::FUSE;
  }

  const float same_place = SAME_PLACE_CHI2 * S;
  const float limit = gate_chi2 * S;
  const float quiet_limit = QUIET_GATE_FRACTION_SQ * gate_chi2;  // of move_chi2: in units of S

  if (stale) {
    // Nothing to judge this sample against, and samples held back before the
    // gap are void
    streak = 0;
    gate.pending = false;
    if (after_dropout) {
      // The state has been running without this sensor, so a first sample
      // away from the prediction is far more likely to show where the state
      // has drifted to than to be an outlier
      gate.move_chi2 = QUIET_AFTER_DROPOUT * quiet_limit;
      if (reanchor_after_dropout && y * y > same_place) {
        gate.y_ref = 0.0f;  // the caller makes the prediction equal the reading
        return JumpVerdict::BACK_AFTER_DROPOUT;
      }
    }
    gate.y_ref = y;
    return JumpVerdict::FUSE;
  }

  // Between zero and the last fused innovation, or within the gate of either
  const float span_low = gate.y_ref < 0.0f ? gate.y_ref : 0.0f;
  const float span_high = gate.y_ref > 0.0f ? gate.y_ref : 0.0f;
  const float below = span_low - y;
  const float above = y - span_high;
  const bool is_jump = (below > 0.0f && below * below > limit) || (above > 0.0f && above * above > limit);
  const bool quiet = gate.move_chi2 < quiet_limit;
  if (!is_jump || !quiet) {
    // (S > 0: the callers return before this for an S that is not)
    const float moved = y - gate.y_ref;
    const float moved_chi2 = moved * moved < QUIET_MOVE_CAP * limit ? moved * moved / S : QUIET_MOVE_CAP * gate_chi2;
    gate.move_chi2 += QUIET_ALPHA * (moved_chi2 - gate.move_chi2);
    streak = 0;
    gate.pending = false;
    gate.y_ref = y;
    return JumpVerdict::FUSE;
  }

  // A jump out of a quiet reading: for how long samples have been held back,
  // and for how long the reading has been where it is now
  if (!gate.pending) {
    gate.pending = true;
    gate.us_withheld = 0;
    gate.us_in_place = 0;
  } else {
    const float change = y - gate.y_pending;
    gate.us_withheld = addFilterTime(gate.us_withheld, since_last_sample_us, FILTER_TIME_LIMIT_US);
    gate.us_in_place = change * change <= same_place
                           ? addFilterTime(gate.us_in_place, since_last_sample_us, FILTER_TIME_LIMIT_US)
                           : 0;
  }
  gate.y_pending = y;

  if (gate.us_in_place >= timing.persist_us) {
    // move_chi2 is kept: the reading is as quiet as it was, at a new level
    streak = 0;
    gate.pending = false;
    gate.y_ref = 0.0f;  // the caller makes the prediction equal the reading
    return JumpVerdict::LEVEL_CHANGED;
  }
  if (gate.us_withheld >= timing.give_up_us) {
    // Not an outlier and not a level: this sample and those after it are
    // fused, until the reading has been quiet again for about 2 s
    streak = 0;
    gate.pending = false;
    gate.move_chi2 = QUIET_MOVE_CAP * gate_chi2;
    gate.y_ref = y;
    return JumpVerdict::FUSE;
  }

  if (streak < UINT32_MAX) streak++;
  rejects++;
  return JumpVerdict::WITHHOLD;
}

bool ExtendedKalmanFilter::updateBarometer(float alt_baro)
{
  if (!finiteWithin(alt_baro, MAX_BARO_ALT_INPUT_M)) {
    _diag.rejected_inputs++;
    return false;
  }

  Matrix<float, 1, STATE_DIM> H_baro;  // 1x10
  H_baro(0, ALT_IDX) = 1.0f;
  H_baro(0, BBARO_IDX) = 1.0f;

  float h_hat = _x(ALT_IDX, 0) + _x(BBARO_IDX, 0);
  float y = alt_baro - h_hat;

  Matrix<float, 1, 1> S = H_baro * _PCovariance * H_baro.transpose();
  S(0, 0) += _R_baro;

  // The reading was validated, so a non-finite innovation is a bad state
  if (!std::isfinite(y) || !std::isfinite(S(0, 0)) || !quaternionIsUnit(_x)) {
    _recoverFromInvalidState("baro update (entry)");
    return false;
  }
  if (S(0, 0) <= 1e-9f) {
    return false;  // Skip update if S is near zero
  }

  // Gate (1 dof) against single corrupted readings and pressure steps (a
  // door, a gust, a hand over the port): see _judgeJump.
  //
  // What the first sample after a dropout does depends on what kept the
  // altitude meanwhile. If the rangefinder did, it is the barometer's offset
  // that moved, and the bias is set from the reading. If nothing did, altitude
  // AND vertical velocity have been running on the accelerometer alone, and
  // only a Kalman update corrects both of them: the sample is fused.
  const JumpGateTiming timing = {BARO_DROPOUT_US, BARO_DROPOUT_US, BARO_JUMP_PERSIST_US, BARO_JUMP_GIVE_UP_US};
  const bool range_holds_altitude = _us_since_range_fused <= RANGE_HOLDS_ALTITUDE_US;
  const JumpVerdict verdict = _judgeJump(
      _baro_gate,
      timing,
      _config.baro_innovation_gate_chi2,
      range_holds_altitude,
      S(0, 0),
      y,
      _diag.baro_reject_streak,
      _diag.baro_rejects);
  if (verdict == JumpVerdict::WITHHOLD) return false;
  if (verdict != JumpVerdict::FUSE) {
    // A jump of the reading that has stayed is the barometer's own: the
    // altitude does not jump within one sample, the pressure does (a door, a
    // gust, prop wash, a burst of corrupted readings). The bias takes it,
    // whether or not the rangefinder is there to hold the altitude.
    _reanchorBaroBias(alt_baro);
    if (!_acceptUpdatedState("baro re-anchor")) return false;
    _diag.baro_reanchors++;
    LOG_WARN(
        "Barometer %s: baro bias re-anchored to the reading (#%u)",
        verdict == JumpVerdict::LEVEL_CHANGED ? "level changed" : "back after a dropout",
        (unsigned)_diag.baro_reanchors);
    return true;
  }

  Matrix<float, STATE_DIM, 1> K = _PCovariance * H_baro.transpose() * (1.0f / S(0, 0));
  _x = _x + K * y;

  // Use Joseph form for covariance update
  Matrix<float, STATE_DIM, STATE_DIM> I = Matrix<float, STATE_DIM, STATE_DIM>::identity();
  Matrix<float, STATE_DIM, STATE_DIM> I_KH = I - K * H_baro;
  Matrix<float, 1, 1> R_baro_mat = {{_R_baro}};
  _PCovariance = I_KH * _PCovariance * I_KH.transpose() + K * R_baro_mat * K.transpose();

  // Enforce symmetry
  _PCovariance = (_PCovariance + _PCovariance.transpose()) * 0.5f;

  // Health check, then normalize quaternion
  return _acceptUpdatedState("baro update");
}

bool ExtendedKalmanFilter::updateRangefinder(float range_reading)
{
  if (!finiteWithin(range_reading, MAX_RANGE_INPUT_M)) {
    _diag.rejected_inputs++;
    return false;
  }

  Matrix<float, 1, STATE_DIM> H_range;  // 1x10
  H_range(0, ALT_IDX) = 1.0f;

  float h_hat = _x(ALT_IDX, 0);
  float y = range_reading - h_hat;

  Matrix<float, 1, 1> S = H_range * _PCovariance * H_range.transpose();
  S(0, 0) += _R_range_finder;

  // The reading was validated, so a non-finite innovation is a bad state
  if (!std::isfinite(y) || !std::isfinite(S(0, 0)) || !quaternionIsUnit(_x)) {
    _recoverFromInvalidState("range update (entry)");
    return false;
  }
  if (S(0, 0) <= 1e-9f) {
    return false;  // Skip update if S is near zero
  }

  // Gate (1 dof): see _judgeJump. The rangefinder measures height above
  // whatever is underneath, so flying over the edge of a table or regaining a
  // reading after barometer-only flight is a STEP in the measurement, not
  // noise. Fusing a step with the very small range noise is what kicks the
  // vertical velocity estimate (and with it the throttle); so a large step
  // that stays is taken up without a Kalman update.
  const JumpGateTiming timing = {
      RANGE_REFERENCE_STALE_US, RANGE_DROPOUT_US, RANGE_JUMP_PERSIST_US, RANGE_JUMP_GIVE_UP_US};
  const JumpVerdict verdict = _judgeJump(
      _range_gate,
      timing,
      _config.range_innovation_gate_chi2,
      true,
      S(0, 0),
      y,
      _diag.range_reject_streak,
      _diag.range_rejects);
  if (verdict == JumpVerdict::WITHHOLD) return false;
  if (verdict != JumpVerdict::FUSE) {
    const float alt_before = _x(ALT_IDX, 0);
    _reanchorAltitudeToRange(range_reading);
    if (!_acceptUpdatedState("range re-anchor")) return false;
    _us_since_range_fused = 0;
    _diag.range_reanchors++;
    LOG_WARN(
        "Rangefinder %s: altitude re-anchored %.2f -> %.2f m (#%u)",
        verdict == JumpVerdict::LEVEL_CHANGED ? "level changed" : "back after a dropout",
        alt_before,
        range_reading,
        (unsigned)_diag.range_reanchors);
    (void)alt_before;
    return true;
  }

  Matrix<float, STATE_DIM, 1> K = _PCovariance * H_range.transpose() * (1.0f / S(0, 0));
  _x = _x + K * y;

  // Use Joseph form for covariance update
  Matrix<float, STATE_DIM, STATE_DIM> I = Matrix<float, STATE_DIM, STATE_DIM>::identity();
  Matrix<float, STATE_DIM, STATE_DIM> I_KH = I - K * H_range;
  Matrix<float, 1, 1> R_range_mat = {{_R_range_finder}};
  _PCovariance = I_KH * _PCovariance * I_KH.transpose() + K * R_range_mat * K.transpose();

  // Enforce symmetry
  _PCovariance = (_PCovariance + _PCovariance.transpose()) * 0.5f;

  // Health check, then normalize quaternion. Only an update that was accepted
  // counts as "the rangefinder holds the altitude" (see updateBarometer).
  if (!_acceptUpdatedState("range update")) return false;
  _us_since_range_fused = 0;
  return true;
}

// Re-anchor (a large jump of the reading has stayed, or the first sample
// after a dropout is outside the gate): altitude := range reading z, and the
// baro bias moves the other way so that alt + b_baro (what the barometer is
// predicted to read) does not change. Vertical velocity and every
// other state are untouched - that is the point: no velocity kick.
//
// Errors (estimate - truth), with z = alt_true + v, v ~ N(0, R_range):
//   e_alt'   = v
//   e_bbaro' = e_bbaro + e_alt - v
//   e_j'     = e_j                      (every other state)
// which is the linear map P' = T P T^T + R_range u u^T, where T is the
// identity except row ALT = 0 and row BBARO = e_bbaro + e_alt, and
// u = e_alt - e_bbaro. Written out in place:
__attribute__((noinline)) void ExtendedKalmanFilter::_reanchorAltitudeToRange(float range_reading)
{
  const float r = _R_range_finder;
  const float new_bbaro_variance = _PCovariance(BBARO_IDX, BBARO_IDX) + _PCovariance(ALT_IDX, ALT_IDX) +
                                   _PCovariance(ALT_IDX, BBARO_IDX) + _PCovariance(BBARO_IDX, ALT_IDX) + r;

  for (int j = 0; j < (int)STATE_DIM; ++j) {
    if (j == ALT_IDX || j == BBARO_IDX) continue;
    const float cov = _PCovariance(BBARO_IDX, j) + _PCovariance(ALT_IDX, j);
    _PCovariance(BBARO_IDX, j) = cov;
    _PCovariance(j, BBARO_IDX) = cov;
    _PCovariance(ALT_IDX, j) = 0.0f;
    _PCovariance(j, ALT_IDX) = 0.0f;
  }
  _PCovariance(BBARO_IDX, BBARO_IDX) = new_bbaro_variance;
  _PCovariance(ALT_IDX, ALT_IDX) = r;
  _PCovariance(ALT_IDX, BBARO_IDX) = -r;
  _PCovariance(BBARO_IDX, ALT_IDX) = -r;

  const float alt_before = _x(ALT_IDX, 0);
  _x(ALT_IDX, 0) = range_reading;
  _x(BBARO_IDX, 0) += alt_before - range_reading;
}

// Barometer re-anchor (a jump of the reading has stayed, or the first sample
// after a dropout during which the rangefinder held the altitude is outside
// the gate): the barometer bias is set so that the prediction, altitude +
// bias, equals the reading z. The altitude, the vertical velocity and every
// other state are untouched.
//
// Errors (estimate - truth), with z = alt_true + b_true + v, v ~ N(0, R_baro):
//   b' = z - alt   =>  e_b' = -e_alt + v
// So the row and column of the bias become minus the row and column of the
// altitude, its variance becomes the altitude's plus R_baro, and their
// covariance minus the altitude's variance. In place and exactly symmetric.
// (Afterwards the variance of altitude + bias is exactly R_baro: the filter
// knows their sum as well as one reading tells it.)
__attribute__((noinline)) void ExtendedKalmanFilter::_reanchorBaroBias(float alt_baro)
{
  const float altitude_variance = _PCovariance(ALT_IDX, ALT_IDX);
  for (int j = 0; j < (int)STATE_DIM; ++j) {
    if (j == BBARO_IDX || j == ALT_IDX) continue;
    const float cov = -_PCovariance(ALT_IDX, j);
    _PCovariance(BBARO_IDX, j) = cov;
    _PCovariance(j, BBARO_IDX) = cov;
  }
  _PCovariance(BBARO_IDX, BBARO_IDX) = altitude_variance + _R_baro;
  _PCovariance(BBARO_IDX, ALT_IDX) = -altitude_variance;
  _PCovariance(ALT_IDX, BBARO_IDX) = -altitude_variance;

  _x(BBARO_IDX, 0) = alt_baro - _x(ALT_IDX, 0);
}

// --- GPS / horizontal measurement updates ---

bool ExtendedKalmanFilter::_applyGatedUpdate2(
    const Matrix<float, 2, STATE_DIM> &H,
    const Matrix<float, 2, 1> &y,
    const Matrix<float, 2, 2> &R,
    float chi2_gate)
{
  if (!quaternionIsUnit(_x)) {
    _recoverFromInvalidState("GPS/ZUPT update (entry)");
    return false;
  }

  // Sequenced statements bound simultaneous expression-template temporaries
  Matrix<float, STATE_DIM, 2> PHt = _PCovariance * H.transpose();
  Matrix<float, 2, 2> S = H * PHt;
  S = S + R;

  // Closed-form 2x2 inverse
  float det = S(0, 0) * S(1, 1) - S(0, 1) * S(1, 0);
  if (std::fabs(det) < 1e-12f) {
    return false;
  }
  Matrix<float, 2, 2> S_inv;
  S_inv(0, 0) = S(1, 1) / det;
  S_inv(0, 1) = -S(0, 1) / det;
  S_inv(1, 0) = -S(1, 0) / det;
  S_inv(1, 1) = S(0, 0) / det;

  // NIS gate: reject measurements wildly inconsistent with the current
  // uncertainty. P grows while measurements are absent, so this never locks
  // out reacquisition after a gap.
  if (chi2_gate > 0.0f) {
    Matrix<float, 2, 1> S_inv_y = S_inv * y;
    float nis = y(0, 0) * S_inv_y(0, 0) + y(1, 0) * S_inv_y(1, 0);
    if (nis > chi2_gate) {
      return false;
    }
  }

  Matrix<float, STATE_DIM, 2> K = PHt * S_inv;
  _x = _x + K * y;

  // Joseph form covariance update
  Matrix<float, STATE_DIM, STATE_DIM> I = Matrix<float, STATE_DIM, STATE_DIM>::identity();
  Matrix<float, STATE_DIM, STATE_DIM> I_KH = I - K * H;
  {
    Matrix<float, STATE_DIM, STATE_DIM> IKH_P = I_KH * _PCovariance;
    _PCovariance = IKH_P * I_KH.transpose();
  }
  _PCovariance = _PCovariance + K * R * K.transpose();
  _PCovariance = (_PCovariance + _PCovariance.transpose()) * 0.5f;

  // Health check, then renormalize quaternion (H rows are zero there, but K
  // still couples states)
  return _acceptUpdatedState("GPS/ZUPT update");
}

bool ExtendedKalmanFilter::updateGPSPosition(float pos_x_m, float pos_y_m, float hdop)
{
  // Invalid arguments: nothing is touched (not even the reject streak - this
  // was not a measurement the gate judged)
  if (!finiteWithin(pos_x_m, MAX_GPS_POS_INPUT_M) || !finiteWithin(pos_y_m, MAX_GPS_POS_INPUT_M) ||
      !finiteWithin(hdop, MAX_GPS_HDOP_INPUT)) {
    _diag.rejected_inputs++;
    return false;
  }

  float sigma = _config.gps_pos_base_noise_m * hdop;
  if (sigma < _config.gps_pos_noise_floor_m) sigma = _config.gps_pos_noise_floor_m;
  if (sigma > _config.gps_pos_noise_cap_m) sigma = _config.gps_pos_noise_cap_m;

  Matrix<float, 2, STATE_DIM> H;
  H(0, PN_IDX) = 1.0f;
  H(1, PE_IDX) = 1.0f;

  Matrix<float, 2, 1> y = {{pos_x_m - _x(PN_IDX, 0)}, {pos_y_m - _x(PE_IDX, 0)}};

  Matrix<float, 2, 2> R;
  R(0, 0) = sigma * sigma;
  R(1, 1) = sigma * sigma;

  bool accepted = _applyGatedUpdate2(H, y, R, _config.gps_innovation_gate_chi2);
  if (accepted) {
    _gpsConsecutiveRejects = 0;
  } else {
    _gpsConsecutiveRejects++;
    LOG_WARN_PERIODIC_MILLIS(
        2000,
        "GPS position update rejected (innovation %.1f, %.1f m; %d consecutive)",
        y(0, 0),
        y(1, 0),
        _gpsConsecutiveRejects);
  }
  return accepted;
}

bool ExtendedKalmanFilter::updateGPSVelocity(float vel_x_m_s, float vel_y_m_s, float sigma_m_s)
{
  if (!finiteWithin(vel_x_m_s, MAX_GPS_VEL_INPUT_M_S) || !finiteWithin(vel_y_m_s, MAX_GPS_VEL_INPUT_M_S) ||
      !(sigma_m_s > 0.0f && sigma_m_s <= MAX_GPS_VEL_SIGMA_INPUT_M_S)) {
    _diag.rejected_inputs++;
    return false;
  }

  Matrix<float, 2, STATE_DIM> H;
  H(0, VN_IDX) = 1.0f;
  H(1, VE_IDX) = 1.0f;

  Matrix<float, 2, 1> y = {{vel_x_m_s - _x(VN_IDX, 0)}, {vel_y_m_s - _x(VE_IDX, 0)}};

  Matrix<float, 2, 2> R;
  R(0, 0) = sigma_m_s * sigma_m_s;
  R(1, 1) = sigma_m_s * sigma_m_s;

  bool accepted = _applyGatedUpdate2(H, y, R, _config.gps_innovation_gate_chi2);
  if (accepted) {
    _gpsConsecutiveRejects = 0;
  } else {
    _gpsConsecutiveRejects++;
    LOG_WARN_PERIODIC_MILLIS(
        2000,
        "GPS velocity update rejected (innovation %.2f, %.2f m/s; %d consecutive)",
        y(0, 0),
        y(1, 0),
        _gpsConsecutiveRejects);
  }
  return accepted;
}

bool ExtendedKalmanFilter::updateZeroHorizontalVelocity()
{
  Matrix<float, 2, STATE_DIM> H;
  H(0, VN_IDX) = 1.0f;
  H(1, VE_IDX) = 1.0f;

  Matrix<float, 2, 1> y = {{-_x(VN_IDX, 0)}, {-_x(VE_IDX, 0)}};

  float sigma = _config.zupt_vel_noise_m_s;
  Matrix<float, 2, 2> R;
  R(0, 0) = sigma * sigma;
  R(1, 1) = sigma * sigma;

  // Same gate, but deliberately NOT counted toward the GPS reject streak: a
  // rejected ZUPT means the filter is confident it's moving (e.g., carried)
  return _applyGatedUpdate2(H, y, R, _config.gps_innovation_gate_chi2);
}

void ExtendedKalmanFilter::resetHorizontalStates()
{
  _resetHorizontalBlock();
  if (!_stateIsHealthy() || !_checkCovariance(true)) {
    // (the recovery brings the previous horizontal block back - reset it again)
    _recoverFromInvalidState("horizontal reset");
    _resetHorizontalBlock();
  }
  // The reset must survive a later recovery
  _takeGoodSnapshot();
  _gpsConsecutiveRejects = 0;
}

void ExtendedKalmanFilter::_resetHorizontalBlock()
{
  const int idx[4] = {PN_IDX, PE_IDX, VN_IDX, VE_IDX};
  for (int k = 0; k < 4; ++k) {
    _x(idx[k], 0) = 0.0f;
    for (int j = 0; j < (int)STATE_DIM; ++j) {
      _PCovariance(idx[k], j) = 0.0f;
      _PCovariance(j, idx[k]) = 0.0f;
    }
  }
  _PCovariance(PN_IDX, PN_IDX) = _config.initial_horiz_pos_uncertainty;
  _PCovariance(PE_IDX, PE_IDX) = _config.initial_horiz_pos_uncertainty;
  _PCovariance(VN_IDX, VN_IDX) = _config.initial_horiz_vel_uncertainty;
  _PCovariance(VE_IDX, VE_IDX) = _config.initial_horiz_vel_uncertainty;
}

// Getters Implementation

Matrix<float, 3, 1> ExtendedKalmanFilter::getYawPitchRollDegrees(void)
{
  auto quaternions = getAttitudeQuaternion();
  return getYawPitchRollDegreesFromQuaternion(quaternions);
}

Matrix<float, 4, 1> ExtendedKalmanFilter::getAttitudeQuaternion()
{
  auto subMatrix = _x.slice<4, 1>(Q0_IDX, 0);
  return subMatrix;
}

float ExtendedKalmanFilter::getAltitude() const { return _x(ALT_IDX, 0); }

float ExtendedKalmanFilter::getVerticalVelocity() const { return _x(VELZ_IDX, 0); }

Matrix<float, 3, 1> ExtendedKalmanFilter::getGyroBias() { return _x.slice<3, 1>(BG_XIDX, 0); }

float ExtendedKalmanFilter::getBarometerBias() const { return _x(BBARO_IDX, 0); }

Matrix<float, 2, 1> ExtendedKalmanFilter::getHorizontalPosition() const
{
  return {{_x(PN_IDX, 0)}, {_x(PE_IDX, 0)}};
}

Matrix<float, 2, 1> ExtendedKalmanFilter::getHorizontalVelocity() const
{
  return {{_x(VN_IDX, 0)}, {_x(VE_IDX, 0)}};
}