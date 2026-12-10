// Filter simulator (open loop, 3-D). See README.md in this directory.
//
// A simulated vehicle flies a scripted flight; what each sensor would deliver is derived from its true motion and fed
// to the real ExtendedKalmanFilter in the firmware's call order; the estimate is scored against the truth. The
// filter's output does not steer the vehicle. Truth model, sensor models and metrics are written here from scratch
// and are ASSUMPTIONS (all overridable on the command line), not measurements of the vehicle.
//
// Build flags (build.sh sets them): -DEKF_AFTER -DEKF_V3 -DEKF_R4 select the filter's present interface; without
// them the source compiles against the filter as it was before 2026-12-06. -fno-access-control: the simulator reads
// and corrupts private filter state.
//
// Firmware call order reproduced (main.cpp::loop + _receivedIMUUpdate, identical in both snapshots):
//   loop(): compass poll -> baro poll -> rangefinder poll -> GPS -> IMU handler
//   IMU handler: predict -> baro (fresh && finite) -> range (fresh && finite) -> mag (fresh) -> accel
//                -> GPS pos (+vel if speed >= 0.7) -> ZUPT (every 100 cycles when on ground and still)
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <limits>
#include <map>
#include <random>
#include <string>
#include <vector>

#include "ExtendedKalmanFilter.h"

#ifdef EKF_AFTER
#define BUILD_NAME "AFTER"
#else
#define BUILD_NAME "BEFORE"
#endif

static const double G0 = 9.81;
static const double D2R = M_PI / 180.0;
static const double R2D = 180.0 / M_PI;

// ------------------------------------------------------------------ math
struct V3
{
  double x = 0, y = 0, z = 0;
};
static inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static inline V3 operator*(V3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
static inline double dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline double norm(V3 a) { return std::sqrt(dot(a, a)); }
struct Qd
{
  double w = 1, x = 0, y = 0, z = 0;
};
static inline Qd qmul(const Qd &a, const Qd &b)
{
  return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
static inline Qd qconj(const Qd &q) { return {q.w, -q.x, -q.y, -q.z}; }
static inline Qd qnormd(Qd q)
{
  double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (!(n > 1e-300)) return {1, 0, 0, 0};
  return {q.w / n, q.x / n, q.y / n, q.z / n};
}
static inline V3 rotBW(const Qd &q, V3 v)
{  // body -> world (same matrix as the firmware's quaternionToRotationMatrix)
  double q0 = q.w, q1 = q.x, q2 = q.y, q3 = q.z;
  V3 r;
  r.x = (q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3) * v.x + 2 * (q1 * q2 - q0 * q3) * v.y + 2 * (q1 * q3 + q0 * q2) * v.z;
  r.y = 2 * (q1 * q2 + q0 * q3) * v.x + (q0 * q0 - q1 * q1 + q2 * q2 - q3 * q3) * v.y + 2 * (q2 * q3 - q0 * q1) * v.z;
  r.z = 2 * (q1 * q3 - q0 * q2) * v.x + 2 * (q2 * q3 + q0 * q1) * v.y + (q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3) * v.z;
  return r;
}
static inline V3 rotWB(const Qd &q, V3 v) { return rotBW(qconj(q), v); }
static inline Qd qexp(V3 rv)
{
  double a = norm(rv);
  if (a < 1e-12) return qnormd({1, 0.5 * rv.x, 0.5 * rv.y, 0.5 * rv.z});
  double s = std::sin(0.5 * a) / a;
  return {std::cos(0.5 * a), rv.x * s, rv.y * s, rv.z * s};
}
static inline Qd qYPR(double yaw, double pitch, double roll)
{
  Qd qz{std::cos(yaw / 2), 0, 0, std::sin(yaw / 2)};
  Qd qy{std::cos(pitch / 2), 0, std::sin(pitch / 2), 0};
  Qd qx{std::cos(roll / 2), std::sin(roll / 2), 0, 0};
  return qmul(qmul(qz, qy), qx);
}
static inline void q2ypr(const Qd &q, double &yaw, double &pitch, double &roll)
{
  double sp = 2 * (q.w * q.y - q.x * q.z);
  sp = std::max(-1.0, std::min(1.0, sp));
  pitch = std::asin(sp);
  roll = std::atan2(2 * (q.w * q.x + q.y * q.z), q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z);
  yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), q.w * q.w + q.x * q.x - q.y * q.y - q.z * q.z);
}
static inline double wrapPi(double a)
{
  while (a > M_PI) a -= 2 * M_PI;
  while (a < -M_PI) a += 2 * M_PI;
  return a;
}
static inline double wrapDeg(double a)
{
  while (a > 180) a -= 360;
  while (a < -180) a += 360;
  return a;
}

// ------------------------------------------------------------------ parameters
struct Params
{
  std::map<std::string, double> v;
  std::map<std::string, bool> used;
  double operator()(const std::string &k, double def)
  {
    used[k] = true;
    auto it = v.find(k);
    return it == v.end() ? def : it->second;
  }
  bool has(const std::string &k) const { return v.find(k) != v.end(); }
};
static Params P;

template <size_t N, class T>
struct Ring
{
  T d[N];
  long head = -1;
  void push(const T &x)
  {
    head++;
    d[head % N] = x;
  }
  // value pushed `back` pushes ago (0 = newest); clamps to the oldest available
  const T &ago(long back) const
  {
    long idx = head - back;
    if (idx < 0) idx = 0;
    if (head - idx >= (long)N) idx = head - (long)N + 1;
    return d[idx % N];
  }
};

// ------------------------------------------------------------------ truth
struct Cmd
{
  double yaw = 0, pitch = 0, roll = 0;  // commanded attitude, rad (ZYX)
  double yawRateFF = 0;                 // rad/s feed-forward about body z
  double alt = 0, vz = 0;               // commanded altitude (m, >0 => fly) and vertical speed feed-forward
  bool motorsOn = false;                // motors spinning
  double groundThr = 0.0;               // thrust fraction (T/g) while sitting on the ground with motors on
};
struct Truth
{
  Qd q;
  V3 w;         // body rate rad/s
  V3 p, v;      // world, z up
  V3 f;         // specific force, body, m/s^2
  double thr = 0;  // T/g
  bool grounded = true;
};

struct Imu
{
  float gx, gy, gz;  // deg/s
  float ax, ay, az;  // m/s^2
};

struct Acc
{
  double s2 = 0, mx = 0, s1 = 0;
  long n = 0;
  void add(double e)
  {
    if (!std::isfinite(e)) e = 1e9;
    s2 += e * e;
    s1 += e;
    if (std::fabs(e) > mx) mx = std::fabs(e);
    n++;
  }
  double rms() const { return n ? std::sqrt(s2 / n) : 0; }
  double mean() const { return n ? s1 / n : 0; }
};
struct Window
{
  std::string name;
  double t0, t1;
  Acc tilt, yaw, roll, pitch, velz, alt, posh, velh, jroll, jpitch, jyaw, jtilt, bgz, bgxy, bbaro, velzEst;
  Acc jalt, jvelz, hag;
  double hagRun = 0, hagRunMax = 0, absRun = 0, absRunMax = 0, lowRun = 0, lowRunMax = 0, velzRun = 0, velzRunMax = 0;
  double altEstMin = 1e9, altEstMax = -1e9;
  double yawEnd = 0, tiltEnd = 0, altEnd = 0, velzEnd = 0;
};

struct Sim
{
  // --- configuration (filled by scenario) ---
  double T_end = 30;
  std::function<void(double, Cmd &)> cmd;                              // quad-mode command
  std::function<bool(double, double, Truth &)> kin;                    // kinematic override; return true if handled
  std::function<V3(double, const Truth &)> magExtWorld;                // additive external field, world frame
  std::function<void(double, const Truth &, V3 &)> magDistort;         // arbitrary change of the body-frame field
  std::function<double(double, const Truth &)> baroDist;               // extra baro altitude (m)
  std::function<double(double, const Truth &)> groundH;                // ground height under the vehicle
  std::function<double(double, const Truth &)> groundR;                // REVIEW_Y: extra surface height seen by the rangefinder only
  std::function<double(double, const Truth &)> groundM;                // REVIEW_Y: the same surface without per-sample scatter (for the metrics)
  std::function<bool(double)> rangeInvalid;                            // force NaN from the rangefinder
  std::function<double(double)> stallMs;                               // stall length starting at t (0 = none)
  std::function<void(double, Imu &)> imuFault;
  std::function<void(double, float &, float &, float &, bool &)> magFault;  // (t, mx,my,mz, deliver)
  std::function<void(double, float &, bool &)> baroFault;              // per delivered reading (t, value, deliver)
  std::function<void(double, float &)> rangeFault;
  std::function<void(double, float &, float &, float &, float &, float &, bool &)> gpsFault;  // x,y,vx,vy,hdop,deliver
  std::function<bool(double)> armedFn, throttleIdleFn, motorDebugFn;
  std::vector<Window> windows;
  bool gpsEnabled = false;
  double gpsFixT = 1e18;

  // --- state ---
  Truth tr;
  std::mt19937_64 rngTruth, rngGyro, rngAcc, rngMag, rngBaro, rngRange, rngGps, rngMisc;
  std::normal_distribution<double> nd{0.0, 1.0};
  V3 gyroBias, accBias, windOU, torqueOU;
  V3 Bworld;
  long seed = 1;

  ExtendedKalmanFilter::Config cfg;
  ExtendedKalmanFilter *ekf = nullptr;
  // diagnostics captured at the end of the run (AFTER only; zero for BEFORE)
  unsigned dResets = 0, dHard = 0, dRejIn = 0, dLongDt = 0, dVibSk = 0, dNormSk = 0, dMagStr = 0, dMagInn = 0, dRealign = 0, dBaroRej = 0,
           dRangeRej = 0, dReanch = 0, dHolds = 0;
  unsigned dBaroReanch = 0;
  int dYawAligned = -1;
  double firstResetT = -1, firstHardT = -1, magBaseEnd = 0;
  double tMaxJyaw = -1, maxJyaw = 0, tMaxJtilt = -1, maxJtilt = 0;
  double tTilt15 = -1, tTilt45 = -1, tEst80 = -1, tVelz2 = -1, tAlt2 = -1, tYaw30 = -1;  // first crossing times (t > 1 s)
  bool aborted = false;
  double abortT = -1;
  std::string abortWhat;
  double nanT = -1;

  // outputs for dump
  FILE *dump = nullptr;
  int dumpDecim = 10;

  // bookkeeping
  long accelGateClosedCycles = 0, cycles = 0;
  double yawSettleT = -1;  // last time |yaw err| >= thresh (boot scenarios)
  double maxAbsBgzDps = 0;

  template <class F>
  void guarded(const char *what, double t, F &&f)
  {
    if (aborted) return;
    try {
      f();
    } catch (const std::exception &e) {
      aborted = true;
      abortT = t;
      abortWhat = std::string(what) + ": " + e.what();
    }
  }

  void run();
};

static double gauss(std::mt19937_64 &r, std::normal_distribution<double> &nd) { return nd(r); }

// Motion detector emulation (main/MotionDetector.cpp, default Config): median-5 on raw gyro (dps) and accel (g)
struct MotionDet
{
  double g[3][5] = {{0}}, a[3][5] = {{0}};
  long n = 0;
  bool inMotion = false;
  double motionStart = -1, stillStart = -1;
  static double med5(const double *v)
  {
    double c[5];
    std::copy(v, v + 5, c);
    std::sort(c, c + 5);
    return c[2];
  }
  void update(const Imu &u, double t)
  {
    int i = n % 5;
    g[0][i] = u.gx;
    g[1][i] = u.gy;
    g[2][i] = u.gz;
    a[0][i] = u.ax / G0;
    a[1][i] = u.ay / G0;
    a[2][i] = u.az / G0;
    n++;
    if (n < 5) return;
    if (n == 5) stillStart = t;
    double gx = med5(g[0]), gy = med5(g[1]), gz = med5(g[2]);
    double ax = med5(a[0]), ay = med5(a[1]), az = med5(a[2]);
    bool motion = (gx * gx + gy * gy + gz * gz > 15.5 * 15.5) || (std::fabs(std::sqrt(ax * ax + ay * ay + az * az) - 1.0) > 0.05);
    if (motion) {
      if (motionStart < 0) motionStart = t;
      stillStart = -1;
      if (t - motionStart >= 0.2) inMotion = true;
    } else {
      if (stillStart < 0) stillStart = t;
      motionStart = -1;
      if (t - stillStart >= 1.0) inMotion = false;
    }
  }
};

void Sim::run()
{
  // ---- sensor/vehicle parameters (assumptions; all overridable on the command line) ----
  const double gyroNoiseRest = P("gyro_noise", 0.07);   // dps per-sample sigma, motors off
  const double gyroVib = P("gyr_vib", 1.0);             // extra dps sigma at hover thrust (white)
  const double gyroBiasSig = P("gyro_bias", 0.05);      // dps, residual after quick calibration (per axis sigma)
  const double gyroBiasFixZ = P("gyro_bias_z", 1e9);    // if set: exact z bias (dps)
  const double gyroDriftDpsMin = P("gyro_drift", 0.02); // dps per minute linear drift (random sign per axis)
  const double gyroSat = P("gyro_sat", 500.0);          // dps full scale (IMU.cpp GYRO_FSR dps500)
  const double gyroScaleErr = P("gyro_scale_err", 0.0); // fractional
  const double accNoiseRest = P("acc_noise", 0.03);     // m/s^2 per-sample sigma, motors off
  const double accVib = P("acc_vib", 0.8);              // m/s^2 white sigma per axis at hover thrust
  const double accVibSine = P("acc_vib_sine", 0.0);     // m/s^2 amplitude per axis at hover thrust
  const double vibHz = P("vib_hz", 233.0);
  const double accVre = P("acc_vre", 0.0);              // vibration rectification: z bias at hover thrust, m/s^2
  const double accBiasSig = P("acc_bias", 0.05);        // m/s^2 per axis sigma
  const double accSat = P("acc_sat", 16.0 * G0);
  const double magNoise = P("mag_noise", 0.01);         // per axis, units of |B_earth|
  const double magLatMs = P("mag_lat_ms", 3.0);
  const double magPollMs = P("mag_poll_ms", 20.0);        // CHANGED for round 3 (was 5.0): the QMC5883L really delivers 50 Hz
  const double motorField = P("motor_field", 0.0);      // units of |B_earth| at hover thrust
  const double motorAz = P("motor_az", 60.0) * D2R, motorEl = P("motor_el", 30.0) * D2R;  // body-frame direction
  const double motorExp = P("motor_exp", 1.5);
  const double magBzSign = P("mag_bz_sign", 1.0);
  const double baroNoise = P("baro_noise", 0.11);       // m per conversion
  const double baroTcBefore = P("baro_tc_before", 99.0);   // ms, BME280 library defaults x16/x16/x16
  const double baroTcAfter = P("baro_tc_after", 38.0);     // ms, P x16 / T x2
  const double baroPollAfter = P("baro_poll_after", 48.0); // ms between reads (46 ms gap + read time)
  const double baroPropwash = P("baro_propwash", 0.0);     // m at hover thrust (sign as given)
  const double baroGE = P("baro_ge", 0.0);                 // extra m at z=0 with hover thrust, decays exp(-z/0.2)
  const double rangeNoise = P("range_noise", 0.01);
  const double rangeOff = P("range_off", 0.03);         // sensor height above the ground when landed
  const double rangeMin = P("range_min", 0.0);          // readings below this are invalid (NaN)
  const double rangeMax = P("range_max", 4.0);          // VL53Manager MAX_RELIABLE_RANGE_M
  const double rangeLatMs = P("range_lat_ms", 25.0);
  const double rangeDropP = P("range_drop_p", 0.0);     // random invalid-status probability
  const double rangeOn = P("range_on", 1.0);
  const double gpsNoiseW = P("gps_noise_w", 0.3);       // m white per axis
  const double gpsNoiseGM = P("gps_noise_gm", 1.0);     // m Gauss-Markov per axis
  const double gpsTau = P("gps_tau", 60.0);
  const double gpsVelNoise = P("gps_vel_noise", 0.15);  // m/s per axis
  const double gpsLatMs = P("gps_lat_ms", 150.0);
  const double gpsHdop = P("gps_hdop", 1.1);
  const double loopMs = P("loop_ms", 1.0);              // loop period (IMU samples in between are dropped)
  const double dtJitterUs = P("dt_jitter_us", 100.0);
  const double kd = P("drag", 0.35), kdz = P("drag_z", 0.1);
  const double wn = P("att_wn", 20.0), zeta = P("att_zeta", 0.8);
  const double turbAcc = P("turb", 3.0);                // rad/s^2 sigma of torque disturbance (OU, tau 0.15 s)
  const double windSig = P("wind", 0.5);                // m/s sigma (OU, tau 3 s)
  const double yaw0 = P("yaw0_deg", 0.0) * D2R;
  const double stanceRoll = P("stance_roll_deg", 5.8) * D2R, stancePitch = P("stance_pitch_deg", 0.0) * D2R;
  const double magOnT = P("mag_on_t", 0.0);             // compass delivers nothing before this time
  const double baroOnT = P("baro_on_t", 0.0);
  const double gTrue = P("g_true", G0);
  const double magTiltCouple = P("mag_axis_yaw_deg", 0.0) * D2R;  // mag chip rotated about body z vs the IMU body frame
  // REVIEW_Y additions
  const double runThr = P("run_thr", 0.2), lowrunHag = P("lowrun_hag", 0.5), velzRunThr = P("velz_run_thr", 0.3);
  const double groundBlendMs = P("ground_blend_ms", 0.0);
  const double rangeFarD0 = P("range_far_d0", 1e9);       // validity probability falls linearly from 1 at d0 to range_far_pmin at range_max
  const double rangeFarPmin = P("range_far_pmin", 0.0);
  const double rangeFirstBad = P("range_first_bad_m", 0.0); // offset of the first valid sample after >= 0.5 s without one
  const double rangeTiltShort = P("range_tilt_short", 0.0); // reading shortened by this fraction x (1 - cos(tilt))/(1 - cos(60 deg))
  const double rangeNoiseFar = P("range_noise_far", 0.0);   // extra sigma (m) per metre of distance beyond 1 m
  const double pwLagMs = P("pw_lag_ms", 0.0);
  const double gyrVibSine = P("gyr_vib_sine", 0.0), gyrVibHz = P("gyr_vib_hz", 80.0);
  double thrPw = 0.0; bool thrPwInit = false;
  double lastRangeValidT = -1e9;
  double altErrPrev = 0, velzErrPrev = 0; bool haveVertPrev = false;
  double lastRangeGateEventT = -1e9; unsigned prevRangeRej = 0, prevRangeReanch = 0;  // (r5) landing-detector hold-off
  const double landHoldoff = P("land_holdoff", 0.0);  // (r5) s after a rangefinder gate event during which "landed" cannot be detected; 0 = the detector as it was
  const double landHoldoffRej = P("land_holdoff_rej", landHoldoff);  // (r5) the same after a sample that was only held back (default: as land_holdoff)
  double landHoldUntil = -1e9;
  Ring<512, double> groundRHist;

  rngTruth.seed(seed * 7919 + 1);
  rngGyro.seed(seed * 7919 + 2);
  rngAcc.seed(seed * 7919 + 3);
  rngMag.seed(seed * 7919 + 4);
  rngBaro.seed(seed * 7919 + 5);
  rngRange.seed(seed * 7919 + 6);
  rngGps.seed(seed * 7919 + 7);
  rngMisc.seed(seed * 7919 + 8);

  gyroBias = {gyroBiasSig * gauss(rngMisc, nd), gyroBiasSig * gauss(rngMisc, nd), gyroBiasSig * gauss(rngMisc, nd)};
  if (gyroBiasFixZ < 1e8) gyroBias.z = gyroBiasFixZ;
  V3 gyroDrift = {gyroDriftDpsMin / 60.0 * (gauss(rngMisc, nd) > 0 ? 1 : -1), gyroDriftDpsMin / 60.0 * (gauss(rngMisc, nd) > 0 ? 1 : -1),
                  gyroDriftDpsMin / 60.0 * (gauss(rngMisc, nd) > 0 ? 1 : -1)};
  accBias = {accBiasSig * gauss(rngMisc, nd), accBiasSig * gauss(rngMisc, nd), accBiasSig * gauss(rngMisc, nd)};
  double vibPhase[3] = {6.283 * (rngMisc() % 1000) / 1000.0, 6.283 * (rngMisc() % 1000) / 1000.0, 6.283 * (rngMisc() % 1000) / 1000.0};
  {
    V3 b{0.446, 0.116, 0.887 * magBzSign};
    double n = norm(b);
    Bworld = b * (1.0 / n);
  }
  const V3 motorDir{std::cos(motorEl) * std::cos(motorAz), std::cos(motorEl) * std::sin(motorAz), std::sin(motorEl)};

  // truth initial state: resting on the ground at its stance
  const Qd stanceQ = qYPR(yaw0, stancePitch, stanceRoll);
  tr.q = stanceQ;
  tr.grounded = true;
  tr.f = rotWB(tr.q, {0, 0, gTrue});

  ExtendedKalmanFilter filter(cfg);
  ekf = &filter;
  const double alphaMax = P("alpha_max", 400.0), thrMax = P("thr_max", 3.0);
  const long dtNegK = (long)P("dt_override_neg", 0);
  const double pokeT0 = P("poke_t0", 1e9), pokeGap = P("poke_gap", 0.001);
  const int pokeN = (int)P("poke_n", 0), pokeKind = (int)P("poke_kind", 1);
  int pokesDone = 0;
  const double yawSettleDeg = P("yaw_settle_deg", 2.0);
  const double jumpT0 = P("jump_t0", 0.0);
  double truthOx = 0, truthOy = 0;

  // --- sensor pipeline state ---
  Ring<64, V3> magHist;
  Ring<128, double> rangeHist;
  Ring<512, double> baroHist;
  struct PV
  {
    double px, py, vx, vy;
  };
  Ring<512, PV> pvHist;

  double tNextLoop = 0.0;  // loop is busy until this time
  double tPrevImu = 0.0;
  double jitPrev = 0.0;
  double lastMagPoll = -1e9, lastRangePoll = -1e9, lastGpsT = -1e9;
  bool magFresh = false, baroFresh = false, rangeFresh = false, gpsFresh = false;
  float magV[3] = {0, 0, 0}, baroV = 0, rangeV = 0;
  float gpsX = 0, gpsY = 0, gpsVX = 0, gpsVY = 0, gpsHd = 99.9f, gpsSpeed = 0;
  bool gpsOrigin = false;
  double gpsOx = 0, gpsOy = 0;
  V3 gpsGM{0, 0, 0};
  // barometer
#ifdef EKF_AFTER
  const double baroTc = baroTcAfter;
  double lastBaroPoll = -1e9;
  const double baroRefErr = baroNoise * 1.2533 / std::sqrt(40.0) * gauss(rngBaro, nd);
#else
  const double baroTc = baroTcBefore;
  double lastBaroPoll = -1e9;
  const double baroRefErr = baroNoise * gauss(rngBaro, nd);
  std::vector<double> baroWin;  // last 10 polled values
#endif
  double baroConvNext = baroTc * 1e-3 * 0.37;  // arbitrary phase
  double baroConvVal = 0.0;
  bool baroHaveConv = false;
  bool baroConvIsNew = false;

  MotionDet md;
  int zuptCounter = 0;
  double estYawPrev = 0, estPitchPrev = 0, estRollPrev = 0;  // degrees, as the firmware hands to the VL53 manager
  bool haveEst = false;
  double eRollPrev = 0, ePitchPrev = 0, eYawPrev = 0;
  V3 gEstPrev{0, 0, 1};
  bool havePrevErr = false;
  double stallUntil = -1;
  V3 gyroSum{0, 0, 0}, accSum{0, 0, 0};

  const double h = 0.0005;  // truth sub-step (2 per IMU sample)
  const long N = (long)std::llround(T_end * 1000.0);
  for (long k = 1; k <= N && !aborted; ++k) {
    const double t = k * 0.001;
    // ------------------------------------------------ truth propagation over this millisecond
    gyroSum = {0, 0, 0};
    accSum = {0, 0, 0};
    for (int s = 0; s < 2; ++s) {
      const double ts = t - 0.001 + (s + 1) * h;
      bool handled = false;
      if (kin) handled = kin(ts, h, tr);
      if (!handled) {
        Cmd c;
        if (cmd) cmd(ts, c);
        // disturbances
        const double aT = h / 0.15, aW = h / 3.0;
        torqueOU.x += -aT * torqueOU.x + turbAcc * std::sqrt(2 * aT) * gauss(rngTruth, nd);
        torqueOU.y += -aT * torqueOU.y + turbAcc * std::sqrt(2 * aT) * gauss(rngTruth, nd);
        torqueOU.z += -aT * torqueOU.z + 0.3 * turbAcc * std::sqrt(2 * aT) * gauss(rngTruth, nd);
        windOU.x += -aW * windOU.x + windSig * std::sqrt(2 * aW) * gauss(rngTruth, nd);
        windOU.y += -aW * windOU.y + windSig * std::sqrt(2 * aW) * gauss(rngTruth, nd);
        if (tr.grounded) {
          tr.w = {0, 0, 0};
          tr.v = {0, 0, 0};
          tr.thr = c.motorsOn ? c.groundThr : 0.0;
          tr.f = rotWB(tr.q, {0, 0, gTrue});
          if (c.motorsOn && c.alt > 0.005) tr.grounded = false;
        } else {
          Qd qc = qYPR(c.yaw, c.pitch, c.roll);
          Qd qe = qmul(qconj(tr.q), qc);
          if (qe.w < 0) qe = {-qe.w, -qe.x, -qe.y, -qe.z};
          V3 e{2 * qe.x, 2 * qe.y, 2 * qe.z};
          V3 wff{0, 0, c.yawRateFF};
          V3 alpha = e * (wn * wn) + (wff - tr.w) * (2 * zeta * wn) + torqueOU;
          double an = norm(alpha);
          if (an > alphaMax) alpha = alpha * (alphaMax / an);
          tr.w = tr.w + alpha * h;
          tr.q = qnormd(qmul(tr.q, qexp(tr.w * h)));
          // thrust
          V3 zb = rotBW(tr.q, {0, 0, 1});
          double azc = 9.0 * (c.alt - tr.p.z) + 5.4 * (c.vz - tr.v.z);
          azc = std::max(-0.6 * gTrue, std::min(1.5 * gTrue, azc));
          double T = (gTrue + azc) / std::max(zb.z, 0.3);
          if (zb.z < 0.1) T = 0.3 * gTrue;
          T = std::max(0.0, std::min(thrMax * gTrue, T));
          if (!c.motorsOn) T = 0;
          tr.thr = T / gTrue;
          V3 vrel = tr.v - V3{windOU.x, windOU.y, 0};
          V3 vb = rotWB(tr.q, vrel);
          V3 dragB{-kd * vb.x, -kd * vb.y, -kdz * vb.z};
          if (!c.motorsOn) dragB = dragB * 0.2;
          tr.f = V3{0, 0, T} + dragB;
          V3 a = rotBW(tr.q, tr.f) - V3{0, 0, gTrue};
          tr.p = tr.p + tr.v * h + a * (0.5 * h * h);
          tr.v = tr.v + a * h;
          double gh = groundH ? groundH(ts, tr) : 0.0;
          if (tr.p.z <= gh && tr.v.z <= 0) {
            tr.p.z = gh;
            if (c.alt <= 0.005) {
              // landed: stop and settle onto the stance (attitude keeps the current yaw)
              double y, p_, r_;
              q2ypr(tr.q, y, p_, r_);
              tr.q = qYPR(y, stancePitch, stanceRoll);
              tr.grounded = true;
              tr.v = {0, 0, 0};
              tr.w = {0, 0, 0};
              tr.f = rotWB(tr.q, {0, 0, gTrue});
            } else {
              tr.v.z = 0;
            }
          }
        }
      }
      gyroSum = gyroSum + tr.w;
      accSum = accSum + tr.f;
    }
    const V3 wAvg = gyroSum * 0.5, fAvg = accSum * 0.5;
    const bool armed = armedFn ? armedFn(t) : false;
    const bool thrIdle = throttleIdleFn ? throttleIdleFn(t) : true;
    const bool motorDebug = motorDebugFn ? motorDebugFn(t) : false;
    const double thr = tr.thr;

    // ------------------------------------------------ IMU sample (always produced at 1 kHz)
    Imu u;
    {
      V3 b = gyroBias + gyroDrift * t;
      double sg = std::sqrt(gyroNoiseRest * gyroNoiseRest + (gyroVib * thr) * (gyroVib * thr));
      V3 g{wAvg.x * R2D * (1 + gyroScaleErr) + b.x + sg * gauss(rngGyro, nd), wAvg.y * R2D * (1 + gyroScaleErr) + b.y + sg * gauss(rngGyro, nd),
           wAvg.z * R2D * (1 + gyroScaleErr) + b.z + sg * gauss(rngGyro, nd)};
      double sa = std::sqrt(accNoiseRest * accNoiseRest + (accVib * thr) * (accVib * thr));
      V3 a{fAvg.x + accBias.x + sa * gauss(rngAcc, nd) + accVibSine * thr * std::sin(2 * M_PI * vibHz * t + vibPhase[0]),
           fAvg.y + accBias.y + sa * gauss(rngAcc, nd) + accVibSine * thr * std::sin(2 * M_PI * vibHz * 1.07 * t + vibPhase[1]),
           fAvg.z + accBias.z + sa * gauss(rngAcc, nd) + accVibSine * thr * std::sin(2 * M_PI * vibHz * t + vibPhase[2]) + accVre * thr * thr};
      // full-scale clipping happens in the sensor frame, which is rotated 45 deg about z from the body frame
      auto clip45 = [](V3 v, double lim) {
        const double c = 0.70710678;
        double sx = c * v.x + c * v.y, sy = -c * v.x + c * v.y, sz = v.z;  // sensor = M^T body
        sx = std::max(-lim, std::min(lim, sx));
        sy = std::max(-lim, std::min(lim, sy));
        sz = std::max(-lim, std::min(lim, sz));
        return V3{c * sx - c * sy, c * sx + c * sy, sz};
      };
      if (gyrVibSine != 0.0) {  // REVIEW_Y
        g.x += gyrVibSine * thr * std::sin(2 * M_PI * gyrVibHz * t + vibPhase[0]);
        g.y += gyrVibSine * thr * std::sin(2 * M_PI * gyrVibHz * 1.07 * t + vibPhase[1]);
        g.z += 0.5 * gyrVibSine * thr * std::sin(2 * M_PI * gyrVibHz * 0.93 * t + vibPhase[2]);
      }
      g = clip45(g, gyroSat);
      a = clip45(a, accSat);
      u = {(float)g.x, (float)g.y, (float)g.z, (float)a.x, (float)a.y, (float)a.z};
      if (imuFault) imuFault(t, u);
    }
    md.update(u, t);

    // ------------------------------------------------ per-millisecond physical sensor signals
    {
      V3 mW = Bworld;
      if (magExtWorld) mW = mW + magExtWorld(t, tr);
      V3 mB = rotWB(tr.q, mW);
      if (motorField != 0.0 && thr > 0) mB = mB + motorDir * (motorField * std::pow(thr, motorExp));
      if (magDistort) magDistort(t, tr, mB);
      if (magTiltCouple != 0.0) {
        double c = std::cos(magTiltCouple), s = std::sin(magTiltCouple);
        mB = {c * mB.x + s * mB.y, -s * mB.x + c * mB.y, mB.z};
      }
      magHist.push(mB);
      double gh = groundH ? groundH(t, tr) : 0.0;
      if (groundR) gh += groundR(t, tr);
      groundRHist.push(gh);
      if (groundBlendMs > 0) {  // the beam footprint crosses an edge: the reading blends old and new surface
        long nb = (long)std::llround(groundBlendMs);
        double acc = 0; for (long i = 0; i < nb; ++i) acc += groundRHist.ago(i);
        gh = acc / nb;
      }
      V3 zb = rotBW(tr.q, {0, 0, 1});
      double d = (zb.z > 0.05) ? (tr.p.z - gh + rangeOff) / zb.z : 1e9;
      if (rangeTiltShort > 0 && zb.z > 0.05) d *= 1.0 - rangeTiltShort * std::min(1.0, (1.0 - zb.z) / 0.5);
      rangeHist.push(d);
      if (!thrPwInit) { thrPw = thr; thrPwInit = true; }
      if (pwLagMs > 0) thrPw += (thr - thrPw) * (1.0 / pwLagMs); else thrPw = thr;
      double bp = tr.p.z + baroPropwash * thrPw + baroGE * thrPw * std::exp(-std::max(0.0, tr.p.z) / 0.2);
      if (baroDist) bp += baroDist(t, tr);
      baroHist.push(bp);
      pvHist.push({tr.p.x, tr.p.y, tr.v.x, tr.v.y});
    }
    // barometer conversions complete on the sensor's own clock, whatever the loop does
    while (t >= baroConvNext) {
      long back = (long)std::llround((t - (baroConvNext - 0.4e-3 * baroTc)) * 1000.0);
      baroConvVal = baroHist.ago(back) + baroNoise * gauss(rngBaro, nd);
      baroHaveConv = true;
      baroConvIsNew = true;
      baroConvNext += baroTc * 1e-3;
    }
    // GPS Gauss-Markov error evolves at 1 kHz
    if (gpsEnabled) {
      double a = 0.001 / gpsTau;
      gpsGM.x += -a * gpsGM.x + gpsNoiseGM * std::sqrt(2 * a) * gauss(rngGps, nd);
      gpsGM.y += -a * gpsGM.y + gpsNoiseGM * std::sqrt(2 * a) * gauss(rngGps, nd);
    }

    // ------------------------------------------------ loop scheduling
    if (t + 1e-9 < tNextLoop) continue;  // loop busy: this IMU sample is never read
    if (stallMs) {
      double sm = stallMs(t);
      if (sm > 0 && t > stallUntil) {
        stallUntil = t + sm * 1e-3;
        tNextLoop = stallUntil;
        continue;  // the loop blocks here; the next iteration happens after the stall
      }
    }
    tNextLoop = t + loopMs * 1e-3 - 1e-6;

    // --- compass poll (QMC5883L::loopHandler: every >= 5 ms)
    if (t - lastMagPoll >= magPollMs * 1e-3 - 1e-9 && t >= magOnT) {
      lastMagPoll = t;
      V3 m = magHist.ago((long)std::llround(magLatMs));
      float mx = (float)(m.x + magNoise * gauss(rngMag, nd)), my = (float)(m.y + magNoise * gauss(rngMag, nd)), mz = (float)(m.z + magNoise * gauss(rngMag, nd));
      bool deliver = true;
      if (magFault) magFault(t, mx, my, mz, deliver);
      if (deliver) {
        magV[0] = mx;
        magV[1] = my;
        magV[2] = mz;
        magFresh = true;
      }
    }
    // --- barometer poll
#ifdef EKF_AFTER
    if (t - lastBaroPoll >= baroPollAfter * 1e-3 - 1e-9 && baroHaveConv && t >= baroOnT) {
      lastBaroPoll = t;
      if (baroConvIsNew) {  // the driver drops a conversion it has already seen
        baroConvIsNew = false;
        float v = (float)(baroConvVal - baroRefErr);
        bool deliver = true;
        if (baroFault) baroFault(t, v, deliver);
        // driver plausibility: non-finite never delivered; step gate 300 Pa ~ 25 m (single outliers withheld)
        if (deliver && std::isfinite(v) && std::fabs(v - tr.p.z) < 25.0) {
          baroV = v;
          baroFresh = true;
        }
      }
    }
#else
    if (t - lastBaroPoll >= 0.010 - 1e-9 && baroHaveConv && t >= baroOnT) {
      lastBaroPoll = t;
      float v = (float)(baroConvVal - baroRefErr);
      bool deliver = true;
      if (baroFault) baroFault(t, v, deliver);  // a fault here is per I2C read (per poll)
      if (deliver) {
        baroWin.push_back(v);
        if (baroWin.size() > 10) baroWin.erase(baroWin.begin());
        std::vector<double> c = baroWin;
        // NaN-safe ordering is not needed by the firmware either; emulate a plain sort
        std::sort(c.begin(), c.end());
        double med = (c.size() % 2) ? c[c.size() / 2] : 0.5 * (c[c.size() / 2 - 1] + c[c.size() / 2]);
        baroV = (float)med;
        baroFresh = true;
      }
    }
#endif
    // --- rangefinder poll (VL53Manager::loopHandler: every >= 50 ms, tilt-compensated with the last EKF attitude)
    if (rangeOn > 0 && t - lastRangePoll >= 0.050 - 1e-9 && haveEst) {
      lastRangePoll = t;
      double d = rangeHist.ago((long)std::llround(rangeLatMs));
      float out = std::numeric_limits<float>::quiet_NaN();
      double noise = (rangeNoise * (1.0 + 0.5 * std::max(0.0, d)) + rangeNoiseFar * std::max(0.0, d - 1.0)) * gauss(rngRange, nd);
      bool dropped = (rangeDropP > 0) && ((rngRange() % 100000) < (uint64_t)(rangeDropP * 100000));
      if (rangeFarD0 < 1e8 && d > rangeFarD0) {
        double pv = 1.0 - (1.0 - rangeFarPmin) * std::min(1.0, (d - rangeFarD0) / std::max(1e-6, rangeMax - rangeFarD0));
        if ((double)(rngRange() % 100000) / 100000.0 >= pv) dropped = true;
      }
      bool invalid = dropped || d > rangeMax || d < rangeMin || (rangeInvalid && rangeInvalid(t));
      if (!invalid && rangeFirstBad != 0.0 && t - lastRangeValidT >= 0.5 && lastRangeValidT > 0) noise += rangeFirstBad;
      if (!invalid) {
        double raw = std::round((d + noise) * 1000.0) / 1000.0;  // sensor reports whole millimetres
        if (raw > 0.0 && raw <= rangeMax && std::fabs(estPitchPrev) <= 60.0 && std::fabs(estRollPrev) <= 60.0) {
          double cf = std::cos(estPitchPrev * D2R) * std::cos(estRollPrev * D2R);
          if (cf > 0) out = (float)(raw * cf);
        }
      }
      if (rangeFault) rangeFault(t, out);
      if (std::isfinite(out)) lastRangeValidT = t;
      rangeV = out;
      rangeFresh = true;
    }
    // --- GPS (10 Hz RMC commit)
    if (gpsEnabled && t >= gpsFixT && t - lastGpsT >= 0.100 - 1e-9) {
      lastGpsT = t;
      PV pv = pvHist.ago((long)std::llround(gpsLatMs));
      double mxp = pv.px + gpsGM.x + gpsNoiseW * gauss(rngGps, nd), myp = pv.py + gpsGM.y + gpsNoiseW * gauss(rngGps, nd);
      double mvx = pv.vx + gpsVelNoise * gauss(rngGps, nd), mvy = pv.vy + gpsVelNoise * gauss(rngGps, nd);
      float fx = (float)mxp, fy = (float)myp, fvx = (float)mvx, fvy = (float)mvy, fh = (float)gpsHdop;
      bool deliver = true;
      if (gpsFault) gpsFault(t, fx, fy, fvx, fvy, fh, deliver);
      if (deliver) {
        if (!gpsOrigin) {
          if (fh <= 2.5f) {
            gpsOrigin = true;
            gpsOx = fx;  // the origin is the first measured position (includes the receiver's error at that moment)
            gpsOy = fy;
            truthOx = pv.px;  // position errors are judged against the true displacement from where the vehicle then was
            truthOy = pv.py;
            guarded("resetHorizontalStates", t, [&] { ekf->resetHorizontalStates(); });
          }
        } else {
          gpsX = (float)(fx - gpsOx);
          gpsY = (float)(fy - gpsOy);
          // firmware: speed/course from RMC, converted back to a vector by GPSLocalFrame::velocityWorld
          float sp = std::sqrt(fvx * fvx + fvy * fvy);
          gpsVX = fvx;
          gpsVY = fvy;
          gpsSpeed = sp;
          gpsHd = fh;
          gpsFresh = true;
        }
      }
    }

    // ------------------------------------------------ IMU handler (_receivedIMUUpdate)
    double jit = dtJitterUs > 0 ? (double)(rngMisc() % 10000) / 10000.0 * dtJitterUs * 1e-6 : 0.0;
    float dt = (float)((t + jit) - (tPrevImu + jitPrev));
    tPrevImu = t;
    jitPrev = jit;
    if (dtNegK > 0 && k == dtNegK) dt = -dt;

    // optional internal corruption (emulates a numerical failure / memory glitch inside the filter): poke_kind 1 = NaN in q0, 2 = negative variance
    if (pokeN > 0 && t >= pokeT0 && pokesDone < pokeN && (pokesDone == 0 || t >= pokeT0 + pokesDone * pokeGap)) {
      pokesDone++;
      if (pokeKind == 1) ekf->_x(0, 0) = std::numeric_limits<float>::quiet_NaN();
      if (pokeKind == 2) ekf->_PCovariance(1, 1) = -1.0f;
      if (pokeKind == 3) ekf->_x(ALT_IDX, 0) = std::numeric_limits<float>::infinity();
    }
    guarded("predict", t, [&] { ekf->predict(u.gx, u.gy, u.gz, u.ax, u.ay, u.az, dt); });
    if (baroFresh) {
      baroFresh = false;
      if (std::isfinite(baroV)) guarded("baro", t, [&] { ekf->updateBarometer(baroV); });
    }
    if (rangeFresh) {
      rangeFresh = false;
      if (std::isfinite(rangeV)) guarded("range", t, [&] { ekf->updateRangefinder(rangeV); });
    }
    if (magFresh) {
      magFresh = false;
#ifdef EKF_AFTER
      const bool motorsStopped = !armed && !motorDebug;
      guarded("mag", t, [&] { ekf->updateMagnetometer(magV[0], magV[1], magV[2], motorsStopped); });
#else
      (void)motorDebug;
      guarded("mag", t, [&] { ekf->updateMagnetometer(magV[0], magV[1], magV[2]); });
#endif
    }
    guarded("accel", t, [&] { ekf->updateAccelerometer(u.ax, u.ay, u.az); });
    if (gpsFresh) {
      gpsFresh = false;
      guarded("gpspos", t, [&] { ekf->updateGPSPosition(gpsX, gpsY, gpsHd); });
      if (gpsSpeed >= 0.7f) {
        const float velSigma = std::max(0.3f, 0.1f * gpsHd);
        guarded("gpsvel", t, [&] { ekf->updateGPSVelocity(gpsVX, gpsVY, velSigma); });
      }
    }
    {
      const bool onGround = (thrIdle || !armed) && !md.inMotion;
      if (onGround) {
        if (++zuptCounter >= 100) {
          zuptCounter = 0;
          guarded("zupt", t, [&] { ekf->updateZeroHorizontalVelocity(); });
        }
      } else {
        zuptCounter = 0;
      }
    }
    if (aborted) break;
    cycles++;
    if (ekf->_accel_vibration > cfg.accel_vibration_gate_m_s2) accelGateClosedCycles++;

    // ------------------------------------------------ outputs as the firmware reads them
    const auto &x = ekf->getState();
    bool finite = true;
    for (int i = 0; i < (int)STATE_DIM; ++i)
      if (!std::isfinite(x(i, 0))) finite = false;
    if (!finite && nanT < 0) nanT = t;
    auto ypr = ekf->getYawPitchRollDegrees();
    estYawPrev = ypr(0, 0);
    estPitchPrev = ypr(1, 0);
    estRollPrev = ypr(2, 0);
    haveEst = true;

    // ------------------------------------------------ metrics
    Qd qe = qnormd({x(0, 0), x(1, 0), x(2, 0), x(3, 0)});
    if (!finite) qe = {1, 0, 0, 0};  // what normalizeQuaternion hands to the controller
    V3 gEst = rotWB(qe, {0, 0, 1}), gTru = rotWB(tr.q, {0, 0, 1});
    double tiltErr = std::acos(std::max(-1.0, std::min(1.0, dot(gEst, gTru)))) * R2D;
    Qd qerr = qmul(qe, qconj(tr.q));
    double yawErrTw = wrapPi(2 * std::atan2(qerr.z, qerr.w)) * R2D;
    double ty, tp, trl;
    q2ypr(tr.q, ty, tp, trl);
    double eRoll = wrapDeg(estRollPrev - trl * R2D), ePitch = estPitchPrev - tp * R2D, eYaw = wrapDeg(estYawPrev - ty * R2D);
    double jr = 0, jp = 0, jy = 0, jt = 0;
    if (havePrevErr) {
      jr = std::fabs(wrapDeg(eRoll - eRollPrev));
      jp = std::fabs(ePitch - ePitchPrev);
      jy = std::fabs(wrapDeg(eYaw - eYawPrev));
      // tilt jump: change of (estimated - true) gravity direction in the body frame
      V3 dPrev = gEstPrev, dNow = gEst - gTru;
      jt = norm(dNow - dPrev) * R2D;
    }
    eRollPrev = eRoll;
    ePitchPrev = ePitch;
    eYawPrev = eYaw;
    gEstPrev = gEst - gTru;
    havePrevErr = true;
    double velzErr = x(VELZ_IDX, 0) - tr.v.z, altErr = x(ALT_IDX, 0) - tr.p.z;
    double ghNow = groundH ? groundH(t, tr) : 0.0;
    if (groundM) ghNow += groundM(t, tr);
    const double hagTrue = tr.p.z - ghNow;
    double hagErr = x(ALT_IDX, 0) - hagTrue;
    double jAlt = 0, jVelz = 0;
    if (haveVertPrev) { jAlt = std::fabs(altErr - altErrPrev); jVelz = std::fabs(velzErr - velzErrPrev); }
    altErrPrev = altErr; velzErrPrev = velzErr; haveVertPrev = true;
    const double cycleDt = (double)dt;
#ifdef EKF_AFTER
    {  // (r5) what main.cpp does after updateRangefinder(): a withheld sample or a re-anchor holds the landing detector off
      const auto &dgl = ekf->getDiagnostics();
      if (dgl.range_rejects != prevRangeRej || dgl.range_reanchors != prevRangeReanch) lastRangeGateEventT = t;
      if (dgl.range_reanchors != prevRangeReanch) landHoldUntil = std::max(landHoldUntil, t + landHoldoff);
      else if (dgl.range_rejects != prevRangeRej) landHoldUntil = std::max(landHoldUntil, t + landHoldoffRej);
      prevRangeRej = dgl.range_rejects; prevRangeReanch = dgl.range_reanchors;
    }
#endif
    const bool lowHeldOff = landHoldoff > 0.0 && t < landHoldUntil;
    const bool lowCond = !lowHeldOff && std::max((double)x(ALT_IDX, 0), 0.0) < 0.30 && std::fabs((double)x(VELZ_IDX, 0)) < 0.15 && hagTrue > lowrunHag;
    double posErr = std::hypot(x(PN_IDX, 0) - (tr.p.x - truthOx), x(PE_IDX, 0) - (tr.p.y - truthOy)), velErr = std::hypot(x(VN_IDX, 0) - tr.v.x, x(VE_IDX, 0) - tr.v.y);
    if (!finite) {
      velzErr = altErr = posErr = velErr = 1e9;
      hagErr = 1e9;
    }
    double bgzDps = x(BGZ_IDX, 0) * R2D;
    double bgxy = std::hypot(x(BG_XIDX, 0), x(BGY_IDX, 0)) * R2D;
    if (std::fabs(bgzDps) > maxAbsBgzDps) maxAbsBgzDps = std::fabs(bgzDps);
    if (std::fabs(yawErrTw) >= yawSettleDeg) yawSettleT = t;
    if (t > 1.0) {
      if (tTilt15 < 0 && tiltErr > 15.0) tTilt15 = t;
      if (tTilt45 < 0 && tiltErr > 45.0) tTilt45 = t;
      if (tEst80 < 0 && (std::fabs(estPitchPrev) > 80.0 || std::fabs(estRollPrev) > 80.0) && std::fabs(tp * R2D) < 60.0 && std::fabs(trl * R2D) < 60.0) tEst80 = t;
      if (tVelz2 < 0 && std::fabs(velzErr) > 2.0) tVelz2 = t;
      if (tAlt2 < 0 && std::fabs(altErr) > 2.0) tAlt2 = t;
      if (tYaw30 < 0 && std::fabs(yawErrTw) > 30.0) tYaw30 = t;
    }
    if (t >= jumpT0) {
      if (jy > maxJyaw) { maxJyaw = jy; tMaxJyaw = t; }
      if (jt > maxJtilt) { maxJtilt = jt; tMaxJtilt = t; }
    }
#ifdef EKF_AFTER
    {
      const auto &dg = ekf->getDiagnostics();
      if (dg.state_resets > 0 && firstResetT < 0) firstResetT = t;
      if (ekf->_hard_reinit_count > 0 && firstHardT < 0) firstHardT = t;
    }
#endif
    for (auto &w : windows) {
      if (t < w.t0 || t >= w.t1) continue;
      w.tilt.add(tiltErr);
      w.yaw.add(yawErrTw);
      w.roll.add(eRoll);
      w.pitch.add(ePitch);
      w.velz.add(velzErr);
      w.alt.add(altErr);
      w.posh.add(posErr);
      w.velh.add(velErr);
      w.jroll.add(jr);
      w.jpitch.add(jp);
      w.jyaw.add(jy);
      w.jtilt.add(jt);
      w.bgz.add(bgzDps - (gyroBias.z + gyroDrift.z * t));
      w.bgxy.add(bgxy);
      w.bbaro.add(x(BBARO_IDX, 0));
      w.velzEst.add(x(VELZ_IDX, 0));
      w.jalt.add(jAlt);
      w.jvelz.add(jVelz);
      w.hag.add(hagErr);
      if (std::fabs(hagErr) > runThr) { w.hagRun += cycleDt; w.hagRunMax = std::max(w.hagRunMax, w.hagRun); } else w.hagRun = 0;
      if (std::fabs(altErr) > runThr) { w.absRun += cycleDt; w.absRunMax = std::max(w.absRunMax, w.absRun); } else w.absRun = 0;
      if (lowCond) { w.lowRun += cycleDt; w.lowRunMax = std::max(w.lowRunMax, w.lowRun); } else w.lowRun = 0;
      if (std::fabs(velzErr) > velzRunThr) { w.velzRun += cycleDt; w.velzRunMax = std::max(w.velzRunMax, w.velzRun); } else w.velzRun = 0;
      w.altEstMin = std::min(w.altEstMin, (double)x(ALT_IDX, 0)); w.altEstMax = std::max(w.altEstMax, (double)x(ALT_IDX, 0));
      w.yawEnd = yawErrTw;
      w.tiltEnd = tiltErr;
      w.altEnd = altErr;
      w.velzEnd = velzErr;
    }
    if (dump && (cycles % dumpDecim == 0)) {
      const auto &Pm = ekf->getCovariance();
      unsigned resets = 0, holds = 0, magrej = 0, rrej = 0, brej = 0, reanch = 0;
#ifdef EKF_AFTER
      const auto &dg = ekf->getDiagnostics();
      resets = dg.state_resets;
      holds = dg.yaw_holds;
      magrej = dg.mag_strength_rejects;
      rrej = dg.range_rejects;
      brej = dg.baro_rejects;
      reanch = dg.range_reanchors;
#endif
      fprintf(dump, "%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.3e,%.3e,%.3e,%.3e,%.3f,%u,%u,%u,%u,%u,%u,%.4f,%.4f,%.3f\n", t,
              ty * R2D, tp * R2D, trl * R2D, estYawPrev, estPitchPrev, estRollPrev, tiltErr, yawErrTw, tr.p.z, (double)x(ALT_IDX, 0), tr.v.z,
              (double)x(VELZ_IDX, 0), (double)x(BBARO_IDX, 0), (double)baroV, (double)rangeV, x(BG_XIDX, 0) * R2D, x(BGY_IDX, 0) * R2D, bgzDps,
              posErr, velErr, (double)ekf->_accel_vibration, (double)Pm(0, 0) + Pm(1, 1) + Pm(2, 2) + Pm(3, 3), (double)Pm(ALT_IDX, ALT_IDX),
              (double)Pm(VELZ_IDX, VELZ_IDX), (double)Pm(BGZ_IDX, BGZ_IDX), thr, resets, holds, magrej, rrej, brej, reanch, (double)ekf->_mag_norm_baseline,
              (double)std::sqrt(magV[0] * magV[0] + magV[1] * magV[1] + magV[2] * magV[2]), (double)dt * 1000.0);
    }
  }
  magBaseEnd = ekf->_mag_norm_baseline;
#ifdef EKF_AFTER
  {
    const auto &d = ekf->getDiagnostics();
    dResets = d.state_resets;
    dHard = ekf->_hard_reinit_count;
    dRejIn = d.rejected_inputs;
    dLongDt = d.long_dt_predicts;
    dVibSk = d.accel_vibration_skips;
    dNormSk = d.accel_norm_skips;
    dMagStr = d.mag_strength_rejects;
    dMagInn = d.mag_innovation_rejects;
    dRealign = d.mag_realigns;
    dBaroRej = d.baro_rejects;
    dRangeRej = d.range_rejects;
    dReanch = d.range_reanchors;
    dHolds = d.yaw_holds;
#ifdef EKF_V3
    dBaroReanch = d.baro_reanchors;
#endif
    dYawAligned = ekf->isYawAligned() ? 1 : 0;
  }
#endif
  ekf = nullptr;
}

// ====================================================================== scenarios
static std::vector<Window> stdWindows(double T, double tA, double tB)
{
  return {{"all", 0, T}, {"pre", 0, tA}, {"ev", tA, tB}, {"post", tB, T}};
}

// Generic flight: boot on the ground -> arm -> take off -> hover / manoeuvre -> (land).
// Everything else (disturbances, faults, stalls) is switched on by parameters.
static void scenFlight(Sim &s)
{
  const double T = P("T", 60);
  s.T_end = T;
  const double tArm = P("t_arm", 3.0), tTo = P("t_to", 5.0), alt = P("alt", 1.5), climb = P("climb", 1.0);
  const double tAlt2 = P("t_alt2", 1e9), alt2 = P("alt2", alt), tAlt3 = P("t_alt3", 1e9), alt3 = P("alt3", alt);
  const double tLand = P("t_land", 1e9), descent = P("descent", 0.5);
  const double tDisarmAfterLand = P("disarm_delay", 1.5);
  const double yaw0 = P("yaw0_deg", 0.0) * D2R;
  const int man = (int)P("man", 0);
  const double manT0 = P("man_t0", tTo + 4.0), manT1 = P("man_t1", 1e9);
  const double manAmp = P("man_amp_deg", man == 2 ? 35.0 : 8.0) * D2R;
  const double manYaw = P("man_yaw_dps", man == 2 ? 75.0 : 15.0) * D2R;
  const double susT0 = P("sus_t0", 1e9), susDur = P("sus_dur", 10), susDeg = P("sus_deg", 20) * D2R, susRollDeg = P("sus_roll_deg", 0) * D2R;
  const double spinT0 = P("spin_t0", 1e9), spinDur = P("spin_dur", 3), spinDps = P("spin_dps", 360) * D2R;
  const double flipT0 = P("flip_t0", 1e9), flipDps = P("flip_dps", 400) * D2R, flipAxis = P("flip_axis", 0);  // 0 roll, 1 pitch
  const double flipTurns = P("flip_turns", 1.0);
  const long seed = s.seed;
  std::mt19937_64 r(seed * 104729 + 17);
  auto uni = [&]() { return (double)(r() % 100000) / 100000.0; };
  double ph[8];
  for (double &p : ph) p = 2 * M_PI * uni();
  const double per[3] = {man == 2 ? 1.7 : 4.1, man == 2 ? 2.9 : 7.3, man == 2 ? 4.3 : 11.9};

  const double climb2 = P("climb2", 1.5), climb3 = P("climb3", 1.5);
  const double mOutRot = P("mag_outlier_rot_deg", 90) * D2R, mOutScale = P("mag_outlier_scale", 1.0);
  // altitude profile (piecewise ramps)
  auto altCmd = [=](double t, double &vz) {
    vz = 0;
    if (t < tTo) return 0.0;
    double a = std::min(alt, climb * (t - tTo) + 0.02);
    if (a < alt) vz = climb;
    auto ramp = [&](double tStart, double from, double to, double rate) {
      double d = to - from, dur = std::fabs(d) / rate;
      if (t >= tStart) {
        double f = std::min(1.0, (t - tStart) / std::max(dur, 1e-6));
        a = from + d * f;
        vz = (f < 1.0) ? (d > 0 ? rate : -rate) : 0.0;
      }
    };
    ramp(tAlt2, alt, alt2, climb2);
    ramp(tAlt3, alt2, alt3, climb3);
    if (t >= tLand) {
      double from = (tLand >= tAlt3) ? alt3 : (tLand >= tAlt2 ? alt2 : alt);
      double dur = from / descent;
      double f = std::min(1.0, (t - tLand) / dur);
      a = from * (1 - f);
      vz = f < 1.0 ? -descent : 0.0;
      if (f >= 1.0) a = 0.0;
    }
    return a;
  };
  const double tLandEnd = tLand < 1e8 ? tLand + ((tLand >= tAlt3) ? alt3 : (tLand >= tAlt2 ? alt2 : alt)) / descent : 1e9;
  const double tDisarm = tLandEnd + tDisarmAfterLand;
  const double tRearm = P("t_rearm", 1e9);
  const double awM = P("alt_wave_m", 0.0), awPer = P("alt_wave_period", 4.0), awT0 = P("alt_wave_t0", 15.0), awT1 = P("alt_wave_t1", 1e9);

  s.armedFn = [=](double t) { return (t >= tArm && t < tDisarm) || t >= tRearm; };
  s.throttleIdleFn = [=](double t) { return !(t >= tTo && t < tLandEnd + 0.3); };
  s.cmd = [=](double t, Cmd &c) {
    c.motorsOn = (t >= tArm && t < tDisarm) || t >= tRearm;
    // idle spin after arming, spool-up over the last 0.4 s before lift-off
    c.groundThr = 0.12;
    if (t > tTo - 0.4 && t < tTo) c.groundThr = 0.12 + 0.88 * (t - (tTo - 0.4)) / 0.4;
    double vz;
    c.alt = altCmd(t, vz);
    c.vz = vz;
    if (awM != 0.0 && t >= awT0 && t < awT1) {  // REVIEW_Y: altitude wave, peak-to-peak awM
      const double ph = 2 * M_PI * (t - awT0) / awPer;
      c.alt += 0.5 * awM * (1 - std::cos(ph));
      c.vz += 0.5 * awM * (2 * M_PI / awPer) * std::sin(ph);
    }
    double yaw = yaw0, pitch = 0, roll = 0, yawRate = 0;
    if (man > 0 && t > manT0 && t < manT1) {
      double tt = t - manT0;
      double env = std::min(1.0, tt / 2.0);
      pitch += env * manAmp * (std::sin(2 * M_PI * tt / per[0] + ph[0]) + 0.6 * std::sin(2 * M_PI * tt / per[1] + ph[1]) + 0.4 * std::sin(2 * M_PI * tt / per[2] + ph[2])) / 1.6;
      roll += env * manAmp * (std::sin(2 * M_PI * tt / per[0] + ph[3]) + 0.6 * std::sin(2 * M_PI * tt / per[1] + ph[4]) + 0.4 * std::sin(2 * M_PI * tt / per[2] + ph[5])) / 1.6;
      // yaw: integrate a sinusoidal rate analytically
      const double Ty = man == 2 ? 6.0 : 13.0;
      yaw += env * manYaw * (Ty / (2 * M_PI)) * (std::cos(ph[6]) - std::cos(2 * M_PI * tt / Ty + ph[6]));
      yawRate = env * manYaw * std::sin(2 * M_PI * tt / Ty + ph[6]);
    }
    if (t > susT0 && t < susT0 + susDur) {
      double f = std::min(1.0, (t - susT0) / 0.4);
      pitch += f * susDeg;
      roll += f * susRollDeg;
    }
    if (t > spinT0) {
      double tt = std::min(t - spinT0, spinDur);
      yaw += spinDps * tt;
      if (t < spinT0 + spinDur) yawRate += spinDps;
    }
    if (t > flipT0) {
      double total = 2 * M_PI * flipTurns;
      double ang = std::min(total, flipDps * (t - flipT0));
      if (flipAxis < 0.5)
        roll += ang;
      else
        pitch += ang;
    }
    c.yaw = yaw;
    c.pitch = pitch;
    c.roll = roll;
    c.yawRateFF = yawRate;
  };

  // ---------------- compass disturbances
  const double mdT0 = P("mag_dist_t0", 1e9), mdDur = P("mag_dist_dur", 5), mdPeriod = P("mag_dist_period", 0);
  const double mdRot = P("mag_dist_rot_deg", 0) * D2R, mdScale = P("mag_dist_scale", 1.0);
  const double mdAx = P("mag_add_x", 0), mdAy = P("mag_add_y", 0), mdAz = P("mag_add_z", 0);
  const double mdBody = P("mag_add_body", 0);  // additive vector is body-fixed (e.g. a battery lead) instead of world-fixed
  const double mdRamp = P("mag_dist_ramp", 0.0);
  auto mdActive = [=](double t) {
    if (t < mdT0) return 0.0;
    double tt = t - mdT0;
    if (mdPeriod > 0) tt = std::fmod(tt, mdPeriod);
    if (tt >= mdDur) return 0.0;
    if (mdRamp > 0) return std::min(1.0, std::min(tt, mdDur - tt) / mdRamp);
    return 1.0;
  };
  s.magDistort = [=](double t, const Truth &tr, V3 &mB) {
    double a = mdActive(t);
    if (a <= 0) return;
    if (mdRot != 0 || mdScale != 1.0) {
      V3 mW = rotBW(tr.q, mB);
      double c = std::cos(mdRot * a), sn = std::sin(mdRot * a);
      V3 r{c * mW.x - sn * mW.y, sn * mW.x + c * mW.y, mW.z};
      r = r * (1.0 + (mdScale - 1.0) * a);
      mB = rotWB(tr.q, r);
    }
    if (mdAx != 0 || mdAy != 0 || mdAz != 0) {
      V3 add{mdAx * a, mdAy * a, mdAz * a};
      if (mdBody > 0)
        mB = mB + add;
      else
        mB = mB + rotWB(tr.q, add);
    }
  };
  const double msT0 = P("mag_silent_t0", 1e9), msDur = P("mag_silent_dur", 1e9);
  const double mstT0 = P("mag_stuck_t0", 1e9), mstDur = P("mag_stuck_dur", 1e9);
  const double mOutP = P("mag_outlier_p", 0.0), mOutMag = P("mag_outlier_mag", 0.5);
  const double mOutFirstN = P("mag_outlier_first_n", 0);  // corrupt the n-th..(n+k) sample after boot
  const double mOutFirstK = P("mag_outlier_first_k", 1);
  const double mNanT0 = P("mag_nan_t0", 1e9), mNanDur = P("mag_nan_dur", 0.001), mNanKind = P("mag_nan_kind", 1);
  auto magCount = std::make_shared<long>(0);
  auto stuck = std::make_shared<std::vector<float>>();
  auto rr = std::make_shared<std::mt19937_64>(seed * 31 + 5);
  s.magFault = [=](double t, float &mx, float &my, float &mz, bool &deliver) {
    (*magCount)++;
    if (t >= msT0 && t < msT0 + msDur) {
      deliver = false;
      return;
    }
    if (t >= mstT0 && t < mstT0 + mstDur) {
      if (stuck->empty()) *stuck = {mx, my, mz};
      mx = (*stuck)[0];
      my = (*stuck)[1];
      mz = (*stuck)[2];
    }
    if (mOutP > 0 && ((*rr)() % 1000000) < (uint64_t)(mOutP * 1e6)) {
      double a = 2 * M_PI * ((*rr)() % 1000) / 1000.0;
      mx += (float)(mOutMag * std::cos(a));
      my += (float)(mOutMag * std::sin(a));
    }
    if (mOutFirstN > 0 && *magCount >= (long)mOutFirstN && *magCount < (long)(mOutFirstN + mOutFirstK)) {
      // rotate the sample about body z by mag_outlier_rot_deg and scale it
      double a = mOutRot, sc = mOutScale;
      float nx = (float)(sc * (std::cos(a) * mx - std::sin(a) * my)), ny = (float)(sc * (std::sin(a) * mx + std::cos(a) * my));
      mx = nx;
      my = ny;
      mz = (float)(mz * sc);
    }
    if (t >= mNanT0 && t < mNanT0 + mNanDur) {
      if (mNanKind == 1) mx = std::numeric_limits<float>::quiet_NaN();
      if (mNanKind == 2) my = std::numeric_limits<float>::infinity();
      if (mNanKind == 3) mz = 9e5f;
      if (mNanKind == 4) mx = my = mz = 0.0f;
      if (mNanKind == 5) mx = 3e38f;
    }
  };

  // ---------------- barometer disturbances
  const double bsT0 = P("baro_step_t0", 1e9), bsDur = P("baro_step_dur", 1e9), bsM = P("baro_step_m", 0), bsRamp = P("baro_step_ramp", 0.0);
  const double bsPeriod = P("baro_step_period", 0);
  const double bdM = P("baro_drift_m", 0), bdPer = P("baro_drift_period", 300), bdT0 = P("baro_drift_t0", 0);
  const double bdLin = P("baro_drift_lin", 0);  // m/s linear drift
  s.baroDist = [=](double t, const Truth &) {
    double v = 0;
    if (t >= bsT0) {
      double tt = t - bsT0;
      if (bsPeriod > 0) tt = std::fmod(tt, bsPeriod);
      if (tt < bsDur) v += bsM * (bsRamp > 0 ? std::min(1.0, tt / bsRamp) : 1.0);
    }
    if (bdM != 0 && t >= bdT0) v += bdM * std::sin(2 * M_PI * (t - bdT0) / bdPer);
    if (bdLin != 0 && t >= bdT0) v += bdLin * (t - bdT0);
    return v;
  };
  const double bStopT0 = P("baro_stop_t0", 1e9), bStopDur = P("baro_stop_dur", 0);
  const double bSpikeP = P("baro_spike_p", 0), bSpikeM = P("baro_spike_m", 0);
  const double bSpikeT0 = P("baro_spike_t0", 1e9), bSpikeN = P("baro_spike_n", 1);  // n consecutive reads corrupted from t0
  const double bNanT0 = P("baro_nan_t0", 1e9), bNanDur = P("baro_nan_dur", 0.001), bNanKind = P("baro_nan_kind", 1);
  const double bStuckT0 = P("baro_stuck_t0", 1e9), bStuckDur = P("baro_stuck_dur", 0);
  auto bCnt = std::make_shared<long>(0);
  auto bStuckV = std::make_shared<float>(std::numeric_limits<float>::quiet_NaN());
  auto rb = std::make_shared<std::mt19937_64>(seed * 37 + 9);
  s.baroFault = [=](double t, float &v, bool &deliver) {
    if (t >= bStopT0 && t < bStopT0 + bStopDur) {
      deliver = false;
      return;
    }
    if (t >= bStuckT0 && t < bStuckT0 + bStuckDur) {
      if (!std::isfinite(*bStuckV)) *bStuckV = v;
#ifdef EKF_AFTER
      deliver = false;  // the new driver drops a repeated identical reading (duplicate suppression)
      return;
#else
      v = *bStuckV;
#endif
    }
    if (bSpikeP > 0 && ((*rb)() % 1000000) < (uint64_t)(bSpikeP * 1e6)) v += (float)(bSpikeM * (((*rb)() & 1) ? 1 : -1));
    if (t >= bSpikeT0 && *bCnt < (long)bSpikeN) {
      (*bCnt)++;
      v += (float)bSpikeM;
    }
    if (t >= bNanT0 && t < bNanT0 + bNanDur) {
      if (bNanKind == 1) v = std::numeric_limits<float>::quiet_NaN();
      if (bNanKind == 2) v = std::numeric_limits<float>::infinity();
      if (bNanKind == 3) v = 9e4f;
      if (bNanKind == 5) v = 3e38f;
    }
  };

  // ---------------- rangefinder disturbances
  const double rdT0 = P("range_drop_t0", 1e9), rdDur = P("range_drop_dur", 0), rdPeriod = P("range_drop_period", 0);
  s.rangeInvalid = [=](double t) {
    if (t < rdT0) return false;
    double tt = t - rdT0;
    if (rdPeriod > 0) tt = std::fmod(tt, rdPeriod);
    return tt < rdDur;
  };
  const double gsT0 = P("ground_step_t0", 1e9), gsDur = P("ground_step_dur", 1e9), gsM = P("ground_step_m", 0), gsPeriod = P("ground_step_period", 0);
  // ground_step_m > 0: the surface under the vehicle is higher by that much (range reading gets shorter)
  s.groundH = [=](double t, const Truth &) {
    if (t < gsT0) return 0.0;
    double tt = t - gsT0;
    if (gsPeriod > 0) tt = std::fmod(tt, gsPeriod);
    return tt < gsDur ? gsM : 0.0;
  };
  // REVIEW_Y terrain seen by the rangefinder (added to groundH)
  const double stT0y = P("stair_t0", 1e9), stH = P("stair_h", 0.0), stPer = P("stair_period", 0.5), stairN = P("stair_n", 1e9), stUpDown = P("stair_updown", 0);
  const double slT0 = P("slope_t0", 1e9), slRate = P("slope_rate", 0.0), slDur = P("slope_dur", 1e9);
  const double gwM = P("gwave_m", 0.0), gwPer = P("gwave_period", 2.0), gwT0 = P("gwave_t0", 0.0);
  const double grSig = P("ground_rough", 0.0), grHold = P("ground_rough_hold", 0.05), grT0 = P("ground_rough_t0", 0.0);
  const double clH = P("clutter_h", 0.0), clDmin = P("clutter_dmin", 0.1), clDmax = P("clutter_dmax", 0.6), clGmin = P("clutter_gmin", 0.2), clGmax = P("clutter_gmax", 2.0), clT0 = P("clutter_t0", 0.0), clFixed = P("clutter_fixed", 0);
  {
    auto rt = std::make_shared<std::mt19937_64>(seed * 53 + 11);
    auto roughIdx = std::make_shared<long>(-1);
    auto roughVal = std::make_shared<double>(0.0);
    auto clNext = std::make_shared<double>(-1.0);   // time of the next change
    auto clVal = std::make_shared<double>(0.0);
    auto clOn = std::make_shared<bool>(false);
    auto clLastT = std::make_shared<double>(-1.0);
    const double bimT0 = P("bim_t0", 1e9), bimM = P("bim_m", 0.0), bimPOld = P("bim_p_old", 0.2), bimHold = P("bim_hold", 0.05), bimDur = P("bim_dur", 1e9);
    auto bimIdx = std::make_shared<long>(-1);
    auto bimOld = std::make_shared<bool>(false);
    auto surf = [=](double t, bool forMetric) {
      double g = 0.0;
      if (stH != 0.0 && t >= stT0y) {
        long k = (long)std::floor((t - stT0y) / stPer) + 1;
        long n = (long)std::min(stairN, 1e9);
        if (stUpDown > 0) { long m = k % (2 * n); k = m <= n ? m : 2 * n - m; } else if (k > n) k = n;
        g += stH * (double)k;
      }
      if (slRate != 0.0 && t >= slT0) g += slRate * std::min(t - slT0, slDur);
      if (gwM != 0.0 && t >= gwT0) g += gwM * std::sin(2 * M_PI * (t - gwT0) / gwPer);
      if (bimM != 0.0 && t >= bimT0) {  // new surface from bim_t0; for bim_dur a slot still shows the old one with probability bim_p_old
        bool old = false;
        if (!forMetric && t < bimT0 + bimDur) {
          long idx = (long)std::floor(t / bimHold);
          if (idx != *bimIdx) { *bimIdx = idx; *bimOld = ((double)((*rt)() % 100000) / 100000.0) < bimPOld; }
          old = *bimOld;
        }
        if (!old) g += bimM;
      }
      if (!forMetric && grSig > 0.0 && t >= grT0) {
        long idx = (long)std::floor(t / grHold);
        if (idx != *roughIdx) { *roughIdx = idx; std::normal_distribution<double> ndl(0.0, 1.0); *roughVal = grSig * ndl(*rt); }
        g += *roughVal;
      }
      if (clH != 0.0 && t >= clT0) {
        if (t > *clLastT) {  // advance the block schedule (time only moves forward)
          *clLastT = t;
          if (*clNext < 0) *clNext = clT0 + clGmin + (clGmax - clGmin) * ((*rt)() % 10000) / 10000.0;
          while (t >= *clNext) {
            *clOn = !*clOn;
            if (*clOn) { *clVal = clFixed > 0 ? clH : clH * (0.3 + 0.7 * ((*rt)() % 10000) / 10000.0); *clNext += clDmin + (clDmax - clDmin) * ((*rt)() % 10000) / 10000.0; }
            else { *clVal = 0.0; *clNext += clGmin + (clGmax - clGmin) * ((*rt)() % 10000) / 10000.0; }
          }
        }
        g += *clVal;
      }
      return g;
    };
    s.groundR = [=](double t, const Truth &) { return surf(t, false); };
    s.groundM = [=](double t, const Truth &) { return surf(t, true); };
  }
  const double rSpikeP = P("range_spike_p", 0), rSpikeM = P("range_spike_m", 0.5);
  const double rNanT0 = P("range_bad_t0", 1e9), rNanDur = P("range_bad_dur", 0.05), rNanKind = P("range_bad_kind", 3);
  const double rStuckT0 = P("range_stuck_t0", 1e9), rStuckDur = P("range_stuck_dur", 0);
  const double rFalseVal = P("range_bad_val", 0.2);
  const double rFalseP = P("range_bad_p", 0.5);
  auto rStuckV = std::make_shared<float>(std::numeric_limits<float>::quiet_NaN());
  auto rrg = std::make_shared<std::mt19937_64>(seed * 41 + 3);
  s.rangeFault = [=](double t, float &v) {
    if (rSpikeP > 0 && std::isfinite(v) && ((*rrg)() % 1000000) < (uint64_t)(rSpikeP * 1e6)) v += (float)(rSpikeM * (((*rrg)() & 1) ? 1 : -1));
    if (t >= rStuckT0 && t < rStuckT0 + rStuckDur) {
      if (!std::isfinite(*rStuckV)) *rStuckV = v;
      v = *rStuckV;
    }
    if (t >= rNanT0 && t < rNanT0 + rNanDur) {
      if (rNanKind == 2) v = std::numeric_limits<float>::infinity();
      if (rNanKind == 3) v = 900.0f;
      if (rNanKind == 4) v = 3.99f;
      if (rNanKind == 5) v = 0.001f;
      if (rNanKind == 7 && ((*rrg)() % 1000000) < (uint64_t)(rFalseP * 1e6)) v = (float)(rFalseVal + 0.005 * ((double)((*rrg)() % 2001) / 1000.0 - 1.0));  // REVIEW_Z: flickering false target
      if (rNanKind == 6) v = (float)(rFalseVal + 0.005 * ((double)((*rrg)() % 2001) / 1000.0 - 1.0));  // REVIEW_Z: false constant reading (not a surface)
    }
  };

  // ---------------- IMU faults
  const double iT0 = P("imu_fault_t0", 1e9), iDur = P("imu_fault_dur", 0.001), iKind = P("imu_fault_kind", 1), iCh = P("imu_fault_ch", 0);
  const double iPeriod = P("imu_fault_period", 0);
  auto iStuck = std::make_shared<std::vector<float>>();
  s.imuFault = [=](double t, Imu &u) {
    if (t < iT0) return;
    double tt = t - iT0;
    if (iPeriod > 0) tt = std::fmod(tt, iPeriod);
    if (tt >= iDur) return;
    float *ch[6] = {&u.gx, &u.gy, &u.gz, &u.ax, &u.ay, &u.az};
    int c = (int)iCh;
    if (iKind == 1) *ch[c] = std::numeric_limits<float>::quiet_NaN();
    if (iKind == 2) *ch[c] = std::numeric_limits<float>::infinity();
    if (iKind == 3) *ch[c] = (c < 3) ? 9000.0f : 900.0f;      // absurd but inside the AFTER input limits
    if (iKind == 5) *ch[c] = (c < 3) ? 500.0f : 156.9f;       // full-scale glitch (what the sensor can physically output)
    if (iKind == 6) *ch[c] = 3e38f;
    if (iKind == 4) {                                          // whole IMU frozen
      if (iStuck->empty()) *iStuck = {u.gx, u.gy, u.gz, u.ax, u.ay, u.az};
      u = {(*iStuck)[0], (*iStuck)[1], (*iStuck)[2], (*iStuck)[3], (*iStuck)[4], (*iStuck)[5]};
    }
  };

  // ---------------- stalls
  const double stT0 = P("stall_t0", 1e9), stMs = P("stall_ms", 0), stPeriod = P("stall_period", 0), stN = P("stall_n", 1);
  const double stRandP = P("stall_rand_p", 0), stRandMs = P("stall_rand_ms", 30);
  auto stCount = std::make_shared<long>(0);
  auto rs = std::make_shared<std::mt19937_64>(seed * 43 + 1);
  s.stallMs = [=](double t) {
    if (stRandP > 0 && t > tTo && ((*rs)() % 1000000) < (uint64_t)(stRandP * 1e6)) return stRandMs * (0.5 + ((*rs)() % 1000) / 1000.0);
    if (t < stT0 || stMs <= 0) return 0.0;
    if (stPeriod <= 0) {
      if (*stCount == 0) {
        (*stCount)++;
        return stMs;
      }
      return 0.0;
    }
    long idx = (long)std::floor((t - stT0) / stPeriod);
    if (idx >= *stCount && idx < (long)stN) {
      *stCount = idx + 1;
      return stMs;
    }
    return 0.0;
  };

  // ---------------- GPS
  s.gpsEnabled = P("gps", 0) > 0;
  s.gpsFixT = P("gps_fix_t", 1.0);
  const double goT0 = P("gps_out_t0", 1e9), goDur = P("gps_out_dur", 0);
  const double gjT0 = P("gps_jump_t0", 1e9), gjDur = P("gps_jump_dur", 1e9), gjM = P("gps_jump_m", 0);
  const double gNanT0 = P("gps_nan_t0", 1e9), gNanDur = P("gps_nan_dur", 0.1), gNanKind = P("gps_nan_kind", 1);
  s.gpsFault = [=](double t, float &x, float &y, float &vx, float &vy, float &hd, bool &deliver) {
    if (t >= goT0 && t < goT0 + goDur) deliver = false;
    if (t >= gjT0 && t < gjT0 + gjDur) x += (float)gjM;
    if (t >= gNanT0 && t < gNanT0 + gNanDur) {
      if (gNanKind == 1) x = std::numeric_limits<float>::quiet_NaN();
      if (gNanKind == 2) vy = std::numeric_limits<float>::infinity();
      if (gNanKind == 3) hd = std::numeric_limits<float>::quiet_NaN();
      if (gNanKind == 4) x = 9e5f;
    }
    (void)vx;
  };

  const double evA = P("win_a", tTo + 4.0), evB = P("win_b", T);
  s.windows = stdWindows(T, evA, evB);
  s.windows.push_back({"fly", tTo + 3.0, std::min(T, tLand)});
  s.windows.push_back({"end", T - 2.0, T});
}

// Kinematic scenario: scripted body rates / world acceleration (hand-held, bench, validation, stall claims)
static void scenKin(Sim &s)
{
  const double T = P("T", 20);
  s.T_end = T;
  const int kind = (int)P("kind", 0);
  // kind 0: rest; 1: constant-rate rotation about axis for a window; 2: carry (hand-held ground handling); 3: sinusoidal rocking
  const double r0 = P("rot_t0", 2.0), rDur = P("rot_dur", 0.3), rDps = P("rot_dps", 150) * D2R;
  const int rAxis = (int)P("rot_axis", 0);
  const double rockAmp = P("rock_amp_deg", 20) * D2R, rockPer = P("rock_period", 2.0);
  const double cT0 = P("carry_t0", 5.0), cT1 = P("carry_t1", 20.0), cYaw = P("carry_yaw_deg", 120) * D2R, cDist = P("carry_dist", 5.0);
  const double cLift = P("carry_lift", 1.0), cWob = P("carry_wobble_deg", 10) * D2R;
  const double accT0 = P("kacc_t0", 1e9), accDur = P("kacc_dur", 1.0), accX = P("kacc_x", 0), accZ = P("kacc_z", 0);
  const double thrK = P("kin_thr", 0.0);  // vibration level (T/g) to assume in kinematic mode
  const double yaw0 = P("yaw0_deg", 0.0) * D2R;
  const double stanceRoll = P("stance_roll_deg", 5.8) * D2R;
  const double gTrue = P("g_true", G0);
  s.kin = [=](double t, double h, Truth &tr) {
    tr.grounded = false;
    V3 w{0, 0, 0};
    V3 a{0, 0, 0};
    if (kind == 1) {
      if (t >= r0 && t < r0 + rDur) {
        if (rAxis == 0) w.x = rDps;
        if (rAxis == 1) w.y = rDps;
        if (rAxis == 2) w.z = rDps;
      }
    } else if (kind == 3) {
      if (t >= r0) {
        double wv = rockAmp * 2 * M_PI / rockPer * std::cos(2 * M_PI * (t - r0) / rockPer);
        if (rAxis == 0) w.x = wv;
        if (rAxis == 1) w.y = wv;
        if (rAxis == 2) w.z = wv;
      }
    } else if (kind == 2) {
      if (t >= cT0 && t < cT1) {
        double f = (t - cT0) / (cT1 - cT0);
        double sm = 0.5 * (1 - std::cos(2 * M_PI * f));        // 0..1..0 bump, integrates to half the span
        // world-frame yaw rate (expressed about body z while roughly level), plus wobble
        double yawRate = cYaw / (cT1 - cT0) * 2 * sm;
        w.z = yawRate;
        w.x = cWob * 2 * M_PI / 1.3 * std::cos(2 * M_PI * (t - cT0) / 1.3) * std::min(1.0, 4 * std::min(f, 1 - f));
        w.y = cWob * 2 * M_PI / 1.9 * std::cos(2 * M_PI * (t - cT0) / 1.9) * std::min(1.0, 4 * std::min(f, 1 - f));
        // translation: smooth move by cDist along world x, lift then lower
        double span = cT1 - cT0;
        // position profile p = cDist * (f - sin(2 pi f)/(2 pi)) -> accel = cDist * 2 pi sin(2 pi f) / span^2
        a.x = cDist * 2 * M_PI * std::sin(2 * M_PI * f) / (span * span);
        // height profile z = cLift * sin^2(pi f) -> accel = cLift * 2 pi^2 cos(2 pi f)/span^2
        a.z = cLift * 2 * M_PI * M_PI * std::cos(2 * M_PI * f) / (span * span);
      } else if (t >= cT1) {
        // put down: come to rest and rotate smoothly onto the stance at the current heading
        double y, p_, r_;
        q2ypr(tr.q, y, p_, r_);
        Qd qt = qYPR(y, 0, stanceRoll);
        Qd qe = qmul(qconj(tr.q), qt);
        if (qe.w < 0) qe = {-qe.w, -qe.x, -qe.y, -qe.z};
        V3 e{2 * qe.x, 2 * qe.y, 2 * qe.z};
        w = e * (1.0 / 0.15);
        tr.v = {0, 0, 0};
        tr.p.z = 0;
      }
    }
    if (t >= accT0 && t < accT0 + accDur) {
      a.x += accX;
      a.z += accZ;
    }
    tr.w = w;
    tr.q = qnormd(qmul(tr.q, qexp(w * h)));
    tr.p = tr.p + tr.v * h + a * (0.5 * h * h);
    tr.v = tr.v + a * h;
    tr.f = rotWB(tr.q, a + V3{0, 0, gTrue});
    tr.thr = thrK;
    return true;
  };
  (void)yaw0;
  const double tArm = P("t_arm", 1e9);
  s.armedFn = [=](double t) { return t >= tArm; };
  s.throttleIdleFn = [=](double) { return true; };
  // reuse the flight scenario's sensor disturbance hooks
  Sim tmp;
  tmp.seed = s.seed;
  // (flight hooks need a few flight params; build them into tmp and steal the sensor-side lambdas)
  scenFlight(tmp);
  s.magDistort = tmp.magDistort;
  s.magFault = tmp.magFault;
  s.baroDist = tmp.baroDist;
  s.baroFault = tmp.baroFault;
  s.rangeInvalid = tmp.rangeInvalid;
  s.rangeFault = tmp.rangeFault;
  s.groundH = tmp.groundH;
  s.groundR = tmp.groundR;
  s.groundM = tmp.groundM;
  s.imuFault = tmp.imuFault;
  s.stallMs = tmp.stallMs;
  s.gpsEnabled = tmp.gpsEnabled;
  s.gpsFixT = tmp.gpsFixT;
  s.gpsFault = tmp.gpsFault;
  s.T_end = T;
  const double evA = P("win_a", 2.0), evB = P("win_b", T);
  s.windows = stdWindows(T, evA, evB);
  s.windows.push_back({"end", T - 2.0, T});
}

int main(int argc, char **argv)
{
  std::string scen = "flight";
  long seed0 = 1, nseeds = 1;
  std::string dumpPath, tag;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto eq = a.find('=');
    if (eq == std::string::npos) continue;
    std::string k = a.substr(0, eq), v = a.substr(eq + 1);
    if (k == "scen")
      scen = v;
    else if (k == "seed")
      seed0 = atol(v.c_str());
    else if (k == "nseeds")
      nseeds = atol(v.c_str());
    else if (k == "dump")
      dumpPath = v;
    else if (k == "tag")
      tag = v;
    else
      P.v[k] = atof(v.c_str());
  }
  for (long sd = seed0; sd < seed0 + nseeds; ++sd) {
    Sim s;
    s.seed = sd;
    // EKF configuration overrides (default = firmware defaults)
#ifdef EKF_AFTER
    if (P.has("cfg_mag_gate")) s.cfg.mag_innovation_gate_chi2 = (float)P("cfg_mag_gate", 0);
    if (P.has("cfg_baro_gate")) s.cfg.baro_innovation_gate_chi2 = (float)P("cfg_baro_gate", 6.63);
    if (P.has("cfg_range_gate")) s.cfg.range_innovation_gate_chi2 = (float)P("cfg_range_gate", 6.63);
    if (P.has("cfg_mag_streak")) s.cfg.mag_realign_reject_streak = (int)P("cfg_mag_streak", 500);   // ADDED round 3 (my copy only)
#ifndef EKF_R4
    if (P.has("cfg_range_streak")) s.cfg.range_gate_max_consecutive_rejects = (int)P("cfg_range_streak", 10);
    if (P.has("cfg_baro_streak")) s.cfg.baro_gate_max_consecutive_rejects = (int)P("cfg_baro_streak", 50);
#else
    (void)P("cfg_range_streak", 10); (void)P("cfg_baro_streak", 50);  // settings removed in round 4
#endif
#endif
#ifdef EKF_V3
    if (P.has("cfg_mag_drift")) s.cfg.mag_outage_yaw_drift_deg_s = (float)P("cfg_mag_drift", 0.5);   // ADDED round 3 (my copy only)
#endif
    if (P.has("cfg_baro_r")) s.cfg.baro_noise_variance = (float)P("cfg_baro_r", 1.0);
    if (P.has("cfg_gbrw")) s.cfg.gyro_bias_random_walk = (float)P("cfg_gbrw", 5e-4);
    if (P.has("cfg_acc_r")) s.cfg.accel_noise_variance = (float)P("cfg_acc_r", 0.7);
    if (P.has("cfg_mag_r")) s.cfg.mag_noise_variance = (float)P("cfg_mag_r", 0.02);
    if (P.has("cfg_range_r")) s.cfg.range_noise_variance = (float)P("cfg_range_r", 0.01);
    if (P.has("cfg_vib_gate")) s.cfg.accel_vibration_gate_m_s2 = (float)P("cfg_vib_gate", 2.5);
    if (scen == "flight")
      scenFlight(s);
    else if (scen == "kin")
      scenKin(s);
    else {
      fprintf(stderr, "unknown scenario %s\n", scen.c_str());
      return 2;
    }
    if (!dumpPath.empty() && sd == seed0) {
      s.dump = fopen(dumpPath.c_str(), "w");
      s.dumpDecim = (int)P("dump_decim", 10);
      fprintf(s.dump, "t,yaw_t,pitch_t,roll_t,yaw_e,pitch_e,roll_e,tilt_err,yaw_err,z_t,alt_e,vz_t,velz_e,bbaro,baro_in,range_in,bgx,bgy,bgz,pos_err,vel_err,vib,Pq,Palt,Pvz,Pbgz,thr,resets,holds,magrej,rrej,brej,reanch,magbase,magnorm,dt_ms\n");
    }
    s.run();
    if (s.dump) fclose(s.dump);
    for (auto &w : s.windows) {
      if (w.tilt.n == 0) continue;
      printf("RES build=%s tag=%s seed=%ld win=%s n=%ld tilt_rms=%.4f tilt_max=%.4f yaw_rms=%.4f yaw_max=%.4f roll_max=%.4f pitch_max=%.4f "
             "jroll=%.4f jpitch=%.4f jyaw=%.4f jtilt=%.4f velz_rms=%.4f velz_max=%.4f alt_rms=%.4f alt_max=%.4f alt_mean=%.4f pos_rms=%.3f pos_max=%.3f "
             "velh_rms=%.3f velh_max=%.3f bgz_err_max=%.4f bgxy_max=%.4f bbaro_max=%.3f yaw_end=%.3f tilt_end=%.3f alt_end=%.3f velz_end=%.3f "
             "jalt=%.4f jvelz=%.4f hag_max=%.4f hag_rms=%.4f hag_run=%.3f abs_run=%.3f lowrun=%.3f velz_run=%.3f altest_min=%.3f altest_max=%.3f\n",
             BUILD_NAME, tag.c_str(), sd, w.name.c_str(), w.tilt.n, w.tilt.rms(), w.tilt.mx, w.yaw.rms(), w.yaw.mx, w.roll.mx, w.pitch.mx, w.jroll.mx,
             w.jpitch.mx, w.jyaw.mx, w.jtilt.mx, w.velz.rms(), w.velz.mx, w.alt.rms(), w.alt.mx, w.alt.mean(), w.posh.rms(), w.posh.mx, w.velh.rms(),
             w.velh.mx, w.bgz.mx, w.bgxy.mx, w.bbaro.mx, w.yawEnd, w.tiltEnd, w.altEnd, w.velzEnd,
             w.jalt.mx, w.jvelz.mx, w.hag.mx, w.hag.rms(), w.hagRunMax, w.absRunMax, w.lowRunMax, w.velzRunMax, w.altEstMin, w.altEstMax);
    }
    printf("DIAG build=%s tag=%s seed=%ld cycles=%ld aborted=%d abort_t=%.3f nan_t=%.3f gate_closed_frac=%.4f yaw_settle_t=%.3f bgz_peak_dps=%.3f "
           "state_resets=%u hard_reinits=%u first_reset_t=%.3f first_hard_t=%.3f rejected_inputs=%u long_dt=%u vib_skips=%u norm_skips=%u mag_strength_rej=%u "
           "mag_innov_rej=%u mag_realigns=%u baro_rej=%u range_rej=%u range_reanchors=%u yaw_holds=%u yaw_aligned=%d mag_base=%.4f t_max_jyaw=%.3f max_jyaw=%.4f "
           "t_max_jtilt=%.3f max_jtilt=%.4f t_tilt15=%.2f t_tilt45=%.2f t_est80=%.2f t_velz2=%.2f t_alt2=%.2f t_yaw30=%.2f baro_reanchors=%u what=%s\n",
           BUILD_NAME, tag.c_str(), sd, s.cycles, (int)s.aborted, s.abortT, s.nanT, s.cycles ? (double)s.accelGateClosedCycles / s.cycles : 0.0, s.yawSettleT,
           s.maxAbsBgzDps, s.dResets, s.dHard, s.firstResetT, s.firstHardT, s.dRejIn, s.dLongDt, s.dVibSk, s.dNormSk, s.dMagStr, s.dMagInn, s.dRealign, s.dBaroRej,
           s.dRangeRej, s.dReanch, s.dHolds, s.dYawAligned, s.magBaseEnd, s.tMaxJyaw, s.maxJyaw, s.tMaxJtilt, s.maxJtilt, s.tTilt15, s.tTilt45, s.tEst80, s.tVelz2, s.tAlt2, s.tYaw30, s.dBaroReanch, s.abortWhat.c_str());
  }
  return 0;
}
