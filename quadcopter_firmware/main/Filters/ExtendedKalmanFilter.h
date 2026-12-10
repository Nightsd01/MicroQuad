#pragma once

#include <Matrix.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "Constants.h"

/**
 * @brief Simple struct to hold 3D vector data (x,y,z).
 */
struct Vector3f
{
  float x;
  float y;
  float z;
};

/**
 * @brief Simple struct to hold Euler yaw, pitch, and roll
 */
struct EulerAngle
{
  float yaw;
  float pitch;
  float roll;
};

constexpr size_t STATE_DIM = 14;

// These are indices into the _x state vector
constexpr int Q0_IDX = 0;
constexpr int Q1_IDX = 1;
constexpr int Q2_IDX = 2;
constexpr int Q3_IDX = 3;
constexpr int ALT_IDX = 4;
constexpr int VELZ_IDX = 5;
constexpr int BG_XIDX = 6;
constexpr int BGY_IDX = 7;
constexpr int BGZ_IDX = 8;
constexpr int BBARO_IDX = 9;
// Horizontal states live in the EKF "world" frame (the frame the mag yaw
// update pins - see WORLD_FRAME_YAW_OFFSET_DEG in Constants.h; GPS
// measurements are rotated into this frame BEFORE being fused). Appended
// after BBARO_IDX so every pre-existing slice offset is unchanged.
constexpr int PN_IDX = 10;  // world-x position, meters from GPS origin
constexpr int PE_IDX = 11;  // world-y position, meters from GPS origin
constexpr int VN_IDX = 12;  // world-x velocity, m/s
constexpr int VE_IDX = 13;  // world-y velocity, m/s

// Quaternion Helper Function Declarations
Matrix<float, 4, 1> quaternionMultiplyHamiltonProduct(const Matrix<float, 4, 1>& q1, const Matrix<float, 4, 1>& q2);
Matrix<float, 3, 1> rotateVectorByQuaternion(const Matrix<float, 3, 1>& v, const Matrix<float, 4, 1>& q);
Matrix<float, 4, 1> normalizeQuaternion(Matrix<float, 4, 1>& q);
Matrix<float, 3, 3> quaternionToRotationMatrix(const Matrix<float, 4, 1>& q);
Matrix<float, 3, 1> getYawPitchRollDegreesFromQuaternion(const Matrix<float, 4, 1>& q);
// Row i = d(R_bw(q)*a_body)_i / d[q0..q3]; exposed for finite-difference tests
Matrix<float, 3, 4> partialAWorldWrtQuaternion(const Matrix<float, 4, 1>& q, const Matrix<float, 3, 1>& abody);

// Defined only by the native unit tests (test/test_extended_kalman_filter.cpp)
// so they can corrupt the private state/covariance and exercise the health
// net; nothing in the firmware defines or uses it.
struct ExtendedKalmanFilterTestAccess;

class ExtendedKalmanFilter
{
 public:
  // Structure to hold configuration parameters
  struct Config
  {
    // Initial state uncertainty (variances for diagonal of P0)
    float initial_quat_uncertainty = 0.1f;
    float initial_alt_uncertainty = 1.0f;
    float initial_velz_uncertainty = 0.1f;
    float initial_gyro_bias_uncertainty = 0.01f;
    float initial_baro_bias_uncertainty = 0.5f;
    float initial_horiz_pos_uncertainty = 100.0f;  // m^2 (10m 1-sigma; meaningless until origin set)
    float initial_horiz_vel_uncertainty = 1.0f;    // (m/s)^2

    // Process noise densities. NOTE: _calculateQ squares these, i.e.
    // variance added over dt = value^2 * dt
    float gyro_noise_density = 0.001f;    // rad/s/sqrt(Hz)
    float gyro_bias_random_walk = 5e-4f;  // rad/s/sqrt(s) — lets the gyro bias track temperature drift
    float velz_Process_noise = 0.1f;      // (m/s^2)^2 / Hz — used directly (NOT squared) in _calculateQ
    float baro_bias_random_walk = 0.05f;  // m/sqrt(s) — lets the baro bias track pressure/temperature drift
    // Horizontal accel PSD, used directly (NOT squared) like velz_Process_noise.
    // Larger than vertical because attitude error leaks g*sin(theta) of phantom
    // horizontal accel (1 deg ~ 0.17 m/s^2) and mag-yaw wander rotates it
    float horiz_accel_process_noise = 0.5f;  // (m/s^2)^2 / Hz

    // Measurement noise variances (scalar)
    float accel_noise_variance = 0.7f;   // (m/s^2)^2 — includes in-flight vibration, not just bench noise
    float mag_noise_variance = 0.02f;    // rad^2 — variance of the compass heading (yaw-only update)
    // Each barometer conversion is fused ONCE (about 21 per second). Before
    // the barometer driver change of 2026-12 every conversion (about 10 per
    // second) was fused about ten times at R = 1.0, which is equivalent to
    // R = 0.1 per conversion; one fusion of about 21 conversions per second at
    // R = 0.21 carries the same information per second. The barometer gate
    // follows R: in hover it is +/-1.20 m wide with the rangefinder holding
    // the altitude and +/-1.26 m on the barometer alone (host simulation
    // 2026-12-07); it would be about +/-2.6 m at R = 1.0.
    // Measured against the old chain as a whole (a conversion every 99 ms,
    // polled at 100 Hz, the median of the last ten polls fused with every
    // poll) the estimate is QUIETER under barometer noise: the new chain
    // delivers twice as many independent readings per second, and without the
    // delay of the median. Barometer-only hover with white barometer noise of
    // 0.3 m sigma: altitude error (rms) 0.20 / 0.28 m then and 0.10 / 0.12 m
    // now, vertical velocity error (rms) 0.14 / 0.17 m/s then and 0.10 / 0.13
    // m/s now; quieter at every noise level tried from 0.11 to 1.0 m sigma, by
    // a factor of 1.5 to 3.2 in altitude and 1.15 to 1.4 in vertical velocity
    // (host simulation 2026-12-08, median / worst of 12 seeds). The estimate also
    // follows a real disturbance of the barometer sooner (ground effect at
    // take-off with the rangefinder blind below 0.15 m: altitude error 1.25 /
    // 1.32 m then, 1.36 / 1.39 m now). R itself has not been retuned against a
    // recording.
    float baro_noise_variance = 0.21f;   // m^2
    float range_noise_variance = 0.01f;  // m^2

    // GPS measurement noise: position sigma = clamp(base*hdop, floor, cap).
    // The floor also absorbs the ~150ms RMC latency at this vehicle's speeds
    float gps_pos_base_noise_m = 2.0f;
    float gps_pos_noise_floor_m = 1.5f;
    float gps_pos_noise_cap_m = 20.0f;
    float gps_vel_noise_floor_m_s = 0.3f;  // sigma = max(floor, 0.1*hdop)
    float zupt_vel_noise_m_s = 0.05f;      // a resting vehicle is genuinely still
    // NIS gate for the 2-row GPS/ZUPT updates: chi^2(2 dof, 99%). Safe across
    // GPS gaps because P (hence S) grows during the gap, so the first fix
    // after a dropout passes. <= 0 disables gating.
    float gps_innovation_gate_chi2 = 9.21f;

    // NIS gates, chi^2 for 1 dof (6.63 = 99%); <= 0 disables the gate
    //
    // COMPASS (see updateMagnetometer). The compass delivers 50 samples per
    // second: a 500-sample streak is 10 s, the 50-sample baseline is 1 s.
    //  - Strength gate: a sample whose field magnitude is more than 40 % off
    //    the learned baseline is not fused; yaw coasts on the gyro. The
    //    rejection is bounded, motors running or not: after
    //    mag_realign_reject_streak rejected samples in a row the baseline is
    //    re-learned from the mean magnitude of the last 50 of them, and the
    //    samples that fit it are fused again. (A field that stays that
    //    different is the field the vehicle has to live with, e.g. an
    //    uncompensated motor current. Host simulation 2026-12-07, 300 s
    //    flights with a vertical motor field as strong as the earth's,
    //    largest yaw error, median / worst of 20 seeds: 73 / 130 deg in hover
    //    and 180 / 180 with gentle manoeuvres while the rejection lasted as
    //    long as the motors ran; 6.0 / 8.6 and 9.2 / 13.6 deg with the bound.)
    //  - Direct re-alignment: yaw is SET from the compass, instead of being
    //    pulled there by the linear update, only by the first alignment and
    //    after a streak whose samples were ALL delivered with
    //    allow_realign == true (motors stopped). This does not depend on the
    //    direction gate.
    //  - Direction gate (mag_innovation_gate_chi2): OFF by default (0: no
    //    gate, no clipping, no forced path; every sample of normal strength is
    //    fused). When enabled, a sample of normal strength whose heading
    //    disagrees with the yaw estimate by more than the gate is ambiguous -
    //    the estimate may be the one that is wrong - so this rejection is
    //    bounded too: after mag_gate_max_consecutive_rejects such samples in a
    //    row they are fused again, with the innovation clipped to the gate
    //    width, until one passes on its own (isMagGateForcedOpen,
    //    Diagnostics::mag_forced_fusions).
    //  - Yaw hold and re-acquisition: while compass samples are rejected or
    //    missing, the yaw variance is held at its fused level (see
    //    Diagnostics::yaw_holds) and does not show the gyro drift that
    //    accumulates. After SILENCE (no valid sample arriving) of more than
    //    0.5 s in total since the last fusion, that drift is added in one go
    //    when the next sample is about to be fused:
    //    (mag_outage_yaw_drift_deg_s * silent time)^2 of yaw variance, at most
    //    (90 deg)^2, uncorrelated with the gyro bias, so the correction goes
    //    to yaw and does not drag the bias estimate along. Time during which
    //    samples arrived but were REJECTED does not count: such an outage is
    //    bounded by the streak (10 s), and what ends it is a field the filter
    //    had reason to distrust - its samples get no extra weight.
    //    (Host simulation 2026-12-07, compass silent for 60 s in flight with
    //    0.3 deg/s of unmodelled drift, 4 seeds: about 20 deg of yaw error at
    //    the return. With the added variance it is gone with the first
    //    sample and the gyro-z bias estimate stays where it was, 0.31 to
    //    0.33 deg/s off; without it yaw stayed more than 3 deg off for 26.9
    //    to 27.7 s and the bias estimate was dragged 1.15 to 1.22 deg/s off.)
    //
    // KNOWN LIMITATIONS
    //  - With the direction gate off, a field that is disturbed in direction
    //    but not in strength moves yaw at once, as it always has - and
    //    further than it did before the covariance followed the quaternion
    //    normalisation (see _projectQuaternionCovariance). Host simulation
    //    2026-12-07, median / worst of 12 seeds: a field turned by 90 deg for
    //    5 s moved yaw by 75 / 78 deg (61 / 64 without the projection); one
    //    turned by 180 deg for 2 s by 73 / 78 deg (56 / 60).
    //  - A field that is more than 40 % off in strength for longer than the
    //    streak (10 s) is adopted and fused, disturbed direction included.
    //    While the streak lasts yaw runs on the gyro.
    //  - While samples are rejected or missing, yaw is worse than its
    //    variance says (the hold). The counters are the health signal, not P.
    //  - mag_outage_yaw_drift_deg_s is an assumed drift rate, not a measured
    //    one: a real drift above it leaves the first correction after an
    //    outage too small, and the remainder is then worked off through the
    //    linear update, which drags the gyro-z bias estimate along.
    //  - With the accelerometer update gated out for tens of seconds (strong
    //    vibration), fusing the compass can drive TILT off: the yaw update is
    //    not confined to yaw once the tilt variance has grown. Not addressed.
    float mag_innovation_gate_chi2 = 0.0f;
    float mag_outage_yaw_drift_deg_s = 0.5f;  // assumed yaw drift while the compass is silent; <= 0 adds nothing
    //
    // RANGEFINDER and BAROMETER (see updateRangefinder, updateBarometer).
    // Both gates use the same rule (_judgeJump in the .cpp). What it keeps out
    // of the state is a JUMP of a QUIET reading. Every sample it lets through
    // is fused exactly as without a gate; all it can do besides is leave a
    // sample out, or set the state from a reading instead of updating it:
    //  - A sample is ORDINARY, and fused, if its innovation lies between zero
    //    and the innovation of the last fused sample of that sensor, or within
    //    the gate of either end of that span. An innovation that stays large
    //    or grows from sample to sample because the STATE is wrong
    //    (accelerometer error, tilt error) is ordinary.
    //  - Any other sample is a jump. It is held back only if the reading has
    //    been QUIET: the mean square of its moves from one fused sample to the
    //    next (a running mean over about 16 samples, each move in units of
    //    the innovation variance of its sample) is below a quarter of the
    //    gate. In a reading that scatters, a jump means nothing and is fused.
    //  - A jump that is gone again with the next sample or the one after it
    //    (an outlier) never reaches the state.
    //  - A jump that STAYS - the reading is in the same place, to within 2.6
    //    sigma, for 0.09 s (rangefinder: three samples at 20 Hz) or 0.18 s
    //    (barometer: five readings) - is a change of level. The state is then
    //    set from the reading in one step, without a Kalman update, so that
    //    the vertical velocity is not touched (of its covariances only those
    //    with the altitude and the barometer bias are rewritten to match).
    //    Rangefinder: the altitude moves to the reading and the barometer bias
    //    the opposite way (the surface under the vehicle has changed).
    //    Barometer: its bias takes the step (the pressure has changed, the
    //    altitude has not), with or without a rangefinder.
    //  - Samples are held back for a limited time: the rangefinder sample
    //    that comes 0.30 s after the first one held back is fused, and so is
    //    the barometer reading that comes 0.53 s after it. That is six
    //    samples (eleven readings) held back at most, and a state that has
    //    then been without the rangefinder for 0.35 s (without the barometer
    //    for 0.58 s). A reading that keeps jumping for longer without staying
    //    anywhere is fused from then on, until it has been quiet again for
    //    about 2 s.
    //  - Rangefinder samples more than 0.275 s apart are not judged against
    //    each other: the later one is fused as it is.
    //  - After a dropout (no valid sample for more than 0.5 s: rangefinder out
    //    of range, too close to the ground or tilted beyond its limit;
    //    barometer driver stalled) the state has run without the sensor. A
    //    first rangefinder sample that is more than 2.6 sigma from the
    //    prediction sets the altitude at once, again without a Kalman update.
    //    A first barometer reading like that sets the barometer bias if a
    //    rangefinder sample was fused within the last 0.5 s (the rangefinder
    //    holds the altitude); otherwise it is fused as an ordinary Kalman
    //    update. The altitude is never SET from a barometer reading. (The
    //    very first sample after boot is such a sample.) After a dropout the
    //    reading has to show that it is quiet before the gate acts on it
    //    again: 11 samples at the least, 0.55 s at the rangefinder's 20 Hz.
    //    (Measured 2026-12-08: the gate first held a jump back after 12
    //    samples with readings that scatter by 0.01 m sigma, 12 to 14 at 0.05
    //    m and 13 to 26, 16 on average, at 0.10 m - the scatter the filter
    //    assumes -, and after 18 when that first sample had been fused just
    //    inside 2.6 sigma.)
    // The gates are in units of the innovation variance: 25 is 5 sigma, about
    // 0.56 m for the rangefinder in hover; 6.63 is 2.6 sigma, about 1.2 m for
    // the barometer. Zero, a negative value or one that is not finite
    // switches a gate off: every sample is fused, and nothing is set after a
    // dropout.
    //
    // FOR CODE THAT READS THE ALTITUDE. When the altitude is set from a
    // rangefinder reading it moves in one step and the vertical velocity does
    // not move at all, and while samples are held back it stays where it was.
    // After either, "low and not moving" is no evidence of being on the
    // ground: a false short reading that stays is taken for a level like any
    // other, and one that is the first sample after a dropout is taken for a
    // level at once. If the rangefinder is silent from then on, nothing
    // brings the altitude back - the barometer bias has moved with it - for
    // as long as the silence lasts. Diagnostics::range_rejects and
    // range_reanchors count these events. main.cpp reports what became of
    // every rangefinder sample to QuadcopterController::noteRangefinderSample(),
    // which keeps the landing detector off until later samples have
    // confirmed the level (LANDING_DETECT_HOLDOFF_SECONDS in
    // QuadcopterController.h, with the measurements).
    // That covers the samples the gate ACTED on. A jump that is fused because
    // the reading was not quiet (the first 0.6 s or more after a dropout,
    // about 2 s after a reading kept jumping), or because the sample before
    // it was more than 0.275 s old, moves altitude and vertical velocity
    // exactly as the filter without gates moved them, counts nowhere and
    // holds nothing off.
    //
    // (Host simulation 2026-12-08, median / worst of 12 seeds, both gates
    // switched off -> on. Surface under the rangefinder 1.0 m lower from one
    // sample to the next: largest vertical velocity error 1.69 / 1.75 m/s ->
    // 0.09 / 0.13. Surface 0.8 m higher for 1.5 s out of every 3 s, the
    // rangefinder away for 0.7 s around each rise: 1.41 / 1.47 m/s -> 0.12 /
    // 0.19. Barometer 5 m off for 3 s in barometer-only
    // flight: altitude error 6.10 / 6.18 m -> 0.19 / 0.36. Barometer step of
    // 2 m, rangefinder lost 0.3 s later: 1.90 / 1.98 m -> 0.12 / 0.17.
    // Rangefinder scatter of 0.3 m sigma throughout: altitude error 0.47 /
    // 0.54 m -> 0.47 / 0.54, unchanged as intended.)
    //
    // KNOWN LIMITATIONS (same simulation unless it says otherwise)
    //  - Steps and outliers smaller than the gate are fused as they always
    //    were: below about 0.56 m for the rangefinder, 1.2 m for the
    //    barometer. Surface 0.5 m lower: vertical velocity error 0.86 / 0.91
    //    m/s -> 0.86 / 0.91. Rangefinder outliers of 0.5 m in 2 % of the
    //    samples: 0.48 / 0.56 m/s -> 0.48 / 0.56.
    //  - The gate does nothing for a reading that is not quiet. A barometer
    //    with noise of 0.6 m sigma that steps by 3 m: altitude error 3.85 /
    //    4.06 m -> 3.85 / 4.06. The barometer gate acts reliably only while
    //    the reading scatters by clearly less than the noise the filter is
    //    configured to assume for it (0.46 m sigma, which is about where
    //    "quiet" ends). Barometer-only hover, barometer 3 m off for 4 s, 10
    //    runs each on 2026-12-08: the altitude error stayed below 1 m in all
    //    10 at a scatter of 0.11, 0.20 and 0.30 m sigma (0.18 / 0.30 m, 0.32 /
    //    0.54 m, 0.48 / 0.82 m; 3.7 m without the gate), in 9 at 0.35 m, in 5
    //    at 0.40 m, in 2 at 0.46 m and in none at 0.60 m.
    //  - An outlier that keeps coming back is held back only if the gate was
    //    active when it first appeared. Every one that is fused makes the
    //    reading "not quiet" for the next second or so, and so the next one
    //    is fused as well. (Hover without noise on 2026-12-08, rangefinder
    //    back after 0.6 s of silence, an outlier of +10 m first in the third
    //    sample after that and then in every 6th to 18th: all of them fused,
    //    altitude error up to 3.7 m, as without gates. In every 22nd: the
    //    first 3 of 19. First in the 14th sample after the silence: none.)
    //  - When a quiet reading STARTS to scatter, the first scattered samples
    //    are jumps out of a quiet reading, and two that happen to lie
    //    together are taken for a level. A burst of rangefinder scatter of
    //    0.4 m, 0.5 m and 0.7 m sigma for 5 s (a second host simulation,
    //    2026-12-08, 40 seeds, the filter as it was before the gates -> this
    //    one): altitude error of the worst seed 0.57 -> 0.73 m, 0.71 -> 0.89 m
    //    and 1.02 -> 1.41 m, medians unchanged.
    //  - Scatter that keeps each value for several samples IS a sequence of
    //    levels as far as the rule can tell, and the altitude follows it in
    //    full instead of being smoothed. Scatter of 0.3 m and of 0.5 m sigma,
    //    a new value every 0.2 s (40 seeds): altitude error (rms) 0.23 / 0.25
    //    m -> 0.27 / 0.30 m and 0.38 / 0.42 m -> 0.48 / 0.52 m; largest
    //    vertical velocity error 1.62 / 2.09 m/s -> 1.52 / 1.86 m/s and 2.61 /
    //    3.04 m/s -> 1.88 / 2.45 m/s.
    //  - Until a new level is confirmed the estimate keeps the old one, and
    //    then it moves there in ONE step, where the filter without gates slid
    //    there over several samples (and kicked the vertical velocity). With
    //    readings of both levels mixed (next to the edge of a table) it takes
    //    longer, and the longer the more samples still show the old level.
    //    Surface 0.8 m lower and the old level still in 30 %, 50 % and 70 % of
    //    the samples: estimate nearer to the old level for 0.42 / 0.60 s ->
    //    0.80 / 1.45 s, 1.02 / 1.45 s -> 2.23 / 3.70 s and 2.08 / 2.95 s ->
    //    6.10 / 11.95 s (largest vertical velocity error meanwhile 1.08 to
    //    1.20 / 1.19 to 1.42 m/s -> 0.11 to 0.13 / 0.15 to 0.18 m/s).
    //  - A sample that is held back and followed by silence (the rangefinder
    //    drops out with the next sample) is lost. The filter without gates
    //    would have fused it.
    //  - The first sample after a dropout is believed as it is. An outlier in
    //    that one rangefinder sample is taken up as the altitude. If samples
    //    follow, they bring the altitude back by ordinary Kalman updates,
    //    with the kick to the vertical velocity that goes with them.
    //    (Rangefinder valid in only half of its samples, at random, and 5 % of
    //    the valid ones 1.5 m off: altitude error 0.82 / 1.12 m -> 0.08 /
    //    1.58 m - the median far better, the worst seed worse.)
    //    If NO sample follows - a false reading, or something passing under
    //    the vehicle, while the surface is out of range - the altitude stays
    //    wrong until the rangefinder is back, and in altitude hold the vehicle
    //    climbs or sinks by the whole error. The filter without gates did
    //    nearly the same: its Kalman update took up about 90 % of such a
    //    sample. (Real filter, real controller and a one-dimensional vehicle
    //    on the host, 2026-12-08, 16 runs, stick centred, ONE false sample of
    //    0.20 m: from a hover at 8 m with the surface out of range the vehicle
    //    climbed to 15.6 m, before the gates to 13.8 m; from 1.3 m with the
    //    rangefinder invalid to 2.6 m, before to 2.3 m.) Holding that first
    //    sample back until the next ones confirm it would close this and has
    //    NOT been built.
    //  - That first sample sets the altitude and nothing else. An error of
    //    the vertical velocity that built up while the rangefinder was away
    //    is left to the samples that follow, which need 0.5 to 1 s for it,
    //    where a Kalman update would have taken part of it out at once.
    //    (Rangefinder away for 0.6 s of every 2 s, accelerometer bias of 1.0
    //    m/s^2 sigma per axis: vertical velocity error (rms) 0.45 / 1.20 m/s
    //    -> 0.45 / 1.37 m/s. With 0.3 m/s^2 the first sample back was never
    //    far enough from the prediction to set anything. Correcting the
    //    velocity with that sample was tried and is NOT done: when the surface
    //    had changed during the gap it kicked the vertical velocity by 0.58
    //    to 0.93 m/s, against 0.12 to 0.22 m/s without.)
    //  - A barometer step that stays goes into the barometer bias. That is
    //    wrong when the step is the END of a disturbance that had built up
    //    slowly enough to be followed (ground effect or prop wash, ended by
    //    cutting the thrust): the altitude error the disturbance had caused
    //    is then kept until the rangefinder is valid again, instead of
    //    decaying with the next readings. (Landing with the rangefinder blind
    //    below 0.30 m and a ground effect of -1.5 m on the barometer, 8
    //    seeds: largest altitude error 1.13 / 1.21 m -> 1.16 / 1.92 m.)
    float baro_innovation_gate_chi2 = 6.63f;
    float range_innovation_gate_chi2 = 25.0f;
    // Unlike the GPS gate the compass gates cannot rely on P growing to let a
    // persistently disagreeing sensor back in, so each has an explicit
    // recovery rule (values below 1 are treated as 1):
    int mag_realign_reject_streak = 500;          // consecutive rejected compass samples (10 s at 50 Hz) before the strength baseline is re-learned; yaw is re-aligned directly only if all of them came with allow_realign == true
    int mag_gate_max_consecutive_rejects = 500;   // consecutive direction-gate rejects of normal-strength compass samples (10 s at 50 Hz) before they are fused again with a clipped innovation

    // Attitude fusion pauses while the mean high-frequency accel magnitude
    // exceeds this (m/s^2): strong vibration shifts the apparent gravity
    // direction and must not be trusted for attitude
    float accel_vibration_gate_m_s2 = 2.5f;

    // Other constants
    float gravity_magnitude = STANDARD_GRAVITY;  // m/s^2
    Matrix<float, 3, 1> mag_reference_vector = MAGNETIC_REFERENCE_VECTOR;
  };

  // Health / gating counters. Serial logs are invisible in flight, so
  // everything the filter refuses, skips or recovers from is counted here.
  struct Diagnostics
  {
    // Monotonic since construction; the filter never clears them
    uint32_t state_resets = 0;            // recoveries after a non-finite/invalid state or covariance was detected
    uint32_t rejected_inputs = 0;         // predict/update calls refused because an argument was non-finite or absurd
    uint32_t long_dt_predicts = 0;        // predict() calls whose dt exceeded the 20 ms single-step limit (loop stalls)
    uint32_t accel_vibration_skips = 0;   // accel updates skipped by the vibration gate
    uint32_t accel_norm_skips = 0;        // accel updates skipped by the |a| - g gate
    uint32_t mag_strength_rejects = 0;    // compass samples rejected by the field-strength gate
    uint32_t mag_innovation_rejects = 0;  // compass samples rejected by the yaw-innovation gate
    uint32_t mag_realigns = 0;            // times yaw was set directly from the compass (the first is the boot alignment)
    uint32_t baro_rejects = 0;            // barometer readings the gate held back (a jump out of a quiet reading): neither fused nor used to set the state
    uint32_t range_rejects = 0;           // rangefinder samples the gate held back (as baro_rejects)
    uint32_t range_reanchors = 0;         // times the altitude was set from a rangefinder reading without a Kalman update (barometer bias moved the other way): a jump of the reading that stayed, or the first sample after a dropout
    // Current streaks: samples in a row that were rejected or held back (0 = the most recent sample of that sensor was used)
    uint32_t mag_reject_streak = 0;
    uint32_t baro_reject_streak = 0;
    uint32_t range_reject_streak = 0;
    // Monotonic, like the first block
    uint32_t mag_forced_fusions = 0;      // compass samples fused with a clipped innovation after the direction gate ran into its bound (each is also counted in mag_innovation_rejects)
    uint32_t yaw_holds = 0;               // yaw-variance holds: a compass sample arrived but was not fused, or none arrived for 0.1 s (then one every 20 ms of filter time)
    uint32_t baro_reanchors = 0;          // times the barometer bias was set from a barometer reading without a Kalman update: a jump of the reading that stayed, or the first reading after a dropout while the rangefinder held the altitude
  };

  ExtendedKalmanFilter(const Config& config);

  // Every mutator below validates its arguments first: a non-finite or
  // physically absurd value makes the call a complete no-op (state,
  // covariance and all auxiliary filters untouched) and increments
  // Diagnostics::rejected_inputs.

  /**
   * @brief  Propagate the state using gyro **and body‑frame linear acceleration**.
   *
   * A dt above 20 ms (loop stall) is integrated in equal sub-steps of at most
   * 20 ms each, up to 10 sub-steps (0.2 s; anything beyond is dropped). The
   * one gyro sample of the call cannot say what happened during the gap, so
   * per axis it is integrated over 20 ms (as a 20 ms step would), and over the
   * rest of the gap only a steady turn that was going on BEFORE the stall and
   * still is: the mean rate of the last 0.1 s, if it is more than twice the
   * mean deviation of the samples from it and has the sign of the new sample,
   * and then the smaller of the two. A turn that has been going on for 0.13 s
   * or longer is integrated through the stall; one that only shows in
   * the newest sample, rocking, vibration and noise are not multiplied by
   * the stall length. Position uses the real elapsed time; the single
   * accelerometer sample is only integrated into velocity over at most 20 ms
   * in total, for the same reason.
   * dt == 0 is a no-op; a negative or non-finite dt is a rejected input, and
   * so is a rate above 2200 deg/s or an acceleration above 200 m/s² (beyond
   * the IMU's largest ranges, 2000 deg/s and 16 g).
   *
   * @param gyro_*_deg_s   Body angular rate (°/s)
   * @param accel_*_m_s2   Body linear acceleration (m/s², *including gravity*)
   * @param dt             Time step (s)
   */
  void predict(
      float gyro_x_deg_s,
      float gyro_y_deg_s,
      float gyro_z_deg_s,
      float accel_x_m_s2,
      float accel_y_m_s2,
      float accel_z_m_s2,
      float dt);

  // Update step using accelerometer measurement (for attitude correction)
  // Accelerometer values in G's in meters / (second ^ 2)
  // Returns true when the sample was fused (false: rejected input or gated)
  bool updateAccelerometer(float accel_x, float accel_y, float accel_z);

  // Update step using magnetometer measurement (yaw-only): the measured field
  // is rotated into the world frame with the current attitude and only its
  // horizontal direction is fused, so the compass cannot corrupt roll/pitch.
  // Values may be in any consistent calibrated units — the typical field
  // magnitude is learned from the first samples (motors off ⇒ clean field)
  // and samples deviating far from it (motor current, nearby iron) are
  // rejected. Only the field *direction* affects the heading.
  //
  // The first usable sample after the baseline is learned sets yaw directly
  // (the filter starts at yaw 0 whichever way the vehicle faces); see
  // isYawAligned(). After that the yaw innovation can be NIS-gated
  // (mag_innovation_gate_chi2, off by default; the rejection is bounded, see
  // Config) and the slow baseline tracking only follows samples that passed
  // both gates.
  // A sample that is not fused still holds the yaw variance (yaw hold), and
  // the first one fused after more than 0.5 s of compass silence first adds
  // the yaw drift that may have accumulated (Config:
  // mag_outage_yaw_drift_deg_s).
  //
  // allow_realign: pass true ONLY while the motors are known to be stopped.
  // After mag_realign_reject_streak consecutive rejected samples the strength
  // baseline is re-learned from the last 50 of them, whatever allow_realign
  // was, and samples that fit it are fused again. Yaw is SET directly from
  // such a sample only if every sample of the streak was delivered with
  // allow_realign == true (any accepted sample, and any call with
  // allow_realign == false, restarts that count); otherwise the samples go
  // through the linear update. So with allow_realign == false yaw is never
  // set directly (except by the first alignment, and after a hard
  // re-initialisation that had to give up the attitude).
  // Direction-rejected samples (direction gate enabled) are dropped up to
  // mag_gate_max_consecutive_rejects in a row and then fused with a clipped
  // innovation. The initial baseline learning and the first alignment happen
  // regardless of allow_realign.
  void updateMagnetometer(float mag_x, float mag_y, float mag_z, bool allow_realign = true);

  // Update step using barometer measurement (for altitude)
  // Barometer value is height difference in meters since initialization
  // Gated against jumps of the reading (baro_innovation_gate_chi2; the rule is
  // described in Config, "RANGEFINDER and BAROMETER"). A jump out of a quiet
  // reading is held back; if the reading stays there for 0.18 s the barometer
  // BIAS is set so that the reading agrees with the altitude again, without
  // touching the altitude or the vertical velocity
  // (Diagnostics::baro_reanchors). The first reading after more than 0.5 s
  // without one does the same at once if it is away from the prediction and
  // a rangefinder sample was fused within the last 0.5 s; otherwise it is
  // fused as it is.
  // Returns true when the reading was fused or used to set the bias, false
  // when it was held back or refused.
  bool updateBarometer(float alt_baro);

  // Update step using rangefinder measurement (for altitude)
  // Range reading value is height difference in meters since initialization
  // Gated against jumps of the reading (range_innovation_gate_chi2; the rule
  // is described in Config, "RANGEFINDER and BAROMETER"). A jump out of a
  // quiet reading is held back; if the reading stays there for 0.09 s the
  // altitude is set to it and the barometer bias moved the opposite way,
  // without touching the vertical velocity (Diagnostics::range_reanchors).
  // The first sample after more than 0.5 s without one (out of range, too
  // close to the ground, tilted too far) does the same at once if it is away
  // from the prediction. A sample that comes more than 0.275 s after the one
  // before it is fused as it is.
  // Returns true when the sample was fused or used to set the altitude, false
  // when it was held back or refused.
  bool updateRangefinder(float range_reading);

  // --- GPS / horizontal updates (all NIS-gated, see gps_innovation_gate_chi2) ---

  // Position in WORLD-frame meters from the GPS origin (i.e., already passed
  // through GPSLocalFrame). Returns false if the innovation gate rejected it
  // or an argument was not finite.
  bool updateGPSPosition(float pos_x_m, float pos_y_m, float hdop);

  // Velocity in WORLD-frame m/s (already through GPSLocalFrame). sigma_m_s is
  // the per-axis measurement sigma chosen by the caller (must be > 0). Returns
  // false on gate rejection or invalid arguments.
  bool updateGPSVelocity(float vel_x_m_s, float vel_y_m_s, float sigma_m_s);

  // Zero-velocity update (ZUPT): fuse vn = ve = 0 while the vehicle is known
  // to be on the ground. Bounds horizontal drift with no GPS. Does NOT count
  // toward the GPS reject streak.
  bool updateZeroHorizontalVelocity();

  // Zero the horizontal states and de-correlate them from the rest of the
  // filter (used when the GPS origin is first captured)
  void resetHorizontalStates();

  // Consecutive gate-rejected GPS updates (position or velocity) - health input
  int consecutiveGpsRejects() const { return _gpsConsecutiveRejects; }

  // --- Health ---
  const Diagnostics& getDiagnostics() const { return _diag; }

  // True once yaw has been set from the compass. False from construction until
  // the first alignment, and again after a hard re-initialisation (see
  // Diagnostics::state_resets) that could not keep the attitude and fell back
  // to identity, until the compass has re-aligned it. (A hard
  // re-initialisation that keeps the attitude keeps this flag as well.) Yaw
  // reads 0 at boot whatever the real heading is, so do not capture a yaw
  // setpoint while this is false.
  bool isYawAligned() const { return _yaw_aligned; }

  // True while the direction gate has rejected mag_gate_max_consecutive_rejects
  // normal-strength compass samples in a row and is therefore fusing them with
  // a clipped innovation; false again once a sample passes on its own (or yaw
  // is re-aligned). While true, yaw is being pulled towards the compass.
  bool isMagGateForcedOpen() const;

  // --- Getters ---
  const Matrix<float, STATE_DIM, 1>& getState() const { return _x; }
  const Matrix<float, STATE_DIM, STATE_DIM>& getCovariance() const { return _PCovariance; }

  Matrix<float, 3, 1> getYawPitchRollDegrees(void);
  Matrix<float, 4, 1> getAttitudeQuaternion();
  float getAltitude() const;
  float getVerticalVelocity() const;
  Matrix<float, 3, 1> getGyroBias();
  float getBarometerBias() const;
  Matrix<float, 2, 1> getHorizontalPosition() const;  // world-frame meters from origin
  Matrix<float, 2, 1> getHorizontalVelocity() const;  // world-frame m/s

 private:
  friend struct ExtendedKalmanFilterTestAccess;

  float _quatToYaw(const Matrix<float, 4, 1>& q) const;

  // Shared 2-row Joseph-form measurement update with optional NIS gating.
  // Returns false when the gate rejects (or S is singular); state untouched.
  bool _applyGatedUpdate2(
      const Matrix<float, 2, STATE_DIM>& H,
      const Matrix<float, 2, 1>& y,
      const Matrix<float, 2, 2>& R,
      float chi2_gate);

  int _gpsConsecutiveRejects = 0;

  // State vector: [q0, q1, q2, q3, alt, vel_z, bias_gx, bias_gy, bias_gz, bias_baro, pn, pe, vn, ve]
  Matrix<float, STATE_DIM, 1> _x;

  // Process noise covariance matrix (diagonal approximation based on config)
  Matrix<float, STATE_DIM, STATE_DIM> _Q_base;  // Base variances per second

  // State covariance matrix
  Matrix<float, STATE_DIM, STATE_DIM> _PCovariance;

  // Measurement noise variances (stored from config)
  float _R_accel;
  float _R_mag;
  float _R_baro;
  float _R_range_finder;
  Matrix<float, 3, 1> _mag_ref_world;  // normalized to unit length

  // Learned typical magnitude of the calibrated field (any units); used to
  // reject transiently distorted samples in updateMagnetometer
  float _mag_norm_baseline = 0.0f;
  int _mag_norm_sample_count = 0;
  // Consecutive rejected compass samples that were all delivered with
  // allow_realign == true (restarts on any accepted sample and on any call
  // with allow_realign == false): a complete one allows the direct
  // re-alignment. The streak that re-learns the baseline is
  // Diagnostics::mag_reject_streak, which counts whatever allow_realign was.
  int _mag_realign_streak = 0;
  // Mean field magnitude over the most recent rejected samples of the current
  // reject streak (the candidate for a re-learned baseline); restarts on any
  // accepted sample
  float _mag_relearn_mean = 0.0f;
  int _mag_relearn_count = 0;
  bool _yaw_aligned = false;
  // Consecutive normal-strength samples rejected by the direction gate (stops
  // counting at the bound; strength-rejected samples neither add nor reset)
  uint32_t _mag_direction_rejects = 0;

  // Filter time: the dt that predict() really integrated, in microseconds,
  // saturating at one hour. (Counted in integers: a float clock would lose
  // its millisecond resolution within hours.)
  static constexpr uint32_t FILTER_TIME_LIMIT_US = 3600000000u;
  uint32_t _us_since_mag_sample = 0;    // since the last valid compass sample arrived (fused or not)
  uint32_t _us_since_silence_hold = 0;  // since predict() last held the yaw variance itself
  uint32_t _us_mag_silent_unfused = 0;  // compass silence (gaps of 0.1 s or more between valid samples) added up since a sample was last fused
  uint32_t _us_since_range_fused = FILTER_TIME_LIMIT_US;  // since a rangefinder sample was last fused or re-anchored to (none yet)

  // Rangefinder and barometer gate (Config: "RANGEFINDER and BAROMETER")
  struct JumpGate
  {
    float y_ref = 0.0f;          // innovation (before its update) of the last sample that was fused
    float y_pending = 0.0f;      // innovation of the latest sample that was held back
    bool pending = false;        // samples are being held back: a jump out of a quiet reading that has neither stayed long enough nor lasted too long yet
    uint32_t us_in_place = 0;    // filter time for which the reading has stayed where it jumped to
    uint32_t us_withheld = 0;    // filter time since the first of the samples that are being held back
    float move_chi2 = 0.0f;      // mean of the square of how far the innovation moved from one fused sample to the next, each in units of its innovation variance: the gate acts only on a quiet reading
    uint32_t us_since_sample = FILTER_TIME_LIMIT_US;  // filter time since this sensor's last valid sample (none yet)
  };
  // Times of one sensor's gate, filter time in microseconds
  struct JumpGateTiming
  {
    uint32_t stale_us;    // a sample is judged against the one before it only if they are no further apart than this
    uint32_t dropout_us;  // no valid sample for longer than this: the sensor had dropped out
    uint32_t persist_us;  // a jump has stayed once the reading has been in the same place for this long
    uint32_t give_up_us;  // samples are held back for at most this long
  };
  enum class JumpVerdict : uint8_t
  {
    FUSE,                // fuse the sample
    WITHHOLD,            // fuse nothing: the sample is held back until the next ones show whether the reading stays there
    LEVEL_CHANGED,       // set the state from the reading: a jump of the reading has stayed where it jumped to
    BACK_AFTER_DROPOUT,  // set the state from the reading: the first sample after a dropout is away from the prediction
  };
  JumpGate _range_gate;
  JumpGate _baro_gate;

  // Mean (0.1 s low-pass) of the raw gyro samples and mean deviation of the
  // samples from it, deg/s: the rate before a loop stall and how steady it
  // was, which decide how much rotation predict() integrates over the gap
  float _gyro_lpf[3] = {0.0f, 0.0f, 0.0f};
  float _gyro_dev[3] = {0.0f, 0.0f, 0.0f};

  Diagnostics _diag;

  // --- State health net ---
  // Last state and covariance that passed the full check (taken at the end of
  // every healthy predict). Restoring them drops whatever operation produced
  // an invalid state while keeping the attitude and the filter's confidence.
  Matrix<float, STATE_DIM, 1> _x_good;
  Matrix<float, STATE_DIM, STATE_DIM> _P_good;
  bool _yaw_aligned_good = false;
  // Escalation: a predict cycle (predict + the updates that follow it) that
  // needed a recovery adds 1000, and every cycle that follows a clean one
  // subtracts 1; above 2500 the filter is hard re-initialised (see
  // _recoverFromInvalidState). That is the third recovery cycle in a row, or
  // the third when fewer than 500 were subtracted between the first and the
  // third IN TOTAL: three faults 250 cycles apart escalate at the third,
  // 251 cycles apart at the fourth. Recoveries that come less often than
  // once per 1000 cycles never add up.
  uint32_t _recovery_score = 0;
  bool _recovered_this_cycle = false;
  // After a hard re-initialisation another one is allowed only once this many
  // predict cycles have passed (clean or not): rebuilding the covariance at
  // the fault rate would pin it at its boot values in flight, but a fault that
  // persists must not be answered with restores for ever either - each restore
  // drops the measurement updates of its cycle.
  uint32_t _hard_reinit_holdoff = 0;
  uint32_t _hard_reinit_count = 0;

  // Vibration tracking for the accelerometer attitude update: low-pass of
  // the accel vector and an EMA of the high-frequency residual magnitude
  float _accel_lpf[3] = {0.0f, 0.0f, 0.0f};
  float _accel_vibration = 0.0f;
  bool _accel_filter_initialized = false;

  // Configuration parameters
  Config _config;

  // Gravity vector (NED frame assumed: North, East, Down)
  Matrix<float, 3, 1> _gravity_world = {{0.0f}, {0.0f}, {_config.gravity_magnitude}};

  // --- Private Helper Methods ---
  // One integration step of at most 20 ms. dt is the real time covered
  // (attitude, biases, velocity -> position, process noise); dt_vel is the
  // time over which the accelerometer sample is integrated into velocity
  // (== dt except when predict() splits a long stall). Returns false, leaving
  // the quaternion un-normalised, if the propagated attitude is not finite.
  bool _predictStep(
      float gyro_x_deg_s,
      float gyro_y_deg_s,
      float gyro_z_deg_s,
      float accel_x_m_s2,
      float accel_y_m_s2,
      float accel_z_m_s2,
      float dt,
      float dt_vel,
      bool propagate_covariance);

  // End-of-cycle health check, snapshot and (rare) recovery for predict()
  void _finishPredictCycle(
      bool steps_ok,
      float gyro_x_deg_s,
      float gyro_y_deg_s,
      float gyro_z_deg_s,
      float accel_x_m_s2,
      float accel_y_m_s2,
      float accel_z_m_s2,
      float dt,
      float dt_vel,
      int steps);

  // All 14 state entries finite and far from float32 overflow, quaternion
  // long enough to be normalised without amplifying rounding error
  bool _stateIsHealthy() const;
  // Variances finite and not negative (a variance below zero by no more than
  // rounding noise is set to exactly zero); with all_entries also every
  // off-diagonal entry finite
  bool _checkCovariance(bool all_entries);

  // Called by every measurement update after it wrote _x/_PCovariance and
  // BEFORE the quaternion is renormalised (normalisation would turn a NaN or
  // zero quaternion into identity and hide the failure). Returns false after
  // recovering if the state is invalid; otherwise renormalises and returns true.
  bool _acceptUpdatedState(const char* source);

  void _recoverFromInvalidState(const char* source);
  void _hardReinitialize();
  void _setInitialCovariance();
  void _sanitizeAuxiliaryFilters();
  void _resetGateBookkeeping();
  void _takeGoodSnapshot();
  void _resetHorizontalBlock();

  // Rotates the attitude about world z by -delta_psi (so the measured
  // horizontal field direction lands on the reference direction) and applies
  // the same linear map to the covariance, in place. Returns false if the
  // result failed the health check (state restored, yaw NOT aligned).
  bool _alignYawToCompass(float delta_psi, float m_norm);
  // Scalar yaw measurement: gain, optional state correction, Joseph update
  void _applyYawMeasurement(const Matrix<float, 1, STATE_DIM>& H, float S, float y, bool update_state);
  // Covariance half of a zero-innovation compass update; the state is untouched
  void _holdYaw();
  // Adds the yaw variance of the drift assumed for elapsed_us of compass
  // silence, along the yaw direction of the current quaternion
  void _addYawDriftVariance(uint32_t elapsed_us);
  // P <- J P J^T, J = I - q q^T on the quaternion block (the covariance side of
  // the quaternion normalisation), in place and exactly symmetric
  void _projectQuaternionCovariance();
  // Compass gate bookkeeping
  bool _magRealignDue(bool allow_realign) const;
  void _noteMagReject(float m_norm, bool allow_realign);
  void _noteMagAccepted(float m_norm);

  // Judges the innovation y (variance S) of a rangefinder or barometer sample
  // and keeps the streak and reject counters of that sensor.
  // reanchor_after_dropout: whether a first sample after a dropout that is
  // away from the prediction is to be taken up by setting the state
  // (BACK_AFTER_DROPOUT) or fused like any other (FUSE).
  static JumpVerdict _judgeJump(
      JumpGate& gate,
      const JumpGateTiming& timing,
      float gate_chi2,
      bool reanchor_after_dropout,
      float S,
      float y,
      uint32_t& streak,
      uint32_t& rejects);
  // Sets altitude to the range reading, moving the baro bias the opposite way
  void _reanchorAltitudeToRange(float range_reading);
  // Sets the baro bias so that the prediction (altitude + bias) equals the
  // barometer reading. Altitude and vertical velocity are untouched.
  void _reanchorBaroBias(float alt_baro);

  // Calculates the state transition Jacobian F for the prediction step
  Matrix<float, STATE_DIM, STATE_DIM> _calculateF(
      const Matrix<float, 4, 1>& q,
      float omega_x,
      float omega_y,
      float omega_z,
      const Matrix<float, 3, 1>& a_body,  // <-- ADDED
      float dt,
      float dt_vel);

  // Calculates the process noise matrix Q for a given dt
  Matrix<float, STATE_DIM, STATE_DIM> _calculateQ(
      const Matrix<float, 4, 1>& q,  // Current quaternion estimate needed for Qqq
      float dt);
};