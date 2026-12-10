#ifndef QUADCOPTERCONTROLLER_H
#define QUADCOPTERCONTROLLER_H

#include <stdint.h>

#include <array>
#include <cmath>
#include <memory>

#include "DebugHelper.h"
#include "FlightMode.h"
#include "PIDController.h"

#define THROTTLE_MIN 1000.0f
#define THROTTLE_MAX 2000.0f
#define MAX_YAW_RATE_DEG_PER_SEC 75.0f
#define MAX_PITCH_ROLL_ANGLE_DEGREES 60.0f
#define MAX_VERTICAL_VELOCITY_METERS_PER_SECOND 1.0f
#define STEADY_STATE_HOVER_THROTTLE 93.0f  // determined via testing on a 0-255 range

// Takeoff attitude blend: below this throttle stick value the vehicle is
// assumed grounded and the attitude setpoint holds the resting attitude
// (so it doesn't fight the ground); above it, the setpoint slews to the
// stick command over the blend duration. Stick center (hover) is 127.5.
#define TAKEOFF_BLEND_THROTTLE_STICK_THRESHOLD 120.0f
#define TAKEOFF_BLEND_DURATION_SECONDS 0.6f

// --- Assisted vertical control (Alt-Hold + GPS) ---
// In these modes the throttle stick commands climb rate rather than thrust:
// centered (inside the deadband) captures and holds an altitude, deflection
// commands m/s. Stabilize keeps its legacy direct-thrust stick.
#define MAX_CLIMB_RATE_M_S 1.5f
// Deadband as a fraction of half-travel. Wider than the horizontal stick's:
// the on-screen throttle springs back to center and any residual offset would
// otherwise command a permanent slow climb or sink.
#define VERTICAL_STICK_DEADBAND 0.12f
// Hover throttle is a per-battery, per-payload quantity;
// STEADY_STATE_HOVER_THROTTLE is only a starting point. Steady-state effort
// migrates out of the climb-rate integrator into a learned feedforward, so the
// loop does not have to rediscover the offset from scratch (at a few throttle
// counts per second) on every takeoff while the vehicle sags.
#define HOVER_LEARN_RATE 0.002f          // fraction of the integrator's output moved per cycle
#define HOVER_LEARN_MAX_SPEED_M_S 0.30f  // only learn while genuinely holding altitude
#define HOVER_THROTTLE_MIN 40.0f
#define HOVER_THROTTLE_MAX 200.0f
// Normalized stick deflection above center that commands takeoff out of the
// Landed vertical state
#define TAKEOFF_CLIMB_STICK_THRESHOLD 0.15f
// A correctly-timed PI controller builds its integral over real elapsed time.
// On the ground that can leave the first second of a takeoff command too close
// to hover throttle to lift decisively. This temporary floor replaces the
// accidental instant integral saturation that previously masked the problem.
// It ramps in, scales down as measured climb rate appears, and releases after
// the vehicle has climbed clear of the ground.
#define TAKEOFF_ASSIST_FULL_STICK_THROTTLE 160.0f
#define TAKEOFF_ASSIST_RAMP_SECONDS 0.40f
#define TAKEOFF_ASSIST_RELEASE_ALTITUDE_METERS 0.50f
// Stabilize considers the direct-throttle stick active above this value. The
// last Stabilize input, rather than altitude alone, decides whether switching
// into an assisted mode is an airborne handover.
#define DIRECT_THROTTLE_ACTIVE_THRESHOLD 20.0f
// Landing is detected only while the pilot continues to command a descent, we
// are near the ground, and vertical motion has stopped. Low altitude plus zero
// vertical speed alone is also a valid low hover and must never cut the motors.
#define LANDING_DETECT_ALTITUDE_METERS 0.30f
#define LANDING_DETECT_SPEED_M_S 0.15f
#define LANDING_DETECT_DURATION_SECONDS 0.75f
// The altitude estimate can change without the vehicle moving: when the
// rangefinder reading jumps (the edge of a table, an obstacle, a false target)
// the EKF holds samples back and may then set the altitude from the reading
// in one step, leaving the vertical velocity as it was. "Low and not moving"
// proves nothing after that, so the landing detector does not count (see
// noteRangefinderSample and holdOffLandingDetection):
//  - for LANDING_DETECT_HOLDOFF_SECONDS after the altitude was SET from a
//    reading or the filter recovered from an invalid state;
//  - after the altitude was set, beyond that time, until
//    LANDING_DETECT_CONFIRM_SAMPLES rangefinder samples in a row (2.5 s at
//    its 20 Hz) have been fused in the ordinary way. The altitude is set from
//    three samples that agree and, after a dropout, from a single one. If
//    the rangefinder says nothing afterwards, nothing brings the altitude
//    back, and no fixed time makes it evidence of the ground: ONE false
//    sample of 0.20 m while the surface was out of range ended in LANDED
//    3.25 s later in 16 of 16 runs, up to 7.8 m above the ground, with the
//    time alone.
//  - for LANDING_DETECT_HOLDOFF_HELD_BACK_SECONDS after a sample that was
//    only held back: the estimate has not changed, but a rangefinder sample
//    has just disagreed with it. Next to the edge of a table the samples that
//    show the floor are held back one by one while the estimate stays at the
//    table, so "landed" needs a stretch without any of them.
//
// MEASURED 2026-12-08 on the host: the real filter, this controller and a
// one-dimensional vehicle in closed loop, 16 or 32 runs each. Hover at 1.3 m
// unless it says otherwise, the pilot commanding a slow descent (0.03 to 0.10
// m/s). Runs in which LANDED was declared more than 0.30 m above the ground,
// with the filter as it was before the gates -> now:
//  - the rangefinder reads a false 0.20 m for 1.5 to 3.0 s and is right
//    again afterwards: 16 of 16 (1.2 to 1.4 s after the false reading began,
//    up to 3.4 m above the ground) -> none. For 3.5 s and longer: 16 of 16
//    -> 16 of 16, after 3.35 s and at 1.1 m. A false reading that stays that
//    long is a surface as far as anything on board can tell.
//  - a false 0.20 m and then no rangefinder at all: for 2.0 or 2.4 s, 16 of
//    16 -> none; for 1.0 s or less, none -> none; for 2.7 s or more, 16 of 16
//    in both.
//  - one to three false samples with no rangefinder otherwise (the surface
//    out of range at 5 or 8 m, or the rangefinder invalid at 1.3 or 3 m):
//    0 to 2 of 16 -> none.
//  - a false 0.20 m in 70 / 90 / 95 % of the samples for 8 s: 3 / 31 / 31 of
//    32 -> 0 / 0 / 11.
//  - 0.25 m over a table and past its edge, the table still in 90 / 95 / 98
//    % of the samples for 10 s: 9 / 29 / 31 of 32 -> 5 / 20 / 32.
// NOT covered: a jump that the EKF fuses instead of holding back - because
// the reading was not quiet, or the sample before it was more than 0.275 s
// old - is a Kalman update like any other and is reported as an ordinary
// sample. A false 0.20 m that begins after a gap of 0.4 s, or 0.3 s after the
// rangefinder came back from a dropout: the vehicle climbs (to 3.2 to 3.9 m
// when it lasts 1.0 to 1.2 s; 2.7 to 3.4 m with the filter before the gates),
// and when it lasts 1.2 s or longer (1.5 s in the second case) LANDED is
// declared in the air 1.1 to 1.4 s after it began, in 15 or 16 of 16 runs,
// then and now.
//
// THE PRICE: the automatic motor stop of a real landing comes later, or not
// at all (the pilot disarms), when the rangefinder reading jumped shortly
// before touchdown or jumps afterwards. Time from touchdown to LANDED in the
// same simulation, descent at 0.7 m/s, then -> now:
//  - no jumps (also at 0.3 m/s, from 8 m, and with the rangefinder blind
//    below 0.15 or 0.30 m): 1.1 to 2.3 s -> 1.0 to 2.1 s.
//  - 2 % of the rangefinder samples 1.0 m off: 1.3 to 3.0 s -> 1.3 to 7.2 s.
//    5 %: all 32 runs within 12.4 s -> 31 runs within 11.5 s, one not within
//    27 s. 10 %: 29 runs within 27 s, the vehicle lifting off again in 3 ->
//    17 runs, lifting off again in none.
//  - landing ON something 1.0 m high that came under the vehicle 0.4 or 0.7 s
//    before touchdown (flying in over a table, a box, a hand): 1.3 to 1.4 s
//    -> 3.0 or 2.7 s. 2.7 s before touchdown: 1.3 to 1.4 s in both.
//    If the pilot lets the stick centre 2 s after that touchdown: stopped in
//    16 of 16 runs -> in none; the vehicle then stands in altitude hold with
//    the motors running until the stick is held down again for 0.75 s or the
//    pilot disarms.
//    If the rangefinder is blind below 0.15 m, so that nothing confirms the
//    level it was set to: stopped in 8 of 16 runs -> in none.
//    With 5 % of the samples 1.0 m off while standing: 1.2 to 7.5 s -> 3.0 to
//    36 s.
// While the stop is delayed by a rangefinder that jumps, its readings also
// disturb the vertical velocity estimate, and a vehicle that has touched down
// can leave the ground again before the stop (3 to 6 of 32 runs with a false
// reading in 70 % or more of the samples).
//
// IF THE RANGEFINDER DELIVERS NO SAMPLE WITH THE VEHICLE STANDING (the
// VL53L1X does not measure below about 4 cm; whether this vehicle's reads on
// the ground has NOT been measured), a level that was set during the last
// 2.5 s before touchdown, or after it, is never confirmed, and the stop does
// not come after landings like these (stopped in so many of 16 runs, then ->
// now; with a rangefinder that reads on the ground 16 -> 16 in all three):
//  - something 0.8 m high passed under the vehicle for 0.6 s during the
//    descent: 16 -> 0.
//  - coming down from above the rangefinder's range, the range being 1.5 m
//    and the barometer having drifted by 1.0 m meanwhile: 16 -> 0. (16 with
//    a drift of 0.8 m, or a range of 2.0 m or more.)
//  - the barometer reading 0.5 m low close to the ground (an assumed ground
//    effect): 16 -> 1.
// A landing with no such event stops as before (16 -> 16).
//
// WHAT FOLLOWS FROM A STOP THAT DOES NOT COME: the vehicle stands in the
// Airborne state with the motors running until it is disarmed. With the stick
// held down, the rate integrator winds down against the ground, and a
// take-off without disarming first comes late (stick down for 17 s, then up:
// off the ground 11 s later, at full stick 4.7 s; otherwise 0.1 s). With the
// stick centred it holds altitude standing on the ground; the hover throttle
// is not learned while the detector is held off (it used to be: down to its
// floor of 40, and that survived the disarm). Disarming ends all of it. The
// app shows "Land: auto-stop held off" for as long as the detector is off
// (AltitudeHoldFlagLandingDetectionOff).
#define LANDING_DETECT_HOLDOFF_SECONDS 2.5f
#define LANDING_DETECT_HOLDOFF_HELD_BACK_SECONDS 1.0f
#define LANDING_DETECT_CONFIRM_SAMPLES 50
// Base throttle (0-255 scale) commanded while Landed in an assisted mode
#define GROUNDED_BASE_THROTTLE 0.0f

// Converts the 0..255 throttle-stick byte into a -1..1 climb-rate command,
// applying the assisted-mode deadband and rescaling the remaining travel.
// main.cpp and QuadcopterController both use this helper so the flight-loop
// start threshold and the vertical state machine cannot disagree.
static inline double normalizeVerticalStickInput(double stickInput)
{
  const double raw = (stickInput - 127.5) / 127.5;
  const double magnitude = std::fabs(raw);
  if (magnitude <= VERTICAL_STICK_DEADBAND) {
    return 0.0;
  }
  const double sign = raw < 0.0 ? -1.0 : 1.0;
  return sign * (magnitude - VERTICAL_STICK_DEADBAND) / (1.0 - VERTICAL_STICK_DEADBAND);
}

// --- GPS mode (horizontal velocity / position-hold outer loop) ---
#define MAX_HORIZONTAL_VELOCITY_M_S 2.0f
// Outer-loop tilt authority - deliberately far below the 60 deg manual limit;
// this is the primary safety envelope of the assisted modes
#define MAX_OUTER_LOOP_TILT_DEGREES 15.0f
// Stick deadband as a fraction of full deflection (~15 counts of 127.5): the
// on-screen joystick is jittery; deflection rescales past the deadband so
// there's no response cliff
#define HORIZONTAL_STICK_DEADBAND 0.118f
// Position hold captures AFTER braking (capturing at stick release would
// command a lurch back through the overshoot)
#define HOLD_CAPTURE_SPEED_M_S 0.3f
#define HOLD_CAPTURE_TIMEOUT_SECONDS 1.5f
// Rate-limit pitch/roll setpoints briefly after any setpoint-source change
// (mode switch, health demotion, outer-loop engage) so the worst-case step
// (15 deg) becomes a smooth ~0.1s ramp instead of a snap
#define SETPOINT_SLEW_DEG_PER_SEC 180.0f
#define SETPOINT_SLEW_WINDOW_SECONDS 0.5f

// Defines the range of the controller inputs starting from 0.0f
#define INPUT_MAX_CONTROLLER_INPUT 255.0f
#define NUM_MOTORS 4

typedef double imu_values_t[3];

typedef struct
{
  imu_values_t gyroOutput;
  imu_values_t yawPitchRollDegrees;
  double altitudeMeters;
  double verticalVelocityMetersPerSec;
  // EKF horizontal states, world frame ([0] = x, [1] = y), meters / m/s.
  // Only meaningful while the GPS estimate is healthy; the outer loop is
  // gated on FlightModeGPS which main.cpp only grants when healthy.
  double horizontalPositionMeters[2];
  double horizontalVelocityMetersPerSec[2];
} imu_output_t;

typedef struct
{
  double x;
  double y;
} stick_input_values_t;

typedef struct
{
  stick_input_values_t leftStickInput;
  stick_input_values_t rightStickInput;
} controller_values_t;

typedef std::array<float, NUM_MOTORS> motor_outputs_t;

typedef struct
{  // yaw, pitch, and roll gains
  gains_t angleGains[3];
  gains_t rateGains[3];
  // Stabilize's throttle loop. NOTE: its setpoint is in raw stick counts, not
  // m/s (see calculateOutputs), so these gains live on a completely different
  // error scale than altitudeRateGains and the two cannot be shared.
  gains_t verticalVelocityGains;
  // GPS-mode outer loops: velocity PI (m/s error -> m/s^2 accel command) and
  // position P (m error -> m/s velocity command)
  gains_t horizontalVelocityGains;
  gains_t positionGains;
  // Assisted-mode vertical loops (Alt-Hold + GPS): climb-rate PID (m/s error
  // -> throttle counts on the 0-255 scale) and altitude PID (m error -> m/s)
  gains_t altitudeRateGains;
  gains_t altitudeGains;
} quadcopter_config_t;

// Vertical state for the assisted modes. Landed parks the altitude loops and
// idles the motors until the pilot commands a takeoff, so a spring-centered
// throttle stick can never spool the vehicle up while it is on the ground.
enum class VerticalState : uint8_t
{
  Landed = 0,
  Airborne = 1,
};

class QuadcopterController
{
 public:
  // Call this in arduino setup()
  QuadcopterController(DebugHelper *debugHelper, unsigned long timeMicros);

  // Should be called at a relatively constant frequency with
  // new accel/gyro/compass readings.
  motor_outputs_t calculateOutputs(
      const quadcopter_config_t &config,
      const imu_output_t &imuValues,
      const controller_values_t &controllerValues,
      unsigned long timeMicros,
      bool recordData,
      FlightMode mode = FlightModeStabilize);

  // Resets all PID state and re-captures the yaw setpoint from the current
  // heading, and returns the assisted-mode vertical axis to Landed. Call on
  // the throttle-up edge at liftoff.
  void reset();

  // Keeps the assisted vertical state machine synchronized with the real arm
  // state. Both arm edges clear all per-flight state, and an unarmed stick
  // command can never affect the next flight or transition to Airborne.
  void setArmed(bool armed);

  // The heading estimate has just been SET to a new value: the EKF aligned its
  // yaw to the compass, which it does with the first compass sample it gets
  // (normally long before arming, but not if the compass only comes alive
  // later) and after a re-initialisation that lost the attitude. That is a
  // step of the estimate, not a rotation of the vehicle. Moves the yaw
  // setpoint by the same step, so that the yaw error - and with it the yaw
  // command - stays what it was instead of jumping by up to 180 degrees.
  // deltaDegrees = heading after - heading before, any representation
  // (wrapped here). Call it before the calculateOutputs() that first sees the
  // new heading.
  void shiftYawSetpoint(double deltaDegrees);

  // The altitude estimate is, for the moment, no evidence of where the ground
  // is. Landing detection is held off for `seconds` from nowUs (the clock
  // calculateOutputs() is given). A hold-off that is running is never cut
  // short by a shorter one, and resetting the controller (arming, disarming)
  // does not end it. This delays the automatic motor stop of a landing and
  // pauses the learning of the hover throttle; nothing else in the controller
  // reads it.
  // main.cpp calls it when the EKF has recovered from an invalid state
  // (ExtendedKalmanFilter::Diagnostics::state_resets moved);
  // noteRangefinderSample() below uses it for the two times that follow from
  // a rangefinder sample.
  void holdOffLandingDetection(unsigned long nowUs, float seconds = LANDING_DETECT_HOLDOFF_SECONDS);

  // What the EKF did with the rangefinder sample it was just given (main.cpp
  // calls this after every ExtendedKalmanFilter::updateRangefinder; nowUs is
  // the clock calculateOutputs() is given). Exactly one of three things:
  //  - altitudeSet: it SET the altitude from the reading
  //    (Diagnostics::range_reanchors moved). Landing detection is held off
  //    for LANDING_DETECT_HOLDOFF_SECONDS, and beyond that for as long as the
  //    new level is unconfirmed: until LANDING_DETECT_CONFIRM_SAMPLES later
  //    samples in a row have been fused in the ordinary way. A level that the
  //    rangefinder does not go on showing - it falls silent, or its samples
  //    are held back or set the altitude again - is never confirmed.
  //  - heldBack: it held the sample back (range_rejects moved). Held off for
  //    LANDING_DETECT_HOLDOFF_HELD_BACK_SECONDS, and the count of confirming
  //    samples starts again.
  //  - fused: an ordinary update (updateRangefinder returned true and neither
  //    counter moved). Counts towards confirming a level that was set.
  // altitudeSet goes before heldBack, heldBack before fused; a sample that the
  // filter refused (none of the three) changes nothing. It is not cleared by
  // arming, disarming or a change of flight mode: it describes the altitude
  // estimate, not the flight. In the controller it delays or prevents the
  // automatic motor stop of a landing and pauses the learning of the hover
  // throttle, nothing else; what follows from a stop that does not come is
  // listed with LANDING_DETECT_HOLDOFF_SECONDS.
  void noteRangefinderSample(unsigned long nowUs, bool fused, bool heldBack, bool altitudeSet);

  // True while an altitude that was set from a rangefinder reading has not
  // been confirmed by later samples (landing detection is off meanwhile)
  bool altitudeLevelUnconfirmed() const { return _altitudeLevelUnconfirmed; }

  // True while the landing detector does not count, for either reason: a
  // hold-off is running at nowUs, or an altitude that was set is unconfirmed.
  // For telemetry (AltitudeHoldFlagLandingDetectionOff): it is what explains
  // an automatic motor stop that does not come after a touchdown.
  bool landingDetectionHeldOff(unsigned long nowUs) const;

  // Assisted modes only (Alt-Hold / GPS). Meaningless in Stabilize, where the
  // throttle stick position is the authority on whether thrust is commanded.
  // main.cpp uses this to decide whether to idle the motors, so it must be
  // Landed by default - before calculateOutputs() has ever run.
  VerticalState verticalState() const { return _verticalState; }

  // Assisted-mode vertical loop internals, for telemetry. Tuning the altitude
  // loops is only possible in the air, where serial logging is useless - these
  // let the app show the loop's actual behavior live.
  bool hasAltitudeTarget() const { return _altTargetValid; }
  double altitudeTargetMeters() const { return _altTargetMeters; }
  double lastClimbCommandMetersPerSec() const { return _lastClimbCommand; }
  double hoverThrottle() const { return _hoverThrottle; }
  double lastBaseThrottle() const { return _lastBaseThrottle; }

 private:
  std::array<std::unique_ptr<PIDController>, 3> _angleControllers;
  std::array<std::unique_ptr<PIDController>, 3> _rateControllers;
  PIDController *_verticalVelocityController;
  double _throttle;
  double _previousUpdateMicros;
  DebugHelper *_debugHelper;
  unsigned long _startTime;
  double _yawSetPointRad;
  bool _initializedYawSetPointDegrees = false;
  unsigned long _lastYawUpdateTimeMicros = 0;

  // Takeoff attitude blend state (see reset()): the vehicle often rests
  // tilted (battery connector on a 60mm frame), so after reset() the
  // pitch/roll setpoints hold the measured resting attitude while grounded,
  // then slew to the stick command as it lifts off
  bool _attitudeBlendActive = false;
  bool _blendCapturedRestAttitude = false;
  double _blendRestPitchRad = 0.0;
  double _blendRestRollRad = 0.0;
  double _attitudeBlendStartSec = -1.0;
  void _yawUpdate(
      unsigned long currentTimeMicros, const controller_values_t &controllerValues, const imu_output_t &imuValues);

  // --- GPS-mode outer loop state ---
  std::unique_ptr<PIDController> _velXController;  // world-x velocity PI
  std::unique_ptr<PIDController> _velYController;  // world-y velocity PI
  bool _holdValid = false;
  double _holdX = 0.0;
  double _holdY = 0.0;
  double _brakingSinceSec = -1.0;

  // Setpoint slew-limiter state (smooths mode/source transitions)
  int _lastSetpointSource = 0;  // 0 = manual stick, 1 = outer loop
  double _setpointSourceChangedAtSec = -1e9;
  bool _haveLastSetpoints = false;
  double _lastPitchSetRad = 0.0;
  double _lastRollSetRad = 0.0;
  double _lastSetpointUpdateSec = 0.0;

  // Computes pitch/roll angle setpoints (radians) from the velocity-command /
  // position-hold outer loop. Only called while the outer loop is engaged.
  void _horizontalOuterLoop(
      const quadcopter_config_t &config,
      const imu_output_t &imuValues,
      const controller_values_t &controllerValues,
      double nowSec,
      float &pitchSetRadOut,
      float &rollSetRadOut);

  // --- Assisted-mode vertical loop state (Alt-Hold + GPS) ---
  std::unique_ptr<PIDController> _altitudeRateController;
  std::unique_ptr<PIDController> _altitudePositionController;
  VerticalState _verticalState = VerticalState::Landed;
  bool _armed = false;
  bool _altTargetValid = false;
  double _altTargetMeters = 0.0;
  double _landingDetectSinceSec = -1.0;
  double _landingHoldoffStartSec = -1.0e18;  // "long ago": no hold-off
  double _landingHoldoffSeconds = 0.0;
  bool _altitudeLevelUnconfirmed = false;  // see noteRangefinderSample
  int _altitudeConfirmingSamples = 0;
  double _lastClimbCommand = 0.0;
  // When Stabilize hands an airborne vehicle to an assisted mode, its old
  // direct-throttle stick position must not be interpreted as a climb-rate
  // command. Hold altitude until the centered-stick update arrives.
  bool _waitForAssistedStickCenter = false;
  bool _takeoffAssistActive = false;
  double _takeoffAssistStartedSec = -1.0;
  double _takeoffAssistStartAltitudeMeters = 0.0;
  // Learned feedforward - deliberately NOT cleared by reset(); it is a property
  // of the airframe and battery, so carrying it across landings within a
  // session is the entire point
  double _hoverThrottle = STEADY_STATE_HOVER_THROTTLE;
  // Base throttle produced by the previous cycle, used to hand the vertical
  // axis over between modes without a throttle step
  double _lastBaseThrottle = STEADY_STATE_HOVER_THROTTLE;
  // Captured only while Stabilize is active, so mode-transition logic can
  // distinguish an airborne handover from selecting Alt-Hold on the ground
  // even if the app has already centered the stick for the new mode.
  double _lastDirectThrottleInput = 0.0;
  FlightMode _lastMode = FlightModeStabilize;
  bool _haveLastMode = false;

  // Throttle-stick -> climb rate, altitude capture/hold, takeoff and landing
  // transitions. Returns the base throttle (0-255 scale).
  float _verticalOuterLoop(
      const quadcopter_config_t &config,
      const imu_output_t &imuValues,
      const controller_values_t &controllerValues,
      double nowSec);

  // Everything reset() does EXCEPT the assisted vertical state, so the
  // Landed -> Airborne transition can reuse the liftoff reset without undoing
  // the transition that triggered it
  void _resetForLiftoff();
  void _resetAssistedVerticalState();
  bool _landingHeldOffAt(double nowSec) const;
  void _handleModeTransition(
      FlightMode previousMode,
      FlightMode newMode,
      const imu_output_t &imuValues);
};

#endif
