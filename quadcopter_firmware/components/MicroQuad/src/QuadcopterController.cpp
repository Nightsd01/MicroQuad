#include "QuadcopterController.h"

#ifndef MATLAB_SIM
#include <Arduino.h>
#endif  // MATLAB_SIM

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "Logger.h"

#define MIN(a, b) (((a) < (b)) ? (a) : (b))
#define MAX(a, b) (((a) > (b)) ? (a) : (b))

static inline float degreesToRadians(double degrees)
{
  return static_cast<float>(degrees * (M_PI / 180.0));
}

static inline double radiansToDegrees(double radians)
{
  return radians * (180.0 / M_PI);
}
/*

    2       4

    3       1

*/
static double mapf(double x, double in_min, double in_max, double out_min, double out_max)
{
  if (x > in_max) return out_max;
  if (x < in_min) return out_min;
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

static inline float wrapPi(float a)
{
  // returns angle in (-π, π]
  if (a > M_PI) a -= 2.0f * M_PI;
  if (a <= -M_PI) a += 2.0f * M_PI;
  return a;
}

// Public functions
QuadcopterController::QuadcopterController(DebugHelper *debugHelper, unsigned long timeMicros)
{
  _debugHelper = debugHelper;
  for (int i = 0; i < 3; i++) {
    _angleControllers[i] = std::make_unique<PIDController>(debugHelper);
    _rateControllers[i] = std::make_unique<PIDController>(debugHelper);
  }
  _verticalVelocityController = new PIDController(debugHelper);
  _velXController = std::make_unique<PIDController>(debugHelper);
  _velYController = std::make_unique<PIDController>(debugHelper);
  _altitudeRateController = std::make_unique<PIDController>(debugHelper);
  _altitudePositionController = std::make_unique<PIDController>(debugHelper);
}

void QuadcopterController::_resetForLiftoff()
{
  for (int i = 0; i < 3; i++) {
    _angleControllers[i]->reset();
    _rateControllers[i]->reset();
  }
  _verticalVelocityController->reset();
  _velXController->reset();
  _velYController->reset();
  _altitudeRateController->reset();
  _altitudePositionController->reset();
  _holdValid = false;
  _brakingSinceSec = -1.0;
  _haveLastSetpoints = false;
  _setpointSourceChangedAtSec = -1e9;
  // Re-capture the yaw setpoint from the current heading on next update, so
  // a stale setpoint cannot command a spin at liftoff
  _initializedYawSetPointDegrees = false;
  _lastYawUpdateTimeMicros = 0;
  // Arm the takeoff attitude blend
  _attitudeBlendActive = true;
  _blendCapturedRestAttitude = false;
  _attitudeBlendStartSec = -1.0;
}

void QuadcopterController::_resetAssistedVerticalState()
{
  _verticalState = VerticalState::Landed;
  _altTargetValid = false;
  _altTargetMeters = 0.0;
  _landingDetectSinceSec = -1.0;
  _lastClimbCommand = 0.0;
  _waitForAssistedStickCenter = false;
  _takeoffAssistActive = false;
  _takeoffAssistStartedSec = -1.0;
  _takeoffAssistStartAltitudeMeters = 0.0;
  _lastBaseThrottle = _hoverThrottle;
  _lastDirectThrottleInput = 0.0;
  _altitudePositionController->reset();
  // _hoverThrottle deliberately survives: it describes the airframe and
  // battery, not this particular flight
}

void QuadcopterController::reset()
{
  _resetForLiftoff();
  _resetAssistedVerticalState();
}

void QuadcopterController::holdOffLandingDetection(unsigned long nowUs, float seconds)
{
  if (!(seconds > 0.0f)) {
    return;  // (also a seconds that is not a number)
  }
  const double nowSec = nowUs * 1e-6;  // as calculateOutputs() derives nowSec
  // A hold-off that is still running is replaced only by one that ends later.
  // (One whose start lies in the future was set before the microsecond clock
  // wrapped: it is over.)
  const double sinceStartSec = nowSec - _landingHoldoffStartSec;
  const bool running = sinceStartSec >= 0.0 && sinceStartSec < _landingHoldoffSeconds;
  if (running && (_landingHoldoffSeconds - sinceStartSec) >= seconds) {
    return;
  }
  _landingHoldoffStartSec = nowSec;
  _landingHoldoffSeconds = seconds;
}

bool QuadcopterController::_landingHeldOffAt(double nowSec) const
{
  // The elapsed time is checked on both sides, so that a wrap of the
  // microsecond clock ends a hold-off instead of extending it.
  const double sinceAltitudeStepSec = nowSec - _landingHoldoffStartSec;
  return _altitudeLevelUnconfirmed || (sinceAltitudeStepSec >= 0.0 && sinceAltitudeStepSec < _landingHoldoffSeconds);
}

bool QuadcopterController::landingDetectionHeldOff(unsigned long nowUs) const
{
  return _landingHeldOffAt(nowUs * 1e-6);  // as calculateOutputs() derives nowSec
}

void QuadcopterController::noteRangefinderSample(unsigned long nowUs, bool fused, bool heldBack, bool altitudeSet)
{
  if (altitudeSet) {
    // The altitude is now what a few samples said, three at most and after a
    // dropout a single one. If they were false (or showed something that only
    // passed under the vehicle) and the rangefinder says nothing more, the
    // estimate stays there for good: time alone must not make it evidence.
    if (!_altitudeLevelUnconfirmed) {
      LOG_INFO("Vertical: altitude set from the rangefinder - landing detection off until later samples confirm it");
    }
    _altitudeLevelUnconfirmed = true;
    _altitudeConfirmingSamples = 0;
    holdOffLandingDetection(nowUs, LANDING_DETECT_HOLDOFF_SECONDS);
  } else if (heldBack) {
    _altitudeConfirmingSamples = 0;
    holdOffLandingDetection(nowUs, LANDING_DETECT_HOLDOFF_HELD_BACK_SECONDS);
  } else if (fused && _altitudeLevelUnconfirmed) {
    if (++_altitudeConfirmingSamples >= LANDING_DETECT_CONFIRM_SAMPLES) {
      _altitudeLevelUnconfirmed = false;  // (the count starts at zero with the next altitude that is set)
      LOG_INFO("Vertical: altitude level confirmed by the rangefinder");
    }
  }
}

void QuadcopterController::shiftYawSetpoint(double deltaDegrees)
{
  // Before the first capture there is no setpoint to keep in step: the capture
  // takes the heading as it is then
  if (!_initializedYawSetPointDegrees || !std::isfinite(deltaDegrees)) {
    return;
  }
  // (fmod first: wrapPi takes out one turn only)
  const double deltaRad = degreesToRadians(std::fmod(deltaDegrees, 360.0));
  _yawSetPointRad = wrapPi(wrapPi(_yawSetPointRad) + wrapPi(deltaRad));
}

void QuadcopterController::setArmed(bool armed)
{
  if (_armed == armed) {
    return;
  }
  _armed = armed;
  // The main loop may continue evaluating the controller while disarmed, so
  // reset on both edges. Resetting again on arm guarantees those unarmed
  // evaluations cannot leave a stale integrator, Airborne state, or direct
  // throttle sample behind for the new flight.
  reset();
  if (!armed) {
    LOG_INFO("Flight controller disarmed - PID and assisted vertical state reset");
  } else {
    LOG_INFO("Flight controller armed - starting with fresh PID and vertical state");
  }
}

void QuadcopterController::_handleModeTransition(
    FlightMode previousMode, FlightMode newMode, const imu_output_t &imu)
{
  const bool wasAssisted = (previousMode != FlightModeStabilize);
  const bool isAssisted = (newMode != FlightModeStabilize);

  if (isAssisted && !wasAssisted) {
    // Entering Alt-Hold / GPS. A low altitude is ambiguous: it can mean either
    // "on the ground" or a legitimate low hover. Use the previous mode's
    // direct-throttle demand plus the real arm state instead. This also avoids
    // cutting the motors during a Stabilize -> Alt-Hold switch below 0.35 m.
    const bool airborneHandover = _armed && _lastDirectThrottleInput > DIRECT_THROTTLE_ACTIVE_THRESHOLD;
    if (airborneHandover) {
      _altitudeRateController->reset();
      _altitudePositionController->reset();
      _verticalState = VerticalState::Airborne;
      _altTargetValid = true;
      _altTargetMeters = imu.altitudeMeters;
      _landingDetectSinceSec = -1.0;
      _waitForAssistedStickCenter = true;
      _takeoffAssistActive = false;
      // Seed the feedforward with the throttle Stabilize was actually holding:
      // that IS this airframe's hover throttle, measured rather than assumed.
      // With a zeroed integrator the handover is then bumpless by construction.
      _hoverThrottle = MIN(MAX(_lastBaseThrottle, (double)HOVER_THROTTLE_MIN), (double)HOVER_THROTTLE_MAX);
      LOG_INFO(
          "Vertical: assisted handover airborne at %.2f m (hover throttle seeded to %.1f)",
          imu.altitudeMeters,
          _hoverThrottle);
    } else {
      _resetAssistedVerticalState();
      _altitudeRateController->reset();
      LOG_INFO("Vertical: assisted mode armed on the ground - waiting for takeoff command");
    }
  } else if (!isAssisted && wasAssisted) {
    // Back to Stabilize. Its center-stick output is ~hover throttle so the
    // handover is benign; just clear the assisted state so a later re-entry
    // starts clean.
    _resetAssistedVerticalState();
    _verticalVelocityController->reset();
    LOG_INFO("Vertical: returned to Stabilize direct-throttle stick");
  }
  // Alt-Hold <-> GPS share the entire vertical path; nothing to hand over.
}

// Assisted-mode vertical loop (Alt-Hold + GPS). The throttle stick commands a
// climb rate in true m/s; releasing it to center brakes and then captures the
// altitude to hold. Returns base throttle on the 0-255 scale.
float QuadcopterController::_verticalOuterLoop(
    const quadcopter_config_t &cfg, const imu_output_t &imu, const controller_values_t &sticks, double nowSec)
{
  if (!_armed) {
    // setArmed(false) normally performs this reset on the edge. Keep the
    // output guard here as a second line of defense against startup ordering.
    if (_verticalState != VerticalState::Landed) {
      _resetAssistedVerticalState();
      _altitudeRateController->reset();
    }
    return GROUNDED_BASE_THROTTLE;
  }

  double stickNorm = normalizeVerticalStickInput(sticks.leftStickInput.y);

  // The old Stabilize throttle value may remain on the wire briefly after a
  // mode switch. It has direct-thrust semantics, not climb-rate semantics.
  // Keep holding the handover altitude until the app/pilot centers the stick.
  if (_waitForAssistedStickCenter) {
    if (stickNorm == 0.0) {
      _waitForAssistedStickCenter = false;
    }
    stickNorm = 0.0;
  }

  if (_verticalState == VerticalState::Landed) {
    // A spring-centered throttle stick sits at hover by default, so takeoff
    // has to be an explicit command - otherwise arming would spool the
    // vehicle up against the ground.
    if (stickNorm > TAKEOFF_CLIMB_STICK_THRESHOLD) {
      _verticalState = VerticalState::Airborne;
      _altTargetValid = false;
      _landingDetectSinceSec = -1.0;
      _takeoffAssistActive = true;
      _takeoffAssistStartedSec = nowSec;
      _takeoffAssistStartAltitudeMeters = imu.altitudeMeters;
      // Same fresh-state guarantee Stabilize gets at its throttle-up edge.
      // Deliberately NOT reset() - that would drop us back to Landed.
      _resetForLiftoff();
      LOG_INFO(
          "Vertical: AIRBORNE (takeoff commanded, assist ramping toward %.0f)",
          (double)TAKEOFF_ASSIST_FULL_STICK_THROTTLE);
    } else {
      _altitudeRateController->reset();
      _altitudePositionController->reset();
      _altTargetValid = false;
      _lastClimbCommand = 0.0;
      return GROUNDED_BASE_THROTTLE;
    }
  }

  double climbCmd = 0.0;
  if (stickNorm != 0.0) {
    _altTargetValid = false;
    _altitudePositionController->reset();
    climbCmd = stickNorm * MAX_CLIMB_RATE_M_S;
  } else {
    // Capture the target the instant the stick is released, NOT after braking
    // to a stop. Brake-then-capture is right for the horizontal loop (capturing
    // at release would command a lurch back through the overshoot) but wrong
    // here: it makes every sag PERMANENT. The vehicle keeps descending until it
    // either slows below the threshold or times out, and then holds wherever it
    // ended up. Capturing at release instead lets the P loop climb back.
    if (!_altTargetValid) {
      _altTargetValid = true;
      _altTargetMeters = imu.altitudeMeters;
      _altitudePositionController->reset();
      LOG_INFO("Altitude hold captured at %.2f m", _altTargetMeters);
    }
    // Altitude PID -> climb-rate command, clamped. This deliberately uses the
    // full configured P/I/D triple; exposing I and D in tuning while ignoring
    // them made those controls no-ops.
    climbCmd = _altitudePositionController->computeOutput(
        cfg.altitudeGains,
        imu.altitudeMeters,
        _altTargetMeters,
        nowSec);
    climbCmd = MIN(MAX(climbCmd, -(double)MAX_CLIMB_RATE_M_S), (double)MAX_CLIMB_RATE_M_S);
  }
  _lastClimbCommand = climbCmd;

  const double rateOut = _altitudeRateController->computeOutput(
      cfg.altitudeRateGains,
      imu.verticalVelocityMetersPerSec,
      climbCmd,
      nowSec);
  double commandedBaseThrottle = _hoverThrottle + rateOut;

  // The old PID timing bug effectively saturated the I term on the second
  // sample, hiding the fact that a real PI loop initially commanded only
  // hover + kP*rateError (123/255 at the defaults). Give ground-initiated
  // takeoffs explicit authority instead. This is a floor, not an additive
  // boost, so aggressive PID tuning still owns the output. Rate-error scaling
  // tapers it naturally as the requested climb develops.
  if (_takeoffAssistActive) {
    const double altitudeGain = imu.altitudeMeters - _takeoffAssistStartAltitudeMeters;
    if (stickNorm <= 0.0 || altitudeGain >= TAKEOFF_ASSIST_RELEASE_ALTITUDE_METERS) {
      _takeoffAssistActive = false;
      LOG_INFO(
          "Vertical: takeoff assist released (altitude gain %.2f m, stick %.2f)",
          altitudeGain,
          stickNorm);
    } else {
      const double ramp = MIN(
          MAX((nowSec - _takeoffAssistStartedSec) / TAKEOFF_ASSIST_RAMP_SECONDS, 0.0),
          1.0);
      const double positiveRateError = MAX(climbCmd - imu.verticalVelocityMetersPerSec, 0.0);
      const double rateErrorFraction = MIN(positiveRateError / MAX_CLIMB_RATE_M_S, 1.0);
      const double fullStickFloor = MAX((double)TAKEOFF_ASSIST_FULL_STICK_THROTTLE, _hoverThrottle);
      const double takeoffFloor =
          _hoverThrottle + ((fullStickFloor - _hoverThrottle) * rateErrorFraction * ramp);
      commandedBaseThrottle = MAX(commandedBaseThrottle, takeoffFloor);
    }
  }

  const float baseThrottle = (float)MIN(MAX(commandedBaseThrottle, 0.0), 255.0);

  // Migrate steady-state effort out of the integrator and into the hover
  // feedforward while we are genuinely holding altitude. Output is unchanged at
  // the moment of transfer - the integrator gives up exactly what the
  // feedforward takes on - but it converges the feedforward onto the real hover
  // throttle, so the next disturbance is corrected from the right operating
  // point instead of from a constant that was measured on one battery.
  //
  // Not while the landing detector is held off (see below): then the vehicle
  // may be standing on the ground without the detector being able to say so,
  // and with the stick centred the rate integrator, wound down against the
  // ground, would be learned as "hover". (Closed-loop simulation 2026-12-08,
  // standing 10 s with the stick down and then centred, landing undetected:
  // the feedforward went from 93 to its floor of 40 in 16 of 16 runs and
  // stayed there over a disarm.) In flight nothing is lost by waiting: the
  // integrator carries the effort meanwhile and the output is the same.
  const bool landingHeldOff = _landingHeldOffAt(nowSec);
  const double iGain = cfg.altitudeRateGains.kI;
  if (!landingHeldOff && _altTargetValid && fabs(climbCmd) < 0.05 &&
      fabs(imu.verticalVelocityMetersPerSec) < HOVER_LEARN_MAX_SPEED_M_S && iGain > 1e-6) {
    const double target = _hoverThrottle + (HOVER_LEARN_RATE * rateOut);
    const double clamped = MIN(MAX(target, (double)HOVER_THROTTLE_MIN), (double)HOVER_THROTTLE_MAX);
    // Only give back what the feedforward actually accepted, so hitting a
    // clamp cannot silently drain the integrator and drop the throttle
    const double applied = clamped - _hoverThrottle;
    _hoverThrottle = clamped;
    _altitudeRateController->primeIntegral(_altitudeRateController->integral() - (applied / iGain));
  }

  // Landing detection requires continuing pilot descent intent. Low altitude
  // plus near-zero vertical speed is also a legitimate low hover; treating a
  // centered stick as landing intent caused deterministic in-air motor cuts.
  //
  // Nor does it prove anything right after the altitude estimate was corrected
  // in a step that was not motion (see holdOffLandingDetection), or while an
  // altitude that was set from the rangefinder is still unconfirmed (see
  // noteRangefinderSample): the detector starts counting only once both are
  // over.
  const bool descentCommanded = stickNorm < 0.0;
  if (!landingHeldOff && descentCommanded && imu.altitudeMeters < LANDING_DETECT_ALTITUDE_METERS &&
      fabs(imu.verticalVelocityMetersPerSec) < LANDING_DETECT_SPEED_M_S) {
    if (_landingDetectSinceSec < 0.0) {
      _landingDetectSinceSec = nowSec;
    }
    if ((nowSec - _landingDetectSinceSec) > LANDING_DETECT_DURATION_SECONDS) {
      LOG_INFO("Vertical: LANDED (touchdown detected at %.2f m)", imu.altitudeMeters);
      _resetAssistedVerticalState();
      _altitudeRateController->reset();
      return GROUNDED_BASE_THROTTLE;
    }
  } else {
    _landingDetectSinceSec = -1.0;
  }

  return baseThrottle;
}

// GPS-mode outer loop. Every yaw-relative mapping here is derived from the
// same quaternion algebra the EKF/controller pair already uses (body-x in
// world = (cos psi, sin psi); +pitch setpoint accelerates toward body +x;
// +roll setpoint accelerates toward body -y), so stick feel matches Stabilize
// by construction regardless of physical mounting.
void QuadcopterController::_horizontalOuterLoop(
    const quadcopter_config_t &cfg,
    const imu_output_t &imu,
    const controller_values_t &sticks,
    double nowSec,
    float &pitchSetRadOut,
    float &rollSetRadOut)
{
  const double yawRad = degreesToRadians(imu.yawPitchRollDegrees[0]);
  const double cosYaw = cos(yawRad);
  const double sinYaw = sin(yawRad);

  // Stick deflection with deadband + rescale (no response cliff)
  auto applyDeadband = [](double n) {
    const double a = fabs(n);
    if (a < HORIZONTAL_STICK_DEADBAND) return 0.0;
    const double sign = (n < 0.0) ? -1.0 : 1.0;
    return sign * (a - HORIZONTAL_STICK_DEADBAND) / (1.0 - HORIZONTAL_STICK_DEADBAND);
  };
  const double pitchNorm = applyDeadband((sticks.rightStickInput.y - 127.5) / 127.5);
  const double rollNorm = applyDeadband((sticks.rightStickInput.x - 127.5) / 127.5);
  const bool sticksActive = (pitchNorm != 0.0) || (rollNorm != 0.0);

  double vxCmd = 0.0, vyCmd = 0.0;  // world-frame velocity command
  if (sticksActive) {
    // Sticks command a yaw-relative velocity with the same signs as the
    // Stabilize angle mapping (+pitch stick -> body +x, +roll -> body -y)
    _holdValid = false;
    _brakingSinceSec = -1.0;
    const double vbx = pitchNorm * MAX_HORIZONTAL_VELOCITY_M_S;
    const double vby = -rollNorm * MAX_HORIZONTAL_VELOCITY_M_S;
    vxCmd = cosYaw * vbx - sinYaw * vby;
    vyCmd = sinYaw * vbx + cosYaw * vby;
  } else if (!_holdValid) {
    // Brake to a stop, THEN capture the hold point - capturing at release
    // would command a lurch back through the braking overshoot
    if (_brakingSinceSec < 0.0) {
      _brakingSinceSec = nowSec;
    }
    const double speed = sqrt(
        imu.horizontalVelocityMetersPerSec[0] * imu.horizontalVelocityMetersPerSec[0] +
        imu.horizontalVelocityMetersPerSec[1] * imu.horizontalVelocityMetersPerSec[1]);
    if (speed < HOLD_CAPTURE_SPEED_M_S || (nowSec - _brakingSinceSec) > HOLD_CAPTURE_TIMEOUT_SECONDS) {
      _holdValid = true;
      _holdX = imu.horizontalPositionMeters[0];
      _holdY = imu.horizontalPositionMeters[1];
      LOG_INFO("Position hold captured at (%.1f, %.1f) m", _holdX, _holdY);
    }
    // vxCmd = vyCmd = 0 while braking
  }

  if (!sticksActive && _holdValid) {
    // Position P loop -> velocity command, vector-clamped
    vxCmd = cfg.positionGains.kP * (_holdX - imu.horizontalPositionMeters[0]);
    vyCmd = cfg.positionGains.kP * (_holdY - imu.horizontalPositionMeters[1]);
    const double vNorm = sqrt(vxCmd * vxCmd + vyCmd * vyCmd);
    if (vNorm > MAX_HORIZONTAL_VELOCITY_M_S) {
      vxCmd *= MAX_HORIZONTAL_VELOCITY_M_S / vNorm;
      vyCmd *= MAX_HORIZONTAL_VELOCITY_M_S / vNorm;
    }
  }

  // Velocity PI -> desired world-frame horizontal acceleration
  double axCmd = _velXController->computeOutput(
      cfg.horizontalVelocityGains,
      imu.horizontalVelocityMetersPerSec[0],
      vxCmd,
      nowSec);
  double ayCmd = _velYController->computeOutput(
      cfg.horizontalVelocityGains,
      imu.horizontalVelocityMetersPerSec[1],
      vyCmd,
      nowSec);

  // Clamp the accel VECTOR (per-axis clamping would distort the commanded
  // direction); the tilt cap is the assisted modes' safety envelope
  const double aMax = 9.81 * tan(degreesToRadians(MAX_OUTER_LOOP_TILT_DEGREES));
  const double aNorm = sqrt(axCmd * axCmd + ayCmd * ayCmd);
  if (aNorm > aMax) {
    axCmd *= aMax / aNorm;
    ayCmd *= aMax / aNorm;
  }

  // World -> yaw frame, then accel -> tilt: a_bx = +g*sin(pitch), a_by = -g*sin(roll)
  const double abx = cosYaw * axCmd + sinYaw * ayCmd;
  const double aby = -sinYaw * axCmd + cosYaw * ayCmd;
  const double sinMax = sin(degreesToRadians(MAX_OUTER_LOOP_TILT_DEGREES));
  const double sp = MIN(MAX(abx / 9.81, -sinMax), sinMax);
  const double sr = MIN(MAX(-aby / 9.81, -sinMax), sinMax);
  pitchSetRadOut = (float)asin(sp);
  rollSetRadOut = (float)asin(sr);
}

void QuadcopterController::_yawUpdate(unsigned long now, const controller_values_t &sticks, const imu_output_t &imu)
{
  if (_lastYawUpdateTimeMicros == 0) {
    _lastYawUpdateTimeMicros = now;
    return;
  }

  const double dt = (now - _lastYawUpdateTimeMicros) * 1e-6;
  _lastYawUpdateTimeMicros = now;

  // 1. stick → desired yaw *rate*  (rad/s). Negated: stick right must
  // command nose-right, and positive yaw in the estimator's frame is the
  // opposite rotation (nose-left)
  const double yawStickNorm = -((sticks.leftStickInput.x - 127.5) / 127.5);
  const double yawRateRad = yawStickNorm * degreesToRadians(MAX_YAW_RATE_DEG_PER_SEC);

  // 2. integrate → yaw *angle* set‑point, then wrap to ±π
  _yawSetPointRad = wrapPi(_yawSetPointRad + yawRateRad * dt);

  // 3. keep it close to current yaw so the PID takes the short path
  const double yawNowRad = degreesToRadians(imu.yawPitchRollDegrees[0]);
  const double diff = wrapPi(_yawSetPointRad - yawNowRad);
  _yawSetPointRad = yawNowRad + diff;  // same numeric value but guaranteed shortest arc
}

// TODO: {bradhesse} Convert whole codebase purely to use radians and not
// degrees It is really poor practice to use one unit of measurement (degrees)
// in some parts of the codebase and another (radians) in other parts, this
// should be consistent throughout the codebase to avoid unit errors. However
// for debugging I understand degrees more intuitively, so I will leave this for
// now
motor_outputs_t QuadcopterController::calculateOutputs(
    const quadcopter_config_t &cfg,
    const imu_output_t &imu,  // attitude in degrees, gyro in DPS
    const controller_values_t &sticks,
    unsigned long nowUs,
    bool recordData,
    FlightMode mode)
{
  // ------------------------------------------------------------------ 0.  time
  // base
  const double nowSec = nowUs * 1e-6;

  // ------------------------------------------------------------------ 0b.
  // mode transitions - the vertical axis changes meaning between Stabilize
  // (thrust) and the assisted modes (climb rate), so the handover is explicit
  if (!_haveLastMode) {
    _haveLastMode = true;
    _lastMode = mode;
  } else if (mode != _lastMode) {
    _handleModeTransition(_lastMode, mode, imu);
    _lastMode = mode;
  }

  const bool assistedVertical = (mode != FlightModeStabilize);

  // ------------------------------------------------------------------ 1.
  // vertical loop
  const double throttleIn = (double)sticks.leftStickInput.y;  // 0 … 255
  float baseThrottle;
  if (assistedVertical) {
    baseThrottle = _verticalOuterLoop(cfg, imu, sticks, nowSec);
  } else {
    // Stabilize: the stick is a direct thrust command. NOTE the setpoint here
    // is in raw stick counts, NOT m/s - verticalVelocityGains are tuned to
    // that scale (~1 throttle count of feedback per m/s), which is exactly
    // why the assisted modes need their own properly-scaled loop.
    const double velSet_mps = (throttleIn - 127.5) * MAX_VERTICAL_VELOCITY_METERS_PER_SECOND;

    const float velPidOut = _verticalVelocityController->computeOutput(
        cfg.verticalVelocityGains,
        imu.verticalVelocityMetersPerSec,
        velSet_mps,
        nowSec);

    baseThrottle = STEADY_STATE_HOVER_THROTTLE + mapf(velPidOut, -1000.f, 1000.f, -127.5f, 127.5f);
    _lastDirectThrottleInput = _armed ? throttleIn : 0.0;
  }
  _lastBaseThrottle = baseThrottle;

  // ------------------------------------------------------------------ 2.  yaw
  // set‑point initialisation
  if (!_initializedYawSetPointDegrees) {
    _initializedYawSetPointDegrees = true;
    _yawSetPointRad = degreesToRadians(imu.yawPitchRollDegrees[0]);
    LOG_INFO("Init yaw SP %.1f°", imu.yawPitchRollDegrees[0]);
  }

  // updates _yawSetPointRad using sticks and dt, keeps it wrapped
  _yawUpdate(nowUs, sticks, imu);

  // ------------------------------------------------------------------ 3.
  // desired roll / pitch angles: manual stick mapping in Stabilize, or the
  // velocity/position-hold outer loop in GPS mode (only once airborne - the
  // takeoff blend owns the setpoints until then)
  // The throttle stick is centered at hover in GPS mode, so "is it airborne"
  // comes from the vertical state machine rather than the stick position
  float pitchSetRad, rollSetRad;
  const bool outerLoopEngaged =
      (mode == FlightModeGPS) && !_attitudeBlendActive && (_verticalState == VerticalState::Airborne);
  if (outerLoopEngaged) {
    _horizontalOuterLoop(cfg, imu, sticks, nowSec, pitchSetRad, rollSetRad);
  } else {
    const double stickNormRoll =
        (sticks.rightStickInput.x - INPUT_MAX_CONTROLLER_INPUT / 2.0) / (INPUT_MAX_CONTROLLER_INPUT / 2.0);
    const double stickNormPitch =
        (sticks.rightStickInput.y - INPUT_MAX_CONTROLLER_INPUT / 2.0) / (INPUT_MAX_CONTROLLER_INPUT / 2.0);
    pitchSetRad = degreesToRadians((float)(MAX_PITCH_ROLL_ANGLE_DEGREES * stickNormPitch));
    rollSetRad = degreesToRadians((float)(MAX_PITCH_ROLL_ANGLE_DEGREES * stickNormRoll));
    // Keep the outer-loop state parked while it's inactive so it engages
    // cleanly (no stale integrals or hold points)
    _velXController->reset();
    _velYController->reset();
    _holdValid = false;
    _brakingSinceSec = -1.0;
  }

  // Stamp setpoint-source transitions for the slew limiter below
  const int setpointSource = outerLoopEngaged ? 1 : 0;
  if (setpointSource != _lastSetpointSource) {
    _lastSetpointSource = setpointSource;
    _setpointSourceChangedAtSec = nowSec;
  }

  // ------------------------------------------------------------------ 4. outer
  // angle PIDs  (rad in / rad out)
  const float angleMeas[3] = {
      degreesToRadians((float)imu.yawPitchRollDegrees[0]),
      degreesToRadians((float)imu.yawPitchRollDegrees[1]),
      degreesToRadians((float)imu.yawPitchRollDegrees[2])};
  float angleSet[3] = {(float)_yawSetPointRad, pitchSetRad, rollSetRad};

  // wrap yaw error to shortest path
  angleSet[0] = angleMeas[0] + wrapPi(angleSet[0] - angleMeas[0]);

  // Takeoff attitude blend (armed by reset()): while grounded, hold the
  // resting attitude so the controller doesn't fight the ground; once the
  // throttle stick approaches liftoff, slew the setpoint to the stick
  // command so the vehicle rights itself smoothly in the air
  if (_attitudeBlendActive) {
    if (!_blendCapturedRestAttitude) {
      _blendCapturedRestAttitude = true;
      _blendRestPitchRad = angleMeas[1];
      _blendRestRollRad = angleMeas[2];
    }
    // Same question, two different answers: in Stabilize a low stick means
    // grounded, but in the assisted modes the stick rests at hover, so the
    // vertical state machine is the authority
    const bool groundedForBlend = assistedVertical ? (_verticalState == VerticalState::Landed)
                                                   : (throttleIn < TAKEOFF_BLEND_THROTTLE_STICK_THRESHOLD);
    if (groundedForBlend) {
      _attitudeBlendStartSec = -1.0;  // still grounded: keep holding
      angleSet[1] = (float)_blendRestPitchRad;
      angleSet[2] = (float)_blendRestRollRad;
    } else {
      if (_attitudeBlendStartSec < 0.0) {
        _attitudeBlendStartSec = nowSec;
      }
      const double f = (nowSec - _attitudeBlendStartSec) / TAKEOFF_BLEND_DURATION_SECONDS;
      if (f >= 1.0) {
        _attitudeBlendActive = false;
      } else {
        angleSet[1] = (float)(f * angleSet[1] + (1.0 - f) * _blendRestPitchRad);
        angleSet[2] = (float)(f * angleSet[2] + (1.0 - f) * _blendRestRollRad);
      }
    }
  }

  // Slew-limit pitch/roll setpoints briefly after a setpoint-source change
  // (mode switch, health demotion, outer-loop engage/disengage): bounds the
  // worst-case step to a smooth ramp instead of a snap
  if (_haveLastSetpoints) {
    const double slewDt = MIN(MAX(nowSec - _lastSetpointUpdateSec, 0.0), 0.1);
    if (nowSec - _setpointSourceChangedAtSec < SETPOINT_SLEW_WINDOW_SECONDS) {
      const float maxStep = (float)(degreesToRadians(SETPOINT_SLEW_DEG_PER_SEC) * slewDt);
      const float dPitch = angleSet[1] - (float)_lastPitchSetRad;
      const float dRoll = angleSet[2] - (float)_lastRollSetRad;
      angleSet[1] = (float)_lastPitchSetRad + MIN(MAX(dPitch, -maxStep), maxStep);
      angleSet[2] = (float)_lastRollSetRad + MIN(MAX(dRoll, -maxStep), maxStep);
    }
  }
  _lastPitchSetRad = angleSet[1];
  _lastRollSetRad = angleSet[2];
  _lastSetpointUpdateSec = nowSec;
  _haveLastSetpoints = true;

  float angleOut[3], rateOut[3];
  for (int i = 0; i < 3; ++i) {
    angleOut[i] = _angleControllers[i]->computeOutput(cfg.angleGains[i], angleMeas[i], angleSet[i], nowSec);

    rateOut[i] = _rateControllers[i]->computeOutput(
        cfg.rateGains[i],
        degreesToRadians(imu.gyroOutput[i]),  // gyro DPS → rad/s
        angleOut[i],                    // desired rad/s
        nowSec);
  }

  // ------------------------------------------------------------------ 5. motor
  // mix
  motor_outputs_t m = {
      (float)(baseThrottle + rateOut[1] - rateOut[2] - rateOut[0]),  // M1
      (float)(baseThrottle - rateOut[1] + rateOut[2] - rateOut[0]),  // M2
      (float)(baseThrottle - rateOut[1] - rateOut[2] + rateOut[0]),  // M3
      (float)(baseThrottle + rateOut[1] + rateOut[2] + rateOut[0])   // M4
  };

  // ------------------------------------------------------------------ 6. scale
  // & clamp to ESC range
  for (int i = 0; i < NUM_MOTORS; ++i) {
    m[i] = MIN(MAX(m[i], 0), 255);  // stick byte range
    m[i] = (m[i] / 255.0f) * (THROTTLE_MAX - THROTTLE_MIN) + THROTTLE_MIN;
    m[i] = MIN(MAX(m[i], THROTTLE_MIN), THROTTLE_MAX);
  }

#ifndef MATLAB_SIM
  if (recordData) {
    _debugHelper->angleOutputs[0] = angleOut[0];
    _debugHelper->angleOutputs[1] = angleOut[1];
    _debugHelper->angleOutputs[2] = angleOut[2];
    _debugHelper->rateOutputs[0] = rateOut[0];
    _debugHelper->rateOutputs[1] = rateOut[1];
    _debugHelper->rateOutputs[2] = rateOut[2];
    _debugHelper->motorValues[0] = m[0];
    _debugHelper->motorValues[1] = m[1];
    _debugHelper->motorValues[2] = m[2];
    _debugHelper->motorValues[3] = m[3];
    _debugHelper->throttle = baseThrottle;
    _debugHelper->setPoints[0] = radiansToDegrees(angleSet[0]);
    _debugHelper->setPoints[1] = radiansToDegrees(angleSet[1]);
    _debugHelper->setPoints[2] = radiansToDegrees(angleSet[2]);
  }
#endif  // MATLAB_SIM

  _previousUpdateMicros = nowUs;
  return m;
}
