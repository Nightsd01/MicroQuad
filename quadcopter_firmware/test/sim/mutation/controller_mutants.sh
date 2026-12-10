#!/bin/bash
# Mutants of the landing-detector hold-off and of the hover-throttle learning pause in QuadcopterController.cpp.
# Every one has to be caught by test_quadcopter_controller.cpp.
M="$(cd "$(dirname "$0")" && pwd)/mutate.sh"
"$M" controller f4_timerkept $'  } else {\n    _landingDetectSinceSec = -1.0;\n  }\n\n  return baseThrottle;' $'  } else if (!landingHeldOff) {\n    _landingDetectSinceSec = -1.0;\n  }\n\n  return baseThrottle;'
"$M" controller detector_ignores_unconfirmed '_altitudeLevelUnconfirmed || (sinceAltitudeStepSec >= 0.0 && sinceAltitudeStepSec < _landingHoldoffSeconds);' '(sinceAltitudeStepSec >= 0.0 && sinceAltitudeStepSec < _landingHoldoffSeconds);'
"$M" controller set_does_not_flag $'    _altitudeLevelUnconfirmed = true;\n    _altitudeConfirmingSamples = 0;\n    holdOffLandingDetection(nowUs, LANDING_DETECT_HOLDOFF_SECONDS);' $'    _altitudeConfirmingSamples = 0;\n    holdOffLandingDetection(nowUs, LANDING_DETECT_HOLDOFF_SECONDS);'
"$M" controller set_without_holdoff $'    _altitudeLevelUnconfirmed = true;\n    _altitudeConfirmingSamples = 0;\n    holdOffLandingDetection(nowUs, LANDING_DETECT_HOLDOFF_SECONDS);' $'    _altitudeLevelUnconfirmed = true;\n    _altitudeConfirmingSamples = 0;'
"$M" controller set_keeps_count $'    _altitudeLevelUnconfirmed = true;\n    _altitudeConfirmingSamples = 0;\n    holdOffLandingDetection(nowUs, LANDING_DETECT_HOLDOFF_SECONDS);' $'    _altitudeLevelUnconfirmed = true;\n    holdOffLandingDetection(nowUs, LANDING_DETECT_HOLDOFF_SECONDS);'
"$M" controller heldback_keeps_count $'  } else if (heldBack) {\n    _altitudeConfirmingSamples = 0;' $'  } else if (heldBack) {'
"$M" controller heldback_without_holdoff $'    holdOffLandingDetection(nowUs, LANDING_DETECT_HOLDOFF_HELD_BACK_SECONDS);\n  } else if (fused' $'  } else if (fused'
"$M" controller heldback_long_holdoff $'    holdOffLandingDetection(nowUs, LANDING_DETECT_HOLDOFF_HELD_BACK_SECONDS);\n  } else if (fused' $'    holdOffLandingDetection(nowUs, LANDING_DETECT_HOLDOFF_SECONDS);\n  } else if (fused'
"$M" controller heldback_flags $'  } else if (heldBack) {\n    _altitudeConfirmingSamples = 0;' $'  } else if (heldBack) {\n    _altitudeLevelUnconfirmed = true;\n    _altitudeConfirmingSamples = 0;'
"$M" controller one_sample_more '++_altitudeConfirmingSamples >= LANDING_DETECT_CONFIRM_SAMPLES' '++_altitudeConfirmingSamples > LANDING_DETECT_CONFIRM_SAMPLES'
"$M" controller one_sample_fewer '++_altitudeConfirmingSamples >= LANDING_DETECT_CONFIRM_SAMPLES' '++_altitudeConfirmingSamples >= LANDING_DETECT_CONFIRM_SAMPLES - 1'
"$M" controller refused_counts '} else if (fused && _altitudeLevelUnconfirmed) {' '} else if (_altitudeLevelUnconfirmed) {'
"$M" controller heldback_before_set $'  if (altitudeSet) {\n    // The altitude is now' $'  if (altitudeSet && !heldBack) {\n    // The altitude is now'
"$M" controller fused_before_heldback $'  } else if (heldBack) {\n    _altitudeConfirmingSamples = 0;' $'  } else if (heldBack && !fused) {\n    _altitudeConfirmingSamples = 0;'
"$M" controller arming_confirms $'void QuadcopterController::reset()\n{\n  _resetForLiftoff();' $'void QuadcopterController::reset()\n{\n  _altitudeLevelUnconfirmed = false;\n  _resetForLiftoff();'
# the earlier mutants of the time hold-off, again
"$M" controller nohold '  _landingHoldoffStartSec = nowSec;
  _landingHoldoffSeconds = seconds;' '  (void)nowSec;'
"$M" controller extendonly_off 'if (running && (_landingHoldoffSeconds - sinceStartSec) >= seconds) {' 'if (false && running && (_landingHoldoffSeconds - sinceStartSec) >= seconds) {'
"$M" controller nowrap 'const bool running = sinceStartSec >= 0.0 && sinceStartSec < _landingHoldoffSeconds;' 'const bool running = sinceStartSec < _landingHoldoffSeconds;'
"$M" controller nowrap_detector '(sinceAltitudeStepSec >= 0.0 && sinceAltitudeStepSec < _landingHoldoffSeconds);' '(sinceAltitudeStepSec < _landingHoldoffSeconds);'
# the read-out for telemetry
"$M" controller readout_wrong_clock 'return _landingHeldOffAt(nowUs * 1e-6);' 'return _landingHeldOffAt(nowUs * 1e-3);'
"$M" controller readout_never 'return _landingHeldOffAt(nowUs * 1e-6);' 'return false;'
"$M" controller readout_time_only 'return _landingHeldOffAt(nowUs * 1e-6);' $'const double since = nowUs * 1e-6 - _landingHoldoffStartSec;\n  return since >= 0.0 && since < _landingHoldoffSeconds;'
"$M" controller readout_flag_only 'return _landingHeldOffAt(nowUs * 1e-6);' 'return _altitudeLevelUnconfirmed;'
# the six mutants that survived the sixth review, and the hover-learning pause
"$M" controller handover_clears_flag $'      _verticalState = VerticalState::Airborne;\n      _altTargetValid = true;\n      _altTargetMeters = imu.altitudeMeters;' $'      _verticalState = VerticalState::Airborne;\n      _altitudeLevelUnconfirmed = false;\n      _altTargetValid = true;\n      _altTargetMeters = imu.altitudeMeters;'
"$M" controller back_to_stabilize_clears_flag $'    _resetAssistedVerticalState();\n    _verticalVelocityController->reset();' $'    _resetAssistedVerticalState();\n    _altitudeLevelUnconfirmed = false;\n    _verticalVelocityController->reset();'
"$M" controller stabilize_cycle_clears_flag $'  const bool assistedVertical = (mode != FlightModeStabilize);' $'  const bool assistedVertical = (mode != FlightModeStabilize);\n  if (!assistedVertical) _altitudeLevelUnconfirmed = false;'
"$M" controller refused_restarts_count $'      LOG_INFO("Vertical: altitude level confirmed by the rangefinder");\n    }\n  }\n}' $'      LOG_INFO("Vertical: altitude level confirmed by the rangefinder");\n    }\n  } else {\n    _altitudeConfirmingSamples = 0;\n  }\n}'
"$M" controller reset_ends_holdoff $'  _lastDirectThrottleInput = 0.0;\n  _altitudePositionController->reset();' $'  _lastDirectThrottleInput = 0.0;\n  _landingHoldoffSeconds = 0.0;\n  _altitudePositionController->reset();'
"$M" controller second_set_no_time $'    _altitudeLevelUnconfirmed = true;\n    _altitudeConfirmingSamples = 0;\n    holdOffLandingDetection(nowUs, LANDING_DETECT_HOLDOFF_SECONDS);' $'    const bool was = _altitudeLevelUnconfirmed;\n    _altitudeLevelUnconfirmed = true;\n    _altitudeConfirmingSamples = 0;\n    if (!was) holdOffLandingDetection(nowUs, LANDING_DETECT_HOLDOFF_SECONDS);'
"$M" controller learns_while_held_off 'if (!landingHeldOff && _altTargetValid && fabs(climbCmd) < 0.05 &&' 'if (_altTargetValid && fabs(climbCmd) < 0.05 &&'
"$M" controller never_learns 'if (!landingHeldOff && _altTargetValid && fabs(climbCmd) < 0.05 &&' 'if (false && _altTargetValid && fabs(climbCmd) < 0.05 &&'
"$M" controller learns_only_held_off 'if (!landingHeldOff && _altTargetValid && fabs(climbCmd) < 0.05 &&' 'if (landingHeldOff && _altTargetValid && fabs(climbCmd) < 0.05 &&'
"$M" controller learning_pause_flag_only 'if (!landingHeldOff && _altTargetValid && fabs(climbCmd) < 0.05 &&' 'if (!_altitudeLevelUnconfirmed && _altTargetValid && fabs(climbCmd) < 0.05 &&'
"$M" controller learning_pause_time_only 'if (!landingHeldOff && _altTargetValid && fabs(climbCmd) < 0.05 &&' 'if (!(landingHeldOff && !_altitudeLevelUnconfirmed) && _altTargetValid && fabs(climbCmd) < 0.05 &&'
