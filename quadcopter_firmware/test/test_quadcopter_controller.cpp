#include <gtest/gtest.h>

#include <cmath>

#include "PIDController.h"
#include "QuadcopterController.h"

namespace
{

quadcopter_config_t testConfig()
{
  quadcopter_config_t config{};
  config.altitudeRateGains = {.kP = 20.0, .kI = 0.0, .kD = 0.0};
  config.altitudeGains = {.kP = 1.0, .kI = 0.0, .kD = 0.0};
  return config;
}

controller_values_t sticks(double throttle)
{
  return {
      .leftStickInput = {.x = 127.5, .y = throttle},
      .rightStickInput = {.x = 127.5, .y = 127.5   },
  };
}

double averageThrottleByte(const motor_outputs_t &outputs)
{
  double sum = 0.0;
  for (float output : outputs) {
    sum += (output - THROTTLE_MIN) * 255.0 / (THROTTLE_MAX - THROTTLE_MIN);
  }
  return sum / outputs.size();
}

class AltitudeHoldControllerTests : public ::testing::Test
{
 protected:
  DebugHelper helper{};
  QuadcopterController controller{&helper, 0};
  quadcopter_config_t config = testConfig();
  imu_output_t imu{};

  void SetUp() override { controller.setArmed(true); }

  motor_outputs_t update(double throttle, unsigned long timeMicros, FlightMode mode = FlightModeAltitudeHold)
  {
    return controller.calculateOutputs(config, imu, sticks(throttle), timeMicros, false, mode);
  }
};

}  // namespace

TEST_F(AltitudeHoldControllerTests, StabilizeHandoverAtLowAltitudeDoesNotCutMotors)
{
  imu.altitudeMeters = 0.20;
  update(100.0, 10000, FlightModeStabilize);

  // Simulate the app having already centered the stick for Alt-Hold before the
  // controller observes the mode change. The previous Stabilize input remains
  // the authority for deciding whether this is an airborne handover.
  const auto outputs = update(127.5, 20000, FlightModeAltitudeHold);

  EXPECT_EQ(controller.verticalState(), VerticalState::Airborne);
  EXPECT_TRUE(controller.hasAltitudeTarget());
  EXPECT_NEAR(controller.altitudeTargetMeters(), 0.20, 1e-6);
  EXPECT_NEAR(averageThrottleByte(outputs), STEADY_STATE_HOVER_THROTTLE, 0.01);
}

TEST_F(AltitudeHoldControllerTests, SelectingAltitudeHoldOnGroundRemainsLanded)
{
  imu.altitudeMeters = 0.20;
  update(0.0, 10000, FlightModeStabilize);
  const auto outputs = update(127.5, 20000, FlightModeAltitudeHold);

  EXPECT_EQ(controller.verticalState(), VerticalState::Landed);
  EXPECT_NEAR(averageThrottleByte(outputs), GROUNDED_BASE_THROTTLE, 0.01);
}

TEST_F(AltitudeHoldControllerTests, CenteredLowHoverIsNotMistakenForLanding)
{
  imu.altitudeMeters = 0.20;
  update(255.0, 10000);

  motor_outputs_t outputs{};
  for (unsigned long timeMicros = 20000; timeMicros <= 1200000; timeMicros += 10000) {
    outputs = update(127.5, timeMicros);
  }

  EXPECT_EQ(controller.verticalState(), VerticalState::Airborne);
  EXPECT_GT(averageThrottleByte(outputs), 0.0);
}

TEST_F(AltitudeHoldControllerTests, ExplicitDescentStillDetectsLanding)
{
  imu.altitudeMeters = 0.20;
  update(255.0, 10000);
  update(127.5, 20000);

  motor_outputs_t outputs{};
  for (unsigned long timeMicros = 30000; timeMicros <= 900000; timeMicros += 10000) {
    outputs = update(0.0, timeMicros);
  }

  EXPECT_EQ(controller.verticalState(), VerticalState::Landed);
  EXPECT_NEAR(averageThrottleByte(outputs), GROUNDED_BASE_THROTTLE, 0.01);
}

TEST_F(AltitudeHoldControllerTests, MainLoopAndControllerShareTakeoffThreshold)
{
  EXPECT_LT(normalizeVerticalStickInput(147.0), TAKEOFF_CLIMB_STICK_THRESHOLD);
  EXPECT_GT(normalizeVerticalStickInput(160.0), TAKEOFF_CLIMB_STICK_THRESHOLD);

  auto outputs = update(147.0, 10000);
  EXPECT_EQ(controller.verticalState(), VerticalState::Landed);
  EXPECT_NEAR(averageThrottleByte(outputs), GROUNDED_BASE_THROTTLE, 0.01);

  outputs = update(160.0, 20000);
  EXPECT_EQ(controller.verticalState(), VerticalState::Airborne);
  EXPECT_GT(averageThrottleByte(outputs), 0.0);
}

TEST_F(AltitudeHoldControllerTests, FullStickTakeoffHasExplicitThrottleAuthority)
{
  // The takeoff floor must not depend on integral windup or a particular set
  // of rate gains. Those gains can be tuned once the vehicle is airborne.
  config.altitudeRateGains = {.kP = 0.0, .kI = 0.0, .kD = 0.0};

  update(255.0, 10000);
  const auto outputs = update(255.0, 410000);

  EXPECT_EQ(controller.verticalState(), VerticalState::Airborne);
  EXPECT_NEAR(averageThrottleByte(outputs), TAKEOFF_ASSIST_FULL_STICK_THROTTLE, 0.01);
}

TEST_F(AltitudeHoldControllerTests, TakeoffAssistReleasesWhenStickCenters)
{
  config.altitudeRateGains = {.kP = 0.0, .kI = 0.0, .kD = 0.0};

  update(255.0, 10000);
  update(255.0, 410000);
  const auto outputs = update(127.5, 420000);

  EXPECT_EQ(controller.verticalState(), VerticalState::Airborne);
  EXPECT_TRUE(controller.hasAltitudeTarget());
  EXPECT_NEAR(averageThrottleByte(outputs), STEADY_STATE_HOVER_THROTTLE, 0.01);
}

TEST_F(AltitudeHoldControllerTests, TakeoffAssistTapersAtCommandedClimbRate)
{
  config.altitudeRateGains = {.kP = 0.0, .kI = 0.0, .kD = 0.0};

  update(255.0, 10000);
  imu.verticalVelocityMetersPerSec = MAX_CLIMB_RATE_M_S;
  const auto outputs = update(255.0, 410000);

  EXPECT_EQ(controller.verticalState(), VerticalState::Airborne);
  EXPECT_NEAR(averageThrottleByte(outputs), STEADY_STATE_HOVER_THROTTLE, 0.01);
}

TEST_F(AltitudeHoldControllerTests, UnarmedStickCannotLatchAirborneState)
{
  controller.setArmed(false);
  auto outputs = update(255.0, 10000);
  EXPECT_EQ(controller.verticalState(), VerticalState::Landed);
  EXPECT_NEAR(averageThrottleByte(outputs), GROUNDED_BASE_THROTTLE, 0.01);

  controller.setArmed(true);
  outputs = update(127.5, 20000);
  EXPECT_EQ(controller.verticalState(), VerticalState::Landed);
  EXPECT_NEAR(averageThrottleByte(outputs), GROUNDED_BASE_THROTTLE, 0.01);
}

TEST_F(AltitudeHoldControllerTests, UnarmedStabilizeThrottleCannotFakeAnAirborneHandover)
{
  controller.setArmed(false);
  update(255.0, 10000, FlightModeStabilize);

  controller.setArmed(true);
  const auto outputs = update(127.5, 20000, FlightModeAltitudeHold);

  EXPECT_EQ(controller.verticalState(), VerticalState::Landed);
  EXPECT_NEAR(averageThrottleByte(outputs), GROUNDED_BASE_THROTTLE, 0.01);
}

TEST_F(AltitudeHoldControllerTests, AltitudePositionIntegralGainAffectsClimbCommand)
{
  config.altitudeGains = {.kP = 0.0, .kI = 2.0, .kD = 0.0};

  imu.altitudeMeters = 0.0;
  update(255.0, 10000);
  imu.altitudeMeters = 1.0;
  update(127.5, 20000);  // capture a 1 m target with zero position error

  imu.altitudeMeters = 0.5;
  const auto outputs = update(127.5, 120000);

  EXPECT_NEAR(controller.lastClimbCommandMetersPerSec(), 0.10, 0.01);
  EXPECT_GT(averageThrottleByte(outputs), STEADY_STATE_HOVER_THROTTLE);
}

TEST_F(AltitudeHoldControllerTests, AltitudePositionDerivativeGainAffectsClimbCommand)
{
  config.altitudeGains = {.kP = 0.0, .kI = 0.0, .kD = 1.0};

  imu.altitudeMeters = 0.0;
  update(255.0, 10000);
  imu.altitudeMeters = 1.0;
  update(127.5, 20000);  // capture a 1 m target with zero position error

  imu.altitudeMeters = 0.9;
  update(127.5, 120000);

  EXPECT_NEAR(controller.lastClimbCommandMetersPerSec(), 1.0, 0.05);
}

TEST(PIDControllerTimingTests, IntegralUsesElapsedTimeBetweenConsecutiveCalls)
{
  DebugHelper helper{};
  PIDController controller(&helper);
  const gains_t integralOnly = {.kP = 0.0, .kI = 1.0, .kD = 0.0};

  EXPECT_DOUBLE_EQ(controller.computeOutput(integralOnly, 0.0, 1.0, 10.0), 0.0);
  EXPECT_NEAR(controller.computeOutput(integralOnly, 0.0, 1.0, 10.1), 0.1, 1e-9);
  EXPECT_NEAR(controller.computeOutput(integralOnly, 0.0, 1.0, 10.2), 0.2, 1e-9);
}

TEST(PIDControllerTimingTests, DerivativeUsesElapsedTimeBetweenConsecutiveCalls)
{
  DebugHelper helper{};
  PIDController controller(&helper);
  const gains_t derivativeOnly = {.kP = 0.0, .kI = 0.0, .kD = 1.0};

  EXPECT_DOUBLE_EQ(controller.computeOutput(derivativeOnly, 0.0, 0.0, 10.0), 0.0);
  EXPECT_NEAR(controller.computeOutput(derivativeOnly, 0.0, 1.0, 10.1), 10.0, 1e-9);
}

TEST(PIDControllerTimingTests, DuplicateTimestampDoesNotDivideByZero)
{
  DebugHelper helper{};
  PIDController controller(&helper);
  const gains_t gains = {.kP = 1.0, .kI = 1.0, .kD = 1.0};

  controller.computeOutput(gains, 0.0, 0.0, 1.0);
  const double output = controller.computeOutput(gains, 0.0, 1.0, 1.0);

  EXPECT_TRUE(std::isfinite(output));
  EXPECT_DOUBLE_EQ(output, 1.0);
}

// --- The estimator re-sets its heading -----------------------------------------
//
// The EKF sets its yaw straight from the compass with the first sample it gets.
// If that sample only comes after arming, the heading the yaw loop holds steps
// by up to 180 degrees although the vehicle has not turned; main.cpp then calls
// shiftYawSetpoint() with the size of the step.

namespace
{

// The fixture's config has no attitude gains at all; the yaw loop needs some
quadcopter_config_t yawLoopConfig()
{
  quadcopter_config_t config = testConfig();
  config.angleGains[0] = {.kP = 4.0, .kI = 0.5, .kD = 0.05};
  config.rateGains[0] = {.kP = 30.0, .kI = 0.0, .kD = 0.0};
  return config;
}

// The yaw term of the motor mix, in the mix's own units (throttle counts)
double yawCommand(const motor_outputs_t &m)
{
  return ((m[2] + m[3]) - (m[0] + m[1])) / 4.0 * 255.0 / (THROTTLE_MAX - THROTTLE_MIN);
}

// One controller flying in Stabilize at hover throttle with the sticks centred
struct YawRig
{
  DebugHelper helper{};
  QuadcopterController controller{&helper, 0};
  quadcopter_config_t config = yawLoopConfig();
  imu_output_t imu{};
  unsigned long timeMicros = 0;

  explicit YawRig(double headingDegrees)
  {
    controller.setArmed(true);
    imu.yawPitchRollDegrees[0] = headingDegrees;
  }

  motor_outputs_t update()
  {
    timeMicros += 1000;
    return controller.calculateOutputs(config, imu, sticks(127.5), timeMicros, false, FlightModeStabilize);
  }
};

// Captures the setpoint at `heading`, then lets the vehicle sit 2 degrees off
// it for 50 ms, so that the proportional, integral and derivative terms of the
// yaw loop all carry something when the heading is re-set
void settleWithAYawError(YawRig &rig, double heading)
{
  rig.update();
  rig.imu.yawPitchRollDegrees[0] = heading + 2.0;
  for (int i = 0; i < 50; i++) rig.update();
}

double wrap180(double degrees)
{
  while (degrees > 180.0) degrees -= 360.0;
  while (degrees <= -180.0) degrees += 360.0;
  return degrees;
}

}  // namespace

TEST(YawSetpointTests, HeadingStepWithoutTheShiftCommandsASpin)
{
  // What the shift is there to prevent, and that the test below can see it
  YawRig reference(10.0), stepped(10.0);
  settleWithAYawError(reference, 10.0);
  settleWithAYawError(stepped, 10.0);

  stepped.imu.yawPitchRollDegrees[0] = wrap180(12.0 + 120.0);
  const double before = yawCommand(reference.update());
  const double after = yawCommand(stepped.update());
  EXPECT_GT(std::fabs(after - before), 20.0) << "a 120 degree step of the heading must show in the yaw command";
}

TEST(YawSetpointTests, ShiftedSetpointLeavesTheYawCommandAsItWas)
{
  // Steps of the heading of every size, including across +-180 degrees, from
  // several headings: with the setpoint shifted, the controller behaves from
  // then on like one whose heading never stepped
  for (double heading : {10.0, 170.0, -175.0, -90.0}) {
    for (double step : {120.0, -120.0, 30.0, 179.0, -179.0, 0.5}) {
      SCOPED_TRACE("heading " + std::to_string(heading) + ", step " + std::to_string(step));
      YawRig reference(heading), stepped(heading);
      settleWithAYawError(reference, heading);
      settleWithAYawError(stepped, heading);

      const double headingBefore = stepped.imu.yawPitchRollDegrees[0];
      const double headingAfter = wrap180(headingBefore + step);
      // (as main.cpp does: the difference of the two wrapped headings, which
      // can be anything within +-360 degrees)
      stepped.controller.shiftYawSetpoint(headingAfter - headingBefore);
      stepped.imu.yawPitchRollDegrees[0] = headingAfter;

      for (int i = 0; i < 100; i++) {
        // then the vehicle really turns a little, the same in both
        if (i == 40) {
          reference.imu.yawPitchRollDegrees[0] = wrap180(reference.imu.yawPitchRollDegrees[0] + 1.0);
          stepped.imu.yawPitchRollDegrees[0] = wrap180(stepped.imu.yawPitchRollDegrees[0] + 1.0);
        }
        const motor_outputs_t a = reference.update();
        const motor_outputs_t b = stepped.update();
        // Single-precision angles of up to 180 degrees differenced over 1 ms
        // by a derivative gain: a few hundredths of a count at most
        ASSERT_NEAR(yawCommand(a), yawCommand(b), 0.05) << "update " << i;
        ASSERT_NE(yawCommand(a), 0.0) << "update " << i << ": the yaw loop has to be doing something";
      }
    }
  }
}

TEST(YawSetpointTests, ShiftBeforeTheFirstCaptureAndNonFiniteShiftsDoNothing)
{
  YawRig reference(45.0), shifted(45.0);
  // No setpoint has been captured yet: the capture takes the heading as it is
  shifted.controller.shiftYawSetpoint(90.0);
  for (int i = 0; i < 20; i++) {
    const motor_outputs_t a = reference.update();
    const motor_outputs_t b = shifted.update();
    for (size_t m = 0; m < a.size(); m++) ASSERT_EQ(a[m], b[m]) << "update " << i;
  }
  shifted.controller.shiftYawSetpoint(std::nan(""));
  shifted.controller.shiftYawSetpoint(INFINITY);
  for (int i = 0; i < 20; i++) {
    const motor_outputs_t a = reference.update();
    const motor_outputs_t b = shifted.update();
    for (size_t m = 0; m < a.size(); m++) ASSERT_EQ(a[m], b[m]) << "update " << i;
  }
}

// ---------------------------------------------------------------------------
// Landing detection after a step of the altitude estimate that was not motion
// ---------------------------------------------------------------------------
// When the rangefinder reading jumps, the EKF holds samples back and may then
// set the altitude from the reading in one step, leaving the vertical velocity
// as it was. The estimate can then read "low and not moving" with the vehicle
// in the air, which is exactly what the landing detector looks for. main.cpp
// reports what became of every rangefinder sample with noteRangefinderSample()
// (further down), which uses holdOffLandingDetection() for the two times; a
// recovery of the filter is reported with holdOffLandingDetection() directly.

namespace
{

constexpr unsigned long kTickMicros = 10000;
const unsigned long kHoldoffMicros = (unsigned long)std::lround(LANDING_DETECT_HOLDOFF_SECONDS * 1e6);
const unsigned long kDetectMicros = (unsigned long)std::lround(LANDING_DETECT_DURATION_SECONDS * 1e6);

}  // namespace

TEST_F(AltitudeHoldControllerTests, LandingDetectionWaitsOutAStepOfTheAltitudeEstimate)
{
  // The measurements next to LANDING_DETECT_HOLDOFF_SECONDS were made with a
  // hold-off of 2.5 s and a detection time of 0.75 s. A shorter sum needs them
  // made again (in an earlier simulation without the controller in the loop,
  // the filter without gates met the detector's condition only after a false
  // low reading had lasted 3.0 s at 3.5 m).
  ASSERT_GE(LANDING_DETECT_HOLDOFF_SECONDS + LANDING_DETECT_DURATION_SECONDS, 3.0f);

  // Airborne at 1.5 m
  imu.altitudeMeters = 1.5;
  update(255.0, 10000);
  update(127.5, 20000);
  ASSERT_EQ(controller.verticalState(), VerticalState::Airborne);

  // The estimate steps to 0.20 m with no vertical velocity while the pilot
  // commands a descent. Without the hold-off this is a landing after 0.75 s
  // (ExplicitDescentStillDetectsLanding).
  const unsigned long stepMicros = 30000;
  imu.altitudeMeters = 0.20;
  controller.holdOffLandingDetection(stepMicros);

  unsigned long timeMicros = stepMicros;
  for (; timeMicros <= stepMicros + kHoldoffMicros + kDetectMicros - kTickMicros; timeMicros += kTickMicros) {
    const auto outputs = update(0.0, timeMicros);
    ASSERT_EQ(controller.verticalState(), VerticalState::Airborne) << "at " << timeMicros << " us";
    ASSERT_GT(averageThrottleByte(outputs), GROUNDED_BASE_THROTTLE) << "at " << timeMicros << " us";
  }

  // The hold-off delays the detection; it does not prevent it
  motor_outputs_t outputs{};
  for (; timeMicros <= stepMicros + kHoldoffMicros + kDetectMicros + 3 * kTickMicros; timeMicros += kTickMicros) {
    outputs = update(0.0, timeMicros);
  }
  EXPECT_EQ(controller.verticalState(), VerticalState::Landed);
  EXPECT_NEAR(averageThrottleByte(outputs), GROUNDED_BASE_THROTTLE, 0.01);
}

TEST_F(AltitudeHoldControllerTests, EveryStepOfTheAltitudeEstimateRestartsTheHoldOff)
{
  imu.altitudeMeters = 1.5;
  update(255.0, 10000);
  update(127.5, 20000);
  imu.altitudeMeters = 0.20;

  // Readings of two levels keep arriving: an event every 2 s
  const unsigned long firstMicros = 30000;
  const unsigned long secondMicros = firstMicros + 2000000;
  const unsigned long thirdMicros = secondMicros + 2000000;
  unsigned long timeMicros = firstMicros;
  for (; timeMicros <= thirdMicros + kHoldoffMicros + kDetectMicros - kTickMicros; timeMicros += kTickMicros) {
    if (timeMicros == firstMicros || timeMicros == secondMicros || timeMicros == thirdMicros) {
      controller.holdOffLandingDetection(timeMicros);
    }
    update(0.0, timeMicros);
    ASSERT_EQ(controller.verticalState(), VerticalState::Airborne) << "at " << timeMicros << " us";
  }
  for (; timeMicros <= thirdMicros + kHoldoffMicros + kDetectMicros + 3 * kTickMicros; timeMicros += kTickMicros) {
    update(0.0, timeMicros);
  }
  EXPECT_EQ(controller.verticalState(), VerticalState::Landed);
}

TEST_F(AltitudeHoldControllerTests, HoldOffDoesNotChangeTheMotorOutputsBeforeALandingWouldBeDetected)
{
  DebugHelper otherHelper{};
  QuadcopterController other{&otherHelper, 0};
  other.setArmed(true);
  auto updateOther = [&](double throttle, unsigned long timeMicros) {
    return other.calculateOutputs(config, imu, sticks(throttle), timeMicros, false, FlightModeAltitudeHold);
  };

  imu.altitudeMeters = 1.5;
  update(255.0, 10000);
  updateOther(255.0, 10000);
  update(127.5, 20000);
  updateOther(127.5, 20000);
  imu.altitudeMeters = 0.20;
  controller.holdOffLandingDetection(30000);

  // Up to the moment the controller without a hold-off detects the landing
  for (unsigned long timeMicros = 30000; timeMicros <= 30000 + kDetectMicros - kTickMicros; timeMicros += kTickMicros) {
    const auto held = update(0.0, timeMicros);
    const auto plain = updateOther(0.0, timeMicros);
    for (size_t motor = 0; motor < held.size(); ++motor) {
      ASSERT_EQ(held[motor], plain[motor]) << "motor " << motor << " at " << timeMicros << " us";
    }
  }
}

TEST_F(AltitudeHoldControllerTests, HoldOffThatIsOverOrLiesInTheFutureOfAWrappedClockChangesNothing)
{
  // (a) an event long ago
  imu.altitudeMeters = 1.5;
  update(255.0, 10000);
  update(127.5, 20000);
  controller.holdOffLandingDetection(20000);
  unsigned long timeMicros = 30000;
  for (; timeMicros <= 20000 + kHoldoffMicros + kTickMicros; timeMicros += kTickMicros) {
    update(127.5, timeMicros);
  }
  ASSERT_EQ(controller.verticalState(), VerticalState::Airborne);
  imu.altitudeMeters = 0.20;
  const unsigned long descentMicros = timeMicros;
  for (; timeMicros <= descentMicros + kDetectMicros + 3 * kTickMicros; timeMicros += kTickMicros) {
    update(0.0, timeMicros);
  }
  EXPECT_EQ(controller.verticalState(), VerticalState::Landed);

  // (b) an event just before the 32-bit microsecond clock wrapped: the clock
  // now reads less than the event's time, and the hold-off must not last
  // until it has caught up (71 minutes)
  DebugHelper otherHelper{};
  QuadcopterController wrapped{&otherHelper, 0};
  wrapped.setArmed(true);
  auto updateWrapped = [&](double throttle, unsigned long nowMicros) {
    return wrapped.calculateOutputs(config, imu, sticks(throttle), nowMicros, false, FlightModeAltitudeHold);
  };
  imu.altitudeMeters = 1.5;
  updateWrapped(255.0, 10000);
  updateWrapped(127.5, 20000);
  imu.altitudeMeters = 0.20;
  wrapped.holdOffLandingDetection(4294900000UL);
  for (unsigned long nowMicros = 30000; nowMicros <= 30000 + kDetectMicros + 3 * kTickMicros; nowMicros += kTickMicros) {
    updateWrapped(0.0, nowMicros);
  }
  EXPECT_EQ(wrapped.verticalState(), VerticalState::Landed);
}

// A sample that was only held back holds the detector off for its own,
// shorter, time; and the two hold-offs never cut each other short.

namespace
{

const unsigned long kHeldBackMicros = (unsigned long)std::lround(LANDING_DETECT_HOLDOFF_HELD_BACK_SECONDS * 1e6);

}  // namespace

TEST_F(AltitudeHoldControllerTests, AHeldBackSampleHoldsLandingDetectionOffForItsOwnTime)
{
  ASSERT_LT(LANDING_DETECT_HOLDOFF_HELD_BACK_SECONDS, LANDING_DETECT_HOLDOFF_SECONDS);

  imu.altitudeMeters = 1.5;
  update(255.0, 10000);
  update(127.5, 20000);
  const unsigned long eventMicros = 30000;
  imu.altitudeMeters = 0.20;
  controller.holdOffLandingDetection(eventMicros, LANDING_DETECT_HOLDOFF_HELD_BACK_SECONDS);

  unsigned long timeMicros = eventMicros;
  for (; timeMicros <= eventMicros + kHeldBackMicros + kDetectMicros - kTickMicros; timeMicros += kTickMicros) {
    update(0.0, timeMicros);
    ASSERT_EQ(controller.verticalState(), VerticalState::Airborne) << "at " << timeMicros << " us";
  }
  for (; timeMicros <= eventMicros + kHeldBackMicros + kDetectMicros + 3 * kTickMicros; timeMicros += kTickMicros) {
    update(0.0, timeMicros);
  }
  EXPECT_EQ(controller.verticalState(), VerticalState::Landed);
}

TEST_F(AltitudeHoldControllerTests, AShorterHoldOffDoesNotCutARunningOneShort)
{
  imu.altitudeMeters = 1.5;
  update(255.0, 10000);
  update(127.5, 20000);
  const unsigned long setMicros = 30000;
  imu.altitudeMeters = 0.20;
  // The altitude is set from a reading; 0.5 s later a sample is held back.
  // The first hold-off ends later than the second would, and stays.
  controller.holdOffLandingDetection(setMicros, LANDING_DETECT_HOLDOFF_SECONDS);

  unsigned long timeMicros = setMicros;
  for (; timeMicros <= setMicros + kHoldoffMicros + kDetectMicros - kTickMicros; timeMicros += kTickMicros) {
    if (timeMicros == setMicros + 500000) {
      ASSERT_LT(500000 + kHeldBackMicros, kHoldoffMicros);
      controller.holdOffLandingDetection(timeMicros, LANDING_DETECT_HOLDOFF_HELD_BACK_SECONDS);
    }
    update(0.0, timeMicros);
    ASSERT_EQ(controller.verticalState(), VerticalState::Airborne) << "at " << timeMicros << " us";
  }
  for (; timeMicros <= setMicros + kHoldoffMicros + kDetectMicros + 3 * kTickMicros; timeMicros += kTickMicros) {
    update(0.0, timeMicros);
  }
  EXPECT_EQ(controller.verticalState(), VerticalState::Landed);
}

TEST_F(AltitudeHoldControllerTests, ALongerHoldOffReplacesARunningShorterOne)
{
  imu.altitudeMeters = 1.5;
  update(255.0, 10000);
  update(127.5, 20000);
  const unsigned long heldBackMicros = 30000;
  const unsigned long setMicros = heldBackMicros + 500000;
  imu.altitudeMeters = 0.20;
  controller.holdOffLandingDetection(heldBackMicros, LANDING_DETECT_HOLDOFF_HELD_BACK_SECONDS);

  unsigned long timeMicros = heldBackMicros;
  for (; timeMicros <= setMicros + kHoldoffMicros + kDetectMicros - kTickMicros; timeMicros += kTickMicros) {
    if (timeMicros == setMicros) {
      controller.holdOffLandingDetection(timeMicros, LANDING_DETECT_HOLDOFF_SECONDS);
    }
    update(0.0, timeMicros);
    ASSERT_EQ(controller.verticalState(), VerticalState::Airborne) << "at " << timeMicros << " us";
  }
  for (; timeMicros <= setMicros + kHoldoffMicros + kDetectMicros + 3 * kTickMicros; timeMicros += kTickMicros) {
    update(0.0, timeMicros);
  }
  EXPECT_EQ(controller.verticalState(), VerticalState::Landed);
}

TEST_F(AltitudeHoldControllerTests, AHoldOffWithoutADurationIsIgnored)
{
  // (a) on its own it changes nothing: the landing is detected as without it
  imu.altitudeMeters = 0.20;
  update(255.0, 10000);
  update(127.5, 20000);
  controller.holdOffLandingDetection(30000, 0.0f);
  controller.holdOffLandingDetection(30000, -1.0f);
  controller.holdOffLandingDetection(30000, std::nanf(""));
  for (unsigned long timeMicros = 30000; timeMicros <= 30000 + kDetectMicros + 3 * kTickMicros; timeMicros += kTickMicros) {
    update(0.0, timeMicros);
  }
  EXPECT_EQ(controller.verticalState(), VerticalState::Landed);

  // (b) and it does not end a hold-off that is running
  DebugHelper otherHelper{};
  QuadcopterController other{&otherHelper, 0};
  other.setArmed(true);
  auto updateOther = [&](double throttle, unsigned long nowMicros) {
    return other.calculateOutputs(config, imu, sticks(throttle), nowMicros, false, FlightModeAltitudeHold);
  };
  imu.altitudeMeters = 1.5;
  updateOther(255.0, 10000);
  updateOther(127.5, 20000);
  imu.altitudeMeters = 0.20;
  other.holdOffLandingDetection(30000, LANDING_DETECT_HOLDOFF_SECONDS);
  other.holdOffLandingDetection(40000, 0.0f);
  other.holdOffLandingDetection(40000, -1.0f);
  other.holdOffLandingDetection(40000, std::nanf(""));
  for (unsigned long nowMicros = 30000; nowMicros <= 30000 + kHoldoffMicros + kDetectMicros - kTickMicros; nowMicros += kTickMicros) {
    updateOther(0.0, nowMicros);
    ASSERT_EQ(other.verticalState(), VerticalState::Airborne) << "at " << nowMicros << " us";
  }
}

TEST_F(AltitudeHoldControllerTests, AHoldOffFromBeforeTheClockWrappedDoesNotBlockANewOne)
{
  imu.altitudeMeters = 1.5;
  update(255.0, 10000);
  update(127.5, 20000);
  imu.altitudeMeters = 0.20;
  // Set just before the 32-bit microsecond clock wrapped ...
  controller.holdOffLandingDetection(4294900000UL, LANDING_DETECT_HOLDOFF_SECONDS);
  // ... and a sample is held back just after: that hold-off has to take effect
  const unsigned long eventMicros = 30000;
  controller.holdOffLandingDetection(eventMicros, LANDING_DETECT_HOLDOFF_HELD_BACK_SECONDS);

  unsigned long timeMicros = eventMicros;
  for (; timeMicros <= eventMicros + kHeldBackMicros + kDetectMicros - kTickMicros; timeMicros += kTickMicros) {
    update(0.0, timeMicros);
    ASSERT_EQ(controller.verticalState(), VerticalState::Airborne) << "at " << timeMicros << " us";
  }
  for (; timeMicros <= eventMicros + kHeldBackMicros + kDetectMicros + 3 * kTickMicros; timeMicros += kTickMicros) {
    update(0.0, timeMicros);
  }
  EXPECT_EQ(controller.verticalState(), VerticalState::Landed);
}

TEST_F(AltitudeHoldControllerTests, TheLandingTimerStartsAgainAfterAHoldOff)
{
  // "Low and not moving" with a descent commanded for 0.5 s, then an event
  // that holds the detector off for 0.3 s. The 0.5 s from before must not
  // count: a landing needs the whole detection time after the hold-off.
  imu.altitudeMeters = 1.5;
  update(255.0, 10000);
  update(127.5, 20000);
  imu.altitudeMeters = 0.20;
  const unsigned long lowMicros = 30000;
  const unsigned long eventMicros = lowMicros + 500000;
  const unsigned long holdMicros = 300000;
  ASSERT_LT(500000, kDetectMicros);
  ASSERT_GT(500000 + holdMicros, kDetectMicros);

  unsigned long timeMicros = lowMicros;
  for (; timeMicros <= eventMicros + holdMicros + kDetectMicros - kTickMicros; timeMicros += kTickMicros) {
    if (timeMicros == eventMicros) {
      controller.holdOffLandingDetection(timeMicros, 0.3f);
    }
    update(0.0, timeMicros);
    ASSERT_EQ(controller.verticalState(), VerticalState::Airborne) << "at " << timeMicros << " us";
  }
  for (; timeMicros <= eventMicros + holdMicros + kDetectMicros + 3 * kTickMicros; timeMicros += kTickMicros) {
    update(0.0, timeMicros);
  }
  EXPECT_EQ(controller.verticalState(), VerticalState::Landed);
}

// ---------------------------------------------------------------------------
// An altitude that was SET from the rangefinder has to be confirmed
// ---------------------------------------------------------------------------
// The EKF sets the altitude from three samples that agree, and after a dropout
// from a single one. If those were false - or showed something that only
// passed under the vehicle - and the rangefinder says nothing afterwards, the
// estimate stays "low and not moving" in the air for as long as the silence
// lasts, and no hold-off of a fixed length protects against that. main.cpp
// reports what became of every rangefinder sample with noteRangefinderSample().

namespace
{

// (fused, heldBack, altitudeSet) as main.cpp derives them
struct RangeSample
{
  bool fused, heldBack, altitudeSet;
};
constexpr RangeSample kFused = {true, false, false};
constexpr RangeSample kHeldBack = {false, true, false};
constexpr RangeSample kAltitudeSet = {true, false, true};  // (updateRangefinder returns true when it sets the altitude)
constexpr RangeSample kRefused = {false, false, false};

}  // namespace

TEST_F(AltitudeHoldControllerTests, AnAltitudeSetFromTheRangefinderIsNotEvidenceOfTheGroundUntilLaterSamplesConfirmIt)
{
  auto note = [&](unsigned long timeMicros, const RangeSample &s) {
    controller.noteRangefinderSample(timeMicros, s.fused, s.heldBack, s.altitudeSet);
  };
  ASSERT_GE(LANDING_DETECT_CONFIRM_SAMPLES, 2);
  ASSERT_FALSE(controller.altitudeLevelUnconfirmed());

  imu.altitudeMeters = 1.5;
  update(255.0, 10000);
  update(127.5, 20000);
  ASSERT_EQ(controller.verticalState(), VerticalState::Airborne);

  // One sample sets the altitude to 0.20 m, and then the rangefinder is
  // silent. The pilot commands a descent for 10 s: no landing, however long.
  const unsigned long setMicros = 30000;
  imu.altitudeMeters = 0.20;
  note(setMicros, kAltitudeSet);
  EXPECT_TRUE(controller.altitudeLevelUnconfirmed());
  unsigned long timeMicros = setMicros;
  for (; timeMicros <= setMicros + 10000000; timeMicros += kTickMicros) {
    const auto outputs = update(0.0, timeMicros);
    ASSERT_EQ(controller.verticalState(), VerticalState::Airborne) << "at " << timeMicros << " us";
    ASSERT_GT(averageThrottleByte(outputs), GROUNDED_BASE_THROTTLE) << "at " << timeMicros << " us";
  }

  // Samples that the filter refuses confirm nothing, and neither do one fewer
  // than it takes
  for (int i = 0; i < 3 * LANDING_DETECT_CONFIRM_SAMPLES; i++) note(timeMicros, kRefused);
  for (int i = 0; i < LANDING_DETECT_CONFIRM_SAMPLES - 1; i++) note(timeMicros, kFused);
  EXPECT_TRUE(controller.altitudeLevelUnconfirmed());
  const unsigned long almostMicros = timeMicros;
  for (; timeMicros <= almostMicros + 2 * kDetectMicros; timeMicros += kTickMicros) {
    update(0.0, timeMicros);
    ASSERT_EQ(controller.verticalState(), VerticalState::Airborne) << "at " << timeMicros << " us";
  }

  // The last one confirms the level: from then on it is a landing like any
  // other, after the whole detection time
  note(timeMicros, kFused);
  EXPECT_FALSE(controller.altitudeLevelUnconfirmed());
  const unsigned long confirmedMicros = timeMicros;
  for (; timeMicros <= confirmedMicros + kDetectMicros - kTickMicros; timeMicros += kTickMicros) {
    update(0.0, timeMicros);
    ASSERT_EQ(controller.verticalState(), VerticalState::Airborne) << "at " << timeMicros << " us";
  }
  for (; timeMicros <= confirmedMicros + kDetectMicros + 3 * kTickMicros; timeMicros += kTickMicros) {
    update(0.0, timeMicros);
  }
  EXPECT_EQ(controller.verticalState(), VerticalState::Landed);
}

TEST_F(AltitudeHoldControllerTests, ConfirmingSamplesDoNotCutTheHoldOffShort)
{
  imu.altitudeMeters = 1.5;
  update(255.0, 10000);
  update(127.5, 20000);
  const unsigned long setMicros = 30000;
  imu.altitudeMeters = 0.20;
  controller.noteRangefinderSample(setMicros, true, false, true);

  // Confirmed within the first second (a rangefinder faster than 20 Hz): the
  // hold-off still runs its time
  unsigned long timeMicros = setMicros;
  int fused = 0;
  for (; timeMicros <= setMicros + kHoldoffMicros + kDetectMicros - kTickMicros; timeMicros += kTickMicros) {
    if (timeMicros > setMicros && fused < LANDING_DETECT_CONFIRM_SAMPLES) {
      controller.noteRangefinderSample(timeMicros, true, false, false);
      fused++;
    }
    update(0.0, timeMicros);
    ASSERT_EQ(controller.verticalState(), VerticalState::Airborne) << "at " << timeMicros << " us";
  }
  ASSERT_EQ(fused, LANDING_DETECT_CONFIRM_SAMPLES);
  ASSERT_LT((unsigned long)LANDING_DETECT_CONFIRM_SAMPLES * kTickMicros, kHoldoffMicros);
  EXPECT_FALSE(controller.altitudeLevelUnconfirmed());
  for (; timeMicros <= setMicros + kHoldoffMicros + kDetectMicros + 3 * kTickMicros; timeMicros += kTickMicros) {
    update(0.0, timeMicros);
  }
  EXPECT_EQ(controller.verticalState(), VerticalState::Landed);
}

TEST_F(AltitudeHoldControllerTests, ASampleHeldBackOrAnotherSetAltitudeStartsTheConfirmationOver)
{
  for (const RangeSample &interruption : {kHeldBack, kAltitudeSet}) {
    SCOPED_TRACE(interruption.altitudeSet ? "the altitude is set again" : "a sample is held back");
    DebugHelper otherHelper{};
    QuadcopterController other{&otherHelper, 0};
    auto note = [&](const RangeSample &s) { other.noteRangefinderSample(30000, s.fused, s.heldBack, s.altitudeSet); };

    note(kAltitudeSet);
    for (int i = 0; i < LANDING_DETECT_CONFIRM_SAMPLES - 1; i++) note(kFused);
    ASSERT_TRUE(other.altitudeLevelUnconfirmed());
    note(interruption);
    // One sample short of the full count again: still unconfirmed
    for (int i = 0; i < LANDING_DETECT_CONFIRM_SAMPLES - 1; i++) {
      note(kFused);
      ASSERT_TRUE(other.altitudeLevelUnconfirmed()) << "after " << (i + 1) << " samples";
    }
    note(kFused);
    EXPECT_FALSE(other.altitudeLevelUnconfirmed());
  }
}

TEST_F(AltitudeHoldControllerTests, OnlyASetAltitudeNeedsConfirming)
{
  // (a) Samples that are fused, refused or held back do not put the altitude
  // in doubt
  for (const RangeSample &s : {kFused, kRefused, kHeldBack}) {
    controller.noteRangefinderSample(30000, s.fused, s.heldBack, s.altitudeSet);
    EXPECT_FALSE(controller.altitudeLevelUnconfirmed());
  }

  // (b) A sample that was held back holds the detector off for its own time,
  // exactly as holdOffLandingDetection() does, and no longer
  DebugHelper otherHelper{};
  QuadcopterController other{&otherHelper, 0};
  other.setArmed(true);
  auto updateOther = [&](double throttle, unsigned long nowMicros) {
    return other.calculateOutputs(config, imu, sticks(throttle), nowMicros, false, FlightModeAltitudeHold);
  };
  imu.altitudeMeters = 1.5;
  updateOther(255.0, 10000);
  updateOther(127.5, 20000);
  imu.altitudeMeters = 0.20;
  const unsigned long eventMicros = 30000;
  other.noteRangefinderSample(eventMicros, false, true, false);
  unsigned long timeMicros = eventMicros;
  for (; timeMicros <= eventMicros + kHeldBackMicros + kDetectMicros - kTickMicros; timeMicros += kTickMicros) {
    updateOther(0.0, timeMicros);
    ASSERT_EQ(other.verticalState(), VerticalState::Airborne) << "at " << timeMicros << " us";
  }
  for (; timeMicros <= eventMicros + kHeldBackMicros + kDetectMicros + 3 * kTickMicros; timeMicros += kTickMicros) {
    updateOther(0.0, timeMicros);
  }
  EXPECT_EQ(other.verticalState(), VerticalState::Landed);

  // (c) Samples that are fused without the altitude having been set change
  // nothing at all: the landing is detected as without them
  DebugHelper thirdHelper{};
  QuadcopterController third{&thirdHelper, 0};
  third.setArmed(true);
  auto updateThird = [&](double throttle, unsigned long nowMicros) {
    return third.calculateOutputs(config, imu, sticks(throttle), nowMicros, false, FlightModeAltitudeHold);
  };
  imu.altitudeMeters = 1.5;
  updateThird(255.0, 10000);
  updateThird(127.5, 20000);
  imu.altitudeMeters = 0.20;
  timeMicros = 30000;
  for (; timeMicros <= 30000 + kDetectMicros - kTickMicros; timeMicros += kTickMicros) {
    third.noteRangefinderSample(timeMicros, true, false, false);
    updateThird(0.0, timeMicros);
    ASSERT_EQ(third.verticalState(), VerticalState::Airborne) << "at " << timeMicros << " us";
  }
  for (; timeMicros <= 30000 + kDetectMicros + 3 * kTickMicros; timeMicros += kTickMicros) {
    third.noteRangefinderSample(timeMicros, true, false, false);
    updateThird(0.0, timeMicros);
  }
  EXPECT_EQ(third.verticalState(), VerticalState::Landed);
}

TEST_F(AltitudeHoldControllerTests, WhatBecameOfASampleIsReadInOrderSetThenHeldBackThenFused)
{
  // A set altitude goes before everything else that is reported with it
  controller.noteRangefinderSample(30000, true, true, true);
  ASSERT_TRUE(controller.altitudeLevelUnconfirmed());

  // "Held back" goes before "fused": with one sample to go, a sample reported
  // as both starts the count over instead of completing it
  for (int i = 0; i < LANDING_DETECT_CONFIRM_SAMPLES - 1; i++) controller.noteRangefinderSample(30000, true, false, false);
  controller.noteRangefinderSample(30000, true, true, false);
  EXPECT_TRUE(controller.altitudeLevelUnconfirmed());
  for (int i = 0; i < LANDING_DETECT_CONFIRM_SAMPLES - 1; i++) controller.noteRangefinderSample(30000, true, false, false);
  EXPECT_TRUE(controller.altitudeLevelUnconfirmed());
  controller.noteRangefinderSample(30000, true, false, false);
  EXPECT_FALSE(controller.altitudeLevelUnconfirmed());
}

TEST_F(AltitudeHoldControllerTests, ArmingAndDisarmingDoNotConfirmAnAltitudeThatWasSet)
{
  // It describes the altitude estimate, not the flight
  controller.noteRangefinderSample(30000, true, false, true);
  controller.setArmed(false);
  EXPECT_TRUE(controller.altitudeLevelUnconfirmed());
  controller.setArmed(true);
  EXPECT_TRUE(controller.altitudeLevelUnconfirmed());

  imu.altitudeMeters = 1.5;
  update(255.0, 10000);
  update(127.5, 20000);
  imu.altitudeMeters = 0.20;
  for (unsigned long timeMicros = 30000; timeMicros <= 30000 + kHoldoffMicros + 4 * kDetectMicros; timeMicros += kTickMicros) {
    update(0.0, timeMicros);
    ASSERT_EQ(controller.verticalState(), VerticalState::Airborne) << "at " << timeMicros << " us";
  }
}

// The app is told when the landing detector is not counting
// (AltitudeHoldFlagLandingDetectionOff), so that a motor stop that does not
// come after a touchdown has its explanation on the screen
TEST_F(AltitudeHoldControllerTests, WhetherLandingDetectionIsHeldOffCanBeReadForTelemetry)
{
  EXPECT_FALSE(controller.landingDetectionHeldOff(0));
  EXPECT_FALSE(controller.landingDetectionHeldOff(5000000));

  // A hold-off: for its time - not after it, and not at a time before it
  // began (the microsecond clock has wrapped)
  const unsigned long startMicros = 1000000;
  controller.holdOffLandingDetection(startMicros, LANDING_DETECT_HOLDOFF_HELD_BACK_SECONDS);
  EXPECT_TRUE(controller.landingDetectionHeldOff(startMicros));
  EXPECT_TRUE(controller.landingDetectionHeldOff(startMicros + kHeldBackMicros - kTickMicros));
  EXPECT_FALSE(controller.landingDetectionHeldOff(startMicros + kHeldBackMicros + kTickMicros));
  EXPECT_FALSE(controller.landingDetectionHeldOff(startMicros - kTickMicros));

  // An altitude that was set: for as long as it is unconfirmed, whatever the
  // time, and once it is confirmed for the rest of the hold-off
  const unsigned long setMicros = 4000000;
  controller.noteRangefinderSample(setMicros, true, false, true);
  EXPECT_TRUE(controller.landingDetectionHeldOff(setMicros + 100 * kHoldoffMicros));
  EXPECT_TRUE(controller.landingDetectionHeldOff(setMicros - kTickMicros));
  for (int i = 0; i < LANDING_DETECT_CONFIRM_SAMPLES; i++) controller.noteRangefinderSample(setMicros, true, false, false);
  ASSERT_FALSE(controller.altitudeLevelUnconfirmed());
  EXPECT_TRUE(controller.landingDetectionHeldOff(setMicros + kHoldoffMicros - kTickMicros));
  EXPECT_FALSE(controller.landingDetectionHeldOff(setMicros + kHoldoffMicros + kTickMicros));
  EXPECT_FALSE(controller.landingDetectionHeldOff(setMicros - kTickMicros));
}

// noteRangefinderSample() is called in every flight mode, and what it notes
// is a fact about the altitude estimate: flying Stabilize, the handover into
// an assisted mode and the way back leave it alone
TEST_F(AltitudeHoldControllerTests, TheUnconfirmedLevelOutlivesStabilizeAndModeChanges)
{
  imu.altitudeMeters = 1.5;
  unsigned long timeMicros = 10000;
  update(160.0, timeMicros, FlightModeStabilize);
  controller.noteRangefinderSample(timeMicros, true, false, true);
  for (int i = 0; i < 200; i++) {
    timeMicros += kTickMicros;
    update(160.0, timeMicros, FlightModeStabilize);
    ASSERT_TRUE(controller.altitudeLevelUnconfirmed()) << "Stabilize cycle " << i;
  }

  timeMicros += kTickMicros;
  update(127.5, timeMicros, FlightModeAltitudeHold);  // (an airborne handover)
  ASSERT_EQ(controller.verticalState(), VerticalState::Airborne);
  EXPECT_TRUE(controller.altitudeLevelUnconfirmed());
  for (int i = 0; i < 20; i++) {
    timeMicros += kTickMicros;
    update(127.5, timeMicros, FlightModeAltitudeHold);
  }
  EXPECT_TRUE(controller.altitudeLevelUnconfirmed());

  timeMicros += kTickMicros;
  update(160.0, timeMicros, FlightModeStabilize);
  EXPECT_TRUE(controller.altitudeLevelUnconfirmed());
}

// "A sample that the filter refused changes nothing": it does not confirm
// (tested above), and it does not start the count over either
TEST_F(AltitudeHoldControllerTests, ASampleTheFilterRefusedDoesNotStartTheConfirmationOver)
{
  auto note = [&](const RangeSample &s) { controller.noteRangefinderSample(30000, s.fused, s.heldBack, s.altitudeSet); };
  note(kAltitudeSet);
  for (int i = 0; i < LANDING_DETECT_CONFIRM_SAMPLES - 1; i++) note(kFused);
  note(kRefused);
  ASSERT_TRUE(controller.altitudeLevelUnconfirmed());
  note(kFused);
  EXPECT_FALSE(controller.altitudeLevelUnconfirmed());
}

// A hold-off is a fact about the altitude estimate as well: resetting the
// controller, which arming and disarming do, does not end it
TEST_F(AltitudeHoldControllerTests, ResettingTheControllerLeavesARunningHoldOffRunning)
{
  const unsigned long startMicros = 1000000;
  controller.holdOffLandingDetection(startMicros, LANDING_DETECT_HOLDOFF_SECONDS);
  controller.reset();
  EXPECT_TRUE(controller.landingDetectionHeldOff(startMicros + kHoldoffMicros - kTickMicros));
  controller.setArmed(false);
  controller.setArmed(true);
  EXPECT_TRUE(controller.landingDetectionHeldOff(startMicros + kHoldoffMicros - kTickMicros));
  EXPECT_FALSE(controller.landingDetectionHeldOff(startMicros + kHoldoffMicros + kTickMicros));

  // ... and so the landing that follows is detected only after it
  imu.altitudeMeters = 1.5;
  update(255.0, startMicros, FlightModeAltitudeHold);
  update(127.5, startMicros + kTickMicros, FlightModeAltitudeHold);
  ASSERT_EQ(controller.verticalState(), VerticalState::Airborne);
  imu.altitudeMeters = 0.20;
  unsigned long timeMicros = startMicros + 2 * kTickMicros;
  for (; timeMicros <= startMicros + kHoldoffMicros + kDetectMicros - kTickMicros; timeMicros += kTickMicros) {
    update(0.0, timeMicros);
    ASSERT_EQ(controller.verticalState(), VerticalState::Airborne) << "at " << timeMicros << " us";
  }
  for (; timeMicros <= startMicros + kHoldoffMicros + kDetectMicros + 3 * kTickMicros; timeMicros += kTickMicros) {
    update(0.0, timeMicros);
  }
  EXPECT_EQ(controller.verticalState(), VerticalState::Landed);
}

// Every altitude that is set starts the hold-off time again: one that follows
// a confirmed one, and one that comes while the one before it is still
// unconfirmed
TEST_F(AltitudeHoldControllerTests, AnAltitudeThatIsSetAgainStartsTheHoldOffTimeAgain)
{
  for (const bool firstConfirmed : {true, false}) {
    SCOPED_TRACE(firstConfirmed ? "the first one confirmed" : "the first one still unconfirmed");
    DebugHelper otherHelper{};
    QuadcopterController other{&otherHelper, 0};
    const unsigned long firstMicros = 1000000, secondMicros = firstMicros + 2000000;
    ASSERT_LT(secondMicros, firstMicros + kHoldoffMicros);
    other.noteRangefinderSample(firstMicros, true, false, true);
    for (int i = 0; firstConfirmed && i < LANDING_DETECT_CONFIRM_SAMPLES; i++) {
      other.noteRangefinderSample(firstMicros + 100000, true, false, false);
    }
    ASSERT_EQ(other.altitudeLevelUnconfirmed(), !firstConfirmed);

    other.noteRangefinderSample(secondMicros, true, false, true);
    for (int i = 1; i <= LANDING_DETECT_CONFIRM_SAMPLES; i++) {
      other.noteRangefinderSample(secondMicros + (unsigned long)i * 8000, true, false, false);  // within 0.4 s
    }
    ASSERT_FALSE(other.altitudeLevelUnconfirmed());
    // (the first hold-off would have been over 2.5 s after the first one)
    EXPECT_TRUE(other.landingDetectionHeldOff(firstMicros + kHoldoffMicros + kTickMicros));
    EXPECT_TRUE(other.landingDetectionHeldOff(secondMicros + kHoldoffMicros - kTickMicros));
    EXPECT_FALSE(other.landingDetectionHeldOff(secondMicros + kHoldoffMicros + kTickMicros));
  }
}

// While the landing detector is held off the vehicle may be standing on the
// ground without the controller knowing it, so what the rate integrator holds
// is not learned as the hover throttle. The motor outputs do not depend on
// it: the integrator keeps what the feedforward would have taken over.
TEST_F(AltitudeHoldControllerTests, TheHoverThrottleIsNotLearnedWhileLandingDetectionIsHeldOff)
{
  config.altitudeRateGains = {.kP = 20.0, .kI = 10.0, .kD = 0.0};
  DebugHelper otherHelper{};
  QuadcopterController heldOff{&otherHelper, 0};
  heldOff.setArmed(true);
  auto both = [&](double throttle, unsigned long timeMicros) {
    const auto a = controller.calculateOutputs(config, imu, sticks(throttle), timeMicros, false, FlightModeAltitudeHold);
    const auto b = heldOff.calculateOutputs(config, imu, sticks(throttle), timeMicros, false, FlightModeAltitudeHold);
    return std::make_pair(averageThrottleByte(a), averageThrottleByte(b));
  };

  imu.altitudeMeters = 1.5;
  both(255.0, 10000);
  both(127.5, 20000);
  ASSERT_EQ(heldOff.verticalState(), VerticalState::Airborne);
  const double hoverBefore = controller.hoverThrottle();
  ASSERT_EQ(heldOff.hoverThrottle(), hoverBefore);

  // Holding altitude with the stick centred, sinking a little all the time:
  // the hover throttle is too low, the integrator makes up for it
  heldOff.noteRangefinderSample(20000, true, false, true);
  imu.verticalVelocityMetersPerSec = -0.05;
  unsigned long timeMicros = 30000;
  for (; timeMicros <= 30000 + 3000000; timeMicros += kTickMicros) {
    const auto throttles = both(127.5, timeMicros);
    ASSERT_NEAR(throttles.first, throttles.second, 1e-6) << "at " << timeMicros << " us";
  }
  EXPECT_GT(controller.hoverThrottle(), hoverBefore + 0.1);
  EXPECT_EQ(heldOff.hoverThrottle(), hoverBefore);

  // Once the level is confirmed and the hold-off time is over, it is learned
  for (int i = 0; i < LANDING_DETECT_CONFIRM_SAMPLES; i++) heldOff.noteRangefinderSample(timeMicros, true, false, false);
  ASSERT_FALSE(heldOff.landingDetectionHeldOff(timeMicros));
  for (const unsigned long endMicros = timeMicros + 1000000; timeMicros <= endMicros; timeMicros += kTickMicros) {
    const auto throttles = both(127.5, timeMicros);
    ASSERT_NEAR(throttles.first, throttles.second, 1e-6) << "at " << timeMicros << " us";
  }
  EXPECT_GT(heldOff.hoverThrottle(), hoverBefore + 0.1);

  // A hold-off for a time alone (a sample that was held back) does the same,
  // for its time
  const double hoverAtHoldOff = heldOff.hoverThrottle(), otherAtHoldOff = controller.hoverThrottle();
  const unsigned long holdOffMicros = timeMicros;
  heldOff.holdOffLandingDetection(holdOffMicros, LANDING_DETECT_HOLDOFF_HELD_BACK_SECONDS);
  for (; timeMicros < holdOffMicros + kHeldBackMicros - kTickMicros; timeMicros += kTickMicros) {
    const auto throttles = both(127.5, timeMicros);
    ASSERT_NEAR(throttles.first, throttles.second, 1e-6) << "at " << timeMicros << " us";
  }
  EXPECT_EQ(heldOff.hoverThrottle(), hoverAtHoldOff);
  EXPECT_GT(controller.hoverThrottle(), otherAtHoldOff + 0.01);
  for (const unsigned long endMicros = timeMicros + 1000000; timeMicros <= endMicros; timeMicros += kTickMicros) {
    both(127.5, timeMicros);
  }
  EXPECT_GT(heldOff.hoverThrottle(), hoverAtHoldOff + 0.01);
}
