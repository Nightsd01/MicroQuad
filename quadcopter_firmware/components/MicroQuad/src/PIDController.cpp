#include "PIDController.h"

#include <math.h>

#include <cmath>

#define MIN(x, y) (x < y ? x : y)
#define MAX(x, y) (x > y ? x : y)

PIDController::PIDController(DebugHelper *helper)
{
  _helper = helper;
  reset();
}

void PIDController::reset()
{
  _firstRun = true;
  _integral = 0.0;
  _previousError = 0.0;
  _previousTimeSeconds = 0.0;
}

void PIDController::primeIntegral(double integral)
{
  _integral = MIN(MAX(integral, -INTEGRAL_MAX), INTEGRAL_MAX);
}

double PIDController::computeOutput(const gains_t &gains, double current, double set, double timeSeconds)
{
  const bool firstRun = _firstRun;
  double deltaTimeSeconds = firstRun ? 0.0 : timeSeconds - _previousTimeSeconds;
  if (!std::isfinite(deltaTimeSeconds) || deltaTimeSeconds <= 0.0) {
    // Duplicate timestamps, timer wrap, or invalid input must not integrate
    // backwards or divide the derivative by zero.
    deltaTimeSeconds = 0.0;
  }
  _previousTimeSeconds = timeSeconds;
  _firstRun = false;
  const double error = set - current;

  _integral += error * deltaTimeSeconds;
  _integral = MIN(_integral, INTEGRAL_MAX);
  _integral = MAX(_integral, -INTEGRAL_MAX);

  // There is no previous sample to difference against on the first call after
  // a reset. Suppress that derivative instead of treating the reset value as a
  // real sample and producing a one-cycle output spike.
  const double derivative = (firstRun || deltaTimeSeconds == 0.0) ? 0.0 : (error - _previousError) / deltaTimeSeconds;
  _previousError = error;

  return (gains.kP * error) + (gains.kI * _integral) + (gains.kD * derivative);
}
