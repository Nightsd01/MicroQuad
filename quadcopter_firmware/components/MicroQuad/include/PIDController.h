#ifndef PIDCONTROLLER_H
#define PIDCONTROLLER_H

#include "DebugHelper.h"

#ifndef RAD_TO_DEG
#define RAD_TO_DEG 57.295779513082320876798154814105
#endif  // RAD_TO_DEG

#ifndef DEG_TO_RAD
#define DEG_TO_RAD 0.017453292519943295769236907684886
#endif  // DEG_TO_RAD

#define ERROR_LEN 11
#define INTEGRAL_MAX 10.0f

enum PIDAxis
{
  yaw,
  pitch,
  roll
};

typedef struct gains_t
{
  double kP;  // Kp
  double kI;  // Ki
  double kD;  // Kd
} gains_t;

class PIDController
{
 public:
  PIDController(DebugHelper *helper);

  double computeOutput(const gains_t &gains, double current, double set, double timeSeconds);

  // Clears integral, derivative history, and timing state. Called at every
  // liftoff so error accumulated while sitting on the ground cannot kick the
  // vehicle sideways the moment it becomes airborne.
  void reset();

  // Seeds the integral term (clamped to the usual limit). Used for bumpless
  // handover: a loop taking over an axis mid-flight can start from the output
  // the previous loop was already producing instead of snapping to zero.
  void primeIntegral(double integral);

  // Current integral accumulator. Exposed so a caller can migrate steady-state
  // effort out of the integrator and into a feedforward term.
  double integral() const { return _integral; }

 private:
  DebugHelper *_helper;
  double _previousError;
  double _integral;
  double _previousTimeSeconds;
  bool _firstRun;
};

#endif
