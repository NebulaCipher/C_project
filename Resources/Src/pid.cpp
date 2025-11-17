#include "pid.hpp"
#include <algorithm>
#include <cmath>

using namespace hello_world::control;

PIDController::PIDController(double kp, double ki, double kd)
    : kp_(kp), ki_(ki), kd_(kd), integrator_(0.0), last_error_(0.0),
      out_min_(-1e9), out_max_(1e9), int_min_(-1e9), int_max_(1e9),
      first_run_(true) {}

void PIDController::setGains(double kp, double ki, double kd) {
  kp_ = kp; ki_ = ki; kd_ = kd;
}

void PIDController::setOutputLimits(double min_out, double max_out) {
  out_min_ = min_out; out_max_ = max_out;
}

void PIDController::setIntegralLimits(double min_int, double max_int) {
  int_min_ = min_int; int_max_ = max_int;
}

void PIDController::reset() {
  integrator_ = 0.0;
  last_error_ = 0.0;
  first_run_ = true;
}

double PIDController::calc(double target, double measurement, double dt) {
  double error = target - measurement;
  return calcError(error, dt);
}

double PIDController::calcError(double error, double dt) {
  if (dt <= 0.0) return 0.0;

  // Proportional
  double p = kp_ * error;

  // Integral (trapezoidal integration)
  integrator_ += 0.5 * (error + last_error_) * dt * ki_;
  // anti-windup via integral clamping
  integrator_ = std::clamp(integrator_, int_min_, int_max_);

  // Derivative
  double derivative = 0.0;
  if (first_run_) {
    derivative = 0.0;
    first_run_ = false;
  } else {
    derivative = (error - last_error_) / dt;
  }
  double d = kd_ * derivative;

  // combine
  double out = p + integrator_ + d;
  // clamp output
  out = std::clamp(out, out_min_, out_max_);

  last_error_ = error;
  return out;
}
