#ifndef PID_HPP_
#define PID_HPP_

#include <cstdint>

namespace hello_world {
namespace control {

class PIDController {
public:
  PIDController(double kp = 0.0, double ki = 0.0, double kd = 0.0);
  void setGains(double kp, double ki, double kd);
  void setOutputLimits(double min_out, double max_out);
  void setIntegralLimits(double min_int, double max_int);
  void reset();

  /**
   * @brief Calculate PID output
   * @param target    setpoint
   * @param measurement current value
   * @param dt        delta time in seconds (must > 0)
   * @return control output
   */
  double calc(double target, double measurement, double dt);

  // convenience: compute with precomputed error
  double calcError(double error, double dt);

private:
  double kp_, ki_, kd_;
  double integrator_;
  double last_error_;
  double out_min_, out_max_;
  double int_min_, int_max_;
  bool first_run_;
};

} // namespace control
} // namespace hello_world

#endif // PID_HPP_
