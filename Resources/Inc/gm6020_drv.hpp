#ifndef GM6020_DRV_HPP_
#define GM6020_DRV_HPP_

#include "can.h"
#include "pid.hpp"
#include <cstdint>

namespace hello_world {
namespace drivers {

class GM6020Drv {
public:
  GM6020Drv(CAN_HandleTypeDef *hcan, uint16_t can_id);
  void enable(bool en);
  bool isEnabled() const;

  // set desired steering angle in degrees (-180 .. +180)
  void setTargetAngleDeg(double deg);

  // call periodically (e.g., 1 kHz or main loop) with dt seconds
  // reads feedback from CAN (via HW_CAN_GetLastFeedback) and executes PID -> current command
  void update(double dt, bool emergency_stop = false);

  // read last raw feedback (encoder 0..8191)
  int16_t getRawAngle() const;
  double getAngleDeg() const;
  int16_t getLastCurrentCmd() const;

  // PID tuning helpers
  void setPositionPIDGains(double kp, double ki, double kd);
  void setCurrentLimit(int16_t mA);

private:
  CAN_HandleTypeDef *hcan_;
  uint16_t can_id_;
  bool enabled_;
  int16_t last_angle_raw_;
  int16_t last_speed_raw_;
  int16_t last_current_raw_;
  uint8_t temperature_;
  int16_t last_sent_current_; // command sent to motor (unit: protocol units)

  double target_angle_deg_;
  hello_world::control::PIDController pos_pid_;
  int16_t current_limit_mA_;

  // convert raw encoder (0..8191) -> degrees (-180..+180)
  double rawToDeg(int16_t raw) const;
  int16_t degToRaw(double deg) const;
};

} // namespace drivers
} // namespace hello_world

#endif // GM6020_DRV_HPP_
