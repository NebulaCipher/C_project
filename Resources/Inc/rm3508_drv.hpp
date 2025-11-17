#ifndef RM3508_DRV_HPP_
#define RM3508_DRV_HPP_

#include "can.h"
#include "pid.hpp"
#include <cstdint>

namespace hello_world {
namespace drivers {

class RM3508Drv {
public:
  RM3508Drv(CAN_HandleTypeDef *hcan, uint16_t can_id);
  void enable(bool en);
  bool isEnabled() const;

  // set target speed in RPM (signed)
  void setTargetSpeedRPM(double rpm);

  // periodic update: reads feedback, runs velocity PID -> send current
  void update(double dt, bool emergency_stop = false);

  // feedback access
  double getSpeedRPM() const;
  int16_t getRawAngle() const;
  int16_t getLastCurrentCmd() const;

  // PID tuning
  void setSpeedPIDGains(double kp, double ki, double kd);
  void setCurrentLimit(int16_t mA);

private:
  CAN_HandleTypeDef *hcan_;
  uint16_t can_id_;
  bool enabled_;

  int16_t last_angle_raw_;
  int16_t last_speed_raw_; // raw units, depends on encoder/timebase
  int16_t last_current_raw_;
  uint8_t temperature_;
  int16_t last_sent_current_;

  double target_rpm_;
  hello_world::control::PIDController speed_pid_;
  int16_t current_limit_mA_;

  // helper: raw speed -> rpm (assumption: motor feedback speed unit -> rpm)
  double rawSpeedToRPM(int16_t raw) const;
};

} // namespace drivers
} // namespace hello_world

#endif // RM3508_DRV_HPP_
