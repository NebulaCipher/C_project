#include "rm3508_drv.hpp"
#include "HW_can.hpp"
#include "can.h"
#include <cmath>
#include <algorithm>

using namespace hello_world::drivers;
using namespace hello_world::control;

RM3508Drv::RM3508Drv(CAN_HandleTypeDef *hcan, uint16_t can_id)
    : hcan_(hcan), can_id_(can_id), enabled_(false),
      last_angle_raw_(0), last_speed_raw_(0), last_current_raw_(0),
      temperature_(0), last_sent_current_(0),
      target_rpm_(0.0), speed_pid_(0.0, 0.0, 0.0), current_limit_mA_(20000) {
  // 默认 limit 20A
  speed_pid_.setOutputLimits(-current_limit_mA_, current_limit_mA_);
  speed_pid_.setIntegralLimits(-current_limit_mA_, current_limit_mA_);
}

void RM3508Drv::enable(bool en) {
  enabled_ = en;
  if (!enabled_) {
    sendMotorCurrent(hcan_, can_id_, 0);
    last_sent_current_ = 0;
  }
  speed_pid_.reset();
}

bool RM3508Drv::isEnabled() const { return enabled_; }

void RM3508Drv::setTargetSpeedRPM(double rpm) { target_rpm_ = rpm; }

void RM3508Drv::update(double dt, bool emergency_stop) {
  MotorFeed mf;
  if (HW_CAN_GetLastFeedback(can_id_, mf)) {
    last_angle_raw_ = mf.angle;
    last_speed_raw_ = mf.speed;
    last_current_raw_ = mf.current;
    temperature_ = mf.temp;
  }

  if (emergency_stop || !enabled_) {
    sendMotorCurrent(hcan_, can_id_, 0);
    last_sent_current_ = 0;
    return;
  }

  double cur_rpm = rawSpeedToRPM(last_speed_raw_);

  double cur_cmd = speed_pid_.calc(target_rpm_, cur_rpm, dt);
  // saturate
  if (std::abs(cur_cmd) > current_limit_mA_) {
    cur_cmd = (cur_cmd > 0) ? current_limit_mA_ : -current_limit_mA_;
  }
  int16_t cur_cmd_i16 = static_cast<int16_t>(std::round(cur_cmd));
  sendMotorCurrent(hcan_, can_id_, cur_cmd_i16);
  last_sent_current_ = cur_cmd_i16;
}

double RM3508Drv::getSpeedRPM() const {
  return rawSpeedToRPM(last_speed_raw_);
}

int16_t RM3508Drv::getRawAngle() const { return last_angle_raw_; }
int16_t RM3508Drv::getLastCurrentCmd() const { return last_sent_current_; }

void RM3508Drv::setSpeedPIDGains(double kp, double ki, double kd) {
  speed_pid_.setGains(kp, ki, kd);
}
void RM3508Drv::setCurrentLimit(int16_t mA) {
  current_limit_mA_ = mA;
  speed_pid_.setOutputLimits(-current_limit_mA_, current_limit_mA_);
  speed_pid_.setIntegralLimits(-current_limit_mA_, current_limit_mA_);
}

double RM3508Drv::rawSpeedToRPM(int16_t raw) const {
  // 注意：不同固件 speed raw 单位不同。这里作常见近似映射：
  // 假设电机固件直接返回 rpm（有些返回 0.01rpm 或 encoder ticks per 100ms）
  // 如果你的固件返回的不是 rpm，请替换这里的转换公式。
  return static_cast<double>(raw);
}
