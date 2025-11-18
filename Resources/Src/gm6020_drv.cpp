#include "gm6020_drv.hpp"
#include "HW_can.hpp"   // for HW_CAN_GetLastFeedback, sendMotorCurrent, MotorFeed
#include <cmath>
#include <algorithm>

using namespace hello_world::drivers;
using namespace hello_world::control;

GM6020Drv::GM6020Drv(CAN_HandleTypeDef *hcan, uint16_t can_id)
    : hcan_(hcan), can_id_(can_id), enabled_(false),
      last_angle_raw_(0), last_speed_raw_(0), last_current_raw_(0),
      temperature_(0), last_sent_current_(0),
      target_angle_deg_(0.0), pos_pid_(0.0, 0.0, 0.0),
      current_limit_mA_(10000) // 默认 10A 限幅（按需调整）
{
  // PID 默认限幅
  pos_pid_.setOutputLimits(-current_limit_mA_, current_limit_mA_);
  pos_pid_.setIntegralLimits(-current_limit_mA_, current_limit_mA_);
}

void GM6020Drv::enable(bool en) {
  enabled_ = en;
  if (!enabled_) {
    // 失能时立刻发送 0 电流保护
    sendMotorCurrent(hcan_, can_id_, 0);
    last_sent_current_ = 0;
  }
  pos_pid_.reset();
}

bool GM6020Drv::isEnabled() const { return enabled_; }

void GM6020Drv::setTargetAngleDeg(double deg) {
  // 归一化到 [0, 360)
  deg = fmod(deg, 360.0);
  if (deg < 0) {
    deg += 360.0;
  }
  target_angle_deg_ = deg;
}

void GM6020Drv::update(double dt, bool emergency_stop) {
  // read feedback
  MotorFeed mf;
  if (HW_CAN_GetLastFeedback(can_id_, mf)) {
    last_angle_raw_ = mf.angle;
    last_speed_raw_ = mf.speed;
    last_current_raw_ = mf.current;
    temperature_ = mf.temp;
  }

  if (emergency_stop || !enabled_) {
    // 立即下零命令
    sendMotorCurrent(hcan_, can_id_, 0);
    last_sent_current_ = 0;
    return;
  }

  // position control: target_angle_deg_ vs current angle
  double cur_deg = rawToDeg(last_angle_raw_); // 当前角度 [0, 360)

  // 计算最短路径误差
  double error_deg = target_angle_deg_ - cur_deg;
  if (error_deg > 180.0) {
    error_deg -= 360.0;
  } else if (error_deg < -180.0) {
    error_deg += 360.0;
  }

  // PID 计算现在基于误差，而不是绝对位置
  // 注意：PID控制器的calcError版本接受误差作为输入
  double cur_cmd = pos_pid_.calcError(error_deg, dt);

  // saturate by current limit
  if (std::abs(cur_cmd) > current_limit_mA_) {
    cur_cmd = (cur_cmd > 0) ? current_limit_mA_ : -current_limit_mA_;
  }

  int16_t cur_cmd_i16 = static_cast<int16_t>(std::round(cur_cmd));
  sendMotorCurrent(hcan_, can_id_, cur_cmd_i16);
  last_sent_current_ = cur_cmd_i16;
}

int16_t GM6020Drv::getRawAngle() const { return last_angle_raw_; }

double GM6020Drv::getAngleDeg() const { return rawToDeg(last_angle_raw_); }

int16_t GM6020Drv::getLastCurrentCmd() const { return last_sent_current_; }

void GM6020Drv::setPositionPIDGains(double kp, double ki, double kd) {
  pos_pid_.setGains(kp, ki, kd);
}

void GM6020Drv::setCurrentLimit(int16_t mA) {
  current_limit_mA_ = mA;
  pos_pid_.setOutputLimits(-current_limit_mA_, current_limit_mA_);
  pos_pid_.setIntegralLimits(-current_limit_mA_, current_limit_mA_);
}

double GM6020Drv::rawToDeg(int16_t raw) const {
  // 编码器范围 0..8191 映射到 0..360.
  const double counts = 8192.0;
  double deg = (static_cast<double>(raw) / counts) * 360.0;
  return deg;
}

int16_t GM6020Drv::degToRaw(double deg) const {
  // 归一化到 [0, 360)
  deg = fmod(deg, 360.0);
  if (deg < 0) {
    deg += 360.0;
  }
  double counts = deg / 360.0 * 8192.0;
  return static_cast<int16_t>(std::round(counts)) & 0x1FFF;
}
