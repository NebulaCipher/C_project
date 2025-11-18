/**
 *******************************************************************************
 * @file      : main_task.cpp
 * @brief     : 主控制任务（含分离/跟随/小陀螺模式实现骨架）
 *******************************************************************************
 */

#include "main_task.hpp"
#include "system_user.hpp"

#include "DT7.hpp"
#include "HW_can.hpp"
#include "dm4310_drv.hpp"
#include "iwdg.h"
#include "math.h"

#include "gm6020_drv.hpp"
#include "rm3508_drv.hpp"
#include "pid.hpp"
#include "imu_task.hpp" // 假定你的 imu_task 提供 ImuIsCalibrated(), ImuGetYawDeg(), ImuGetPitchDeg()

#include <cstring>

using namespace hello_world::drivers;

// === 配置与常量（请按实际硬件改） ===
// timer（htim6） 的周期决定控制周期 dt，假设 htim6 每 10 ms 呼叫一次 MainTask（你需要确认）
#define CONTROL_DT_SEC (0.01f) // 10 ms 控制周期。若你的定时器频率不同，请修改。

// CAN ID 占位（请替换为实际电机 ID）
constexpr uint16_t CAN_ID_STEERING = 0x201;   // GM6020 舵向电机 ID（示例）
constexpr uint16_t CAN_ID_DRIVE_L  = 0x202;   // 左驱动轮（RM3508）
constexpr uint16_t CAN_ID_DRIVE_R  = 0x203;   // 右驱动轮（RM3508）

// 驱动对象（文件顶部静态或全局）
static GM6020Drv *g_steering = nullptr;
static RM3508Drv *g_drive_l = nullptr;
static RM3508Drv *g_drive_r = nullptr;

// 远控器对象（DT7）
namespace remote_control = hello_world::devices::remote_control;
static const uint8_t kRxBufLen = remote_control::kRcRxDataLen;
static uint8_t rx_buf[kRxBufLen];
static remote_control::DT7 *rc_ptr = nullptr;

// 任务计数
uint32_t tick = 0;

// 模式枚举
enum class ControlMode { SEPARATION = 0, FOLLOW = 1, SPINNING = 2 };
static ControlMode current_mode = ControlMode::SEPARATION;

// Yaw 无缝累计（处理 -180..180 到连续角）
static double imu_yaw_unwrapped = 0.0;
static double imu_yaw_prev = 0.0;
static bool imu_first = true;

// 安全/状态标志
static bool imu_ready = false;
static bool emergency_stop = false;

// 控制命令（由遥控器映射）
struct ChassisCmd {
  double vx;   // 前向速度 (m/s) 或 RPM 映射，按你系统选单位
  double vy;   // 侧向速度 (m/s)
  double wz;   // 角速度 (deg/s) 或 rad/s
} chassis_cmd;

// =============== 工具函数 ===============

// 将角度归一化到 (-180,180]
static inline double NormalizeAngleDeg(double a) {
  while (a > 180.0) a -= 360.0;
  while (a <= -180.0) a += 360.0;
  return a;
}

// 更新 imu_yaw_unwrapped，输入 imu_yaw_raw 单位 degree (-180..180]
static void UpdateUnwrappedYaw(double imu_yaw_raw_deg) {
  if (imu_first) {
    imu_yaw_unwrapped = imu_yaw_raw_deg;
    imu_yaw_prev = imu_yaw_raw_deg;
    imu_first = false;
    return;
  }
  double delta = imu_yaw_raw_deg - imu_yaw_prev;
  // 处理 wrap-around
  if (delta > 180.0) delta -= 360.0;
  if (delta < -180.0) delta += 360.0;
  imu_yaw_unwrapped += delta;
  imu_yaw_prev = imu_yaw_raw_deg;
}

// 简单的舵轮 / 底盘运动学占位函数（你必须按实际几何替换）
// 输入：期望 chassis vx, vy, wz -> 输出：每侧轮子目标 rpm / steering angle
// 这里我们用一个非常简化的差速+单舵向模型：
//  - steering motor 负责偏航角（舵向）
//  - 左/右驱动轮负责前进速度（相同 rpm）并通过差速产生旋转分量
// 真实四舵轮/舵轮机器人请替换为你的运动学
static void KinematicsSimple(double vx, double vy, double wz,
                             double &steer_angle_deg, double &left_rpm, double &right_rpm) {
  // 参数占位
  constexpr double max_rpm = 2000.0;
  constexpr double speed_to_rpm = 1000.0; // 映射比例：1(m/s) -> 1000 rpm (示例)
  constexpr double wz_to_steer_deg = 30.0; // 角速度到舵角映射（示例）

  steer_angle_deg = wz * wz_to_steer_deg; // 简单映射
  left_rpm  = vx * speed_to_rpm - wz * 10.0; // 差速示例
  right_rpm = vx * speed_to_rpm + wz * 10.0;

  // 限幅
  if (left_rpm > max_rpm) left_rpm = max_rpm;
  if (left_rpm < -max_rpm) left_rpm = -max_rpm;
  if (right_rpm > max_rpm) right_rpm = max_rpm;
  if (right_rpm < -max_rpm) right_rpm = -max_rpm;
}

// 根据遥控器输入生成底盘速度指令（示例映射）
static void MapRcToChassisCmd(const remote_control::DT7 &rc, ChassisCmd &out) {
  // 假设 rc.rc_lv (左摇杆纵) -> 线速度，rc.rc_rh (右摇杆横) -> 角速度
  const double vmax = 1.0;    // m/s 最大前进速度（示例）
  const double wmax = 90.0;   // deg/s 最大角速度（示例）
  out.vx = rc.rc_lv() * vmax;
  out.vy = rc.rc_lh() * vmax; // 若你支持侧向
  out.wz = rc.rc_rh() * wmax;
}

// 根据开关选择控制模式。DT7 中的开关编码需与你实际遥控器一致
static ControlMode MapSwitchToMode(const remote_control::DT7 &rc) {
  // 假设 rc.rc_r_switch 的值 0/1/2 对应三模式 （请验证）
  if (rc.rc_r_switch() == 0) return ControlMode::SEPARATION;
  if (rc.rc_r_switch() == 1) return ControlMode::FOLLOW;
  return ControlMode::SPINNING;
}

// 检查并更新急停/安全逻辑
static void SafetyCheck() {
    if (!rc_ptr) return;

    emergency_stop = false;  // DT7 目前没有急停功能

    imu_ready = true;        // 没有 ImuIsCalibrated，默认 ready
}

// =============== 初始化函数 ===============

void RobotInit(void) {
  // 建立远控对象
  rc_ptr = new remote_control::DT7();

  // 初始化驱动对象（请把 CAN ID 更换为你的真实 ID）
  g_steering = new GM6020Drv(&hcan1, CAN_ID_STEERING);
  g_drive_l  = new RM3508Drv(&hcan1, CAN_ID_DRIVE_L);
  g_drive_r  = new RM3508Drv(&hcan1, CAN_ID_DRIVE_R);

  // 默认 PID 参数（保守值，实际需台上调参）
  g_steering->setPositionPIDGains(8.0, 0.0, 0.5); // 位置 PID
  g_steering->setCurrentLimit(8000); // 8A 示例

  g_drive_l->setSpeedPIDGains(0.5, 0.1, 0.0);
  g_drive_l->setCurrentLimit(15000);
  g_drive_r->setSpeedPIDGains(0.5, 0.1, 0.0);
  g_drive_r->setCurrentLimit(15000);
}

void MainInit(void) {
  RobotInit();

  // CAN init (保留你原来逻辑)
  CanFilter_Init(&hcan1);
  HAL_CAN_Start(&hcan1);
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

  CanFilter_Init(&hcan2);
  HAL_CAN_Start(&hcan2);
  HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);

  // 遥控接收 (DMA)
  HAL_UARTEx_ReceiveToIdle_DMA(&huart3, rx_buf, kRxBufLen);

  // TIM 启动（确保 htim6 已配置为 CONTROL_DT_SEC）
  HAL_TIM_Base_Start_IT(&htim6);
}

// =============== 主周期控制 ===============
void ControlLoopOnce(double dt) {
  tick++;

  // --- IMU 更新 ---
  ImuUpdate();

  // IMU yaw/pitch 从 rad 转成 deg
  double imu_yaw_deg   = euler_angles[0] * 180.0 / M_PI;
  double imu_pitch_deg = euler_angles[1] * 180.0 / M_PI;

  // IMU “准备好”
  static bool imu_initialized_once = false;
  imu_ready = true;
  if (!imu_initialized_once) {
    imu_initialized_once = true;
  }

  // 安全检查
  SafetyCheck();

  if (emergency_stop || !imu_ready) {
    g_steering->enable(false);
    g_drive_l->enable(false);
    g_drive_r->enable(false);
    return;
  }

  // 驱动器使能
  g_steering->enable(true);
  g_drive_l->enable(true);
  g_drive_r->enable(true);

  // pitch 保护
  const double pitch_limit_deg = 45.0;
  if (imu_pitch_deg > pitch_limit_deg || imu_pitch_deg < -pitch_limit_deg) {
    g_steering->enable(false);
    g_drive_l->enable(false);
    g_drive_r->enable(false);
    return;
  }

  // --- yaw unwrapped ---
  UpdateUnwrappedYaw(imu_yaw_deg);

  // 读取遥控器速度
  MapRcToChassisCmd(*rc_ptr, chassis_cmd);

  // 模式切换
  ControlMode mode = MapSwitchToMode(*rc_ptr);
  current_mode = mode;

  double steer_angle_cmd = 0;
  double left_rpm_cmd = 0, right_rpm_cmd = 0;

  switch (mode) {
    case ControlMode::SEPARATION: {
      KinematicsSimple(chassis_cmd.vx, chassis_cmd.vy, chassis_cmd.wz,
                       steer_angle_cmd, left_rpm_cmd, right_rpm_cmd);
      break;
    }
    case ControlMode::FOLLOW: {
      // 简化 yaw 对齐
      double desired_yaw = imu_yaw_unwrapped;
      double yaw_error = NormalizeAngleDeg(desired_yaw - imu_yaw_unwrapped);
      double wz_adjust = chassis_cmd.wz - yaw_error * 0.1;
      KinematicsSimple(chassis_cmd.vx, chassis_cmd.vy, wz_adjust,
                       steer_angle_cmd, left_rpm_cmd, right_rpm_cmd);
      break;
    }
    case ControlMode::SPINNING: {
      const double spin_wz = 60.0;
      double wz_total = chassis_cmd.wz;
      if (fabs(wz_total) < 1e-3) wz_total = spin_wz;
      KinematicsSimple(chassis_cmd.vx, chassis_cmd.vy, wz_total,
                       steer_angle_cmd, left_rpm_cmd, right_rpm_cmd);
      break;
    }
  }

  g_steering->setTargetAngleDeg(steer_angle_cmd);
  g_drive_l->setTargetSpeedRPM(left_rpm_cmd);
  g_drive_r->setTargetSpeedRPM(right_rpm_cmd);

  g_steering->update(dt, emergency_stop);
  g_drive_l->update(dt, emergency_stop);
  g_drive_r->update(dt, emergency_stop);
}


// =============== 定时器回调 ===============
void MainTask(void) { /* 保留旧调用（也可为空） */ }

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
  if (htim == &htim6) {
    // 建议 htim6 每 10ms 触发（与 CONTROL_DT_SEC 一致）
    ControlLoopOnce(CONTROL_DT_SEC);
  }
}

// =============== UART 回调（遥控器 RX） ===============
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
  if (huart == &huart3) {
    if (Size == remote_control::kRcRxDataLen) {
      // 刷新看门狗（确保只在收到遥控器数据时刷新，或根据系统要求放在其他安全位置）
      extern IWDG_HandleTypeDef hiwdg;
      HAL_IWDG_Refresh(&hiwdg);

      // 解码遥控器数据（内部也做了看门狗刷新）
      rc_ptr->decode(rx_buf);
    }
    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, rx_buf, kRxBufLen);
  }
}
