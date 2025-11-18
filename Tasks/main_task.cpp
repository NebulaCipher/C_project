/**
 *******************************************************************************
 * @file      : main_task.cpp
 * @brief     : 主控制任务（含分离/跟随/小陀螺模式实现骨架）
 *******************************************************************************
 */

#include "main_task.hpp"
#include "main.h"
#include "tim.h"
#include "iwdg.h"
#include "usart.h"
#include "gpio.h"
#include "can.h"
#include "dma.h"

#include "system_user.hpp"
#include "ahrs.hpp"
#include "tick.hpp"
#include "imu_task.hpp"
#include "rm3508_drv.hpp"
#include "gm6020_drv.hpp"
#include "pid.hpp"
#include "DT7.hpp"
#include "HW_can.hpp"

#include <cmath>
#include <algorithm>
#include <array>
#include <memory>
#include <vector>
#include <numeric>

using namespace hello_world::drivers;
using namespace hello_world::control;

// === 配置与常量（请按实际硬件改） ===
// timer（htim6） 的周期决定控制周期 dt，假设 htim6 每 1 ms 呼叫一次 MainTask（你需要确认）
#define CONTROL_DT_SEC (0.001f) // 1 ms 控制周期。若你的定时器频率不同，请修改。

// === 底盘物理参数（必须按实际测量修改！） ===
#define WHEELBASE 0.384f  // 轴距 (m)，前后轮中心距
#define TRACKWIDTH 0.310f // 轮距 (m)，左右轮中心距

// CAN ID 占位（请替换为实际电机 ID）
// can1: 4个舵向电机 (GM6020)
constexpr uint16_t CAN_ID_STEER_LF = 0x1F1; // 左前
constexpr uint16_t CAN_ID_STEER_RF = 0x1F2; // 右前
constexpr uint16_t CAN_ID_STEER_LB = 0x1F3; // 左后
constexpr uint16_t CAN_ID_STEER_RB = 0x1F4; // 右后

// can2: 4个驱动电机 (RM3508)
constexpr uint16_t CAN_ID_DRIVE_LF = 0x201;   // 左前
constexpr uint16_t CAN_ID_DRIVE_RF = 0x202;   // 右前
constexpr uint16_t CAN_ID_DRIVE_LB = 0x203;   // 左后
constexpr uint16_t CAN_ID_DRIVE_RB = 0x204;   // 右后

// can2: 上下板通信ID
constexpr uint16_t CAN_ID_GIMBAL_BOARD = 0x301;

constexpr uint32_t WATCHDOG_GRACE_TICKS = 1000; // 约 1s 暂停窗口

// ===== IMU 零漂累积 =====
static double imu_bias_sum_yaw_deg = 0.0;
static double imu_bias_sum_pitch_deg = 0.0;
static double imu_bias_sum_roll_deg = 0.0;
static uint32_t imu_bias_sample_count = 0;
static bool imu_bias_ready = false;
static double imu_bias_yaw_deg = 0.0;
static double imu_bias_pitch_deg = 0.0;
static double imu_bias_roll_deg = 0.0;


// 驱动对象（文件顶部静态或全局）
// 转向电机
static GM6020Drv *g_steer_lf = nullptr;
static GM6020Drv *g_steer_rf = nullptr;
static GM6020Drv *g_steer_lb = nullptr;
static GM6020Drv *g_steer_rb = nullptr;
// 驱动电机
static RM3508Drv *g_drive_lf = nullptr;
static RM3508Drv *g_drive_rf = nullptr;
static RM3508Drv *g_drive_lb = nullptr;
static RM3508Drv *g_drive_rb = nullptr;
// 跟随模式PID
static hello_world::control::PIDController *g_chassis_follow_pid = nullptr;

// 远控器对象（DT7）
namespace remote_control = hello_world::devices::remote_control;
static const uint8_t kRxBufLen = remote_control::kRcRxDataLen;
static uint8_t rx_buf[kRxBufLen];
static remote_control::DT7 *rc_ptr = nullptr;

// 上下板通信数据（云台 yaw 电机相对角）
static double g_yaw_relative_deg = 0.0;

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

// 舵轮运动学解算
// 输入: vx, vy (m/s), wz (rad/s), 云台-底盘相对角度 relative_yaw_rad
// 输出: 4个轮子的目标角度(deg)和速度(rpm)
static void SwerveKinematics(double vx, double vy, double wz, double gimbal_chassis_relative_yaw_rad,
                             double &angle_lf, double &speed_lf,
                             double &angle_rf, double &speed_rf,
                             double &angle_lb, double &speed_lb,
                             double &angle_rb, double &speed_rb)
{
    // 遥控器输入的速度指令是基于云台坐标系的，需要转换到机器人（底盘）坐标系
    // relative_yaw_rad 是 云台指向 - 底盘指向
    double vx_robot = vx * cos(gimbal_chassis_relative_yaw_rad) - vy * sin(gimbal_chassis_relative_yaw_rad);
    double vy_robot = vx * sin(gimbal_chassis_relative_yaw_rad) + vy * cos(gimbal_chassis_relative_yaw_rad);

    // 舵轮几何参数
    const double L = WHEELBASE / 2.0;
    const double W = TRACKWIDTH / 2.0;

    // 每个轮子在机器人中心坐标系下的速度分量
    double v_lf_x = vx_robot - wz * W; // 注意：这里是 W 和 L 的使用，取决于你的坐标系定义
    double v_lf_y = vy_robot + wz * L;

    double v_rf_x = vx_robot + wz * W;
    double v_rf_y = vy_robot + wz * L;

    double v_lb_x = vx_robot - wz * W;
    double v_lb_y = vy_robot - wz * L;

    double v_rb_x = vx_robot + wz * W;
    double v_rb_y = vy_robot - wz * L;

    // 计算每个轮子的速度大小和角度
    speed_lf = sqrt(v_lf_x * v_lf_x + v_lf_y * v_lf_y);
    angle_lf = atan2(v_lf_y, v_lf_x) * 180.0 / M_PI;

    speed_rf = sqrt(v_rf_x * v_rf_x + v_rf_y * v_rf_y);
    angle_rf = atan2(v_rf_y, v_rf_x) * 180.0 / M_PI;

    speed_lb = sqrt(v_lb_x * v_lb_x + v_lb_y * v_lb_y);
    angle_lb = atan2(v_lb_y, v_lb_x) * 180.0 / M_PI;

    speed_rb = sqrt(v_rb_x * v_rb_x + v_rb_y * v_rb_y);
    angle_rb = atan2(v_rb_y, v_rb_x) * 180.0 / M_PI;

    // 速度单位转换 (m/s -> rpm)
    // 轮径104mm, 减速比14:1
    constexpr double kWheelDiameter = 0.104;
    constexpr double kReductionRatio = 14.0;
    constexpr double speed_to_rpm = 60.0 / (M_PI * kWheelDiameter) * kReductionRatio;
    speed_lf *= speed_to_rpm;
    speed_rf *= speed_to_rpm;
    speed_lb *= speed_to_rpm;
    speed_rb *= speed_to_rpm;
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
  // 假设 rc.rc_r_switch 的值 1/3/2 (上/中/下) 对应三模式
  if (rc.rc_r_switch() == 1) return ControlMode::SEPARATION;
  if (rc.rc_r_switch() == 3) return ControlMode::FOLLOW;
  return ControlMode::SPINNING;
}

// 检查并更新急停/安全逻辑
static void SafetyCheck() {
    if (!rc_ptr) return;

    emergency_stop = false;  // DT7 目前没有急停功能

    imu_ready = true;        // 没有 ImuIsCalibrated，默认 ready
}

static void AccumulateImuZeroDrift(double yaw_deg, double pitch_deg, double roll_deg) {
  if (imu_bias_ready) {
    return;
  }

  imu_bias_sum_yaw_deg += yaw_deg;
  imu_bias_sum_pitch_deg += pitch_deg;
  imu_bias_sum_roll_deg += roll_deg;
  imu_bias_sample_count++;

  if (imu_bias_sample_count >= WATCHDOG_GRACE_TICKS) {
    imu_bias_yaw_deg = imu_bias_sum_yaw_deg / static_cast<double>(imu_bias_sample_count);
    imu_bias_pitch_deg = imu_bias_sum_pitch_deg / static_cast<double>(imu_bias_sample_count);
    imu_bias_roll_deg = imu_bias_sum_roll_deg / static_cast<double>(imu_bias_sample_count);
    imu_bias_ready = true;
  }
}

static void ApplyImuZeroDrift(double &yaw_deg, double &pitch_deg, double &roll_deg) {
  if (!imu_bias_ready) {
    return;
  }
  yaw_deg -= imu_bias_yaw_deg;
  pitch_deg -= imu_bias_pitch_deg;
  roll_deg -= imu_bias_roll_deg;
}

// =============== 初始化函数 ===============

void RobotInit(void) {
  // 建立远控对象
  rc_ptr = new remote_control::DT7();

  // 初始化驱动对象（请把 CAN ID 更换为你的真实 ID）
  // can1: 4个舵向电机 (GM6020)
  g_steer_lf = new GM6020Drv(&hcan1, CAN_ID_STEER_LF);
  g_steer_rf = new GM6020Drv(&hcan1, CAN_ID_STEER_RF);
  g_steer_lb = new GM6020Drv(&hcan1, CAN_ID_STEER_LB);
  g_steer_rb = new GM6020Drv(&hcan1, CAN_ID_STEER_RB);

  // can2: 4个驱动电机 (RM3508)
  g_drive_lf  = new RM3508Drv(&hcan2, CAN_ID_DRIVE_LF);
  g_drive_rf  = new RM3508Drv(&hcan2, CAN_ID_DRIVE_RF);
  g_drive_lb  = new RM3508Drv(&hcan2, CAN_ID_DRIVE_LB);
  g_drive_rb  = new RM3508Drv(&hcan2, CAN_ID_DRIVE_RB);

  // 初始化跟随PID
  g_chassis_follow_pid = new PIDController(2.0, 0.0, 0.1); // Kp, Ki, Kd
  g_chassis_follow_pid->setOutputLimits(-180.0, 180.0); // 输出限制为角速度 deg/s
  g_chassis_follow_pid->setIntegralLimits(-90.0, 90.0);

  // 默认 PID 参数（保守值，实际需台上调参）
  g_steer_lf->setPositionPIDGains(8.0, 0.0, 0.5);
  g_steer_lf->setCurrentLimit(8000);
  g_steer_rf->setPositionPIDGains(8.0, 0.0, 0.5);
  g_steer_rf->setCurrentLimit(8000);
  g_steer_lb->setPositionPIDGains(8.0, 0.0, 0.5);
  g_steer_lb->setCurrentLimit(8000);
  g_steer_rb->setPositionPIDGains(8.0, 0.0, 0.5);
  g_steer_rb->setCurrentLimit(8000);

  g_drive_lf->setSpeedPIDGains(0.5, 0.1, 0.0);
  g_drive_lf->setCurrentLimit(15000);
  g_drive_rf->setSpeedPIDGains(0.5, 0.1, 0.0);
  g_drive_rf->setCurrentLimit(15000);
  g_drive_lb->setSpeedPIDGains(0.5, 0.1, 0.0);
  g_drive_lb->setCurrentLimit(15000);
  g_drive_rb->setSpeedPIDGains(0.5, 0.1, 0.0);
  g_drive_rb->setCurrentLimit(15000);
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

  // --- 通信与IMU更新 ---
  BoardComm_Update(CAN_ID_GIMBAL_BOARD, g_yaw_relative_deg); // 从CAN总线更新云台角度
  ImuUpdate();

  // IMU yaw/pitch/roll 从 rad 转成 deg
  double imu_yaw_deg   = euler_angles[0] * 180.0 / M_PI;
  double imu_pitch_deg = euler_angles[1] * 180.0 / M_PI;
  double imu_roll_deg  = euler_angles[2] * 180.0 / M_PI;

  AccumulateImuZeroDrift(imu_yaw_deg, imu_pitch_deg, imu_roll_deg);
  ApplyImuZeroDrift(imu_yaw_deg, imu_pitch_deg, imu_roll_deg);

  // IMU “准备好”
  static bool imu_initialized_once = false;
  imu_ready = true;
  if (!imu_initialized_once) {
    imu_initialized_once = true;
  }

  // 安全检查
  SafetyCheck();

  if (emergency_stop || !imu_ready) {
    g_steer_lf->enable(false);
    g_steer_rf->enable(false);
    g_steer_lb->enable(false);
    g_steer_rb->enable(false);
    g_drive_lf->enable(false);
    g_drive_rf->enable(false);
  g_drive_lb->enable(false);
  g_drive_rb->enable(false);
    return;
  }

  // 驱动器使能
  g_steer_lf->enable(true);
  g_steer_rf->enable(true);
  g_steer_lb->enable(true);
  g_steer_rb->enable(true);
  g_drive_lf->enable(true);
  g_drive_rf->enable(true);
  g_drive_lb->enable(true);
  g_drive_rb->enable(true);

  // pitch 保护
  const double pitch_limit_deg = 45.0;
  if (imu_pitch_deg > pitch_limit_deg || imu_pitch_deg < -pitch_limit_deg) {
    g_steer_lf->enable(false);
    g_steer_rf->enable(false);
    g_steer_lb->enable(false);
    g_steer_rb->enable(false);
    g_drive_lf->enable(false);
    g_drive_rf->enable(false);
  g_drive_lb->enable(false);
  g_drive_rb->enable(false);
    return;
  }

  // --- yaw unwrapped ---
  UpdateUnwrappedYaw(imu_yaw_deg);

  const bool watchdog_silence = (tick < WATCHDOG_GRACE_TICKS);

  // 读取遥控器速度
  MapRcToChassisCmd(*rc_ptr, chassis_cmd);

  // 模式切换
  ControlMode mode = MapSwitchToMode(*rc_ptr);
  current_mode = mode;

  auto hold_angle = [](GM6020Drv *motor) {
  return motor ? motor->getAngleDeg() : 0.0;
  };

  double angle_lf_cmd = hold_angle(g_steer_lf);
  double angle_rf_cmd = hold_angle(g_steer_rf);
  double angle_lb_cmd = hold_angle(g_steer_lb);
  double angle_rb_cmd = hold_angle(g_steer_rb);
  double speed_lf_cmd = 0.0;
  double speed_rf_cmd = 0.0;
  double speed_lb_cmd = 0.0;
  double speed_rb_cmd = 0.0;

  if (!watchdog_silence) {
  double wz_deg_s = chassis_cmd.wz; // 遥控器输入的期望旋转角速度

  // 计算云台与底盘的相对角度（直接使用云台板发送的 yaw 电机角度）
  double relative_yaw_deg = NormalizeAngleDeg(g_yaw_relative_deg);

  // 根据模式调整角速度
  if (mode == ControlMode::FOLLOW && g_chassis_follow_pid) {
    // 跟随模式：PID计算补偿角速度，使底盘对齐云台
    double follow_wz_comp = g_chassis_follow_pid->calcError(relative_yaw_deg, dt);
    wz_deg_s += follow_wz_comp;
  } else if (mode == ControlMode::SPINNING) {
    // 小陀螺模式：强制一个非零旋转
    const double spin_wz_deg_s = 120.0; // 小陀螺旋转速度
    if (fabs(wz_deg_s) < 1.0) { // 如果遥控器没有输入旋转，则使用默认值
      wz_deg_s = spin_wz_deg_s;
    }
  }
  // 分离模式：直接使用遥控器wz

  double wz_rad_s = wz_deg_s * M_PI / 180.0;
  double relative_yaw_rad = relative_yaw_deg * M_PI / 180.0;

  SwerveKinematics(chassis_cmd.vx, chassis_cmd.vy, wz_rad_s, relative_yaw_rad,
             angle_lf_cmd, speed_lf_cmd,
             angle_rf_cmd, speed_rf_cmd,
             angle_lb_cmd, speed_lb_cmd,
             angle_rb_cmd, speed_rb_cmd);
  }


  g_steer_lf->setTargetAngleDeg(angle_lf_cmd);
  g_steer_rf->setTargetAngleDeg(angle_rf_cmd);
  g_steer_lb->setTargetAngleDeg(angle_lb_cmd);
  g_steer_rb->setTargetAngleDeg(angle_rb_cmd);

  g_drive_lf->setTargetSpeedRPM(speed_lf_cmd);
  g_drive_rf->setTargetSpeedRPM(speed_rf_cmd);
  g_drive_lb->setTargetSpeedRPM(speed_lb_cmd);
  g_drive_rb->setTargetSpeedRPM(speed_rb_cmd);

  g_steer_lf->update(dt, emergency_stop);
  g_steer_rf->update(dt, emergency_stop);
  g_steer_lb->update(dt, emergency_stop);
  g_steer_rb->update(dt, emergency_stop);
  g_drive_lf->update(dt, emergency_stop);
  g_drive_rf->update(dt, emergency_stop);
  g_drive_lb->update(dt, emergency_stop);
  g_drive_rb->update(dt, emergency_stop);
}


// =============== 定时器回调 ===============
void MainTask(void) { /* 保留旧调用（也可为空） */ }

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
  if (htim == &htim6) {
    // 建议 htim6 每 1ms 触发（与 CONTROL_DT_SEC 一致）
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
