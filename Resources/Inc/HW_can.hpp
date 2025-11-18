#ifndef HW_CAN_HPP_
#define HW_CAN_HPP_

#include "can.h"
#include <cstdint>

// ---------------- Motor Feedback Struct ---------------- //
typedef struct {
    uint16_t id;
    int16_t angle;
    int16_t speed;
    int16_t current;
    uint8_t temp;
} MotorFeed;

// ---------------- API Declaration ---------------- //
void CanFilter_Init(CAN_HandleTypeDef *hcan);

// 发送电流到单个电机（DM4310 / 6020 / 3508 等）
HAL_StatusTypeDef sendMotorCurrent(CAN_HandleTypeDef *hcan, uint16_t tx_id, int16_t current);

// CAN 中断数据解析（由中断回调调用）
void HW_CAN_RxParse(CAN_HandleTypeDef *hcan, CAN_RxHeaderTypeDef *header, uint8_t data[8]);

// 获取某个电机最后一次反馈
bool HW_CAN_GetLastFeedback(uint16_t tx_id, MotorFeed &out);

void CAN_Send_Msg(CAN_HandleTypeDef *hcan, uint8_t *msg, uint32_t id, uint8_t len);

// 发送数据到 CAN（用于板载通信）
void CAN_Send_Data(CAN_HandleTypeDef* hcan, uint16_t ID, int16_t* data, uint8_t length);
void CAN_Send_Data(CAN_HandleTypeDef* hcan, uint16_t ID, uint8_t* data, uint8_t length);

// 板载通信更新（用于更新姿态）
void BoardComm_Update(uint16_t can_id, double &gimbal_yaw);

#endif // HW_CAN_HPP_
