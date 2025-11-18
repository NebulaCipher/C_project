/**
 *******************************************************************************
 * @file      :HW_can.cpp
 *******************************************************************************
 */

#include "HW_can.hpp"
#include "dm4310_drv.hpp"
#include <cstring>
#include <map>

// CAN 接收消息结构体
struct CAN_Rx_Msg {
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    uint8_t length;
};

// 全局的CAN消息映射
static std::map<uint16_t, CAN_Rx_Msg*> g_can_rx_msgs_map;

// ---------------- Motor Feedback Cache ---------------- //
static MotorFeed motor_feedback[32];   // 可存最多 32 个电机
static CAN_RxHeaderTypeDef rx_header1, rx_header2;
static uint8_t can1_rx_data[8], can2_rx_data[8];
uint32_t pTxMailbox;

// ---------------- Filter Init (你原来的保持不变) ---------------- //
void CanFilter_Init(CAN_HandleTypeDef *hcan)
{
    CAN_FilterTypeDef canfilter;

    canfilter.FilterMode = CAN_FILTERMODE_IDLIST;
    canfilter.FilterScale = CAN_FILTERSCALE_16BIT;

    canfilter.FilterActivation = ENABLE;
    canfilter.SlaveStartFilterBank = 14;
    if (hcan == &hcan1) {
        canfilter.FilterFIFOAssignment = CAN_FilterFIFO0;

        canfilter.FilterMode = CAN_FILTERMODE_IDMASK;
        canfilter.FilterScale = CAN_FILTERSCALE_32BIT;
        canfilter.FilterIdHigh = 0x0000;
        canfilter.FilterIdLow = 0x0000;
        canfilter.FilterMaskIdHigh = 0x0000;
        canfilter.FilterMaskIdLow = 0x0000;
        canfilter.FilterBank = 0;
        canfilter.FilterActivation = ENABLE;
        if (HAL_CAN_ConfigFilter(hcan, &canfilter) != HAL_OK) {
            Error_Handler();
        }
    } 
    else if (hcan == &hcan2) {
        canfilter.FilterFIFOAssignment = CAN_FilterFIFO1;
        canfilter.FilterMode = CAN_FILTERMODE_IDMASK;
        canfilter.FilterScale = CAN_FILTERSCALE_32BIT;
        canfilter.FilterIdHigh = 0x0000;
        canfilter.FilterIdLow = 0x0000;
        canfilter.FilterMaskIdHigh = 0x0000;
        canfilter.FilterMaskIdLow = 0x0000;
        canfilter.FilterActivation = ENABLE;
        canfilter.FilterBank = 14;

        if (HAL_CAN_ConfigFilter(hcan, &canfilter) != HAL_OK) {
            Error_Handler();
        }
    }
}

// ---------------- Save Received Motor Feedback ---------------- //
void HW_CAN_RxParse(CAN_HandleTypeDef *hcan, CAN_RxHeaderTypeDef *header, uint8_t data[8])
{
    // 更新电机反馈
    MotorFeed mf;
    mf.id = header->StdId;
    mf.angle   = (int16_t)((data[0] << 8) | data[1]);
    mf.speed   = (int16_t)((data[2] << 8) | data[3]);
    mf.current = (int16_t)((data[4] << 8) | data[5]);
    mf.temp    = data[6];

    for (int i = 0; i < 32; i++) {
        if (motor_feedback[i].id == mf.id || motor_feedback[i].id == 0) {
            motor_feedback[i] = mf;
            break;
        }
    }

    // 更新通用CAN消息映射
    if (g_can_rx_msgs_map.find(header->StdId) == g_can_rx_msgs_map.end()) {
        g_can_rx_msgs_map[header->StdId] = new CAN_Rx_Msg();
    }
    CAN_Rx_Msg* msg = g_can_rx_msgs_map[header->StdId];
    msg->header = *header;
    memcpy(msg->data, data, 8);
    msg->length = header->DLC;
}

// ---------------- Retrieve Latest Feedback ---------------- //
bool HW_CAN_GetLastFeedback(uint16_t tx_id, MotorFeed &out)
{
    for (int i = 0; i < 32; i++) {
        if (motor_feedback[i].id == tx_id) {
            out = motor_feedback[i];
            return true;
        }
    }
    return false;
}

// ---------------- Send Motor Current ---------------- //
HAL_StatusTypeDef sendMotorCurrent(CAN_HandleTypeDef *hcan, uint16_t tx_id, int16_t current)
{
    uint8_t msg[8] = {0};
    msg[0] = current >> 8;
    msg[1] = current & 0xFF;

    CAN_TxHeaderTypeDef header;
    header.StdId = tx_id;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 8;

    return HAL_CAN_AddTxMessage(hcan, &header, msg, &pTxMailbox);
}

// ---------------- Your original CAN receive interrupts ---------------- //
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if(hcan == &hcan1){
        if(HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header1, can1_rx_data) == HAL_OK)
        {
            HW_CAN_RxParse(hcan, &rx_header1, can1_rx_data);
        }
    }
    HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if(hcan == &hcan2){
        if(HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1, &rx_header2, can2_rx_data) == HAL_OK)
        {
            HW_CAN_RxParse(hcan, &rx_header2, can2_rx_data);
        }
    }
    HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO1_MSG_PENDING);
}

// ---------------- Your original CAN_Send_Msg 保留 ---------------- //
void CAN_Send_Msg(CAN_HandleTypeDef *hcan, uint8_t *msg, uint32_t id, uint8_t len)
{
    CAN_TxHeaderTypeDef TxMessageHeader = {0};
    TxMessageHeader.StdId = id;
    TxMessageHeader.IDE = CAN_ID_STD;
    TxMessageHeader.RTR = CAN_RTR_DATA;
    TxMessageHeader.DLC = len;
    HAL_CAN_AddTxMessage(hcan, &TxMessageHeader, msg, &pTxMailbox);
}

void CAN_Send_Data(CAN_HandleTypeDef* hcan, uint16_t ID, uint8_t* data, uint8_t length)
{
  CAN_TxHeaderTypeDef TxHeader;
  TxHeader.StdId = ID;
  TxHeader.IDE   = CAN_ID_STD;
  TxHeader.RTR   = CAN_RTR_DATA;
  TxHeader.DLC   = length;
  uint32_t TxMailbox; // 添加缺失的声明
  HAL_CAN_AddTxMessage(hcan, &TxHeader, data, &TxMailbox);
}

void BoardComm_Update(uint16_t can_id, double &gimbal_yaw)
{
    if (g_can_rx_msgs_map.count(can_id)) { // 使用正确的全局变量名
        CAN_Rx_Msg* msg = g_can_rx_msgs_map[can_id];
        if (msg->length == 8) {
            int32_t yaw_raw = 0;
            yaw_raw |= (int32_t)msg->data[0] << 24;
            yaw_raw |= (int32_t)msg->data[1] << 16;
            yaw_raw |= (int32_t)msg->data[2] << 8;
            yaw_raw |= (int32_t)msg->data[3];
            gimbal_yaw = (double)yaw_raw / 1000.0; // 假设云台发送的角度乘以了1000
        }
    }
}
