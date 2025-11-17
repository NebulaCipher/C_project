/**
 *******************************************************************************
 * @file      :HW_can.cpp
 *******************************************************************************
 */

#include "HW_can.hpp"
#include "dm4310_drv.hpp"
#include <cstring>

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
