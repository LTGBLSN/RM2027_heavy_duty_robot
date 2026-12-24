//
// Created by 21481 on 2026/12/23.
//

#include "BOARD_CAN_COM.h"

#include <string.h>

#include "can_receive.h"
#include "fdcan.h"
#include "cmsis_os.h"
#include "GET_RC_TASK.h"
#include "STATE_COMPUTE_TASK.h"


void BOARD_CAN_COM()
{
    while (1)
    {
        if (rcData.rc.s[0] == 2)//用于联动泄力，云台方向无遥控器，通过rc_s_A有头无头来确定是否云台上电
        {
            board_can_com_rc(
            rcData.rc.ch[2],
            rcData.rc.ch[3],
            rcData.rc.ch[4],
            (uint8_t)rcData.rc.s[1],
            (uint8_t)rcData.rc.s[3],
            0xA1, CAN_CHANNEL_3);
        }
        else
        {
            board_can_com_rc(
            rcData.rc.ch[2],
            rcData.rc.ch[3],
            rcData.rc.ch[4],
            0x01,
            (uint8_t)rcData.rc.s[3],
            0xA1, CAN_CHANNEL_3);
        }


        osDelay(1);
    }
}


void board_can_com_rc(int16_t rc_ch_A, int16_t rc_ch_B, int16_t rc_ch_C, uint8_t rc_s_A, uint8_t rc_s_B, uint16_t id, uint8_t can_channel)
{
    // 假设这些全局变量已经定义，或者在函数内部定义
    FDCAN_TxHeaderTypeDef tx_message;
    uint8_t can_send_data[8];

    // 1. 配置发送报文头部
    tx_message.Identifier = id;
    tx_message.IdType = FDCAN_STANDARD_ID;   // 标准 ID
    tx_message.TxFrameType = FDCAN_DATA_FRAME; // 数据帧
    tx_message.DataLength = FDCAN_DLC_BYTES_8; // 数据长度：8字节

    // 以下是 FDCAN 特有的配置项，因你用的是 Classic Mode，全设为 OFF/Disable
    tx_message.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_message.BitRateSwitch = FDCAN_BRS_OFF;      // 不开启速率切换
    tx_message.FDFormat = FDCAN_CLASSIC_CAN;       // 经典 CAN 模式
    tx_message.TxEventFifoControl = FDCAN_NO_TX_EVENTS; // 不保存发送事件
    tx_message.MessageMarker = 0;                  // 消息标记

    // 2. 填充数据（大端模式：高8位在前，低8位在后）
    can_send_data[0] = rc_ch_A >> 8;
    can_send_data[1] = rc_ch_A;
    can_send_data[2] = rc_ch_B >> 8;
    can_send_data[3] = rc_ch_B;
    can_send_data[4] = rc_ch_C >> 8;
    can_send_data[5] = rc_ch_C;
    can_send_data[6] = rc_s_A;
    can_send_data[7] = rc_s_B;

    // 3. 发送函数：FDCAN 使用的是 AddMessageToTxFifoQ
    if (can_channel == 1)
    {
        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_message, can_send_data) != HAL_OK)
        {
        }
    }
    else if (can_channel == 2)
    {
        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &tx_message, can_send_data) != HAL_OK)
        {
        }
    } else if (can_channel == 3)
    {
        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan3, &tx_message, can_send_data) != HAL_OK)
        {
        }
    }
}



void can_com_rx_float(const uint8_t rx_data[8])
{
    uint32_t bits_A = ((uint32_t)rx_data[0] << 24)
                    | ((uint32_t)rx_data[1] << 16)
                    | ((uint32_t)rx_data[2] << 8)
                    |  (uint32_t)rx_data[3];

    uint32_t bits_B = ((uint32_t)rx_data[4] << 24)
                    | ((uint32_t)rx_data[5] << 16)
                    | ((uint32_t)rx_data[6] << 8)
                    |  (uint32_t)rx_data[7];

    head_com_online_time = HAL_GetTick();

    if (head_state == HAVE_HEAD)
    {
        memcpy(&DM4310_01.give_tor, &bits_A, sizeof(bits_A));

    }

    // memcpy(&rx_motor_tor_B, &bits_B, sizeof(bits_B));
}