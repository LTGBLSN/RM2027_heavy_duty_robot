//
// Created by 21481 on 2026/12/23.
//


#include <string.h>

#include "cmsis_os.h"
#include "fdcan.h"
#include "GET_RC_TASK.h"
#include "BOARD_CAN_COM.h"

#include "can_receive.h"
#include "mit_motor.h"

void BOARD_CAN_COM(void)
{
    while (1)
    {
        board_can_com_float(
            DM4310_01_CHASSIS_BOARD.give_tor,
            0.0f,
            0xA2,CAN_CHANNEL_3);

        // board_can_com_float(
        //     1.0f,
        //     0.0f,
        //     0xA2,CAN_CHANNEL_3);

        osDelay(1);
    }
}


void board_can_com_float(float motor_tor_A, float motor_tor_B,uint16_t id, uint8_t can_channel)
{
    FDCAN_TxHeaderTypeDef tx_message;
    uint8_t can_send_data[8];
    uint32_t bits_A;
    uint32_t bits_B;

    tx_message.Identifier = id;
    tx_message.IdType = FDCAN_STANDARD_ID;
    tx_message.TxFrameType = FDCAN_DATA_FRAME;
    tx_message.DataLength = FDCAN_DLC_BYTES_8;
    tx_message.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_message.BitRateSwitch = FDCAN_BRS_OFF;
    tx_message.FDFormat = FDCAN_CLASSIC_CAN;
    tx_message.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx_message.MessageMarker = 0;

    memcpy(&bits_A, &motor_tor_A, sizeof(bits_A));
    memcpy(&bits_B, &motor_tor_B, sizeof(bits_B));

    can_send_data[0] = (uint8_t)(bits_A >> 24);
    can_send_data[1] = (uint8_t)(bits_A >> 16);
    can_send_data[2] = (uint8_t)(bits_A >> 8);
    can_send_data[3] = (uint8_t)bits_A;

    can_send_data[4] = (uint8_t)(bits_B >> 24);
    can_send_data[5] = (uint8_t)(bits_B >> 16);
    can_send_data[6] = (uint8_t)(bits_B >> 8);
    can_send_data[7] = (uint8_t)bits_B;

    if (can_channel == 1)
    {
        HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_message, can_send_data);
    }
    else if (can_channel == 2)
    {
        HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &tx_message, can_send_data);
    }
    else if (can_channel == 3)
    {
        HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan3, &tx_message, can_send_data);
    }
}

void can_com_rx_rc(const uint8_t rx_data[8])
{
    rcData.rc.ch[2] = (int16_t)(((uint16_t)rx_data[0] << 8) | rx_data[1]);
    rcData.rc.ch[3] = (int16_t)(((uint16_t)rx_data[2] << 8) | rx_data[3]);
    rcData.rc.ch[4] = (int16_t)(((uint16_t)rx_data[4] << 8) | rx_data[5]);
    rcData.rc.s[1]  = (int16_t)rx_data[6];
    rcData.rc.s[3]  = (int16_t)rx_data[7];


}


