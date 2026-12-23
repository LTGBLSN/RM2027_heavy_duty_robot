//
// Created by 21481 on 2026/12/23.
//


#include "cmsis_os.h"
#include "GET_RC_TASK.h"

void BOARD_CAN_COM(void)
{
    while (1)
    {


        osDelay(1);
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


