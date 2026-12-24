//
// Created by 21481 on 2026/12/23.
//

#ifndef DM_H723_LIB_BOARD_CAN_COM_H
#define DM_H723_LIB_BOARD_CAN_COM_H

#include "main.h"

void board_can_com_rc(int16_t rc_ch_A, int16_t rc_ch_B, int16_t rc_ch_C, uint8_t rc_s_A, uint8_t rc_s_B, uint16_t id, uint8_t can_channel);
void can_com_rx_float(const uint8_t rx_data[8]);

#endif //DM_H723_LIB_BOARD_CAN_COM_H
