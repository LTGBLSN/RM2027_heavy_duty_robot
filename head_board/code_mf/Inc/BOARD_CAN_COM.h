//
// Created by 21481 on 2026/12/23.
//

#ifndef DM_H723_LIB_BOARD_CAN_COM_H
#define DM_H723_LIB_BOARD_CAN_COM_H

void board_can_com_float(float motor_tor_A, float motor_tor_B,uint16_t id, uint8_t can_channel);
void can_com_rx_rc(const uint8_t rx_data[8]);

#endif //DM_H723_LIB_BOARD_CAN_COM_H
