//
// Created by 21481 on 2026/1/29.
//

#include "main.h"
#include "uart_printf.h"
#include "cmsis_os.h"
#include "remote_control.h"
#include "IMU_DATA_GET.h"
#include "DJI_motors.h"
#include "mit_motor.h"
#include "GET_RC_TASK.h"

void DEBUG_UART_TASK()
{
    while (1)
    {
        usart1_printf("%f,%f,%f,%f,%f,%d \r\n",
                      DM4310_01_CHASSIS_BOARD.give_angle,
                      imu_data_from_board_BMI088_mahony.yaw_degree_angle,
                      DM4310_01_CHASSIS_BOARD.give_speed,
                      imu_data_from_board_BMI088_mahony.yaw_radian_vel,
                      DM4310_01_CHASSIS_BOARD.give_tor,
                      rcData.rc.s[1]
        );


        // usart1_printf("%d,%d,%d,%d,%d \r\n",
        //               rcData.rc.ch[2],
        //               rcData.rc.ch[3],
        //               rcData.rc.ch[4],
        //               rcData.rc.s[1],
        //               rcData.rc.s[3]
        // );

        // usart1_printf("hello world \r\n");
        osDelay(1);
    }
}
