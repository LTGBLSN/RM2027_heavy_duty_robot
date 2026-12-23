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
        usart1_printf("%f,%d,%d \r\n",
            SHOOT_3508_ID5_GIVEN_SPEED,
            SHOOT_3508_ID5_GIVEN_CURRENT,
            motor_can1_data[4].speed_rpm);

        // usart1_printf("%f,%f,%f,%f,%f \r\n",
        //     LZEL05_04.give_speed,
        //     LZEL05_04.return_speed,
        //     LZEL05_04.give_angle,
        //     LZEL05_04.return_angle,
        //     LZEL05_04.give_tor);
        osDelay(1);
    }
}

