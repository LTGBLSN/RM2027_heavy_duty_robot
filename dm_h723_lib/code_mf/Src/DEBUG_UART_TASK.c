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
        usart1_printf("%f,%f,%f,%f,%f \r\n",
            DM4310_01.give_speed,
            DM4310_01.return_speed,
            DM4310_01.give_angle,
            DM4310_01.return_angle,
            DM4310_01.give_tor);
        osDelay(1);
    }
}

