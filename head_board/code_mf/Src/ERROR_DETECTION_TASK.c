//
// Created by 21481 on 2026/12/20.
//

#include "main.h"
#include "ERROR_DETECTION_TASK.h"
#include "cmsis_os.h"
#include "mit_motor.h"


void ERROR_DETECTION_TASK()
{
    while (1)
    {
        mit_motor_status();
        osDelay(1);
    }
}

//傻逼EL05电机怎么出厂还不是最新固件
void mit_motor_status()
{

    if((HAL_GetTick() - DM4310_02.last_online_time) > MIT_MOTOR_CHECK_TIME ||
       DM4310_02.state == DM_STATE_DISABLED)
    {
        DM4310_02.online_state = MIT_MOTOR_DIE ;//离线
    }
    else
    {
        DM4310_02.online_state = MIT_MOTOR_SAFE;//在线

    }

}
