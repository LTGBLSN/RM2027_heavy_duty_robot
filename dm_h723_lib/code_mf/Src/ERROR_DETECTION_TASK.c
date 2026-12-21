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

//傻逼EL05电机怎么手册协议还有问题
// void mit_motor_status()
// {
//     const uint8_t LZEL05_reset_state = 0x00;
//
//     if((HAL_GetTick() - DM4310_01.last_online_time) > MIT_MOTOR_CHECK_TIME ||
//        DM4310_01.state == DM_STATE_DISABLED)
//     {
//         DM4310_01.online_state = MIT_MOTOR_DIE ;//离线
//     }
//     else
//     {
//         DM4310_01.online_state = MIT_MOTOR_SAFE;//在线
//
//     }
//
//     if((HAL_GetTick() - LZEL05_03.last_online_time) > MIT_MOTOR_CHECK_TIME ||
//        LZEL05_03.state == LZEL05_STATE_DISABLED)
//     {
//         LZEL05_03.online_state = MIT_MOTOR_DIE ;//离线
//     }
//     else
//     {
//         LZEL05_03.online_state = MIT_MOTOR_SAFE;//在线
//
//     }
//
//     if((HAL_GetTick() - LZEL05_04.last_online_time) > MIT_MOTOR_CHECK_TIME ||
//        LZEL05_04.state == LZEL05_STATE_DISABLED)
//     {
//         LZEL05_04.online_state = MIT_MOTOR_DIE ;//离线
//     }
//     else
//     {
//         LZEL05_04.online_state = MIT_MOTOR_SAFE;//在线
//
//     }
//
//     if((HAL_GetTick() - LZEL05_05.last_online_time) > MIT_MOTOR_CHECK_TIME ||
//        LZEL05_05.state == LZEL05_STATE_DISABLED)
//     {
//         LZEL05_05.online_state = MIT_MOTOR_DIE ;//离线
//     }
//     else
//     {
//         LZEL05_05.online_state = MIT_MOTOR_SAFE;//在线
//
//     }
//
//
// }


void mit_motor_status()
{
    if ((HAL_GetTick() - DM4310_01.last_online_time) > MIT_MOTOR_CHECK_TIME || DM4310_01.state == DM_STATE_DISABLED)
    {
        DM4310_01.online_state = MIT_MOTOR_DIE; //离线
    }
    else
    {
        DM4310_01.online_state = MIT_MOTOR_SAFE; //在线
    }

    if ((HAL_GetTick() - LZEL05_03.last_online_time) > MIT_MOTOR_CHECK_TIME)
    {
        LZEL05_03.online_state = MIT_MOTOR_DIE; //离线
    }
    else
    {
        LZEL05_03.online_state = MIT_MOTOR_SAFE; //在线
    }

    if ((HAL_GetTick() - LZEL05_04.last_online_time) > MIT_MOTOR_CHECK_TIME)
    {
        LZEL05_04.online_state = MIT_MOTOR_DIE; //离线
    }
    else
    {
        LZEL05_04.online_state = MIT_MOTOR_SAFE; //在线
    }

    if ((HAL_GetTick() - LZEL05_05.last_online_time) > MIT_MOTOR_CHECK_TIME)
    {
        LZEL05_05.online_state = MIT_MOTOR_DIE; //离线
    }
    else
    {
        LZEL05_05.online_state = MIT_MOTOR_SAFE; //在线
    }
}
