//
// Created by 21481 on 2026/1/30.
//



#include "cmsis_os.h"
#include "DJI_motors.h"
#include "remote_control.h"
#include "can_receive.h"
#include "mit_motor.h"
#include "GET_RC_TASK.h"
#include "CAN_SENT_TASK.h"

#include "ERROR_DETECTION_TASK.h"

void CAN_SENT_TASK()
{
    while (1)
    {

        if(rcData.rc.s[0] == 2 )
        {
            MIT_CAN_SENT(MIT_GIVE_CURRENT);
            FDCAN_DJI_motors(
                CHASSIS_3508_ID1_GIVEN_CURRENT,
                CHASSIS_3508_ID2_GIVEN_CURRENT,
                CHASSIS_3508_ID3_GIVEN_CURRENT,
                CHASSIS_3508_ID4_GIVEN_CURRENT,
                0x200, CAN_CHANNEL_1);
            FDCAN_DJI_motors(
                SHOOT_3508_ID5_GIVEN_CURRENT,
                0,
                0,
                0,
                0x1FF, CAN_CHANNEL_1);


        }

        else
        {
            MIT_CAN_SENT(MIT_NO_CURRENT);
            FDCAN_DJI_motors(0, 0, 0, 0, 0x200, CAN_CHANNEL_1);
            FDCAN_DJI_motors(0, 0, 0, 0, 0x1FF, CAN_CHANNEL_1);
        }



        osDelay(1);
    }
}


void MIT_CAN_SENT(uint8_t MIT_can_sent_state)
{
    //第一个电机
    if(DM4310_01.online_state == MIT_MOTOR_SAFE)
    {
        switch (MIT_can_sent_state)
        {
            case MIT_GIVE_CURRENT:
            {
                MIT_Can_Send(DM4310_01.can_channel,DM4310_01.can_id,DM4310_01.motor_type,DM4310_01.give_tor);
                break;
            }
            case MIT_NO_CURRENT:
            {
                MIT_Can_Send(DM4310_01.can_channel,DM4310_01.can_id,DM4310_01.motor_type,0);
                break;
            }
            default:
            {
                break;
            }
        }
    }
    else//电机保活
    {
        mit_motor_mode_set(CMD_ENABLE_MODE, DM4310_01.can_channel,DM4310_01.can_id);
    }



    if(LZEL05_03.online_state == MIT_MOTOR_SAFE)
    {
        switch (MIT_can_sent_state)
        {
            case MIT_GIVE_CURRENT:
            {
                MIT_Can_Send(LZEL05_03.can_channel,LZEL05_03.can_id,LZEL05_03.motor_type,LZEL05_03.give_tor);
                break;
            }
            case MIT_NO_CURRENT:
            {
                MIT_Can_Send(LZEL05_03.can_channel,LZEL05_03.can_id,LZEL05_03.motor_type,0);
                break;
            }
            default:
            {
                break;
            }
        }
    }
    else//电机保活
    {
        mit_motor_mode_set(CMD_ENABLE_MODE, LZEL05_03.can_channel,LZEL05_03.can_id);
    }

    if(LZEL05_04.online_state == MIT_MOTOR_SAFE)
    {
        switch (MIT_can_sent_state)
        {
            case MIT_GIVE_CURRENT:
            {
                MIT_Can_Send(LZEL05_04.can_channel,LZEL05_04.can_id,LZEL05_04.motor_type,LZEL05_04.give_tor);
                break;
            }
            case MIT_NO_CURRENT:
            {
                MIT_Can_Send(LZEL05_04.can_channel,LZEL05_04.can_id,LZEL05_04.motor_type,0);
                break;
            }
            default:
            {
                break;
            }
        }
    }
    else//电机保活
    {
        mit_motor_mode_set(CMD_ENABLE_MODE, LZEL05_04.can_channel,LZEL05_04.can_id);
    }

    if(LZEL05_05.online_state == MIT_MOTOR_SAFE)
    {
        switch (MIT_can_sent_state)
        {
            case MIT_GIVE_CURRENT:
            {
                MIT_Can_Send(LZEL05_05.can_channel,LZEL05_05.can_id,LZEL05_05.motor_type,LZEL05_05.give_tor);
                break;
            }
            case MIT_NO_CURRENT:
            {
                MIT_Can_Send(LZEL05_05.can_channel,LZEL05_05.can_id,LZEL05_05.motor_type,0);
                break;
            }
            default:
            {
                break;
            }
        }
    }
    else//电机保活
    {
        mit_motor_mode_set(CMD_ENABLE_MODE, LZEL05_05.can_channel,LZEL05_05.can_id);
    }

}


