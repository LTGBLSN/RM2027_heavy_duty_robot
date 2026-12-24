//
// Created by 21481 on 2026/12/22.
//

#include "YAW_MOTOR_TASK.h"

#include "cmsis_os.h"
#include "GET_RC_TASK.h"
#include "mit_motor.h"
#include "pid.h"
#include "remote_control.h"
#include "STATE_COMPUTE_TASK.h"

pid_type_def YAW_4310_01_speed_pid;
pid_type_def YAW_4310_01_angle_pid;


void YAW_MOTOR_TASK()
{
    yaw_4310_01_speed_pid_init();
    yaw_4310_01_angle_pid_init();
    while (1)
    {
        if (head_state == NO_HEAD)
        {
            yaw_4310_01_tor_compute();
        }
        else if (head_state == HAVE_HEAD)
        {
            //此处由can中断更新角度
            if (HAL_GetTick() - head_com_online_time > 100)
            {
                DM4310_01.give_tor = 0.0f;
            }
        }
        else
        {
            DM4310_01.give_tor = 0.0f;
        }



        osDelay(1);
    }
}

void yaw_4310_01_tor_compute()
{
    DM4310_01.give_angle = (rcData.rc.ch[4] + DBUS_CHANNEL_HALF_RANGE )  / (DBUS_CHANNEL_HALF_RANGE * 2.0f) * M_PI;
    DM4310_01.give_speed = yaw_4310_01_angle_pid_loop(DM4310_01.give_angle);
    DM4310_01.give_tor = yaw_4310_01_speed_pid_loop(DM4310_01.give_speed);
}


void yaw_4310_01_speed_pid_init(void)
{
    static fp32 yaw_4310_01_speed_kpkikd[3] = {YAW_4310_ID1_SPEED_PID_KP,YAW_4310_ID1_SPEED_PID_KI,YAW_4310_ID1_SPEED_PID_KD};
    PID_init(&YAW_4310_01_speed_pid,PID_POSITION,yaw_4310_01_speed_kpkikd,YAW_4310_ID1_SPEED_PID_OUT_MAX,YAW_4310_ID1_SPEED_PID_KI_MAX);

}

float yaw_4310_01_speed_pid_loop(float yaw_4310_01_speed_set_loop)
{
    PID_calc(&YAW_4310_01_speed_pid, DM4310_01.return_speed, yaw_4310_01_speed_set_loop);
    float yaw_4310_01_given_current_loop = YAW_4310_01_speed_pid.out;

    return yaw_4310_01_given_current_loop ;

}

void yaw_4310_01_angle_pid_init(void)
{
    static fp32 yaw_4310_01_angle_kpkikd[3] = {YAW_4310_ID1_ANGLE_PID_KP,YAW_4310_ID1_ANGLE_PID_KI,YAW_4310_ID1_ANGLE_PID_KD};
    PID_init(&YAW_4310_01_angle_pid,PID_POSITION,yaw_4310_01_angle_kpkikd,YAW_4310_ID1_ANGLE_PID_OUT_MAX,YAW_4310_ID1_ANGLE_PID_KI_MAX);

}

float yaw_4310_01_angle_pid_loop(float yaw_4310_01_angle_set_loop)
{
    PID_calc(&YAW_4310_01_angle_pid, DM4310_01.return_angle, yaw_4310_01_angle_set_loop);
    float yaw_4310_01_given_current_loop = YAW_4310_01_angle_pid.out;

    return yaw_4310_01_given_current_loop ;

}


