//
// Created by 21481 on 2026/12/23.
//

#include "main.h"
#include "SHOOT_TASK.h"
#include "cmsis_os.h"
#include "DJI_motors.h"
#include "GET_RC_TASK.h"
#include "pid.h"
#include "STATE_COMPUTE_TASK.h"

pid_type_def shoot_3508_ID5_speed_pid;

void SHOOT_TASK()
{
    shoot_3508_ID5_speed_pid_init();
    while (1)
    {
        shoot_pid_control();

        osDelay(1);
    }
}

void SHOOT_STOP_TASK()
{
    while (1)
    {
        shoot_speed_compute(); //目标速度计算
        shoot_stop_check();

        osDelay(1);
    }
}


void shoot_speed_compute()
{
    if (head_state == HAVE_HEAD)
    {
        if ((rcData.rc.s[3] == 2) || rcData.mouse.press_l == 1)
        {
            SHOOT_3508_ID5_GIVEN_SPEED = SHOOT_TURN_ON_SPEED;
        }
        else
        {
            SHOOT_3508_ID5_GIVEN_SPEED = 0.0f;
        }
    }
    else
    {
        SHOOT_3508_ID5_GIVEN_SPEED = 0.0f;
    }

}

void shoot_stop_check()
{
    if (SHOOT_3508_ID5_GIVEN_SPEED > 0)
    {
        //如果卡住了//待更新，卡弹检测灵敏度不够，存才缓慢旋转
        if (motor_can1_data[4].speed_rpm == 0)
        {
            osDelay(SHOOT_SPEED_CHECK_TIME);
            if (motor_can1_data[4].speed_rpm == 0)
            {
                SHOOT_3508_ID5_GIVEN_SPEED = SHOOT_TURN_OFF_SPEED;
                osDelay(SHOOT_TURN_OFF_TIME);
                shoot_speed_compute(); //目标速度计算
            }
        }
    }
}


void shoot_pid_control()
{
    //shoot
    SHOOT_3508_ID5_GIVEN_CURRENT = shoot_3508_ID5_speed_pid_loop(SHOOT_3508_ID5_GIVEN_SPEED);
}


//shoot
void shoot_3508_ID5_speed_pid_init(void)
{
    static fp32 shoot_3508_ID5_speed_kpkikd[3] = {
        SHOOT_3508_ID5_SPEED_PID_KP, SHOOT_3508_ID5_SPEED_PID_KI, SHOOT_3508_ID5_SPEED_PID_KD
    };
    PID_init(&shoot_3508_ID5_speed_pid, PID_POSITION, shoot_3508_ID5_speed_kpkikd, SHOOT_3508_ID5_SPEED_PID_OUT_MAX,
             SHOOT_3508_ID5_SPEED_PID_KI_MAX);
}

int16_t shoot_3508_ID5_speed_pid_loop(float shoot_3508_ID5_speed_set_loop)
{
    PID_calc(&shoot_3508_ID5_speed_pid, motor_can1_data[4].speed_rpm, shoot_3508_ID5_speed_set_loop);
    int16_t shoot_3508_ID5_given_current_loop = (int16_t) (shoot_3508_ID5_speed_pid.out);

    return shoot_3508_ID5_given_current_loop;
}
