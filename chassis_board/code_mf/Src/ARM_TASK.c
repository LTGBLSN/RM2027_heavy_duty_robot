//
// Created by 21481 on 2026/12/21.
//


#include "ARM_TASK.h"

#include "cmsis_os.h"
#include "GET_RC_TASK.h"
#include "mit_motor.h"
#include "pid.h"
#include "remote_control.h"
#include "STATE_COMPUTE_TASK.h"

pid_type_def ARM_EL05_03_speed_pid;
pid_type_def ARM_EL05_03_angle_pid;
pid_type_def ARM_EL05_04_speed_pid;
pid_type_def ARM_EL05_04_angle_pid;
pid_type_def ARM_EL05_05_speed_pid;
pid_type_def ARM_EL05_05_angle_pid;


void ARM_TASK()
{
    arm_el05_03_speed_pid_init();
    arm_el05_04_speed_pid_init();
    arm_el05_04_angle_pid_init();
    arm_el05_05_speed_pid_init();
    arm_el05_05_angle_pid_init();

    while (1)
    {
        arm_motor_angle_compute();
        arm_motor_speed_compute();
        arm_motor_speed_pid_compute();



        osDelay(1);
    }
}
void arm_motor_angle_compute()
{
    if (rcData.rc.s[2] == 1)
    {
        LZEL05_05.give_angle = CLAW_CLOSE_ANGLE ;
    }
    else if (rcData.rc.s[2] == 2)
    {
        LZEL05_05.give_angle = CLAW_OPEN_ANGLE ;
    }
    else
    {
        LZEL05_05.give_angle = CLAW_CLOSE_ANGLE ;
    }

    if (head_state == NO_HEAD)
    {
        LZEL05_04.give_angle = ARM_MIN_ANGLE + ( (rcData.rc.ch[5] + DBUS_CHANNEL_HALF_RANGE )/(2.0f * DBUS_CHANNEL_HALF_RANGE) * (ARM_MAX_ANGLE - ARM_MIN_ANGLE) ) ;
    }
    else
    {
        LZEL05_04.give_angle = ARM_MAX_ANGLE ;
    }


}

void arm_motor_speed_compute()
{
    LZEL05_04.give_speed = arm_el05_04_angle_pid_loop(LZEL05_04.give_angle);
    LZEL05_05.give_speed = arm_el05_05_angle_pid_loop(LZEL05_05.give_angle);

    if (head_state == NO_HEAD)
    {
        if (rcData.rc.s[3] == 1)
        {


            if (HAL_GPIO_ReadPin(KEY_DOWN_GPIO_Port, KEY_DOWN_Pin) == 0)
            {
                LZEL05_03.give_speed = 0.0f ;

            }



            else
            {
                LZEL05_03.give_speed = ARM_VZ_MOTOR_MAX_SPEED;
            }

        }
        else if (rcData.rc.s[3] == 3)
        {
            LZEL05_03.give_speed = 0.0f ;
        }
        else if (rcData.rc.s[3] == 2)
        {
            if (HAL_GPIO_ReadPin(KEY_HIGH_GPIO_Port, KEY_HIGH_Pin) == 0)
            {
                LZEL05_03.give_speed = 0.0f ;
            }
            else
            {
                LZEL05_03.give_speed = -ARM_VZ_MOTOR_MAX_SPEED;
            }



        }
        else
        {
            LZEL05_03.give_speed = 0.0f ;
        }

    }
    else
    {
        LZEL05_03.give_speed = 0.0f ;
    }
}

void arm_motor_speed_pid_compute()
{
    LZEL05_03.give_tor = arm_el05_03_speed_pid_loop(LZEL05_03.give_speed);
    LZEL05_04.give_tor = arm_el05_04_speed_pid_loop(LZEL05_04.give_speed);
    LZEL05_05.give_tor = arm_el05_05_speed_pid_loop(LZEL05_05.give_speed);



}

void arm_el05_03_speed_pid_init(void)
{
    static fp32 arm_el05_03_speed_kpkikd[3] = {ARM_LZEL05_ID3_SPEED_PID_KP,ARM_LZEL05_ID3_SPEED_PID_KI,ARM_LZEL05_ID3_SPEED_PID_KD};
    PID_init(&ARM_EL05_03_speed_pid,PID_POSITION,arm_el05_03_speed_kpkikd,ARM_LZEL05_SPEED_PID_OUT_MAX,ARM_LZEL05_SPEED_PID_KI_MAX);

}

float arm_el05_03_speed_pid_loop(float arm_el05_03_speed_set_loop)
{
    PID_calc(&ARM_EL05_03_speed_pid, LZEL05_03.return_speed, arm_el05_03_speed_set_loop);
    float arm_el05_03_given_current_loop = ARM_EL05_03_speed_pid.out;

    return arm_el05_03_given_current_loop ;

}

void arm_el05_04_speed_pid_init(void)
{
    static fp32 arm_el05_04_speed_kpkikd[3] = {ARM_LZEL05_ID4_SPEED_PID_KP,ARM_LZEL05_ID4_SPEED_PID_KI,ARM_LZEL05_ID4_SPEED_PID_KD};
    PID_init(&ARM_EL05_04_speed_pid,PID_POSITION,arm_el05_04_speed_kpkikd,ARM_LZEL05_SPEED_PID_OUT_MAX,ARM_LZEL05_SPEED_PID_KI_MAX);

}

float arm_el05_04_speed_pid_loop(float arm_el05_04_speed_set_loop)
{
    PID_calc(&ARM_EL05_04_speed_pid, LZEL05_04.return_speed, arm_el05_04_speed_set_loop);
    float arm_el05_04_given_current_loop = ARM_EL05_04_speed_pid.out;

    return arm_el05_04_given_current_loop ;

}

void arm_el05_04_angle_pid_init(void)
{
    static fp32 arm_el05_04_angle_kpkikd[3] = {ARM_LZEL05_ID4_ANGLE_PID_KP,ARM_LZEL05_ID4_ANGLE_PID_KI,ARM_LZEL05_ID4_ANGLE_PID_KD};
    PID_init(&ARM_EL05_04_angle_pid,PID_POSITION,arm_el05_04_angle_kpkikd,ARM_LZEL05_ANGLE_PID_OUT_MAX,ARM_LZEL05_ANGLE_PID_KI_MAX);

}

float arm_el05_04_angle_pid_loop(float arm_el05_04_angle_set_loop)
{
    PID_calc(&ARM_EL05_04_angle_pid, LZEL05_04.return_angle, arm_el05_04_angle_set_loop);
    float arm_el05_04_angle_given_speed_loop = ARM_EL05_04_angle_pid.out;

    return arm_el05_04_angle_given_speed_loop ;

}






void arm_el05_05_speed_pid_init(void)
{
    static fp32 arm_el05_05_speed_kpkikd[3] = {ARM_LZEL05_ID5_SPEED_PID_KP,ARM_LZEL05_ID5_SPEED_PID_KI,ARM_LZEL05_ID5_SPEED_PID_KD};
    PID_init(&ARM_EL05_05_speed_pid,PID_POSITION,arm_el05_05_speed_kpkikd,ARM_LZEL05_CLAW_SPEED_PID_OUT_MAX,ARM_LZEL05_CLAW_SPEED_PID_KI_MAX);

}

float arm_el05_05_speed_pid_loop(float arm_el05_05_speed_set_loop)
{
    PID_calc(&ARM_EL05_05_speed_pid, LZEL05_05.return_speed, arm_el05_05_speed_set_loop);
    float arm_el05_05_given_current_loop = ARM_EL05_05_speed_pid.out;

    return arm_el05_05_given_current_loop ;

}



void arm_el05_05_angle_pid_init(void)
{
    static fp32 arm_el05_05_angle_kpkikd[3] = {ARM_LZEL05_ID5_ANGLE_PID_KP,ARM_LZEL05_ID5_ANGLE_PID_KI,ARM_LZEL05_ID5_ANGLE_PID_KD};
    PID_init(&ARM_EL05_05_angle_pid,PID_POSITION,arm_el05_05_angle_kpkikd,ARM_LZEL05_ANGLE_PID_OUT_MAX,ARM_LZEL05_ANGLE_PID_KI_MAX);

}

float arm_el05_05_angle_pid_loop(float arm_el05_05_angle_set_loop)
{
    PID_calc(&ARM_EL05_05_angle_pid, LZEL05_05.return_angle, arm_el05_05_angle_set_loop);
    float arm_el05_05_angle_given_speed_loop = ARM_EL05_05_angle_pid.out;

    return arm_el05_05_angle_given_speed_loop ;

}







