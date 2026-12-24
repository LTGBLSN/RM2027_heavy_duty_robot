//
// Created by 21481 on 2026/12/22.
//

#ifndef DM_H723_LIB_YAW_MOTOR_TASK_H
#define DM_H723_LIB_YAW_MOTOR_TASK_H

#include "pid.h"


#define YAW_4310_ID1_SPEED_PID_OUT_MAX   7.0f
#define YAW_4310_ID1_SPEED_PID_KI_MAX    1.0f
#define YAW_4310_ID1_SPEED_PID_KP   0.3f
#define YAW_4310_ID1_SPEED_PID_KI   0.01f
#define YAW_4310_ID1_SPEED_PID_KD   0.0f

#define YAW_4310_ID1_ANGLE_PID_OUT_MAX   10.0f
#define YAW_4310_ID1_ANGLE_PID_KI_MAX    0.0f
#define YAW_4310_ID1_ANGLE_PID_KP   20.0f
#define YAW_4310_ID1_ANGLE_PID_KI   0.0f
#define YAW_4310_ID1_ANGLE_PID_KD   0.0f



extern pid_type_def YAW_4310_01_speed_pid;
extern pid_type_def YAW_4310_01_angle_pid;

void yaw_4310_01_tor_compute(void);

void yaw_4310_01_speed_pid_init(void);
float yaw_4310_01_speed_pid_loop(float yaw_4310_01_speed_set_loop);
void yaw_4310_01_angle_pid_init(void);
float yaw_4310_01_angle_pid_loop(float yaw_4310_01_angle_set_loop);

#endif //DM_H723_LIB_YAW_MOTOR_TASK_H
