//
// Created by 21481 on 2026/12/21.
//

#ifndef DM_H723_LIB_CHASSIS_TASK_H
#define DM_H723_LIB_CHASSIS_TASK_H

#include "pid.h"



#define CHASSIS_3508_SPEED_PID_OUT_MAX   16384.0f   //max+_16384,for all chassis 3508 motors form id1 to id4
#define CHASSIS_3508_SPEED_PID_KI_MAX   0.0f


#define CHASSIS_3508_ID1_SPEED_PID_KP   5.0f
#define CHASSIS_3508_ID1_SPEED_PID_KI   0.0f
#define CHASSIS_3508_ID1_SPEED_PID_KD   0.0f


#define CHASSIS_3508_ID2_SPEED_PID_KP   5.0f
#define CHASSIS_3508_ID2_SPEED_PID_KI   0.0f
#define CHASSIS_3508_ID2_SPEED_PID_KD   0.0f


#define CHASSIS_3508_ID3_SPEED_PID_KP   5.0f
#define CHASSIS_3508_ID3_SPEED_PID_KI   0.0f
#define CHASSIS_3508_ID3_SPEED_PID_KD   0.0f


#define CHASSIS_3508_ID4_SPEED_PID_KP   5.0f
#define CHASSIS_3508_ID4_SPEED_PID_KI   0.0f
#define CHASSIS_3508_ID4_SPEED_PID_KD   0.0f



#define CHASSIS_FOLLOW_GIMBAL_PID_KP   3000.0f
#define CHASSIS_FOLLOW_GIMBAL_PID_KI   0.0f
#define CHASSIS_FOLLOW_GIMBAL_PID_KD   0.0f
#define CHASSIS_FOLLOW_GIMBAL_PID_OUT_MAX   2000.0f
#define CHASSIS_FOLLOW_GIMBAL_PID_KI_MAX   0.0f



#define YAW_MID_ECD 0.0f

#define CHASSIS_MAX_VX_SPEED 2.0f //底盘最大移动速度，仅作为系数，未映射物理单位
#define CHASSIS_MAX_VY_SPEED 2.0f //底盘最大移动速度，仅作为系数，未映射物理单位

#define GIMBAL_2CHASSIS_VX_KP 3000.0f //需要换算
#define GIMBAL_2CHASSIS_VY_KP 3000.0f //需要换算

// 功率限制值 (根据比赛规则调整，如 40, 60, 80, 100)
#define CHASSIS_POWER_LIMIT_SET 70.0f

#define pk1 1.01994012f
#define pk2 -0.00667557f
#define pk3 -0.00060801f
#define pk4 0.01563177f
#define pk5 0.38979390f
#define pk6 0.00001769f




extern pid_type_def chassis_3508_ID1_speed_pid;
extern pid_type_def chassis_3508_ID2_speed_pid;
extern pid_type_def chassis_3508_ID3_speed_pid;
extern pid_type_def chassis_3508_ID4_speed_pid;

extern pid_type_def chassis_follow_gimbal_pid;

void gimbal_speed_get();

void gimbal_to_chassis_speed_compute();

void chassis_vround_compute();

void chassis_follow_gimbal();

void chassis_settlement();

void motor_chassis_pid_compute();

float calculate_power_limit_k(float P_limit);

void chassis_3508_id1_speed_pid_init(void);
int16_t chassis_3508_id1_speed_pid_loop(float chassis_3508_ID1_speed_set_loop);
void chassis_3508_id2_speed_pid_init(void);
int16_t chassis_3508_id2_speed_pid_loop(float chassis_3508_ID2_speed_set_loop);
void chassis_3508_id3_speed_pid_init(void);
int16_t chassis_3508_id3_speed_pid_loop(float chassis_3508_ID3_speed_set_loop);
void chassis_3508_id4_speed_pid_init(void);
int16_t chassis_3508_id4_speed_pid_loop(float chassis_3508_ID4_speed_set_loop);

void chassis_follow_gimbal_pid_init(void);
float chassis_follow_gimbal_pid_loop(float chassis_follow_gimbal_set_loop);




#endif //DM_H723_LIB_CHASSIS_TASK_H
