//
// Created by 21481 on 2026/12/21.
//

#ifndef DM_H723_LIB_ARM_TASK_H
#define DM_H723_LIB_ARM_TASK_H
#include "pid.h"

#define GX 0
#define ZK 1
#define PROJECT GX
// Speed PID
#define ARM_LZEL05_SPEED_PID_OUT_MAX   6.0f
#define ARM_LZEL05_SPEED_PID_KI_MAX    1.0f


#define ARM_LZEL05_ID3_SPEED_PID_KP   0.5f
#define ARM_LZEL05_ID3_SPEED_PID_KI   0.0f
#define ARM_LZEL05_ID3_SPEED_PID_KD   0.0f


#if PROJECT == GX

#define ARM_LZEL05_ID4_SPEED_PID_KP   1.2f
#define ARM_LZEL05_ID4_SPEED_PID_KI   0.1f
#define ARM_LZEL05_ID4_SPEED_PID_KD   0.0f

#endif

#if PROJECT == ZK

#define ARM_LZEL05_ID4_SPEED_PID_KP   0.73f
#define ARM_LZEL05_ID4_SPEED_PID_KI   0.0f
#define ARM_LZEL05_ID4_SPEED_PID_KD   0.001f

#endif




#define ARM_LZEL05_CLAW_SPEED_PID_OUT_MAX   1.0f
#define ARM_LZEL05_CLAW_SPEED_PID_KI_MAX    1.0f

#define ARM_LZEL05_ID5_SPEED_PID_KP   1.0f
#define ARM_LZEL05_ID5_SPEED_PID_KI   0.01f
#define ARM_LZEL05_ID5_SPEED_PID_KD   0.0f


// Angle PID

#define ARM_LZEL05_ANGLE_PID_OUT_MAX   5.0f
#define ARM_LZEL05_ANGLE_PID_KI_MAX    0.0f


#define ARM_LZEL05_ID3_ANGLE_PID_KP   1.0f
#define ARM_LZEL05_ID3_ANGLE_PID_KI   0.0f
#define ARM_LZEL05_ID3_ANGLE_PID_KD   0.0f

#if PROJECT == GX

#define ARM_LZEL05_ID4_ANGLE_PID_KP   10.0f
#define ARM_LZEL05_ID4_ANGLE_PID_KI   0.0f
#define ARM_LZEL05_ID4_ANGLE_PID_KD   0.0f

#endif

#if PROJECT == ZK

#define ARM_LZEL05_ID4_ANGLE_PID_KP   10.0f
#define ARM_LZEL05_ID4_ANGLE_PID_KI   0.0f
#define ARM_LZEL05_ID4_ANGLE_PID_KD   0.0f

#endif



#define ARM_LZEL05_ID5_ANGLE_PID_KP   10.0f
#define ARM_LZEL05_ID5_ANGLE_PID_KI   0.0f
#define ARM_LZEL05_ID5_ANGLE_PID_KD   0.0f


#define ARM_VZ_MOTOR_MAX_SPEED 20.0f

#define ARM_MAX_ANGLE   3.3f
#define ARM_MIN_ANGLE   0.0f

#define CLAW_OPEN_ANGLE  1.81f
// #define CLAW_CLOSE_ANGLE 0.05f
#define CLAW_CLOSE_ANGLE -10.05f



extern pid_type_def ARM_EL05_03_speed_pid;
extern pid_type_def ARM_EL05_03_angle_pid;
extern pid_type_def ARM_EL05_04_speed_pid;
extern pid_type_def ARM_EL05_04_angle_pid;
extern pid_type_def ARM_EL05_05_speed_pid;
extern pid_type_def ARM_EL05_05_angle_pid;


void arm_motor_angle_compute();
void arm_motor_speed_compute();
void arm_motor_speed_pid_compute();


void arm_el05_03_speed_pid_init(void);
float arm_el05_03_speed_pid_loop(float arm_el05_03_speed_set_loop);


void arm_el05_04_speed_pid_init(void);
float arm_el05_04_speed_pid_loop(float arm_el05_04_speed_set_loop);
void arm_el05_04_angle_pid_init(void);
float arm_el05_04_angle_pid_loop(float arm_el05_04_angle_set_loop);


void arm_el05_05_speed_pid_init(void);
float arm_el05_05_speed_pid_loop(float arm_el05_05_speed_set_loop);
void arm_el05_05_angle_pid_init(void);
float arm_el05_05_angle_pid_loop(float arm_el05_05_angle_set_loop);






#endif //DM_H723_LIB_ARM_TASK_H
