//
// Created by 21481 on 2026/12/23.
//

#ifndef DM_H723_LIB_SHOOT_TASK_H
#define DM_H723_LIB_SHOOT_TASK_H




#define SHOOT_3508_ID5_SPEED_PID_KP        10.0f
#define SHOOT_3508_ID5_SPEED_PID_KI        1.0f
#define SHOOT_3508_ID5_SPEED_PID_KD        0.0f
#define SHOOT_3508_ID5_SPEED_PID_OUT_MAX   16384.0f
#define SHOOT_3508_ID5_SPEED_PID_KI_MAX    16384.0f


#define SHOOT_TURN_ON_SPEED  500
#define SHOOT_TURN_OFF_SPEED (-2000)

#define SHOOT_SPEED_CHECK_TIME 100
#define SHOOT_STOP_CHECK_SPEED 100  //+-500,卡弹检测速度区间，区间内都视为卡弹
#define SHOOT_TURN_OFF_TIME 400


#define SHOOT_MAX_STOP_TIME 500 //ms

void shoot_speed_compute();
void shoot_stop_check();
void shoot_pid_control();

void shoot_3508_ID5_speed_pid_init(void);
int16_t shoot_3508_ID5_speed_pid_loop(float shoot_3508_ID5_speed_set_loop);




#endif //DM_H723_LIB_SHOOT_TASK_H
