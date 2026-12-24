//
// Created by 21481 on 2026/12/21.
//

#include "CHASSIS_TASK.h"

#include "cmsis_os.h"
#include "DJI_motors.h"
#include "GET_RC_TASK.h"
#include "mit_motor.h"
#include "STATE_COMPUTE_TASK.h"

pid_type_def chassis_3508_ID1_speed_pid;
pid_type_def chassis_3508_ID2_speed_pid;
pid_type_def chassis_3508_ID3_speed_pid;
pid_type_def chassis_3508_ID4_speed_pid;

pid_type_def chassis_follow_gimbal_pid;


void CHASSIS_TASK()
{

    chassis_3508_id1_speed_pid_init();
    chassis_3508_id2_speed_pid_init();
    chassis_3508_id3_speed_pid_init();
    chassis_3508_id4_speed_pid_init();

    chassis_follow_gimbal_pid_init();

    while (1)
    {

        //云台速度获取
        gimbal_speed_get();

        //云台转换到底盘
        gimbal_to_chassis_speed_compute();

        //底盘旋转计算
        chassis_vround_compute();

        //轮子速度解算
        chassis_settlement();
        //pid计算
        motor_chassis_pid_compute();



        osDelay(1);
    }
}

void gimbal_speed_get()
{
    //此处写键盘控制

    // if (rcData.rc.ch[0] == 0 && rcData.rc.ch[1] == 0)
    // {
    //     if(rcData.key.v & KEY_PRESSED_OFFSET_W)
    //     {
    //         gimbal_vx = CHASSIS_MAX_VX_SPEED;
    //     }
    //     else if (rcData.key.v & KEY_PRESSED_OFFSET_S)
    //     {
    //         gimbal_vx = -CHASSIS_MAX_VX_SPEED;
    //     }
    //     else
    //     {
    //         gimbal_vx = 0.0f ;
    //     }
    //
    //     if (rcData.key.v & KEY_PRESSED_OFFSET_A)
    //     {
    //         gimbal_vy = -CHASSIS_MAX_VY_SPEED;
    //     }
    //     else if (rcData.key.v & KEY_PRESSED_OFFSET_D)
    //     {
    //         gimbal_vy = CHASSIS_MAX_VY_SPEED;
    //     }
    //     else
    //     {
    //         gimbal_vy = 0.0f ;
    //     }
    //
    //
    // }
    // else
    // {
    //     gimbal_vx = ( (float)rcData.rc.ch[1]/660.0f) * CHASSIS_MAX_VX_SPEED;
    //     gimbal_vy = ( (float)rcData.rc.ch[0]/660.0f) * CHASSIS_MAX_VY_SPEED;
    // }

    gimbal_vx = ( (float)rcData.rc.ch[1]/660.0f) * CHASSIS_MAX_VX_SPEED;
    gimbal_vy = ( (float)rcData.rc.ch[0]/660.0f) * CHASSIS_MAX_VY_SPEED;





}



void gimbal_to_chassis_speed_compute()
{


    if (head_state == NO_HEAD)
    {
        chassis_vx = GIMBAL_2CHASSIS_VX_KP * gimbal_vx;
        chassis_vy = GIMBAL_2CHASSIS_VY_KP * gimbal_vy;
    }
    else if (head_state == HAVE_HEAD)
    {
        float relative_angle_rad = DM4310_01.return_angle - YAW_MID_ECD;
        float cos_theta = cosf(relative_angle_rad);
        float sin_theta = sinf(relative_angle_rad);
        chassis_vx = GIMBAL_2CHASSIS_VX_KP * ( gimbal_vx * cos_theta + gimbal_vy * sin_theta) ;
        chassis_vy = GIMBAL_2CHASSIS_VY_KP * (-gimbal_vx * sin_theta + gimbal_vy * cos_theta);
    }
    else
    {
        chassis_vx = 0.0f ;
        chassis_vy = 0.0f ;
    }




}

void chassis_vround_compute()
{

    if (head_state == NO_HEAD)
    {
        chassis_vround = CHASSIS_FOLLOW_GIMBAL_PID_OUT_MAX * (float)rcData.rc.ch[3]/660.0f;
    }
    else if (head_state == HAVE_HEAD)
    {
        if (rcData.rc.ch[4] > 0)
        {
            chassis_vround = CHASSIS_FOLLOW_GIMBAL_PID_OUT_MAX;
        }
        else
        {
            chassis_follow_gimbal();
            // chassis_vround = 0.0f;
        }
    }
    else
    {
        chassis_vround = 0.0f;
    }

}

void chassis_follow_gimbal()
{
    // int16_t raw_error = (int16_t)(motor_can1_data[4].ecd - YAW_MID_ECD);
    //
    // // 2. 过零点最短路径处理
    // if (raw_error < -4096)
    // {
    //     COMPUTE_YAW_ECD_ERROR = (int16_t)(raw_error + 8192);
    // }
    // else if (raw_error > 4096)
    // {
    //     COMPUTE_YAW_ECD_ERROR = (int16_t)(raw_error - 8192);
    // }
    // else
    // {
    //     COMPUTE_YAW_ECD_ERROR =raw_error;
    // }
    chassis_vround = chassis_follow_gimbal_pid_loop(0);
}


void chassis_settlement()
{
    CHASSIS_3508_ID1_GIVEN_SPEED = ( chassis_vy - chassis_vx  + chassis_vround) ;
    CHASSIS_3508_ID2_GIVEN_SPEED = ( chassis_vy + chassis_vx  + chassis_vround) ;
    CHASSIS_3508_ID3_GIVEN_SPEED = (-chassis_vy + chassis_vx  + chassis_vround) ;
    CHASSIS_3508_ID4_GIVEN_SPEED = (-chassis_vy - chassis_vx  + chassis_vround) ;




}

void motor_chassis_pid_compute()
{
    CHASSIS_3508_ID1_GIVEN_CURRENT = chassis_3508_id1_speed_pid_loop(CHASSIS_3508_ID1_GIVEN_SPEED);
    CHASSIS_3508_ID2_GIVEN_CURRENT = chassis_3508_id2_speed_pid_loop(CHASSIS_3508_ID2_GIVEN_SPEED);
    CHASSIS_3508_ID3_GIVEN_CURRENT = chassis_3508_id3_speed_pid_loop(CHASSIS_3508_ID3_GIVEN_SPEED);
    CHASSIS_3508_ID4_GIVEN_CURRENT = chassis_3508_id4_speed_pid_loop(CHASSIS_3508_ID4_GIVEN_SPEED);

    // 2. 预测当前功率（可选，为了判断是否需要限功）
    // 这里简单起见，我们直接进入限功解算
    // 假设 robot_max_power 存储的是裁判系统给的功率上限（瓦特）
    // 如果没有裁判系统，可以直接传 80.0f
    float k = calculate_power_limit_k(CHASSIS_POWER_LIMIT_SET);

    // 3. 将计算出的 k 系数应用到电流上
    CHASSIS_3508_ID1_GIVEN_CURRENT = (int16_t)((float)CHASSIS_3508_ID1_GIVEN_CURRENT * k);
    CHASSIS_3508_ID2_GIVEN_CURRENT = (int16_t)((float)CHASSIS_3508_ID2_GIVEN_CURRENT * k);
    CHASSIS_3508_ID3_GIVEN_CURRENT = (int16_t)((float)CHASSIS_3508_ID3_GIVEN_CURRENT * k);
    CHASSIS_3508_ID4_GIVEN_CURRENT = (int16_t)((float)CHASSIS_3508_ID4_GIVEN_CURRENT * k);


}


float calculate_power_limit_k(float P_limit)
{
    // 1. 准备数据：电流 I 和 转速 W
    float I[4], W[4];

    // 把当前 PID 算出来的“预发送”电流转换为安培 (M3508: 16384对应20A)
    I[0] = (float)CHASSIS_3508_ID1_GIVEN_CURRENT * 20.0f / 16384.0f;
    I[1] = (float)CHASSIS_3508_ID2_GIVEN_CURRENT * 20.0f / 16384.0f;
    I[2] = (float)CHASSIS_3508_ID3_GIVEN_CURRENT * 20.0f / 16384.0f;
    I[3] = (float)CHASSIS_3508_ID4_GIVEN_CURRENT * 20.0f / 16384.0f;

    // 获取电机当前转速并转为 rad/s
    for(int i=0; i<4; i++) {
        W[i] = (float)motor_can1_data[i].speed_rpm * 0.1047197f; // RPM to rad/s
    }

    // 2. 构造一元二次方程 Ak^2 + Bk + C = 0 的系数
    float S_i2 = I[0]*I[0] + I[1]*I[1] + I[2]*I[2] + I[3]*I[3];
    float S_iw = I[0]*W[0] + I[1]*W[1] + I[2]*W[2] + I[3]*W[3];
    float S_i  = I[0] + I[1] + I[2] + I[3];
    float S_w  = W[0] + W[1] + W[2] + W[3];
    float S_w2 = W[0]*W[0] + W[1]*W[1] + W[2]*W[2] + W[3]*W[3];

    float A = pk5 * S_i2;
    float B = pk2 * S_i + pk4 * S_iw;
    float C = (4.0f * pk1 + pk3 * S_w + pk6 * S_w2) - P_limit;

    // 3. 解方程
    if (A < 1e-6f) return 1.0f; // 电流几乎为0，不限制

    float delta = B * B - 4.0f * A * C;
    if (delta < 0) return 0.1f; // 方程无解（说明基础功率就超了），给个极小值

    float k1 = (-B + sqrtf(delta)) / (2.0f * A);
    float k2 = (-B - sqrtf(delta)) / (2.0f * A);

    float k = (k1 > k2) ? k1 : k2; // 取较大的根

    // 限制 k 的范围在 0 到 1 之间
    if (k > 1.0f) k = 1.0f;
    if (k < 0.0f) k = 0.0f;

    return k;
}



void chassis_follow_gimbal_pid_init(void)
{
    static fp32 chassis_follow_gimbal_kpkikd[3] = {CHASSIS_FOLLOW_GIMBAL_PID_KP,CHASSIS_FOLLOW_GIMBAL_PID_KI,CHASSIS_FOLLOW_GIMBAL_PID_KD};
    PID_init(&chassis_follow_gimbal_pid, PID_POSITION, chassis_follow_gimbal_kpkikd, CHASSIS_FOLLOW_GIMBAL_PID_OUT_MAX, CHASSIS_FOLLOW_GIMBAL_PID_KI_MAX);

}

float chassis_follow_gimbal_pid_loop(float chassis_follow_gimbal_set_loop)
{
    PID_calc(&chassis_follow_gimbal_pid, DM4310_01.return_angle, chassis_follow_gimbal_set_loop);
    float chassis_follow_gimbal_given_current_loop = (float)(chassis_follow_gimbal_pid.out);

    return chassis_follow_gimbal_given_current_loop ;

}



//1号电机
void chassis_3508_id1_speed_pid_init(void)
{
    static fp32 chassis_3508_id1_speed_kpkikd[3] = {CHASSIS_3508_ID1_SPEED_PID_KP,CHASSIS_3508_ID1_SPEED_PID_KI,CHASSIS_3508_ID1_SPEED_PID_KD};
    PID_init(&chassis_3508_ID1_speed_pid,PID_POSITION,chassis_3508_id1_speed_kpkikd,CHASSIS_3508_SPEED_PID_OUT_MAX,CHASSIS_3508_SPEED_PID_KI_MAX);

}

int16_t chassis_3508_id1_speed_pid_loop(float chassis_3508_ID1_speed_set_loop)
{
    PID_calc(&chassis_3508_ID1_speed_pid, motor_can1_data[0].speed_rpm, chassis_3508_ID1_speed_set_loop);
    int16_t chassis_3508_ID1_given_current_loop = (int16_t)(chassis_3508_ID1_speed_pid.out);

    return chassis_3508_ID1_given_current_loop ;

}



//2号电机
void chassis_3508_id2_speed_pid_init(void)
{
    static fp32 chassis_3508_id2_speed_kpkikd[3] = {CHASSIS_3508_ID2_SPEED_PID_KP,CHASSIS_3508_ID2_SPEED_PID_KI,CHASSIS_3508_ID2_SPEED_PID_KD};
    PID_init(&chassis_3508_ID2_speed_pid,PID_POSITION,chassis_3508_id2_speed_kpkikd,CHASSIS_3508_SPEED_PID_OUT_MAX,CHASSIS_3508_SPEED_PID_KI_MAX);

}

int16_t chassis_3508_id2_speed_pid_loop(float chassis_3508_ID2_speed_set_loop)
{
    PID_calc(&chassis_3508_ID2_speed_pid, motor_can1_data[1].speed_rpm, chassis_3508_ID2_speed_set_loop);
    int16_t chassis_3508_ID2_given_current_loop = (int16_t)(chassis_3508_ID2_speed_pid.out);

    return chassis_3508_ID2_given_current_loop ;

}



//3号电机
void chassis_3508_id3_speed_pid_init(void)
{
    static fp32 chassis_3508_id3_speed_kpkikd[3] = {CHASSIS_3508_ID3_SPEED_PID_KP,CHASSIS_3508_ID3_SPEED_PID_KI,CHASSIS_3508_ID3_SPEED_PID_KD};
    PID_init(&chassis_3508_ID3_speed_pid,PID_POSITION,chassis_3508_id3_speed_kpkikd,CHASSIS_3508_SPEED_PID_OUT_MAX,CHASSIS_3508_SPEED_PID_KI_MAX);

}

int16_t chassis_3508_id3_speed_pid_loop(float chassis_3508_ID3_speed_set_loop)
{
    PID_calc(&chassis_3508_ID3_speed_pid, motor_can1_data[2].speed_rpm , chassis_3508_ID3_speed_set_loop);
    int16_t chassis_3508_ID3_given_current_loop = (int16_t)(chassis_3508_ID3_speed_pid.out);

    return chassis_3508_ID3_given_current_loop ;

}



//4号电机
void chassis_3508_id4_speed_pid_init(void)
{
    static fp32 chassis_3508_id4_speed_kpkikd[3] = {CHASSIS_3508_ID4_SPEED_PID_KP,CHASSIS_3508_ID4_SPEED_PID_KI,CHASSIS_3508_ID4_SPEED_PID_KD};
    PID_init(&chassis_3508_ID4_speed_pid,PID_POSITION,chassis_3508_id4_speed_kpkikd,CHASSIS_3508_SPEED_PID_OUT_MAX,CHASSIS_3508_SPEED_PID_KI_MAX);

}

int16_t chassis_3508_id4_speed_pid_loop(float chassis_3508_ID4_speed_set_loop)
{
    PID_calc(&chassis_3508_ID4_speed_pid, motor_can1_data[3].speed_rpm , chassis_3508_ID4_speed_set_loop);
    int16_t chassis_3508_ID4_given_current_loop = (int16_t)(chassis_3508_ID4_speed_pid.out);

    return chassis_3508_ID4_given_current_loop ;

}
