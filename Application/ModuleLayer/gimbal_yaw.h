#ifndef __GIMBAL_YAW_H
#define __GIMBAL_YAW_H

#include "pid.h"

#define YAW_MEC         0       //机械模式
#define YAW_IMU         1       //陀螺仪模式
#define YAW_SLEEP       2       //关控模式
#define YAW_DEAD_DEG    0.0f    //机械模式死区角
#define GYRO_DEAD_DEG   0.8f    //陀螺仪模式死区角
#define MEC_OUTER_KP    20.0f
#define MEC_INNER_KP    0.08f
#define GYRO_OUTER_KP   6.0f
#define GYRO_INNER_KP   0.045f
#define YAW_BRAKE_ALPHA 1600.0f //制动角加速度
#define YAW_CRUISE_DPS  500.0f  //巡航速度上限

typedef struct Gimbal_Yaw_struct_t
{
    float current_angle;        //电机相对角度
    float ang_vel;              //角速度(度/秒)
    float target_angle;         //目标角度
    float output_torque;        //输出力矩
    pid_ctrl_t yaw_outer;       //位置环
    pid_ctrl_t yaw_inner;       //速度环
    void (*update)(struct Gimbal_Yaw_struct_t *gimbal);
} Gimbal_Yaw_t;

extern Gimbal_Yaw_t Gimbal_Yaw;

void Gimbal_Yaw_Init(Gimbal_Yaw_t *Gimbal_Yaw);

#endif
