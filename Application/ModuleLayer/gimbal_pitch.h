#ifndef __GIMBAL_PITCH_H
#define __GIMBAL_PITCH_H

#include "communicate.h"
#include "pid.h"

#define PITCH_FRONT         2.59309077f
#define PITCH_MAX_DEG       28.0f
#define PITCH_MIN_DEG       -8.0f
#define PITCH_DEAD_DEG      0.5f
#define PITCH_OUT_MAX       8.0f

typedef struct Gimbal_Pitch_struct_t{
    float motor_angle;   // 相对中位的弧度
    float mec_360_deg;   // 相对中位的角度
    float mec_speed_dps; // 电机转速(度/秒)
    float gravity_f;     // 重力补偿值
    float target_deg;    // 目标角度
    float out_torque;    // 输出力矩
    pid_ctrl_t outer;    // 位置外环
    pid_ctrl_t inner;    // 速度内环
    void (*update)(struct Gimbal_Pitch_struct_t *Pitch);
} Gimbal_Pitch_t;

extern Gimbal_Pitch_t Gimbal_Pitch;

void Gimbal_Pitch_Init(Gimbal_Pitch_t *Pitch);

#endif
