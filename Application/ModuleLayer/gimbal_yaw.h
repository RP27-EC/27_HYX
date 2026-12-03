#ifndef __GIMBAL_YAW_H
#define __GIMBAL_YAW_H

#include "communicate.h"

#define YAW_FRONT_RAD      (-22.316185f * DEG2RAD)
#define YAW_BACK_RAD       (157.683815f * DEG2RAD)
#define PITCH_TAR_SENS     100.0f
#define PITCH_TAR_MAX_DEG  28.0f
#define PITCH_TAR_MIN_DEG  -8.0f

typedef enum {
    YAW_MEC,
    YAW_GYRO,
    YAW_SLEEP,
} Yaw_Mode_e;

typedef enum{
	YAW_FRONT,
	YAW_BACK,
}Posi_e;

// 目标角
typedef struct
{
    float gyro_tar;        //陀螺世界角目标
    float pitch_mec;       //机械档 Pitch 相对角目标
    float pitch_imu;       //陀螺档 Pitch 世界角偏移
    float pitch_entry;     //进入陀螺时的机械角
} Gimbal_Tar_t;

// 左拨轮记录
typedef struct
{
    uint8_t up_last[2];    //上推边沿记录
    uint8_t dn_last[2];    //下拨边沿记录
    uint8_t fire_cnt;      //发弹计数(发回下板)
} Gimbal_Knob_t;

// 掉头状态机
typedef struct
{
    uint8_t  mec_hold;     //机械掉头进行中
    uint8_t  gyro_on;      //陀螺换头进行中
    uint16_t mec_tick;     //机械掉头计时
    uint16_t gyro_tick;    //陀螺换头计时
    float    world_tar;    //换头目标世界角
} Gimbal_Uturn_t;

typedef struct Gimbal_Yaw_struct_t
{
    Yaw_Mode_e mode;
    Posi_e     posi;
    float      target_rad;
    void (*update)(struct Gimbal_Yaw_struct_t *Gimbal_Yaw);
    Gimbal_Tar_t   tar;
    Gimbal_Knob_t  knob;
    Gimbal_Uturn_t uturn;
} Gimbal_Yaw_t;

extern Gimbal_Yaw_t Gimbal_Yaw;

void Gimbal_Yaw_Init(Gimbal_Yaw_t *Gimbal_Yaw);

#endif
