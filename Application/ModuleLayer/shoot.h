#ifndef __SHOOT_H
#define __SHOOT_H

#include "motor.h"
#include "rc_sensor.h"
#include "communicate.h"
#include "pid.h"


#define DIAL_ONE_BULLET_CNT    65536.0f

//拨盘模式枚举
#define DIAL_OK                0u
#define DIAL_STUCK             1u
#define DIAL_TEMP              2u

//解卡步骤枚举
#define DIAL_UNJAM_NONE        0u
#define DIAL_UNJAM_REVERSE     1u
#define DIAL_UNJAM_RELOAD      2u

//摩擦轮
typedef struct
{
    float target_rpm;       //目标转速
    float L_speed_rpm;      //左轮反馈转速
    float R_speed_rpm;      //右轮反馈转速
    float L_target_rpm;     //左轮目标转速(含符号)
    float R_target_rpm;     //右轮目标转速(含符号)
    float L_out;            //左轮输出
    float R_out;            //右轮输出
    uint8_t enabled;
    void (*work)(void);
} Fric_t;

//拨盘配置
typedef struct
{
    float    stuck_spd;           //堵转转速阈值(dps)
    float    stuck_cur;           //堵转实测电流阈值
    float    stuck_iq;            //堵转iq指令阈值
    uint16_t stuck_confirm_tick;  //堵转确认拍数
    int8_t   temp_max;            //超温阈值(摄氏度)
    uint16_t fault_reset_tick;    //故障复位拍数

    uint16_t unjam_step_timeout;  //解卡每步超时
    float    unjam_reach_err;     //解卡到位判据(编码器计数)
    uint8_t  unjam_try_max;       //一次卡弹最多解卡次数
    float    unjam_ok_spd;        //恢复正常转速判据(dps)
    uint16_t unjam_ok_tick;       //恢复正常持续拍数

    int16_t  fire_dps_th;         //拨轮下推阈值
    float    fire_dps;            //连发目标转速(dps)
} DialCfg_t;

//拨盘堵转状态
typedef struct
{
    uint16_t tick;     //堵转计时(拍)
    uint8_t  state;    //堵转状态
    uint8_t  hold;     //复位计时(拍)
} DialStuck_t;

//拨盘解卡状态
typedef struct
{
    uint8_t  step;     //解卡状态
    uint8_t  cnt;      //本次卡弹已解卡次数
    uint16_t tick;     //当前步计时
    uint16_t ok_tick;  //恢复正常计时
    float    base;     //解卡前的原目标
} DialUnjam_t;

typedef struct
{
    pid_ctrl_t  speed;        //下位速度单环
    pid_ctrl_t  pos_inner;    //中位速度内环
    pid_ctrl_t  pos_outer;    //中位位置外环

    float       outer_tar;    //位置目标(编码器多圈累计)
    uint8_t     mode;         //0->卸力 1->速度 2->位置
    uint8_t     enabled;

    DialCfg_t   cfg;          //拨盘配置
    DialStuck_t stuck;        //堵转状态
    DialUnjam_t unjam;        //解卡状态
} Dial_t;

extern Fric_t Fric;
extern Dial_t Dial;

void Dial_Init(void);
void Dial_Work(void);
void Fric_Init(void);

#endif
