#include "gimbal_yaw.h"
#include "communicate.h"
#include "pid.h"
#include "motor.h"
#include "imu_sensor.h"

static void Gimbal_Yaw_Update(Gimbal_Yaw_t *Gimbal_Yaw);

Gimbal_Yaw_t Gimbal_Yaw=
{
	//位置外环
	.yaw_outer.kp = 15.0f,
	.yaw_outer.ki = 0.0f,
	.yaw_outer.kd = 0.0f,
	.yaw_outer.integral_max = 0.0f,
	.yaw_outer.out_max = 500.0f,
	.yaw_outer.a = 1,
	
	//速度内环
	.yaw_inner.kp = 0.12f,
	.yaw_inner.ki = 0.0f,
	.yaw_inner.kd = 0.0f,
	.yaw_inner.integral_max = 0.0f,
	.yaw_inner.out_max = 10.0f,
	.yaw_inner.a = 1,
};

void Gimbal_Yaw_Init(Gimbal_Yaw_t *Gimbal_Yaw)
{
    Yaw_Motor.single_init(&Yaw_Motor);
	Gimbal_Yaw->update = Gimbal_Yaw_Update;
    C_Board_Rx.heartbeat = 200;

	//单发力矩
    Yaw_Motor.tx_info->Kp = 0.0f;
    Yaw_Motor.tx_info->Kd = 0.0f;
    Yaw_Motor.tx_info->target_angle = 0.0f;
    Yaw_Motor.tx_info->target_speed = 0.0f;
    Yaw_Motor.tx_info->torque = 0.0f;
	Yaw_Motor.single_set_torque(&Yaw_Motor);
}

static void Gimbal_Yaw_Update(Gimbal_Yaw_t *gimbal)
{
    float dead_deg;
	uint8_t mode = YAW_MEC;

	// Yaw 保护
    if(Yaw_Motor.state->status != DEV_ONLINE ||
       C_Board_Rx.heartbeat > 100 ||
       C_Board_Rx.gimbal_mode == YAW_SLEEP)
	{
        pid_clear(&gimbal->yaw_outer);
        pid_clear(&gimbal->yaw_inner);
        Yaw_Motor.tx_info->Kp = 0.0f;
        Yaw_Motor.tx_info->Kd = 0.0f;
        Yaw_Motor.tx_info->target_angle = 0.0f;
        Yaw_Motor.tx_info->target_speed = 0.0f;
        Yaw_Motor.tx_info->torque = 0.0f;
        Yaw_Motor.single_set_torque(&Yaw_Motor);
        C_Board_Rx.heartbeat++;
        return;
    }

	//必须陀螺仪零偏校准完才能进陀螺仪
    if(C_Board_Rx.gimbal_mode == YAW_IMU &&
	   imu_sensor.work_state.cali_end)
    {
        mode = YAW_IMU;
    }
    if(mode == YAW_IMU)
    {
        float coupling = imu_sensor.info->base_info.yaw -
                         Yaw_Motor.rx_info->motor_angle * RAD2DEG;
        gimbal->target_angle = Wrap180(C_Board_Rx.yaw_mec_tar * RAD2DEG + coupling);
        gimbal->current_angle = imu_sensor.info->base_info.yaw;
        gimbal->ang_vel = imu_sensor.info->base_info.ave_rate_yaw;
        gimbal->yaw_outer.kp = GYRO_OUTER_KP;
        gimbal->yaw_inner.kp = GYRO_INNER_KP;
        dead_deg = GYRO_DEAD_DEG;
    }
    else
    {
        gimbal->target_angle = C_Board_Rx.yaw_mec_tar * RAD2DEG;
        gimbal->current_angle = Yaw_Motor.rx_info->motor_angle * RAD2DEG;
        gimbal->ang_vel = imu_sensor.info->base_info.ave_rate_yaw;
        gimbal->yaw_outer.kp = MEC_OUTER_KP;
        gimbal->yaw_inner.kp = MEC_INNER_KP;
        dead_deg = YAW_DEAD_DEG;
    }

	//位置外环
    gimbal->yaw_outer.target = gimbal->target_angle;
    gimbal->yaw_outer.measure = gimbal->current_angle;
    pid_err_cal(&gimbal->yaw_outer);
    gimbal->yaw_outer.err = Wrap180(gimbal->yaw_outer.err);
    if(fabsf(gimbal->yaw_outer.err) < dead_deg)
	{
		gimbal->yaw_inner.target = 0.0f;
	}

    //平方根制动曲线
    else if (mode == YAW_IMU)
    {
        /* 死区修正: 距离从死区边界算, 死区边界处 w=0(消除 49dps 阶跃导致的晃), 大角度几乎不减速 */
        float e2 = fabsf(gimbal->yaw_outer.err) - dead_deg;
        if(e2 < 0.0f)
        {
            e2 = 0.0f;
        }
        float w = sqrtf(2 * YAW_BRAKE_ALPHA * e2);
        if(w > YAW_CRUISE_DPS)
        {
            w = YAW_CRUISE_DPS;
        }
        gimbal->yaw_inner.target = (gimbal->yaw_outer.err > 0.0f)? w: - w;
    }
    else
    {
        single_pid_ctrl(&gimbal->yaw_outer);
        gimbal->yaw_inner.target = gimbal->yaw_outer.out;
    }

	//速度内环
    gimbal->yaw_inner.measure = gimbal->ang_vel;
    pid_err_cal(&gimbal->yaw_inner);
    single_pid_ctrl(&gimbal->yaw_inner);
    gimbal->output_torque = gimbal->yaw_inner.out;

	//单发力矩
    Yaw_Motor.tx_info->Kp = 0.0f;
    Yaw_Motor.tx_info->Kd = 0.0f;
    Yaw_Motor.tx_info->target_angle = 0.0f;
    Yaw_Motor.tx_info->target_speed = 0.0f;
    Yaw_Motor.tx_info->torque = gimbal->output_torque;
    Yaw_Motor.single_set_torque(&Yaw_Motor);
    C_Board_Rx.heartbeat++;
}
