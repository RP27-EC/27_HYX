#include "gimbal_pitch.h"
#include "gimbal_yaw.h"
#include "imu_sensor.h"
#include "motor.h"
#include "rp_math.h"
#include "arm_math.h"


static float pitch_ofs = 0.0f;//陀螺仪进场对齐偏移
static uint8_t pitch_last_mode = 0xFF;

static void Gimbal_Pitch_Update(Gimbal_Pitch_t *Pitch);
static void Pitch_Output_Zero(Gimbal_Pitch_t *Pitch);

Gimbal_Pitch_t Gimbal_Pitch=
{	
	//位置外环
	.outer.kp = 10.0f,
	.outer.ki= 0.0f,
	.outer.integral_max = 0.0f,
	.outer.out_max = 100.0f,
	.outer.a = 1,
	
	//速度内环
	.inner.kp = 0.023,
	.inner.ki = 0.0f,
	.inner.kd = 0.0f,
	.inner.integral_max = 0.0f,
	.inner.out_max = 8.0f,
	.inner.a = 1,
}; 


void Gimbal_Pitch_Init(Gimbal_Pitch_t *Pitch)
{
	Pitch->update = Gimbal_Pitch_Update,
	Pitch->motor_angle = 0.0f;
	Pitch->mec_360_deg = 0.0f;
	Pitch->mec_speed_dps = 0.0f;
	Pitch->target_deg = 0.0f;
	Pitch->out_torque = 0.0f;
	Pitch->gravity_f = 1.0f;
    Pitch_Output_Zero(Pitch);
}

// Pitch 卸力
static void Pitch_Output_Zero(Gimbal_Pitch_t *Pitch)
{
    pitch_last_mode = 0xFF;
    pid_clear(&Pitch->outer);
    pid_clear(&Pitch->inner);
    Pitch->out_torque = 0.0f;
    Pitch->gravity_f = 0.0f;
    Pitch_Motor.tx_info->Kp = 0.0f;
    Pitch_Motor.tx_info->Kd = 0.0f;
    Pitch_Motor.tx_info->target_angle = 0.0f;
    Pitch_Motor.tx_info->target_speed = 0.0f;
    Pitch_Motor.tx_info->torque = 0.0f;
    Pitch_Motor.single_set_torque(&Pitch_Motor);
}

static void Gimbal_Pitch_Update(Gimbal_Pitch_t *Pitch)
{
    //关控保护
    if(Pitch_Motor.state->status != DEV_ONLINE ||
       C_Board_Rx.heartbeat > 100 ||
       C_Board_Rx.gimbal_mode == YAW_SLEEP)
    {
        Pitch_Output_Zero(Pitch);
        return;
    }
    Pitch->motor_angle = motor_half_cycle(Pitch_Motor.rx_info->motor_angle -
                                          PITCH_FRONT, 2 * PI);
    Pitch->mec_360_deg = Pitch->motor_angle * RAD2DEG;
    Pitch->mec_speed_dps = Pitch_Motor.rx_info->speed * RAD2DEG;
    Pitch->target_deg = C_Board_Rx.pitch_mec_tar * RAD2DEG;
    Pitch->gravity_f = 1.0f;

	//陀螺仪进场对齐
	if(C_Board_Rx.gimbal_mode == YAW_IMU)
	{
		if(pitch_last_mode == YAW_MEC)
		{
			pitch_ofs = imu_sensor.info->base_info.pitch - Pitch->target_deg;
		}
		else if(pitch_last_mode != YAW_IMU)
		{
			pitch_ofs = imu_sensor.info->base_info.pitch - Pitch->mec_360_deg;
		}
		Pitch->target_deg += pitch_ofs;
	}
	pitch_last_mode = C_Board_Rx.gimbal_mode;
	if(C_Board_Rx.gimbal_mode == YAW_IMU)
	{
		//陀螺仪模式 Pitch 必须指向世界系
		float coupling = imu_sensor.info->base_info.pitch - Pitch->mec_360_deg;
		float rel_tar = Pitch->target_deg - coupling;
		if (rel_tar > PITCH_MAX_DEG)
		{
		    rel_tar = PITCH_MAX_DEG;
		}
		if (rel_tar < PITCH_MIN_DEG)
		{
		    rel_tar = PITCH_MIN_DEG;
		}
		Pitch->target_deg = rel_tar + coupling;
	}
	else
	{
		if (Pitch->target_deg > PITCH_MAX_DEG)
		{
		    Pitch->target_deg = PITCH_MAX_DEG;
		}
		if (Pitch->target_deg < PITCH_MIN_DEG)
		{
		    Pitch->target_deg = PITCH_MIN_DEG;
		}
	}
	float measure_deg, speed_dps;
	if(C_Board_Rx.gimbal_mode == YAW_IMU)
	{
		measure_deg = imu_sensor.info->base_info.pitch;
		speed_dps = imu_sensor.info->base_info.rate_pitch;
	}
	else
	{
		measure_deg = Pitch->mec_360_deg;
		speed_dps = Pitch->mec_speed_dps;
	}

    //位置外环
    Pitch->outer.target = Pitch->target_deg;
	Pitch->outer.measure = measure_deg;
    pid_err_cal(&Pitch->outer);
    Pitch->outer.err = Wrap180(Pitch->outer.err);
    if (fabsf(Pitch->outer.err) < PITCH_DEAD_DEG)
    {
        Pitch->inner.target = 0.0f;
    }
    else
    {
        single_pid_ctrl(&Pitch->outer);
        Pitch->inner.target = Pitch->outer.out;
    }

    //速度内环
	Pitch->inner.measure = speed_dps;
    pid_err_cal(&Pitch->inner);
    single_pid_ctrl(&Pitch->inner);
	Pitch->out_torque = Pitch->inner.out + Pitch->gravity_f;

    //输出限制+单发力矩
    if (Pitch->out_torque > PITCH_OUT_MAX)
    {
        Pitch->out_torque = PITCH_OUT_MAX;
    }
    if (Pitch->out_torque < -PITCH_OUT_MAX)
    {
        Pitch->out_torque = -PITCH_OUT_MAX;
    }
    Pitch_Motor.tx_info->Kp = 0.0f;
    Pitch_Motor.tx_info->Kd = 0.0f;
    Pitch_Motor.tx_info->target_angle = 0.0f;
    Pitch_Motor.tx_info->target_speed = 0.0f;
    Pitch_Motor.tx_info->torque = Pitch->out_torque;
    Pitch_Motor.single_set_torque(&Pitch_Motor);
}
