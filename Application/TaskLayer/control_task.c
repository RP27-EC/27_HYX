/**
  ******************************************************************************
  * @file    control_task.c
  * @brief   
  ******************************************************************************
  */
#include "control_task.h"
#include "gimbal_yaw.h"
#include "gimbal_pitch.h"
#include "communicate.h"
#include "shoot.h"
#include "motor.h"

void StartControlTask(void const * argument)
{
	Gimbal_Yaw_Init(&Gimbal_Yaw);
	Gimbal_Pitch_Init(&Gimbal_Pitch);
	Fric_Init();
	Dial_Init();
	for(;;) 
	{
		if ((imu_sensor.work_state.err_code==IMU_NONE_ERR)||
			(imu_sensor.work_state.err_code==IMU_DATA_CALI))
			imu_sensor.update(&imu_sensor);
		Gimbal_Yaw.update(&Gimbal_Yaw);
		Gimbal_Pitch.update(&Gimbal_Pitch);
		{
			static uint8_t st_tick = 0;

			Dial_Work();
			if(!Dial.enabled && ++st_tick >= 20)
			{
				st_tick = 0;
				kt_motor[0].tx_R_cmd(&kt_motor[0], STATE2_ID);
			}
		}
		Fric.work();
		C_Board_Send();
		osDelay(1);
	}
}



