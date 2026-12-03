/**
 * @file  device.c
 */
 
/* Includes ------------------------------------------------------------------*/
#include "device.h"

/* Private macro -------------------------------------------------------------*/
/* Private function prototypes -----------------------------------------------*/
/* Private typedef -----------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* Exported variables --------------------------------------------------------*/


/* Private functions ---------------------------------------------------------*/
/* Exported functions --------------------------------------------------------*/
void DEVICE_Init(void)
{
	imu_sensor.init(&imu_sensor);
	rc_sensor.init(&rc_sensor);
	rm_motor_list_init();
    kt_motor_list_init();
	ht_motor_list_init();
	dm_motor_list_init();
}


/* 心跳: 失联检测, 必须周期调用(1ms) */
void DEVICE_Heart_Beat(void)
{
	imu_sensor.heart_beat(&imu_sensor.work_state);
	rc_sensor.heart_beat(&rc_sensor);
	rm_motor_list_heart_beat();
	kt_motor[0].heartbeat(&kt_motor[0]);
}
