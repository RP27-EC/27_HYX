#include "gimbal_yaw.h"
#include "rc_sensor.h"
#include "gimbal_motor.h"
#include "chassis.h"
								   
Gimbal_Yaw_t Gimbal_Yaw;           
								   
static void Yaw_Mec_Target_Config(void);
static void Yaw_Gyro_Target_Config(void);
static void Yaw_Pitch_Ctrl(Gimbal_Yaw_t *Gimbal_Yaw);
static void Yaw_Knob_Ctrl(Gimbal_Yaw_t *Gimbal_Yaw);
static void Uturn_Start(void);
static void Gimbal_Yaw_Update(Gimbal_Yaw_t *Gimbal_Yaw);

void Gimbal_Yaw_Init(Gimbal_Yaw_t *Gimbal_Yaw)
{
    Gimbal_Yaw->update = Gimbal_Yaw_Update;
	Gimbal_Yaw->mode = YAW_SLEEP;
    Gimbal_Yaw->posi = YAW_FRONT;
    Gimbal_Yaw->tar.gyro_tar = 0.0f;
	
}

static void Yaw_Mec_Target_Config(void)
{
    float m = Board_Rx.yaw_mec;

    //选离当前机械角最近的稳定位置
    float df = fabsf(Wrap180((m - YAW_FRONT_RAD) * RAD2DEG));
    float db = fabsf(Wrap180((m - YAW_BACK_RAD) * RAD2DEG));

	//10度滞环防临界抖动
    if(db + 10.0f < df)
    {
        Gimbal_Yaw.posi = YAW_BACK;
    }
    else if(df + 10.0f < db) Gimbal_Yaw.posi = YAW_FRONT;
    Gimbal_Yaw.target_rad = (Gimbal_Yaw.posi == YAW_BACK)?YAW_BACK_RAD:YAW_FRONT_RAD;
}

static void Yaw_Gyro_Target_Config(void)
{
    float stick = RC_RIGH_CH_LR_VALUE / RC_MAX;
	stick = DeathZoom(stick,0.0f,0.1f);

    //掉头状态锁摇杆积分
    if(!Gimbal_Yaw.uturn.gyro_on)
    {
        Gimbal_Yaw.tar.gyro_tar += -stick * GYRO_YAW_SENS * CTRL_DT;
    }
    Gimbal_Yaw.tar.gyro_tar = Wrap180(Gimbal_Yaw.tar.gyro_tar);
    Gimbal_Yaw.target_rad = Wrap180(Gimbal_Yaw.tar.gyro_tar - (Board_Rx.yaw_imu * RAD2DEG - Board_Rx.yaw_mec * RAD2DEG)) * DEG2RAD;
}

static void Uturn_Start(void)
{
	//防下次上控掉头响应
	if(Gimbal_Yaw.mode == YAW_SLEEP)
	{
	    return;
	}
    if(Gimbal_Yaw.uturn.gyro_on)
    {
        return;
    }
    Gimbal_Yaw.uturn.world_tar = Wrap180(Board_Rx.yaw_imu * RAD2DEG + 180.0f);                                
    Gimbal_Yaw.tar.gyro_tar = Wrap180(Gimbal_Yaw.tar.gyro_tar + 180.0f);
    Gimbal_Yaw.uturn.gyro_tick = 0;
    Gimbal_Yaw.uturn.gyro_on = 1;
}

static void Yaw_Pitch_Ctrl(Gimbal_Yaw_t *Gimbal_Yaw)
{
	static uint8_t pitch_mec_was = 0xFF;
	if(Gimbal_Yaw->mode == YAW_MEC && pitch_mec_was != YAW_MEC)
	{
		if(pitch_mec_was == YAW_GYRO)
		{
		    Gimbal_Yaw->tar.pitch_mec = Board_Rx.pitch_mec * RAD2DEG;
		}
		else
			Gimbal_Yaw->tar.pitch_mec = 0.0f;
	}

	//用切入的机械角来算陀螺仪的世界目标角范围
	if(Gimbal_Yaw->mode == YAW_GYRO && pitch_mec_was != YAW_GYRO)
	{
		Gimbal_Yaw->tar.pitch_entry = Board_Rx.pitch_mec * RAD2DEG;
		Gimbal_Yaw->tar.pitch_imu = 0.0f;
	}
	pitch_mec_was = Gimbal_Yaw->mode;

    //右摇杆上下映射
	if(Gimbal_Yaw->mode != YAW_SLEEP)
	{
		float stp = RC_RIGH_CH_UD_VALUE / RC_MAX;
		stp = DeathZoom(stp,0.0f,0.06f);
		if(Gimbal_Yaw->mode == YAW_MEC)
		{
			Gimbal_Yaw->tar.pitch_mec += stp * PITCH_TAR_SENS * CTRL_DT;
			if(Gimbal_Yaw->tar.pitch_mec > PITCH_TAR_MAX_DEG)
			{
			    Gimbal_Yaw->tar.pitch_mec = PITCH_TAR_MAX_DEG;
			}
			if(Gimbal_Yaw->tar.pitch_mec < PITCH_TAR_MIN_DEG)
			{
			    Gimbal_Yaw->tar.pitch_mec = PITCH_TAR_MIN_DEG;
			}
			Board_Tx.pitch_mec_tar = Gimbal_Yaw->tar.pitch_mec * DEG2RAD;
		}
		else
		{
			//没到界或往回走才积分
			float imu_max = PITCH_TAR_MAX_DEG - Gimbal_Yaw->tar.pitch_entry;
			float imu_min = PITCH_TAR_MIN_DEG - Gimbal_Yaw->tar.pitch_entry;
			if((Gimbal_Yaw->tar.pitch_imu < imu_max || stp < 0) && (Gimbal_Yaw->tar.pitch_imu > imu_min || stp > 0))
			{
			    Gimbal_Yaw->tar.pitch_imu += stp * PITCH_TAR_SENS * CTRL_DT;
			}
			if(Gimbal_Yaw->tar.pitch_imu > imu_max)
			{
			    Gimbal_Yaw->tar.pitch_imu = imu_max;
			}
			if(Gimbal_Yaw->tar.pitch_imu < imu_min)
			{
			    Gimbal_Yaw->tar.pitch_imu = imu_min;
			}
			Board_Tx.pitch_mec_tar = (Gimbal_Yaw->tar.pitch_entry + Gimbal_Yaw->tar.pitch_imu) * DEG2RAD;
		}
	}
}

//左拨轮控制映射
static void Yaw_Knob_Ctrl(Gimbal_Yaw_t *Gimbal_Yaw)
{
	//上推边沿->掉头(除小陀螺)
	if(rc_sensor.info->thumbwheel.step[RC_TB_UP] != Gimbal_Yaw->knob.up_last[0] || 
	   rc_sensor.info->thumbwheel.step[RC_TB_MU] != Gimbal_Yaw->knob.up_last[1])
    {
        Gimbal_Yaw->knob.up_last[0] = rc_sensor.info->thumbwheel.step[RC_TB_UP];
        Gimbal_Yaw->knob.up_last[1] = rc_sensor.info->thumbwheel.step[RC_TB_MU];

        if(Gimbal_Yaw->mode == YAW_MEC)
        {
            if(!Gimbal_Yaw->uturn.mec_hold)
            {
                Gimbal_Yaw->posi = (Gimbal_Yaw->posi == YAW_BACK) ? YAW_FRONT : YAW_BACK;
                Gimbal_Yaw->uturn.mec_hold = 1;
                Gimbal_Yaw->uturn.mec_tick = 0;
            }
        }
        else if(Gimbal_Yaw->mode == YAW_GYRO && RC_SW2_VALUE != RC_SW_DOWN)
        {
            Uturn_Start();
        }
    }

    //下拨边沿检测
    if(rc_sensor.info->thumbwheel.step[RC_TB_DN] != Gimbal_Yaw->knob.dn_last[0] || 
       rc_sensor.info->thumbwheel.step[RC_TB_MD] != Gimbal_Yaw->knob.dn_last[1])
    {
        Gimbal_Yaw->knob.dn_last[0] = rc_sensor.info->thumbwheel.step[RC_TB_DN];
        Gimbal_Yaw->knob.dn_last[1] = rc_sensor.info->thumbwheel.step[RC_TB_MD];

        if(RC_SW1_VALUE == RC_SW_MID)
        {
            Gimbal_Yaw->knob.fire_cnt++;
        }
    }
}

static void Gimbal_Yaw_Update(Gimbal_Yaw_t *Gimbal_Yaw)
{
    if(!Board_Rx_Seen ||
	   rc_sensor.errno == DEV_ID_ERR || 
	   rc_sensor.work_state == DEV_OFFLINE || 
	   Board_Rx.heartbeat > 100)
         Gimbal_Yaw->mode = YAW_SLEEP;
    else if(RC_SW2_VALUE == RC_SW_UP)	   //上位->机械
         Gimbal_Yaw->mode = YAW_MEC;       //中位->陀螺仪 
    else Gimbal_Yaw->mode = YAW_GYRO;      //下位->小陀螺 

	//关控清积分并置零标识位
	if(Gimbal_Yaw->mode == YAW_SLEEP)
	{
		Gimbal_Yaw->tar.gyro_tar = 0.0f;
		Gimbal_Yaw->tar.pitch_mec = 0.0f;
		Gimbal_Yaw->tar.pitch_imu = 0.0f;
		Gimbal_Yaw->uturn.gyro_on = 0;
		Gimbal_Yaw->uturn.mec_hold = 0;
		Gimbal_Yaw->uturn.mec_tick = 0;
		Gimbal_Yaw->uturn.gyro_tick = 0;
		Chassis_FollowReset();
	}
	static uint8_t yaw_gyro_was = 0xFF;

	//陀螺<->机械 Pitch 位置保持
	if(Gimbal_Yaw->mode == YAW_GYRO && yaw_gyro_was != YAW_GYRO)
	{
	    Gimbal_Yaw->tar.gyro_tar = Wrap180(Board_Rx.yaw_imu * RAD2DEG);
	}
	yaw_gyro_was = Gimbal_Yaw->mode;

	Yaw_Pitch_Ctrl(Gimbal_Yaw);
	//关控->开控后0.1s内持续同步拨轮边沿
	static uint8_t  yaw_mode_was   = 0xFF;
	static uint16_t knob_sync_tick = 0;
	if(yaw_mode_was == YAW_SLEEP && Gimbal_Yaw->mode != YAW_SLEEP)
	{
		knob_sync_tick = 100;
	}
	if(knob_sync_tick > 0)
	{
		knob_sync_tick--;
		Gimbal_Yaw->knob.up_last[0] = rc_sensor.info->thumbwheel.step[RC_TB_UP];
		Gimbal_Yaw->knob.up_last[1] = rc_sensor.info->thumbwheel.step[RC_TB_MU];
		Gimbal_Yaw->knob.dn_last[0] = rc_sensor.info->thumbwheel.step[RC_TB_DN];
		Gimbal_Yaw->knob.dn_last[1] = rc_sensor.info->thumbwheel.step[RC_TB_MD];
	}
	yaw_mode_was = Gimbal_Yaw->mode;

	Yaw_Knob_Ctrl(Gimbal_Yaw);
    if(Gimbal_Yaw->mode != YAW_MEC)
    {
        Gimbal_Yaw->uturn.mec_hold = 0;
    }
	switch(Gimbal_Yaw->mode)
	{
		case YAW_SLEEP:
			Gimbal_Yaw->target_rad = Board_Rx.yaw_mec;
			break;
		case YAW_MEC:
			if(Gimbal_Yaw->uturn.mec_hold)
			{
				Gimbal_Yaw->target_rad = 
				(Gimbal_Yaw->posi == YAW_BACK) ? YAW_BACK_RAD : YAW_FRONT_RAD;
				{
					float u_err = Gimbal_Yaw->target_rad - Board_Rx.yaw_mec;
					while(u_err > PI) u_err -= 2 * PI;
					while(u_err < -PI) u_err += 2 * PI;

					//掉头成功->标识位置零
					if(fabsf(u_err) < 3.0f * DEG2RAD)
					{
					    Gimbal_Yaw->uturn.mec_hold = 0;
					}
				}
				//过2秒掉头失败->放弃
				if(++Gimbal_Yaw->uturn.mec_tick > 2000)
				{
				    Gimbal_Yaw->uturn.mec_hold = 0;
				}
			}
			else
			{
				Yaw_Mec_Target_Config();
			}
			break;
		case YAW_GYRO:
			Yaw_Gyro_Target_Config();
			break;
		default:
			break;
	}

    //换头状态判定
    if(Gimbal_Yaw->uturn.gyro_on)
    {
        float err = Board_Rx.yaw_imu * RAD2DEG - Gimbal_Yaw->uturn.world_tar;
        err = Wrap180(err);
        if(fabsf(err) <= 3.0f)
        {
            Gimbal_Yaw->uturn.gyro_on = 0;
        }
        //过2秒掉头失败->放弃
        if(++Gimbal_Yaw->uturn.gyro_tick > 2000)
        {
            Gimbal_Yaw->uturn.gyro_on = 0;
        }
    }
    if(Gimbal_Yaw->mode != YAW_GYRO)
    {
        Gimbal_Yaw->uturn.gyro_on = 0;
    }
    Board_Rx.heartbeat++;
    Board_Tx.gimbal_mode = (uint8_t)Gimbal_Yaw->mode;
    Board_Tx.rc_online = ((rc_sensor.errno == NONE_ERR) &&
                       (rc_sensor.work_state == DEV_ONLINE)) ? 1 : 0;
	Board_Tx.rc_sw1 = (uint8_t)RC_SW1_VALUE;
	Board_Tx.rc_wheel = rc_sensor.info->thumbwheel.value;
	Board_Tx.wheel_fire_cnt = Gimbal_Yaw->knob.fire_cnt;
    Board_Tx.yaw_mec_tar = Gimbal_Yaw->target_rad;
    Board_Send_To_C();
}
