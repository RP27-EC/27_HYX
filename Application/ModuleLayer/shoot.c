#include "shoot.h"
#include "gimbal_yaw.h"


/*=================== 摩擦轮 ===================*/

Fric_t Fric;

static void Fric_Work(void);
static void Fric_Output(uint8_t state);
static float Dial_SafetyCheck(float iq_cmd);

void Fric_Init(void)
{
    Fric.work = Fric_Work;
    Fric.L_speed_rpm = 0.0f;
    Fric.R_speed_rpm = 0.0f;
    Fric.L_target_rpm = 0.0f;
    Fric.R_target_rpm = 0.0f;
    Fric.L_out = 0.0f;
    Fric.R_out = 0.0f;
	Fric.target_rpm = 2000.0f;
    Fric.enabled = 0;
    pid_clear(L_Fric.ctrl->speed_ctrl);
    pid_clear(R_Fric.ctrl->speed_ctrl);
    Fric_Output(0);
}

static void Fric_Work(void)
{
    Fric.L_speed_rpm = (float)L_Fric.rx_info->encoder_speed;
    Fric.R_speed_rpm = (float)R_Fric.rx_info->encoder_speed;

    //发射机构使能条件
    if((C_Board_Rx.rc_sw1 == RC_SW_MID || C_Board_Rx.rc_sw1 == RC_SW_DOWN) &&
       C_Board_Rx.rc_online &&
       C_Board_Rx.heartbeat < 100 &&
       L_Fric.state->status == DEV_ONLINE &&
       R_Fric.state->status == DEV_ONLINE)
    {
        Fric.enabled = 1;
    }
    else
    {
        Fric.enabled = 0;
    }

    //关控保护
    if(!Fric.enabled)
    {
        Fric.L_target_rpm = 0.0f;
        Fric.R_target_rpm = 0.0f;
        Fric.L_out = 0.0f;
        Fric.R_out = 0.0f;
        pid_clear(L_Fric.ctrl->speed_ctrl);
        pid_clear(R_Fric.ctrl->speed_ctrl);
        Fric_Output(0);
        return;
    }

    //左右两摩擦轮转速相反
    Fric.L_target_rpm =  Fric.target_rpm;
    Fric.R_target_rpm = -Fric.target_rpm;

    //左摩擦轮速度单环
    L_Fric.ctrl->speed_ctrl->target = Fric.L_target_rpm;
    L_Fric.ctrl->speed_ctrl->measure = Fric.L_speed_rpm;
    pid_err_cal(L_Fric.ctrl->speed_ctrl);
    single_pid_ctrl(L_Fric.ctrl->speed_ctrl);
    Fric.L_out = L_Fric.ctrl->speed_ctrl->out;

    //右摩擦轮速度单环
    R_Fric.ctrl->speed_ctrl->target = Fric.R_target_rpm;
    R_Fric.ctrl->speed_ctrl->measure = Fric.R_speed_rpm;
    pid_err_cal(R_Fric.ctrl->speed_ctrl);
    single_pid_ctrl(R_Fric.ctrl->speed_ctrl);
    Fric.R_out = R_Fric.ctrl->speed_ctrl->out;
    Fric_Output(1);
}

//摩擦轮力矩输出
static void Fric_Output(uint8_t state)
{
    if(state)
    {
        L_Fric.tx_info->torque = Fric.L_out;
        R_Fric.tx_info->torque = Fric.R_out;
    }
    else
    {
        L_Fric.tx_info->torque = 0.0f;
        R_Fric.tx_info->torque = 0.0f;
    }
    RM_Group.group_set_torque(&RM_Group);
}

/*==================== 拨盘 ====================*/
static float dial_target_dps;

Dial_t Dial=
{
	.speed=
	{
		.kp = 0.26f,
		.ki = 0.008f,
		.kd = 1.4f,
		.a = 1.0f,
		.integral_max = 500.0f,
		.out_max = 1000.0f,
	},
	
	.pos_inner=
	{
		.kp = 0.2f,
		.ki = 0.0f,
		.kd = 0.0f,
		.a = 1.0f,
		.integral_max = 0.0f,
		.out_max = 1000.0f,
	},
	
	.pos_outer=
	{
		.kp = 0.05f,
		.ki = 0.0f,
		.kd = 0.0f,
		.a = 1.0f,
		.integral_max = 0.0f,
		.out_max = 6000.0f,
	},

	.cfg =
	{
		.stuck_spd          = 10.0f,
		.stuck_cur          = 200.0f,
		.stuck_iq           = 300.0f,
		.stuck_confirm_tick = 100,
		.temp_max           = 75,
		.fault_reset_tick   = 50,
		.unjam_step_timeout = 200,
		.unjam_reach_err    = 6553.6f,
		.unjam_try_max      = 2,
		.unjam_ok_spd       = 500.0f,
		.unjam_ok_tick      = 100,
		.fire_dps_th        = 300,
		.fire_dps           = 6000.0f,
	},
};

//堵转处理 & 超温保护
static float Dial_SafetyCheck(float iq_cmd)
{
	float  cur = (float)kt_motor[0].KT_motor_info.rx_info.current;
	float  spd = (float)kt_motor[0].KT_motor_info.rx_info.speed;
	int8_t tmp = kt_motor[0].KT_motor_info.rx_info.temperature;

	//卸力档
	if(Dial.mode == 0)
	{
		Dial.stuck.tick = 0;
		if(Dial.stuck.state != DIAL_OK)
		{
			if(++Dial.stuck.hold >= Dial.cfg.fault_reset_tick)
			{
				Dial.stuck.state = DIAL_OK;
				Dial.stuck.hold = 0;
			}
		}
		return 0.0f;
	}

	//温度超限
	if(tmp >= Dial.cfg.temp_max)
	{
		Dial.stuck.state = DIAL_TEMP;
	}

	//解卡过程中不判堵转(靠每步限时保护) 否则退弹起步阶段转速低会被误判
	if(Dial.unjam.step != DIAL_UNJAM_NONE && Dial.stuck.state == DIAL_OK)
	{
		Dial.stuck.tick = 0;
		return iq_cmd;
	}

	//堵转且电流超阈值
	if(fabsf(spd) < Dial.cfg.stuck_spd &&
	   (fabsf(cur) > Dial.cfg.stuck_cur || fabsf(iq_cmd) > Dial.cfg.stuck_iq))
	{
		if(Dial.stuck.tick < Dial.cfg.stuck_confirm_tick)
		{
			Dial.stuck.tick++;
		}
		if(Dial.stuck.tick >= Dial.cfg.stuck_confirm_tick)
		{
			Dial.stuck.state = DIAL_STUCK;
		}
	}
	else
	{
		//转起来了或没在用力->计时清零
		Dial.stuck.tick = 0;    
	}

	//故障期间强制卸力
	if(Dial.stuck.state != DIAL_OK)
	{
		pid_clear(&Dial.speed);
		pid_clear(&Dial.pos_inner);
		pid_clear(&Dial.pos_outer);
		Dial.stuck.hold = 0;
		return 0.0f;
	}

	return iq_cmd;
}

void Dial_Init(void)
{
	Dial.outer_tar  = 0.0f;
	Dial.stuck.tick = 0;
	Dial.stuck.state = DIAL_OK;
	Dial.stuck.hold = 0;
	Dial.unjam.step = DIAL_UNJAM_NONE;
	Dial.unjam.cnt  = 0;
	Dial.unjam.ok_tick = 0;
	Dial.unjam.tick = 0;
	Dial.unjam.base = 0.0f;
	Dial.mode = 0;
	Dial.enabled = 0;
	pid_clear(&Dial.speed);
	pid_clear(&Dial.pos_inner);
	pid_clear(&Dial.pos_outer);
}

void Dial_Work(void)
{
	static uint8_t last_mode = 0xFF;
	static uint8_t fire_last = 0xFF;
	uint8_t ready;
	pid_ctrl_t *inner;
	float inner_out;

	Dial.pos_outer.measure = (float)(int32_t)kt_motor[0].KT_motor_info.rx_info.encoder_sum;
	//摩擦轮使能判断
	ready = (C_Board_Rx.rc_online &&
	         C_Board_Rx.heartbeat < 100 &&
	         C_Board_Rx.gimbal_mode != YAW_SLEEP &&
	         Fric.enabled);          

	//左拨杆上位拨盘卸力 中位单发 下位连发
	if(!ready)                               Dial.mode = 0;
	else if(C_Board_Rx.rc_sw1 == RC_SW_MID)  Dial.mode = 2;
	else if(C_Board_Rx.rc_sw1 == RC_SW_DOWN) Dial.mode = 1;
	else                                     Dial.mode = 0;
	Dial.enabled = (Dial.mode != 0) ? 1 : 0;

	//切模式清积分并将当前位置设为外环目标
	if(Dial.mode != last_mode)
	{
		pid_clear(&Dial.speed);
		pid_clear(&Dial.pos_inner);
		pid_clear(&Dial.pos_outer);
		Dial.outer_tar = Dial.pos_outer.measure;

		//切模式放弃解卡
		Dial.unjam.step = DIAL_UNJAM_NONE;   
		Dial.unjam.cnt  = 0;
		if(Dial.stuck.state == DIAL_STUCK)
		{
			Dial.stuck.state      = DIAL_OK;
			Dial.stuck.hold = 0;
			Dial.stuck.tick = 0;
		}

		fire_last = C_Board_Rx.wheel_fire_cnt;
		last_mode = Dial.mode;
	}

	if(Dial.mode == 0)
	{
		//关闭发射->拨盘卸力
		pid_clear(&Dial.speed);
		pid_clear(&Dial.pos_inner);
		pid_clear(&Dial.pos_outer);
		Dial_SafetyCheck(0.0f);
		kt_motor[0].W_iqControl(&kt_motor[0], 0);
		kt_motor[0].tx_W_cmd(&kt_motor[0], TORQUE_CLOSE_LOOP_ID);
		return;
	}

	if(Dial.mode == 1)
	{
		if(Dial.unjam.step == DIAL_UNJAM_NONE && Dial.stuck.state == DIAL_STUCK &&
		   Dial.unjam.cnt < Dial.cfg.unjam_try_max)
		{
			Dial.unjam.cnt++;
			Dial.unjam.base = Dial.pos_outer.measure;
			Dial.unjam.step = DIAL_UNJAM_REVERSE;
			Dial.outer_tar  = Dial.pos_outer.measure - DIAL_ONE_BULLET_CNT;
			Dial.unjam.tick = 0;
			Dial.stuck.state = DIAL_OK;
		}

		if(Dial.unjam.step != DIAL_UNJAM_NONE)
		{
			float ue = Dial.outer_tar - Dial.pos_outer.measure;

			if(Dial.unjam.step == DIAL_UNJAM_REVERSE)
			{
				if(fabsf(ue) < Dial.cfg.unjam_reach_err || ++Dial.unjam.tick > Dial.cfg.unjam_step_timeout)
				{
					Dial.unjam.step = DIAL_UNJAM_RELOAD;
					Dial.outer_tar  = Dial.pos_outer.measure + DIAL_ONE_BULLET_CNT;
					Dial.unjam.tick = 0;
				}
			}
			else
			{
				if(fabsf(ue) < Dial.cfg.unjam_reach_err || ++Dial.unjam.tick > Dial.cfg.unjam_step_timeout)
				{
					Dial.unjam.step = DIAL_UNJAM_NONE;
					Dial.outer_tar  = Dial.unjam.base;
					Dial.unjam.tick = 0;
				}
			}

			Dial.pos_outer.target = Dial.outer_tar;
			pid_err_cal(&Dial.pos_outer);
			single_pid_ctrl(&Dial.pos_outer);
			inner_out = Dial.pos_outer.out;
			if(inner_out >  8000.0f) inner_out =  8000.0f;
			if(inner_out < -8000.0f) inner_out = -8000.0f;
			inner = &Dial.pos_inner;
			inner->target = inner_out;
		}
		else
		{
			if(C_Board_Rx.rc_wheel > Dial.cfg.fire_dps_th)
			{
				dial_target_dps = Dial.cfg.fire_dps;
			}
			else
			{
				dial_target_dps = 0.0f;
			}
			inner = &Dial.speed;
			inner->target = dial_target_dps;
		}

		//解卡结束后转速恢复正常或拨轮松开持续0.1s->清解卡次数
		{
			float spd_now = (float)kt_motor[0].KT_motor_info.rx_info.speed;
			if(Dial.unjam.step == DIAL_UNJAM_NONE && Dial.unjam.cnt > 0 &&
			   (fabsf(spd_now) > Dial.cfg.unjam_ok_spd || C_Board_Rx.rc_wheel <= Dial.cfg.fire_dps_th))
			{
				if(++Dial.unjam.ok_tick >= Dial.cfg.unjam_ok_tick)
				{
					Dial.unjam.cnt     = 0;
					Dial.unjam.ok_tick = 0;
				}
			}
			else
			{
				Dial.unjam.ok_tick = 0;
			}
		}
	}
	else
	{
		//位置串级
		if(C_Board_Rx.wheel_fire_cnt != fire_last)
		{
			if(fire_last != 0xFF)
			{
				Dial.outer_tar += DIAL_ONE_BULLET_CNT;
			}
			fire_last = C_Board_Rx.wheel_fire_cnt;
			//新开一发->重计解卡次数
			Dial.unjam.cnt = 0;   
			Dial.unjam.ok_tick = 0;
		}

		//卡弹自动解卡:退一格再回一格
		if(Dial.unjam.step == DIAL_UNJAM_NONE)
		{
			if(Dial.stuck.state == DIAL_STUCK && Dial.unjam.cnt < Dial.cfg.unjam_try_max)
			{
				Dial.unjam.cnt++;
				//记住原目标角
				Dial.unjam.base = Dial.outer_tar;                 
				Dial.unjam.step = DIAL_UNJAM_REVERSE;
				Dial.outer_tar  = Dial.pos_outer.measure - DIAL_ONE_BULLET_CNT;
				Dial.unjam.tick = 0;
				//解锁发力矩退弹
				Dial.stuck.state      = DIAL_OK;                        
			}
		}
		else if(Dial.unjam.step == DIAL_UNJAM_REVERSE)
		{
			float ue = Dial.outer_tar - Dial.pos_outer.measure;
			if(fabsf(ue) < Dial.cfg.unjam_reach_err || ++Dial.unjam.tick > Dial.cfg.unjam_step_timeout)
			{
				Dial.unjam.step = DIAL_UNJAM_RELOAD;
				Dial.outer_tar  = Dial.pos_outer.measure + DIAL_ONE_BULLET_CNT;
				Dial.unjam.tick = 0;
			}
		}
		else
		{
			float ue = Dial.outer_tar - Dial.pos_outer.measure;
			if(fabsf(ue) < Dial.cfg.unjam_reach_err || ++Dial.unjam.tick > Dial.cfg.unjam_step_timeout)
			{
				Dial.unjam.step = DIAL_UNJAM_NONE;
				//回原目标把弹补完
				Dial.outer_tar  = Dial.unjam.base;                
				Dial.unjam.tick = 0;
			}
		}
		//位置外环
		Dial.pos_outer.target = Dial.outer_tar;
		pid_err_cal(&Dial.pos_outer);
		single_pid_ctrl(&Dial.pos_outer);

		//外环输出限幅后作为内环目标转速
		inner_out = Dial.pos_outer.out;
		if(inner_out >  8000.0f) inner_out =  8000.0f;
		if(inner_out < -8000.0f) inner_out = -8000.0f;
		inner = &Dial.pos_inner;
		inner->target = inner_out;
	}

	//速度内环
	inner->measure = (float)kt_motor[0].KT_motor_info.rx_info.speed;
	pid_err_cal(inner);
	single_pid_ctrl(inner);

	//内环输出限幅
	inner_out = inner->out;
	if(inner_out >  1000.0f) inner_out =  1000.0f;
	if(inner_out < -1000.0f) inner_out = -1000.0f;
	inner_out = Dial_SafetyCheck(inner_out);
	kt_motor[0].W_iqControl(&kt_motor[0], (int16_t)inner_out);
	kt_motor[0].tx_W_cmd(&kt_motor[0], TORQUE_CLOSE_LOOP_ID);
}
