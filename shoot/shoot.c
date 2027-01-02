#include "shoot.h"
#include "PID.h"
#include "pid.h"
#include "can_init.h"
#include "can.h"
#include "user_init.h"
#include "remote.h"
#include <stdint.h>
#include <string.h>


Shoot shoot;
Motor_FeedbackTypeDef feeding_feedback;
Motor_FeedbackTypeDef friction_feedback[2];

int16_t shoot_data[3];
uint8_t Shoot_send[8];
float v1 = 2850;   /* 拨弹目标速度，待接入上层设定 */

/* ---------------- 换模式时需要清零的运行状态 ----------------
 * 原来分散在各控制函数里的函数内 static 改到文件作用域，
 * Shoot_State_Reset() 才能在模式切换时统一清掉，避免把上一个模式的
 * PID 积分、堵转恢复计时、摩擦轮就绪去抖、单发状态带到新模式。 */
static uint16_t stall_counter = 0;      /* 连续低速计数（Feeding_CONTROL） */
static uint8_t  stall_flag    = 0;      /* 1 = 堵转恢复中 */
static uint16_t recover_timer = 0;      /* 堵转恢复计时 */
static uint16_t ready_cnt     = 0;      /* 摩擦轮就绪去抖计数（Friction_Wheel_Ready） */

static SingleShotState state   = SINGLE_SHOT_HOMING;  /* 单发状态机 */
static uint8_t  started        = 0;     /* 上电/重进单发都要初始化一次 */
static uint8_t  home_started   = 0;     /* 1：拨弹盘已停稳、两轮到速，回零送弹已开始 */
static uint8_t  home_valid     = 0;     /* 1：本次单发已实测到起始位 */
static uint8_t  first_shot     = 0;     /* 1：本次回零后的第一发，走 1.5 个弹位 */
static float    home_pos       = 0.0f;  /* 实测起始位（两轮转速突变点，编码值） */
static int32_t  home_start_pos = 0;     /* 回零起点（判行程上限） */
static uint16_t home_jump_hold[2] = {0U, 0U};  /* 两轮各自“刚发生突变”的保持计数 */
static int16_t  last_wheel_speed[2] = {0, 0};  /* 上一周期两轮转速 */
static uint32_t home_tick      = 0;     /* 回零计时起点（等停稳 / 送弹开始） */
static uint32_t last_call_tick = 0;
static uint32_t move_tick      = 0;

/* 单发卡弹 / 补转状态（见 single_shoot()）。 */
static float    shot_step         = 0.0f;  /* 当前这一发计划走的编码值（含补转，不含反转补偿） */
static float    next_shot_trim    = 0.0f;  /* 上一发补转的量，下一发的步长里扣掉 */
static uint8_t  jam_retry_cnt     = 0;     /* 这一发已经反转重试的次数 */
static uint8_t  supplement_cnt    = 0;     /* 这一发已经补转的次数 */
static uint16_t jam_stall_cnt     = 0;     /* 走位中连续低速的周期数 */
static float    backoff_start_pos = 0.0f;  /* 检测到卡住时的拨弹盘位置 */

/* 单发信号（shoot_signal）拨动检测的状态，见 SingleShot_Signal_Update()。 */
static uint8_t  signal_armed      = 0;  /* 1：已回中停稳，允许下一次拨动 */
static uint16_t signal_center_cnt = 0;  /* 连续在中位的周期数 */

/* 单发调试波形：vofa_send 是阻塞式串口发送（约 1ms/帧），
 * 默认关闭，避免拖慢 2ms 控制周期、影响堵转判定时序。需要时改成 1。 */
#define SHOOT_SINGLE_VOFA 0

/* 单个 PID 的历史清零（不动 Kp/Ki/Kd 和积分限幅）。 */
static void Shoot_Pid_Clear(PID *pid)
{
	pid->error_now   = 0.0f;
	pid->error_last  = 0.0f;
	pid->error_inter = 0.0f;
	pid->pid_out     = 0.0f;
}

/* 模式切换时调用：清掉上一个模式留下的全部控制状态。 */
void Shoot_State_Reset(void)
{
	Shoot_Pid_Clear(&pid_shoot_fedding);
	Shoot_Pid_Clear(&pid_shoot_Friction_left);
	Shoot_Pid_Clear(&pid_shoot_Friction_right);
	Shoot_Pid_Clear(&pid_shoot_position);
	Shoot_Pid_Clear(&pid_shoot_speed);

	stall_counter = 0;
	stall_flag    = 0;
	recover_timer = 0;
	ready_cnt     = 0;

	state          = SINGLE_SHOT_HOMING;
	started        = 0;
	home_started   = 0;
	home_valid     = 0;
	first_shot     = 1;
	home_pos       = 0.0f;
	home_start_pos = 0;
	home_jump_hold[0] = 0;
	home_jump_hold[1] = 0;
	last_wheel_speed[0] = 0;
	last_wheel_speed[1] = 0;
	home_tick      = 0;
	last_call_tick = 0;
	move_tick      = 0;

	shot_step         = 0.0f;
	next_shot_trim    = 0.0f;
	jam_retry_cnt     = 0;
	supplement_cnt    = 0;
	jam_stall_cnt     = 0;
	backoff_start_pos = 0.0f;

	signal_armed      = 0;
	signal_center_cnt = 0;

	Flag.singleshoot   = 0;     /* 丢掉旧的开火命令 */
	shoot.target_angle = 0.0f;  /* 目标值直接给 0 */
}

void Friction_Wheel_Control() //摩擦轮控制
{
	int16_t data;
	int16_t data2;
	PID_Control(friction_feedback[0].speed,6000, &pid_shoot_Friction_left, FRICTION_PID_LIMIT);
	data = (int16_t)pid_shoot_Friction_left.pid_out;
	PID_Control(friction_feedback[1].speed,-6000, &pid_shoot_Friction_right, FRICTION_PID_LIMIT);   //右边2 左边3
	data2 = (int16_t)pid_shoot_Friction_right.pid_out;
	
	/* 只存自己的输出值，打包发送统一在 Shoot_Send() 里做。 */
	shoot_data[1] = data;    /* 0x202 左摩擦轮 */
	shoot_data[2] = data2;   /* 0x203 右摩擦轮 */
}

/* 摩擦轮速度 PID 目标给 0：单动拨弹盘时用 PID 把摩擦轮刹住，
 * 而不是让 shoot_data 保持 0、电机 0 电流滑行。 */
void Friction_Wheel_Stop(void)
{
	PID_Control(friction_feedback[0].speed, 0, &pid_shoot_Friction_left, FRICTION_PID_LIMIT);
	shoot_data[1] = (int16_t)pid_shoot_Friction_left.pid_out;   /* 0x202 左摩擦轮 */

	PID_Control(friction_feedback[1].speed, 0, &pid_shoot_Friction_right, FRICTION_PID_LIMIT);
	shoot_data[2] = (int16_t)pid_shoot_Friction_right.pid_out;  /* 0x203 右摩擦轮 */
}

/* ---------------- 摩擦轮就绪判定（供连发联动/单发起转发弹用） ---------------- */
/* 目标转速与 Friction_Wheel_Control 里一致：±6000 RPM。
 * 就绪 = 两个摩擦轮都在线，且转速都达到就绪下限，并连续保持若干周期（去抖）。
 * 单发里只有它返回 1，拨弹盘才会开始走弹。 */
#define FRICTION_READY_SPEED     5000.0f    /* 转速就绪下限（RPM），目标 6000 的 ~83% */
#define FRICTION_READY_CYCLES    25U        /* 连续满足的周期数：2ms × 25 = 50ms */

uint8_t Friction_Wheel_Ready(void)
{
    uint8_t ready;

    /* 两个摩擦轮都在线，且转速都达到就绪下限（方向无所谓，只比较大小）。 */
    ready = (MotorCheck.friction_left.online  != 0) &&
            (MotorCheck.friction_right.online != 0) &&
            (ABS(friction_feedback[0].speed) >= FRICTION_READY_SPEED) &&
            (ABS(friction_feedback[1].speed) >= FRICTION_READY_SPEED);

    if (ready)
    {
        if (ready_cnt < FRICTION_READY_CYCLES)
        {
            ready_cnt++;
        }
    }
    else
    {
        ready_cnt = 0;
    }

    return (ready_cnt >= FRICTION_READY_CYCLES) ? 1U : 0U;
}

/* 单发卡弹判据里的“摩擦轮正常”：两轮在线，且转速没有掉下来（左右轮方向相反，
 * 取绝对值）。不要求精确到 6000，给带弹掉速留余量。 */
static uint8_t SingleShot_Wheels_Normal(void)
{
	return ((MotorCheck.friction_left.online  != 0) &&
	        (MotorCheck.friction_right.online != 0) &&
	        (ABS(friction_feedback[0].speed) >= SINGLE_SHOT_JAM_WHEEL_OK_SPEED) &&
	        (ABS(friction_feedback[1].speed) >= SINGLE_SHOT_JAM_WHEEL_OK_SPEED)) ? 1U : 0U;
}

void Feeding_CONTROL(void)  //拨弹盘控制
{
	int16_t data3;

		PID_Control_shoot(feeding_feedback.speed, v1, &pid_shoot_fedding, SHOOT_PID_LIMIT);
		data3 = (int16_t)pid_shoot_fedding.pid_out;
		shoot_data[0] = data3;   /* 0x201 拨弹盘 */
				 if(ABS(feeding_feedback.speed)<500)
				 {
							stall_counter++;
							if(stall_counter >= 50&&recover_timer==0)
							{   
									stall_flag = 1;
									stall_counter = 0;
									recover_timer = 0;	 
								
							}			
			  }
			  else
			  {
				stall_counter = 0;
		  	  }
				if(stall_flag == 1)
			  {
					if(recover_timer <= 200)   
					{
							recover_timer++;
							PID_Control_shoot(feeding_feedback.speed, -v1, &pid_shoot_fedding, SHOOT_PID_LIMIT);
							data3 = (int16_t)pid_shoot_fedding.pid_out;
							shoot_data[0] = data3;
					}
					else   
					{
							PID_Control_shoot(feeding_feedback.speed, 0, &pid_shoot_fedding, SHOOT_PID_LIMIT);
							data3 = (int16_t)pid_shoot_fedding.pid_out;
							shoot_data[0] = data3;
							recover_timer++;   
					}
					if(recover_timer >= 250)
					{
							stall_flag = 0;
							stall_counter = 0;
							recover_timer = 0;
					}
			 }
  
}

/* 拨弹盘速度 PID 目标给 0：单动摩擦轮时用 PID 把拨弹盘刹住，
 * 而不是让 shoot_data[0] 保持 0、电机 0 电流滑行。 */
void Feeding_Stop(void)
{
	PID_Control_shoot(feeding_feedback.speed, 0, &pid_shoot_fedding, SHOOT_PID_LIMIT);
	shoot_data[0] = (int16_t)pid_shoot_fedding.pid_out;   /* 0x201 拨弹盘 */
}

/* 单发信号（shoot_signal）：遥控通道 2（ch2）的拨动检测。
 * 只在 shoot_signal 模式下每 2 ms 调用一次，检测到一次“拨动”就置
 * Flag.singleshoot = 1，由 single_shoot() 在 READY 时消费。
 *
 * 行为（SINGLE_SHOT_TRIGGER_* 见 user_init.h）：
 * - 以 1024 为中位，±DEADZONE 以内视为中位；
 * - 离开中位就发一发，按住不重复；
 * - 回到中位并连续 SETTLE_CYCLES 拍保持在中位，才重新允许下一发；
 * - 进模式时默认未武装，必须先回中停稳。 */
void SingleShot_Signal_Update(void)
{
	int16_t stick = remote.ch2 - 1024;
	int16_t dist;

	/* 中位 1024 附近 ±20 视为 0，滤掉回中误差和抖动。 */
	if ((stick >= -SINGLE_SHOT_TRIGGER_DEADZONE) &&
	    (stick <= SINGLE_SHOT_TRIGGER_DEADZONE))
	{
		stick = 0;
	}

	dist = (stick < 0) ? -stick : stick;

	if (dist > 0)
	{
		/* 离开中位：发一发，然后必须回中停稳才能再发。 */
		signal_center_cnt = 0;

		if (signal_armed != 0)
		{
			signal_armed     = 0;
			Flag.singleshoot = 1;
		}
	}
	else
	{
		/* 在中位：连续停稳若干拍才重新武装。 */
		if (signal_center_cnt < SINGLE_SHOT_TRIGGER_SETTLE_CYCLES)
		{
			signal_center_cnt++;
		}
		else
		{
			signal_armed = 1;
		}
	}
}

/* 单发控制（参数和状态定义见 user_init.h）：
 * - 只在单发模式下每 2 ms 调用一次。
 * - 进单发摩擦轮就一直开。等拨弹盘停稳、两轮到速后，拨弹盘低速正转；
 *   两个摩擦轮的转速同时突变（弹被轮子咬住）时停住拨弹盘，当前位置
 *   就是起始位 home_pos。不依赖上电时拨弹盘的机械位置。
 * - 回零找到起始位后，自动走 SINGLE_SHOT_FIRST_ANGLE（0.5 格）上膛到待发位，
 *   到位后进 READY；之后每次触发都从实际位置走 1 个弹位，上一发的到位误差
 *   自动带上；上一发补转过的话，这一发扣掉补转量。
 * - 走位中拨弹盘卡住（离目标还远但连续低速，两轮正常、拨弹盘在线）：先反转
 *   一点，再按“这一发步长 + 实际反转编码值”重新走这一发。
 * - 走位超时还没到位：目标再补转一点，下一发扣掉补转量；补转后仍不到位才进
 *   SINGLE_SHOT_ERROR，锁存到下次重新进入单发模式。 */
void single_shoot(void)
{
	uint32_t now = HAL_GetTick();
	int32_t  pos = feeding_feedback.position_continue;

	/* 每次进入单发模式（或停调用超过 100ms 再回来）：重新回零。 */
	if (started == 0 || (now - last_call_tick) >= SINGLE_SHOT_SESSION_GAP_MS)
	{
		Shoot_Pid_Clear(&pid_shoot_position);
		Shoot_Pid_Clear(&pid_shoot_speed);
		Shoot_Pid_Clear(&pid_shoot_fedding);

		home_started   = 0;
		home_valid     = 0;
		first_shot     = 1;
		home_pos       = 0.0f;
		home_start_pos = pos;
		home_jump_hold[0] = 0;
		home_jump_hold[1] = 0;
		last_wheel_speed[0] = friction_feedback[0].speed;
		last_wheel_speed[1] = friction_feedback[1].speed;

		shot_step         = 0.0f;
		next_shot_trim    = 0.0f;
		jam_retry_cnt     = 0;
		supplement_cnt    = 0;
		jam_stall_cnt     = 0;
		backoff_start_pos = 0.0f;

		Flag.singleshoot = 0;      /* 清掉旧命令，避免一进模式就自动开火 */
		state     = SINGLE_SHOT_HOMING;
		home_tick = now;
		move_tick = now;
		started   = 1;
	}

	last_call_tick = now;

	/* ---------------- 回零：摩擦轮常开，检测两轮转速突变 ---------------- */
	if (state == SINGLE_SHOT_HOMING)
	{
		/* 进单发后摩擦轮一直开：既当回零传感器，也当发射轮。 */
		Friction_Wheel_Control();

		/* 先等拨弹盘从上一个模式停稳、两轮到速，再开始送弹。
		 * 两轮从 0 冲到 6000 的过程本身就是大变化，直接判突变会误触发。 */
		if (home_started == 0)
		{
			if ((ABS(feeding_feedback.speed) > SINGLE_SHOT_FEED_STOP_SPEED) ||
			    (Friction_Wheel_Ready() == 0U))
			{
				Feeding_Stop();
				if ((now - home_tick) >= SINGLE_SHOT_HOME_SETTLE_TIMEOUT_MS)
				{
					state = SINGLE_SHOT_ERROR;
				}
				return;
			}

			/* 拨弹盘停稳、两轮到速：开始低速送弹，从现在重新计时。 */
			home_started       = 1;
			home_tick          = now;
			home_start_pos     = pos;
			home_jump_hold[0]  = 0;
			home_jump_hold[1]  = 0;
			last_wheel_speed[0] = friction_feedback[0].speed;
			last_wheel_speed[1] = friction_feedback[1].speed;
			Shoot_Pid_Clear(&pid_shoot_fedding);
		}

		/* 行程上限：空仓或弹链缺口时不要一路把整串弹都送过轮隙。 */
		if (ABS(pos - home_start_pos) > (int32_t)SINGLE_SHOT_HOME_MAX_TRAVEL)
		{
			Feeding_Stop();
			state = SINGLE_SHOT_ERROR;
			return;
		}

		if ((now - home_tick) >= SINGLE_SHOT_HOME_TIMEOUT_MS)
		{
			Feeding_Stop();
			state = SINGLE_SHOT_ERROR;
			return;
		}

		/* 低速把弹往轮隙里送。 */
		PID_Control_shoot(feeding_feedback.speed,
		                  SINGLE_SHOT_DIR * SINGLE_SHOT_HOME_SPEED,
		                  &pid_shoot_fedding, SINGLE_SHOT_HOME_LIMIT);
		shoot_data[0] = (int16_t)pid_shoot_fedding.pid_out;

		/* 两轮转速都突变：弹已经进轮隙。两路反馈有先后，用保持窗 口覆盖。 */
		{
			int16_t w[2] = { friction_feedback[0].speed, friction_feedback[1].speed };
			uint8_t i;

			for (i = 0; i < 2U; i++)
			{
				if (ABS(w[i] - last_wheel_speed[i]) >= SINGLE_SHOT_HOME_WHEEL_JUMP_DELTA)
				{
					home_jump_hold[i] = SINGLE_SHOT_HOME_WHEEL_JUMP_HOLD_CYCLES;
				}
				else if (home_jump_hold[i] > 0U)
				{
					home_jump_hold[i]--;
				}
				last_wheel_speed[i] = w[i];
			}
		}

		if ((home_jump_hold[0] > 0U) && (home_jump_hold[1] > 0U))
		{
			Feeding_Stop();
			home_pos   = (float)pos;
			home_valid = 1;

			/* 回零后自动上膛：先走 SINGLE_SHOT_FIRST_ANGLE（0.5 格）到待发位，
			 * 由 MOVING 逻辑走到位后切 READY；之后第一拨就是正常的 1.0 格单发，
			 * 不再空占一次触发。 */
			shot_step          = SINGLE_SHOT_FIRST_ANGLE;
			shoot.target_angle = home_pos + SINGLE_SHOT_DIR * shot_step;
			first_shot         = 0;
			jam_retry_cnt      = 0;
			supplement_cnt     = 0;
			jam_stall_cnt      = 0;

			Shoot_Pid_Clear(&pid_shoot_fedding);
			Shoot_Pid_Clear(&pid_shoot_position);
			Shoot_Pid_Clear(&pid_shoot_speed);

			state     = SINGLE_SHOT_MOVING;
			move_tick = now;
			return;
		}
		return;
	}

	/* ---------------- 故障：两边都刹住，等下次重进单发 ---------------- */
	if (state == SINGLE_SHOT_ERROR)
	{
		Friction_Wheel_Stop();
		Feeding_Stop();
		return;
	}

	/* ---------------- READY / MOVING / BACKOFF：摩擦轮一直开 ---------------- */
	Friction_Wheel_Control();

	/* 卡住后先反转：反转到位或超时后回到走位，这一发的目标改成
	 * 当前实际位置 + (这一发步长 + 实际反转的编码值)，把反转量补回来。 */
	if (state == SINGLE_SHOT_BACKOFF)
	{
		if (((ABS(shoot.target_angle - (float)pos) <= SINGLE_SHOT_POS_TOL) &&
		     (ABS(feeding_feedback.speed) <= SINGLE_SHOT_SPEED_TOL) &&
		     (MotorCheck.feeding.online != 0)) ||
		    ((now - move_tick) >= SINGLE_SHOT_JAM_BACK_TIMEOUT_MS))
		{
			float rev = SINGLE_SHOT_DIR * (backoff_start_pos - (float)pos);

			if (rev < 0.0f)
			{
				rev = 0.0f;   /* 没退回去就不补 */
			}

			shoot.target_angle = (float)pos + SINGLE_SHOT_DIR * (shot_step + rev);

			Shoot_Pid_Clear(&pid_shoot_position);
			Shoot_Pid_Clear(&pid_shoot_speed);
			jam_stall_cnt = 0;

			state     = SINGLE_SHOT_MOVING;
			move_tick = now;
		}
	}

	/* 走位：到位判定、卡住反转、没到位补转。 */
	if (state == SINGLE_SHOT_MOVING)
	{
		float remain = SINGLE_SHOT_DIR * (shoot.target_angle - (float)pos);

		if ((ABS(shoot.target_angle - (float)pos) <= SINGLE_SHOT_POS_TOL) &&
		    (ABS(feeding_feedback.speed) <= SINGLE_SHOT_SPEED_TOL) &&
		    (MotorCheck.feeding.online != 0))
		{ 
		   	state = SINGLE_SHOT_READY;          
		}                    
		else          
		{        
			/* 卡住判据：离目标还差 POS_TOL 以上，但连续 JAM_STALL_CYCLES 拍
			 * 转速都低于 JAM_STALL_SPEED。 */ 
			if ((remain > SINGLE_SHOT_POS_TOL) &&
			    (ABS(feeding_feedback.speed) < SINGLE_SHOT_JAM_STALL_SPEED) &&
			    (MotorCheck.feeding.online != 0))
			{
				if (jam_stall_cnt < 0xFFFFU)
				{
					jam_stall_cnt++;
				}
			}  
			else
			{  
				jam_stall_cnt = 0;
			}  

			if ((jam_stall_cnt >= SINGLE_SHOT_JAM_STALL_CYCLES) &&
			    (jam_retry_cnt < SINGLE_SHOT_JAM_MAX_RETRY) &&
			    (SingleShot_Wheels_Normal() != 0))
			{
				/* 摩擦轮正常、拨弹盘反馈正常但卡住：先反转一点，再重新走这一发。 */
				jam_retry_cnt++;
				jam_stall_cnt     = 0;
				backoff_start_pos = (float)pos;

				shoot.target_angle = (float)pos -
				                     SINGLE_SHOT_DIR * SINGLE_SHOT_JAM_BACK_ANGLE;

				Shoot_Pid_Clear(&pid_shoot_position);
				Shoot_Pid_Clear(&pid_shoot_speed);

				state     = SINGLE_SHOT_BACKOFF;
				move_tick = now;
			}
			else if ((now - move_tick) >= SINGLE_SHOT_TIMEOUT_MS)
			{
				if ((remain > SINGLE_SHOT_POS_TOL) &&
				    (supplement_cnt < SINGLE_SHOT_SUPPLEMENT_MAX) &&
				    (SingleShot_Wheels_Normal() != 0) &&
				    (MotorCheck.feeding.online != 0))
				{
					/* 没转到位：目标再往前补转一点；下一发扣掉这个量。 */
					supplement_cnt++;
					shoot.target_angle += SINGLE_SHOT_DIR * SINGLE_SHOT_SUPPLEMENT_ANGLE;
					shot_step          += SINGLE_SHOT_SUPPLEMENT_ANGLE;
					next_shot_trim     += SINGLE_SHOT_SUPPLEMENT_ANGLE;
					jam_stall_cnt = 0;
					move_tick = now;
				}
				else
				{
					/* 超时还没到位：锁存故障，不再当 READY 用。 */
					state = SINGLE_SHOT_ERROR;
					Friction_Wheel_Stop();
					Feeding_Stop();
					return;
				}
			}
		}
	}       
            
	/* 开火命令：READY 时消费；每次都从当前实际位置出发走 1 个弹位，
	 * 上一发的到位误差自动带上；上一发补转过的话，这一发步长扣掉补转量。
	 * （首发余量 SINGLE_SHOT_FIRST_ANGLE 已在回零后自动走掉，first_shot 已清 0。） */
	if ((state == SINGLE_SHOT_READY) && (Flag.singleshoot == 1) && (home_valid != 0))
	{
		float base_step = (first_shot != 0) ? SINGLE_SHOT_FIRST_ANGLE : SingleShot;
		float step      = base_step - next_shot_trim;

		if (step < SINGLE_SHOT_MIN_STEP)
		{
			step = SINGLE_SHOT_MIN_STEP;
		}            
		next_shot_trim = 0.0f;     /* 补转量只从下一发里扣一次 */

		Flag.singleshoot = 0;      /* 消费这次开火命令，一发一次 */

		shot_step = step;
		shoot.target_angle = (float)pos + SINGLE_SHOT_DIR * step;
		first_shot = 0;

		jam_retry_cnt  = 0;
		supplement_cnt = 0;
		jam_stall_cnt  = 0;

		Shoot_Pid_Clear(&pid_shoot_position);
		Shoot_Pid_Clear(&pid_shoot_speed);

		state     = SINGLE_SHOT_MOVING;
		move_tick = now;     
	}  

	/* 位置 → 速度串级（READY/MOVING/BACKOFF 共用）。
	 * 单发走位用独立限幅，不用连发的 SHOOT_PID_LIMIT=8000。 */
	PID_Control(feeding_feedback.position_continue, shoot.target_angle,
	            &pid_shoot_position, SINGLE_SHOT_MOVE_SPEED_LIMIT);
	PID_Control(feeding_feedback.speed, pid_shoot_position.pid_out,
	            &pid_shoot_speed, SINGLE_SHOT_MOVE_CURRENT_LIMIT);
	shoot_data[0] = (int16_t)pid_shoot_speed.pid_out;   /* 0x201 拨弹盘；打包发送由 Shoot_Send() 统一做 */

#if SHOOT_SINGLE_VOFA
	vofa_send(4, (float)feeding_feedback.speed, (float)feeding_feedback.current,
	          shoot.target_angle, (float)feeding_feedback.position_continue);
#endif
}     
void Shoot_heat_control()
{
	                                                
}

void Shoot_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    uint8_t rx_data[8] = {0};
    CAN_RxHeaderTypeDef RX;

    // 云台 摩擦轮 2 3 拨弹盘 1
    if (hcan == &hcan1)
    {
        HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &RX, rx_data);
        switch (RX.StdId)
        {
            case 0x201: /* 拨弹盘 M3508 */
                CAN_FEEDBACK_feeding(&hcan1, 0x201, &feeding_feedback, rx_data);
                Motor_Check_Update(&MotorCheck.feeding);
				status.feeding=1;
                break;
				

            case 0x202: /* 摩擦轮 M3508 1 */
                CAN_FEEDBACK(&hcan1, 0x202, &friction_feedback[0], rx_data);
                Motor_Check_Update(&MotorCheck.friction_left);
				status.friction_left=1;
                break;

            case 0x203: /* 摩擦轮 M3508 2 */
                CAN_FEEDBACK(&hcan1, 0x203, &friction_feedback[1], rx_data);
                Motor_Check_Update(&MotorCheck.friction_right);
				status.friction_right=1;
                break;

        }
    }
}


void Shoot_check(void)
{
    status.feeding        = MotorCheck.feeding.online;
    status.friction_left  = MotorCheck.friction_left.online;
    status.friction_right = MotorCheck.friction_right.online;

    Flag.shoot_online = (status.feeding && status.friction_left && status.friction_right) ? 1U : 0U;
}


/* 0x200 一帧统一发送：拨弹盘 + 左右摩擦轮。每周期调用一次。 */
void Shoot_Send(void)
{
	tx_data_deal(Shoot_send, shoot_data[0], shoot_data[1], shoot_data[2], 0);
	CAN_SEND(&hcan1,0x200,Shoot_send);
}

void Shoot_Stop()
{
	PID_Control(feeding_feedback.speed,0,&pid_shoot_fedding,SHOOT_PID_LIMIT);
	shoot_data[0] = (int16_t)pid_shoot_fedding.pid_out;        /* 0x201 拨弹盘 */

	PID_Control(friction_feedback[0].speed,0,&pid_shoot_Friction_left,FRICTION_PID_LIMIT);
	shoot_data[1] = (int16_t)pid_shoot_Friction_left.pid_out;  /* 0x202 左摩擦轮 */

	PID_Control(friction_feedback[1].speed,0,&pid_shoot_Friction_right,FRICTION_PID_LIMIT);
	shoot_data[2] = (int16_t)pid_shoot_Friction_right.pid_out; /* 0x203 右摩擦轮 */
}

void Shoot_Disable()
{
	/* 清输出值；帧内容由 Shoot_Send() 统一打包，直接清 Shoot_send 会被覆盖。 */
	shoot_data[0] = 0;
	shoot_data[1] = 0;
	shoot_data[2] = 0;
}