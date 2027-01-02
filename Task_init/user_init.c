#include "user_init.h"
#include "main.h"
#include <stdarg.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include "remote.h"
#include "usart.h"
#include "pid.h"


//本文件夹里面写了 一些全局变量的定义和初始化函数 以及一些通用函数 

/* PID 全局对象：在头文件中 extern，这里定义一次。 */
PID pid_shoot_fedding;
PID pid_shoot_Friction_left;
PID pid_shoot_Friction_right;
PID pid_gimbal_position_underpitch[pitch_mode];
PID pid_gimbal_speed_underpitch[pitch_mode];
PID pid_gimbal_position_pitch[GIMBAL_MODE];
PID pid_gimbal_speed_pitch[GIMBAL_MODE];
PID pid_gimbal_position_yaw[GIMBAL_MODE];
PID pid_gimbal_speed_yaw[GIMBAL_MODE];
PID pid_shoot_speed;
PID pid_shoot_position;

estatus status;
efalg Flag;
eaim Aim;
eGIMBALMODE  Gimbal_Mode;
eSHOOTMODE   Shoot_Mode;
eGimbalPidMode     GimbalPidMode;
eUnderPitchPidMode UnderPitchPidMode;
RC Rc;



/* 6 路电机反馈在线检测：回调里更新时间戳，控制周期里统一判定。 */
MotorCheckGroupTypeDef MotorCheck;

/* 收到某路电机的一帧反馈时调用（CAN 接收中断里）。 */
void Motor_Check_Update(MotorCheckTypeDef *motor)
{
    motor->last_tick = HAL_GetTick();
}

/* 每周期调用：刷新 6 路电机的在线状态，全部在线才返回 1。
   last_tick == 0 表示上电后还没收到过该路反馈，按离线处理。 */
uint8_t Motor_Check_All(void)
{
    uint32_t now = HAL_GetTick();

    MotorCheck.yaw.online            = (MotorCheck.yaw.last_tick            != 0U) && ((now - MotorCheck.yaw.last_tick)            <= MOTOR_TIMEOUT_MS);
    MotorCheck.pitch_up.online       = (MotorCheck.pitch_up.last_tick       != 0U) && ((now - MotorCheck.pitch_up.last_tick)       <= MOTOR_TIMEOUT_MS);
    MotorCheck.pitch_down.online     = (MotorCheck.pitch_down.last_tick     != 0U) && ((now - MotorCheck.pitch_down.last_tick)     <= MOTOR_TIMEOUT_MS);
    MotorCheck.feeding.online        = (MotorCheck.feeding.last_tick        != 0U) && ((now - MotorCheck.feeding.last_tick)        <= MOTOR_TIMEOUT_MS);
    MotorCheck.friction_left.online  = (MotorCheck.friction_left.last_tick  != 0U) && ((now - MotorCheck.friction_left.last_tick)  <= MOTOR_TIMEOUT_MS);
    MotorCheck.friction_right.online = (MotorCheck.friction_right.last_tick != 0U) && ((now - MotorCheck.friction_right.last_tick) <= MOTOR_TIMEOUT_MS);

    return (uint8_t)(MotorCheck.yaw.online && MotorCheck.pitch_up.online && MotorCheck.pitch_down.online &&
                     MotorCheck.feeding.online && MotorCheck.friction_left.online && MotorCheck.friction_right.online);
}

void CAN_FEEDBACK(CAN_HandleTypeDef *hcan,uint32_t id,Motor_FeedbackTypeDef *motor_fb,uint8_t can_rx_data[8])
{
	
   motor_fb->position = (can_rx_data[0] << 8) | can_rx_data[1];
   motor_fb->speed  = ((can_rx_data[2] << 8)|can_rx_data[3]);
   motor_fb->current = (can_rx_data[4] << 8) | can_rx_data[5];
   motor_fb->temperature = can_rx_data[6];
   motor_fb->status = can_rx_data[7];

}

void CAN_FEEDBACK_feeding(CAN_HandleTypeDef *hcan,uint32_t id,Motor_FeedbackTypeDef *motor_fb,uint8_t can_rx_data[8])
{
	int16_t last_MechanicalAngle = motor_fb->position;
	motor_fb->position = (can_rx_data[0] << 8) | can_rx_data[1];
    motor_fb->speed  = ((can_rx_data[2] << 8)|can_rx_data[3]);
    motor_fb->current = (can_rx_data[4] << 8) | can_rx_data[5];
    motor_fb->temperature = can_rx_data[6];
    motor_fb->status = can_rx_data[7];
	 int16_t diff = motor_fb->position - last_MechanicalAngle;
	if(diff>4096)
	{
		motor_fb->number --;
	}
	if(diff<-4096)
	{
		motor_fb->number ++;
	}
	motor_fb->position_continue=motor_fb->number*8192+motor_fb->position;
	 
	 
}

void DM4310_FEEDBACK(CAN_HandleTypeDef *hcan,DM4310_FeedbackTypeDef *motor_fb,uint8_t can_rx_data[8])
{
	
    motor_fb->position = (can_rx_data[0] << 8) | can_rx_data[1];
    int16_t speed  = ((can_rx_data[2] << 8)|can_rx_data[3]);
    motor_fb->speed_raw = speed / 100.0f;
    /* 一阶低通：控制用 speed，原始值留在 speed_raw。 */
    motor_fb->speed += DM4310_SPEED_FILTER_ALPHA * (motor_fb->speed_raw - motor_fb->speed);
    motor_fb->current = (can_rx_data[4] << 8) | can_rx_data[5];
    motor_fb->temperature = can_rx_data[6];
    motor_fb->status = can_rx_data[7];
	
}

void tx_data_deal(uint8_t data[8],int16_t data1,int16_t data2,int16_t data3,int16_t data4)
{
	data[0] = (data1 >> 8) & 0xFF;
    data[1] = data1 & 0xFF;
    data[2] = (data2 >> 8) & 0xFF;
    data[3] = data2 & 0xFF;
    data[4] = (data3 >> 8) & 0xFF;
    data[5] = data3 & 0xFF;
    data[6] = (data4 >> 8) & 0xFF;
    data[7] = data4 & 0xFF;
	
}

void DM4310_tx_data_deal(uint8_t data[8],int16_t data1,int16_t data2,int16_t data3,int16_t data4)
{
	data[0] =  data1;
    data[1] = (data1>>8) & 0xFF;
    data[2] =  data2;
    data[3] = (data2>>8) & 0xFF;
    data[4] =  data3;
    data[5] = (data3>>8) & 0xFF;
    data[6] =  data4;
    data[7] = (data4>>8) & 0xFF;
        
}

void vofa_send(int count, ...)
{
    if (count <= 0 || count > vofa_count) {
        return;
    }
    uint32_t data_len = count * sizeof(float);
    uint32_t total_len = data_len + 4;
    uint8_t buffer[total_len];
    va_list args;
    va_start(args, count);
    for (int i = 0; i < count; i++) 
    {
        double val = va_arg(args, double);
        float value = (float)val;
        if (isnan(value) || isinf(value)) 
        {
            value = 0.0f;
        }

    
        memcpy(&buffer[i * sizeof(float)], &value, sizeof(float));
    }
    va_end(args);
    buffer[data_len]     = 0x00;
    buffer[data_len + 1] = 0x00;
    buffer[data_len + 2] = 0x80;
    buffer[data_len + 3] = 0x7F;
    HAL_UART_Transmit(&huart1, buffer, total_len, HAL_MAX_DELAY);
}

void all_motor_status_clear()     //所有状态机默认异常 正常收到信息变为正常
{
    status.yaw=0;
    status.pitch=0;
    status.under_pitch=0;
    status.friction_left=0;
    status.friction_right=0;
    status.feeding=0;
    status.chassis=0;
    status.remote=0;
}



void remote_mode(void)
{

    if(remote.s1==left_down&&remote.s2==right_down)
    { Rc.gimbal_mode=gimbal_stop;    Rc.shoot_mode=shoot_stop; }
    if(remote.s1==left_down&&remote.s2==right_up)
    { Rc.gimbal_mode=gimbal_stop;  Rc.shoot_mode=shoot_feeding; }
    if(remote.s1==left_down&&remote.s2==right_center)
    { Rc.gimbal_mode=gimbal_common;  Rc.shoot_mode=shoot_common;  }

    if(remote.s1==left_up&&remote.s2==right_up)
    { Rc.gimbal_mode=gimbal_common; Rc.shoot_mode=shoot_signal; }
    if(remote.s1==left_up&&remote.s2==right_center)
    { Rc.gimbal_mode=gimbal_gyro;    Rc.shoot_mode=shoot_stop; }
    if(remote.s1==left_up&&remote.s2==right_down)
    { Rc.gimbal_mode=gimbal_common;  Rc.shoot_mode=shoot_stop; }

    if(remote.s1==left_center&&remote.s2==right_center)
    { Rc.gimbal_mode=gimbal_common;     Rc.shoot_mode=shoot_signal;  }
    if(remote.s1==left_center&&remote.s2==right_up)
    { Rc.gimbal_mode=gimbal_lay;     Rc.shoot_mode=shoot_stop;  }
    if(remote.s1==left_center&&remote.s2==right_down)   
    // { Rc.gimbal_mode=gimbal_lay;     Rc.shoot_mode=shoot_common;  };
    { Rc.gimbal_mode=gimbal_common;     Rc.shoot_mode=shoot_stop;  };
    
}
 




void PID_shoot_init(void)
{
    Pid_Init(&pid_shoot_fedding, 10, 0, 0, 0);
    Pid_Init(&pid_shoot_Friction_left, 10, 0, 0, 0);
    Pid_Init(&pid_shoot_Friction_right, 10, 0, 0, 0);
    Pid_Init(&pid_shoot_position, 2, 0, 10, 0);
    Pid_Init(&pid_shoot_speed, 5, 0, 0, 0);

}

void PID_gimbal_init(void)
{
        Pid_Init(&pid_gimbal_position_underpitch[lay], 2, 0, 0, 0);
        Pid_Init(&pid_gimbal_speed_underpitch[lay], 2.5, 0, 0, 0);
        Pid_Init(&pid_gimbal_position_pitch[INIT], 12, 0, 47.5, 0);
        pid_gimbal_position_pitch[INIT].d_deadband = 1.0f;   /* 位置环 D 软死区 1 count，滤掉 1-count 量化跳变 */
        Pid_Init(&pid_gimbal_speed_pitch[INIT], 20, 0.1, 0, 100);
        Pid_Init(&pid_gimbal_position_yaw[INIT], 0, 0 , 0, 0);   
        Pid_Init(&pid_gimbal_speed_yaw[INIT], 0, 0, 0, 0);


        Pid_Init(&pid_gimbal_position_underpitch[lay_static], 0, 0, 0, 0);
        Pid_Init(&pid_gimbal_speed_underpitch[lay_static], 0, 0, 0, 0);
        Pid_Init(&pid_gimbal_position_pitch[AIM], 0, 0, 0, 0);
        Pid_Init(&pid_gimbal_speed_pitch[AIM], 0, 0, 0, 0);
        Pid_Init(&pid_gimbal_position_yaw[AIM], 0, 0, 0, 0);
        Pid_Init(&pid_gimbal_speed_yaw[AIM], 0, 0, 0, 0);

        Pid_Init(&pid_gimbal_position_underpitch[left_static], 0, 0, 0, 0);
        Pid_Init(&pid_gimbal_speed_underpitch[left_static], 0, 0, 0, 0);
        Pid_Init(&pid_gimbal_position_pitch[FOLLOW], 0, 0, 0, 0);
        Pid_Init(&pid_gimbal_speed_pitch[FOLLOW], 0, 0, 0, 0);
        Pid_Init(&pid_gimbal_position_yaw[FOLLOW], 0, 0, 0, 0);
        Pid_Init(&pid_gimbal_speed_yaw[FOLLOW], 0, 0, 0, 0);

        Pid_Init(&pid_gimbal_position_underpitch[left], 1, 0, 0, 0);
        Pid_Init(&pid_gimbal_speed_underpitch[left], 2, 0, 0, 0);
        Pid_Init(&pid_gimbal_position_pitch[GYRO], 0, 0, 0, 0);
        Pid_Init(&pid_gimbal_speed_pitch[GYRO], 0, 0, 0, 0);
        Pid_Init(&pid_gimbal_position_yaw[GYRO], 0, 0, 0, 0);
        Pid_Init(&pid_gimbal_speed_yaw[GYRO], 0, 0, 0, 0);
        
    }

    void Flag_Clear(void)
    {
        Flag.singleshoot=0;
        Flag.gimbal_online=0;
        Flag.shoot_online=0;
        Flag.all_online=0;
        Flag.lay=0;
    }

/* 编码值 → 机械角度（deg）。
 * encoded     : 当前编码值，可以是单圈 position，也可以是 position_continue。
 * max_encoded : 一圈对应的编码值总数（M3508 电机轴 8192，19:1 输出轴 155648）。
 * 返回值归一化到 [-180, 180)。
 */
float Encoded_to_Angle(float encoded, float max_encoded)
{
    if (max_encoded <= 0.0f)
    {
        return 0.0f;
    }

    float angle = fmodf(encoded / max_encoded * 360.0f, 360.0f);
    if (angle >= 180.0f)
    {
        angle -= 360.0f;
    }
    else if (angle < -180.0f)
    {
        angle += 360.0f;
    }

    return angle;
}



int16_t Ramp_Step(int16_t Expected, int16_t Current, int16_t Step)
{
	float buffer = Expected - Current;
	if (buffer > 0)
	{
		if (buffer > Step)  
			Current += Step;  
		else
			Current += buffer;
	}		
	else
	{
		if (buffer < -Step)
			Current += -Step;
		else
			Current += buffer;
	}
	return Current;
}