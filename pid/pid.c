/**
 * @file    PID.c
 * @author  yao
 * @date    1-May-2020
 * @brief   PID模块
 */

#include "PID.h"

void PID_Control(float current, float expected, PID *parameter, float pidout_limit) {
    parameter->error_last = parameter->error_now;
    parameter->error_now = expected - current;
    parameter->error_inter += parameter->error_now;

    if (parameter->error_inter > parameter->iout_limit)
        parameter->error_inter = parameter->iout_limit;
    if (parameter->error_inter < -parameter->iout_limit)
        parameter->error_inter = -parameter->iout_limit;
    parameter->pid_out = parameter->Kp * parameter->error_now + parameter->Ki * parameter->error_inter +
                         parameter->Kd * (parameter->error_now - parameter->error_last);
		if( parameter->pid_out>pidout_limit){ parameter->pid_out=pidout_limit;}
		if( parameter->pid_out<-pidout_limit){ parameter->pid_out=-pidout_limit;}
		
		
}

void PID_Control_DM4310(float current, float expected, PID *parameter,float pidout_limit) {
    parameter->error_last = parameter->error_now;
    parameter->error_now = expected - current;
    parameter->error_inter += parameter->error_now;

    if (parameter->error_inter > parameter->iout_limit)
        parameter->error_inter = parameter->iout_limit;
    if (parameter->error_inter < -parameter->iout_limit)
        parameter->error_inter = -parameter->iout_limit;
    parameter->pid_out = parameter->Kp * parameter->error_now + parameter->Ki * parameter->error_inter +
                         parameter->Kd * (parameter->error_now - parameter->error_last);
		if( parameter->pid_out>pidout_limit){ parameter->pid_out=pidout_limit;}
		if( parameter->pid_out<-pidout_limit){ parameter->pid_out=-pidout_limit;}
		parameter->pid_out=parameter->pid_out/5000*2500;
	}	

void PID_Control_shoot(float current, float expected, PID *parameter,float pidout_limit) {
    parameter->error_last = parameter->error_now;
    parameter->error_now = expected - current;
    parameter->error_inter += parameter->error_now;

    if (parameter->error_inter > parameter->iout_limit)
        parameter->error_inter = parameter->iout_limit;
    if (parameter->error_inter < -parameter->iout_limit)
        parameter->error_inter = -parameter->iout_limit;
    parameter->pid_out = parameter->Kp * parameter->error_now + parameter->Ki * parameter->error_inter +
                         parameter->Kd * (parameter->error_now - parameter->error_last);
		if( parameter->pid_out>pidout_limit){ parameter->pid_out=pidout_limit;}
		if( parameter->pid_out<-pidout_limit){ parameter->pid_out=-pidout_limit;}
}

void PID_Angle_Control(float current, float expected, PID *parameter,float pidout_limit) {
    parameter->error_last = parameter->error_now;
    parameter->error_now = expected - current;
      while (parameter->error_now > 180.0f)  parameter->error_now-= 360.0f;
    while (parameter->error_now< -180.0f) parameter->error_now+= 360.0f;
    parameter->error_inter += parameter->error_now;

    if (parameter->error_inter > parameter->iout_limit)
        parameter->error_inter = parameter->iout_limit;
    if (parameter->error_inter < -parameter->iout_limit)
        parameter->error_inter = -parameter->iout_limit;
    parameter->pid_out = parameter->Kp * parameter->error_now + parameter->Ki * parameter->error_inter +
                         parameter->Kd * (parameter->error_now - parameter->error_last);
        if( parameter->pid_out>pidout_limit){ parameter->pid_out=pidout_limit;}
        if( parameter->pid_out<-pidout_limit){ parameter->pid_out=-pidout_limit;}
}
/**
 * @brief 编码值位置式PID：误差按一圈编码值回绕，取最短路径
 * @param[in] current 实际编码值
 * @param[in] expected 期望编码值
 * @param[in] parameter PID参数
 * @param[in] max_encoder 一圈对应的编码值总数（如 8192、65536）
 * @param[in] pidout_limit PID输出限幅
 */
void PID_Encoder_Control(float current, float expected, PID *parameter, float max_encoder, float pidout_limit) {
    parameter->error_last = parameter->error_now;
    parameter->error_now = expected - current;

    /* 编码值是一圈回绕的（8191 之后从 0 重新开始），误差取最短路径。 */
    if (max_encoder > 0.0f) {
        const float half = max_encoder * 0.5f;
        while (parameter->error_now > half)
            parameter->error_now -= max_encoder;
        while (parameter->error_now < -half)
            parameter->error_now += max_encoder;
    }

    parameter->error_inter += parameter->error_now;

    if (parameter->error_inter > parameter->iout_limit)
        parameter->error_inter = parameter->iout_limit;
    if (parameter->error_inter < -parameter->iout_limit)
        parameter->error_inter = -parameter->iout_limit;

    /* 微分软死区：静止时编码值 1 count 的来回跳（|Δe|<=死区）直接忽略，
     * 真正运动（|Δe| 超过死区）按 (|Δe|-死区) 计微分，避免量化跳变被 Kd 放大。 */
    float d_error = parameter->error_now - parameter->error_last;
    if (parameter->d_deadband > 0.0f) {
        if (d_error > parameter->d_deadband) {
            d_error -= parameter->d_deadband;
        } else if (d_error < -parameter->d_deadband) {
            d_error += parameter->d_deadband;
        } else {
            d_error = 0.0f;
        }
    }

    parameter->pid_out = parameter->Kp * parameter->error_now + parameter->Ki * parameter->error_inter +
                         parameter->Kd * d_error;
    if (parameter->pid_out > pidout_limit) {
        parameter->pid_out = pidout_limit;
    }
    if (parameter->pid_out < -pidout_limit) {
        parameter->pid_out = -pidout_limit;
    }
}

void PID_Control_FFB(float current, float expected, PID_FFB *parameter) {
    parameter->error_last = parameter->error_now;
    parameter->error_now = expected - current;
    parameter->error_inter += parameter->error_now;

    if (parameter->error_inter > parameter->iout_limit)
        parameter->error_inter = parameter->iout_limit;
    if (parameter->error_inter < -parameter->iout_limit)
        parameter->error_inter = -parameter->iout_limit;
    parameter->pid_out = parameter->Kp * parameter->error_now + parameter->Ki * parameter->error_inter +
                         parameter->Kd * (parameter->error_now - parameter->error_last) +
						 parameter->Kf * (expected - parameter->expected_last);
	
	parameter->expected_last = expected;
}

float PID_Increment(float current, float expect, PID_ADD *parameter) {
    parameter->error_now = expect - current;

    parameter->increament =
            parameter->Kp * (parameter->error_now - parameter->error_next) + parameter->Ki * (parameter->error_now) +
            parameter->Kd * (parameter->error_now - 2 * parameter->error_next + parameter->error_last);

    parameter->error_last = parameter->error_next;
    parameter->error_next = parameter->error_now;

    return parameter->increament;
}

void PID_Control_Smis(float current, float expected, PID_Smis *parameter, float speed) {
    parameter->error_now = expected - current;
    parameter->error_inter += parameter->error_now;

    if (parameter->error_inter > parameter->iout_limit)
        parameter->error_inter = parameter->iout_limit;
    if (parameter->error_inter < -parameter->iout_limit)
        parameter->error_inter = -parameter->iout_limit;

    parameter->pid_out = parameter->Kp * parameter->error_now + parameter->Ki * parameter->error_inter +
                         parameter->Kd * speed;
}

void Pid_Init(PID *parameter, float kp, float ki, float kd, float i_limit)
{
	parameter->Kp = kp;
	parameter->Ki = ki;
	parameter->Kd = kd;
	parameter->iout_limit = i_limit;
	parameter->d_deadband = 0.0f;
}

void Pid_FFB_Init(PID_FFB *parameter, float kp, float ki, float kd, float kf, float i_limit)
{
	parameter->Kp = kp;
	parameter->Ki = ki;
	parameter->Kd = kd;
	parameter->Kf = kf;
	parameter->iout_limit = i_limit;
}

void Pid_Smis_Init(PID_Smis *parameter, float kp, float ki, float kd, float i_limit)
{
	parameter->Kp = kp;
	parameter->Ki = ki;
	parameter->Kd = kd;
	parameter->iout_limit = i_limit;
}
