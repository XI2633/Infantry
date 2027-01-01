#ifndef _GIMBAL_H_
#define _GIMBAL_H_

#include "main.h"
#include <stdint.h>

/* 云台 CAN 接收（CAN2：DM4310 偏航/俯仰）。 */
void Gimbal_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);

extern uint8_t lay_done;         /* lay 一次性动作完成标志（1 = 完成/未触发） */
extern uint32_t lay_start_tick;  /* 本次 lay 动作开始时刻（HAL_GetTick） */
void Lay_OnSwitch(void);         /* 进入 lay：按当前位姿选目标并触发一次动作 */

void Gimbal_State_Reset(void);   /* 模式切换时清掉上一模式留下的控制状态 */
void Gimbal_Common_Control(void);
void lay_control(void);
void Gimbal_online_check(void);
void Gimbal_Center(void);
void Gimbal_Stop(void);
void Gimbal_Aim_Control(void);
void Gimbal_Disable(void);
void Gimbal_Send(void);
void Gimbal_Gyro_Control(void);
void Gimbal_Follow_Control(void);


#endif
