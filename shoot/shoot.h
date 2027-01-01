#ifndef _SHOOT_H_
#define _SHOOT_H_

#include "main.h"
#include "pid.h"
#include "user_init.h"

#ifndef ABS
#define ABS(x) ((x) >= 0 ? (x) : -(x))
#endif

typedef struct {
    float target_angle;   // 待用：拨弹盘目标角度
    int16_t number;       // 待用：多圈计数
    uint8_t flag;         // 模式/状态标志
} Shoot;

/* 全局对象定义在 shoot.c 中。 */
extern Shoot shoot;
extern Motor_FeedbackTypeDef feeding_feedback;
extern Motor_FeedbackTypeDef friction_feedback[2];
extern float v1;          // 拨弹目标速度，待接入上层设定
extern uint8_t Shoot_send[8];
extern int16_t shoot_data[3];   /* [0]=拨弹盘 [1]=左摩擦轮 [2]=右摩擦轮 */

void Friction_Wheel_Control(void);
void Friction_Wheel_Stop(void);       /* 摩擦轮速度 PID 目标 0（单动拨弹时刹停摩擦轮） */
uint8_t Friction_Wheel_Ready(void);   /* 摩擦轮是否达到目标转速（拨弹联动门控） */
void Shoot_State_Reset(void);         /* 模式切换时清掉上一模式留下的控制状态 */
void Shoot_Send(void);
void Feeding_CONTROL(void);
void Feeding_Stop(void);              /* 拨弹盘速度 PID 目标 0（单动摩擦轮时刹停拨弹盘） */
void Shoot_heat_control(void);
void SingleShot_Signal_Update(void);   /* 单发信号：右摇杆左右拨动检测（shoot_signal） */
void single_shoot(void);
void Shoot_check(void);
void Shoot_Stop(void);
void Shoot_Disable(void);

/* 发射机构 CAN 接收（CAN1：拨弹盘、摩擦轮）。 */
void Shoot_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);


#endif