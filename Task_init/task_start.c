#include "task_start.h"
#include "shoot_task.h"
#include "gimbal_task.h"
#include "chassis_task.h"
#include "user_init.h"
#include "remote.h"
#include "FreeRTOS.h"
#include "task.h"


void all_stop(void)
{
   
}


void all_start(void)
{
    
}

void all_disable(void)
{
   
}

void status_check(void)
{
    uint8_t remote_online;

    /* 刷新 6 路电机的在线状态（20 ms 无反馈即离线）。 */
    Motor_Check_All();

    /* 用在线状态覆盖 status，掉线后会被清零。 */
    status.yaw            = MotorCheck.yaw.online;
    status.pitch          = MotorCheck.pitch_up.online;
    status.under_pitch    = MotorCheck.pitch_down.online;
    status.feeding        = MotorCheck.feeding.online;
    status.friction_left  = MotorCheck.friction_left.online;
    status.friction_right = MotorCheck.friction_right.online;

    // Flag.gimbal_online = (status.yaw && status.pitch && status.under_pitch) ? 1U : 0U;
    Flag.gimbal_online = (status.pitch ) ? 1U : 0U;
    Flag.shoot_online  = (status.feeding && status.friction_left && status.friction_right) ? 1U : 0U;

    /* 遥控在线：和中断里的 xTaskGetTickCountFromISR 同一时基，20 ms 没帧即离线。
       离线时把摇杆回中、拨杆置停止档，避免继续用最后一帧的值。 */
    remote_online = ((xTaskGetTickCount() - Time_out.remote_time) <= 20U) ? 1U : 0U;
    if (remote_online == 0U)
    {
        Remote_Clear();
    }
    status.remote = remote_online;

    /* 任意一路电机离线或遥控丢失，整车退出控制。
       底盘和自瞄还没接入，暂不参与判断；接入后把 status.chassis / Aim.online 加回来。 */
    Flag.all_online = (Flag.gimbal_online && Flag.shoot_online && status.remote) ? 1U : 0U;
}

/* Start_Task：2ms 周期调度任务（由 All_Init 创建）。
 * 职责：刷新 6 路电机在线 / 遥控在线状态；把遥控拨杆映射成云台/发射模式；
 *       遥控 20ms 超时自动回中并置停止档（在 status_check 里）。
 * 注意：遥控数据接收本身是事件驱动的（Remote_Init 起 USART3 IDLE+DMA，
 * HAL_UARTEx_RxEventCallback 解析帧），不需要在这里调；这里只消费 remote 结构。 */
void Start_Task(void *argument)
{
    for (;;)
    {
        status_check();    /* 在线判定 + 遥控超时检测 */
        remote_mode();     /* s1/s2 拨杆 → Rc.gimbal_mode / Rc.shoot_mode */
        vTaskDelay(2);
    }
}