#include "gimbal_task.h"
#include "FreeRTOS.h"
#include "remote.h"
#include "task.h"
#include "gimbal.h"
#include "user_init.h"
#include "Task_Init.h"
#ifdef PITCH_RTT
#include "pitch_rtt.h"
#endif


void Gimbal_Task(void *argument)
{
    static uint8_t last_mode = 0xFF;   /* 上电第一次也会触发一次清状态 */
#ifdef PITCH_RTT
    PitchRtt_Init();
#endif

    for (;;)
    {
        uint8_t mode = Rc.gimbal_mode;   /* 每周期只读一次，避免两次读之间被 Start_Task 改掉 */

        /* 每进一个新的云台模式，先把上一个模式留下的状态清掉：
         * 6 组云台 PID 的历史 + 输出值。 */
        if (mode != last_mode)
        {
            last_mode = mode;
            Gimbal_State_Reset();
            if (mode == gimbal_lay)
            {
                Lay_OnSwitch();          /* 每次切进 lay：按当前位姿选另一个目标并触发一次 */
            }
        }

        if (Flag.gimbal_online == 1)
        {
            if      (mode == gimbal_common)       Gimbal_Common_Control();
            else if (mode == gimbal_lay)          lay_control();
            else if (mode == gimbal_aim)          Gimbal_Aim_Control();
            else if (mode == gimbal_stop)         Gimbal_Stop();
            else if (mode == gimbal_disable)      Gimbal_Disable();
            else if (mode == gimbal_gyro)         Gimbal_Gyro_Control();
            else if (mode == gimbal_follow)       Gimbal_Follow_Control();
            else                                  Gimbal_Stop();   /* 未知/未初始化模式，输出置 0 */
        }
        else
        {
            /* 任意电机离线：所有输出置 0，但仍然发送，保证电调收到 0 电流。 */
            Gimbal_Stop();
        }

        /* 一帧 0x3FE 统一发送，只在这里发一次。 */
        Gimbal_Send();
        vTaskDelay(2);
    }
}
