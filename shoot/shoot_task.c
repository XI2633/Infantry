#include "shoot_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "shoot.h"
#include "user_init.h"
#include "Task_Init.h"


void Shoot_Task(void *argument)
{
    static uint8_t last_mode = 0xFF;      /* 上电第一次也会触发一次清状态 */

    for (;;)
    {
        /* 每进一个新的发射模式，先把上一个模式留下的状态清掉：
         * PID 历史、拨弹堵转恢复、摩擦轮就绪去抖、单发状态机、旧开火命令。 */
        if (Rc.shoot_mode != last_mode)
        {
            last_mode = Rc.shoot_mode;
            Shoot_State_Reset();
        }

        if (Flag.shoot_online == 1)
        {
            if (Rc.shoot_mode == shoot_stop)
            {
                Shoot_Stop();
            }
            else if (Rc.shoot_mode == shoot_onlyfriction)
            {
                Friction_Wheel_Control();
                /* 单动摩擦轮：拨弹盘速度 PID 目标 0，主动刹停。 */
                Feeding_Stop();
            }
            else if (Rc.shoot_mode == shoot_feeding)
            {
                Feeding_CONTROL();
                /* 单动拨弹盘：摩擦轮速度 PID 目标 0，主动刹停。 */
                Friction_Wheel_Stop();
            }
            else if (Rc.shoot_mode == shoot_common)
            {
                Friction_Wheel_Control();
                /* 摩擦轮达到目标转速后拨弹盘才开始转；
                 * 没就绪时拨弹盘也走 PID 目标 0，不留 0 电流。 */
                if (Friction_Wheel_Ready())
                {
                    Feeding_CONTROL();
                }
                else
                {
                    Feeding_Stop();
                }
            }
            else if (Rc.shoot_mode == shoot_disable)
            {
                Shoot_Disable();
            }
            else if (Rc.shoot_mode == shoot_signal)
            {
                
                SingleShot_Signal_Update();
                single_shoot();
            }
            else
            {
                Shoot_Stop();
            }
        }
        else
        {
            Shoot_Stop();
        }

        Shoot_Send();
        vTaskDelay(2);
    }
}