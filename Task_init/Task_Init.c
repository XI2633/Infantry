#include "Task_Init.h"
#include "user_init.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "can_init.h"
#include "ins_task.h"
#include "pid.h"
#include "user_init.h"
#include "usart.h"
#include "remote.h"

// static TaskHandle_t ins_task_handle;
static TaskHandle_t Gimbal_task_handle;
static TaskHandle_t Shoot_task_handle;
static TaskHandle_t Start_task_handle;
static TaskHandle_t Initialisation_task_handle;




/* All_Init：在调度器启动前创建 IMU 解算任务。
   栈 512 word = 2 KiB，优先级 7 低于底盘任务的 24；分配失败直接进入错误处理。 */
void All_Init(void)
{
    // if ( xTaskCreate(INS_Task, "ins_task", 512, NULL, 7, &ins_task_handle) != pdPASS)
    //     Error_Handler();
    if ( xTaskCreate(Gimbal_Task, "Gimbal_task", 512, NULL, 7, &Gimbal_task_handle) != pdPASS)
        Error_Handler();
    if ( xTaskCreate(Shoot_Task, "Shoot_task", 512, NULL, 7, &Shoot_task_handle) != pdPASS)
        Error_Handler();
    if ( xTaskCreate(Start_Task, "Start_task", 512, NULL, 7, &Start_task_handle) != pdPASS)
        Error_Handler();
    if ( xTaskCreate(Initialisation_Task, "Initialisation_task", 512, NULL, 7, &Initialisation_task_handle) != pdPASS)
        Error_Handler();
}  

  // 单独调用一次的任务 一些初始化 清空一些标志 进行云台归中 开一次串口接受以便于遥控器的数据接受
void Initialisation_Task(void *argument)
{
    PID_shoot_init();
    PID_gimbal_init();  
    all_motor_status_clear();
    Flag_Clear();
    // Gimbal_Center();
    Remote_Init();
    vTaskDelete(NULL);

}

