#ifndef TASK_INIT_H
#define TASK_INIT_H

/* 创建 IMU 姿态解算任务。必须在 FreeRTOS 调度器启动前调用（内部使用 xTaskCreate）。 */
void All_Init(void);
void Gimbal_Task(void *argument);
void Shoot_Task(void *argument);
void Start_Task(void *argument);
void Initialisation_Task(void *argument);

#endif /* TASK_INIT_H */