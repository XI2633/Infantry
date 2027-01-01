#ifndef INS_TASK_H
#define INS_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

/* VQF 姿态解算输出：角度单位 deg，角速度 deg/s，角加速度 deg/s^2。 */
typedef struct
{
    float roll_deg;
    float pitch_deg;
    float yaw_deg;

    /* 机体系角速度（取自 VQF 解算用的去零偏角速度），单位 deg/s。 */
    float ang_vel_x_dps;
    float ang_vel_y_dps;
    float ang_vel_z_dps;

    /* 机体系角加速度（VQF 角速度差分 + 低通），单位 deg/s^2。 */
    float ang_acc_x_dps2;
    float ang_acc_y_dps2;
    float ang_acc_z_dps2;
} vqf_output_t;

extern volatile vqf_output_t vqf_output;

/* BMI088 + VQF 姿态解算任务入口，供 All_Init 创建线程使用。 */
void INS_Task(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* INS_TASK_H */