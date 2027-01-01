//
// 创建日期：2026/10/7。
//

#include <math.h>
#include <stdint.h>

#include "cmsis_os2.h"

#include "calib_task.h"
#include "bias_config.h"
#include "peripheral/pwm/pwm.h"
#include "algorithm/vqf/vqf.h"
#include "ins_task.h"

#define RAD_TO_DEG 57.295779513f
/* 角加速度由角速度差分得到，差分会放大噪声，需一阶低通，截止频率单位 Hz。 */
#define ANG_ACC_LPF_HZ 20.0f
#define ANG_ACC_LPF_ALPHA (VQF_GYR_DT / (VQF_GYR_DT + 1.0f / (6.283185307f * ANG_ACC_LPF_HZ)))

float gyro[3], accel[3];
float quat6d[4];
volatile vqf_output_t vqf_output;

static vqf_real_t gyro_bias[CAL_AXES];
static vqf_real_t gyro_bias_sigma;
float temperature_c;


static void quat_to_euler_deg(const float q[4], float euler[3]);
static void body_rate_update(float ang_vel[3], float ang_acc[3]);
static bool startup_ready(void);
static bool load_bias(void);


void INS_Task(void *argument)
{
    uint32_t next_tick;
    uint32_t last_heater_tick;
    (void) argument;

    if (!startup_ready() || !load_bias())
    {
        for (;;)
        {
            osDelay(1000U);
        }
    }

    initVqf(VQF_GYR_DT, VQF_ACC_DT, 0.0f);
    setBiasEstimate(gyro_bias, gyro_bias_sigma);
    next_tick = osKernelGetTickCount();
    last_heater_tick = next_tick;

    for (;;)
    {

        /* 先取 ready 标志再读数据：BMI088 的 drdy 位在数据寄存器被读取后清零，
           反过来查会永远读不到新样本，updateAcc() 就不会执行。 */
        const bool acc_ready = Calib_IsAccelReady();
        if (!Calib_ReadImu(gyro, accel, &temperature_c))
        {
            next_tick += 1U;
            osDelayUntil(next_tick);
            continue;
        }

        const uint32_t now_tick = osKernelGetTickCount();
        const uint32_t heater_elapsed_ticks = now_tick - last_heater_tick;
        if ((float)heater_elapsed_ticks * 0.001f >= HEATER_CONTROL_PERIOD_S)
        {
            (void)Heater_Update(temperature_c, (float)heater_elapsed_ticks * 0.001f);
            last_heater_tick = now_tick;
        }

        updateGyr(gyro);

        if (acc_ready)
        {
            updateAcc(accel);
        }

        getQuat6D(quat6d);

        float euler_deg[3];
        float ang_vel[3];
        float ang_acc[3];

        quat_to_euler_deg(quat6d, euler_deg);
        body_rate_update(ang_vel, ang_acc);

        vqf_output.roll_deg = euler_deg[0];
        vqf_output.pitch_deg = euler_deg[1];
        vqf_output.yaw_deg = euler_deg[2];

        vqf_output.ang_vel_x_dps = ang_vel[0] * RAD_TO_DEG;
        vqf_output.ang_vel_y_dps = ang_vel[1] * RAD_TO_DEG;
        vqf_output.ang_vel_z_dps = ang_vel[2] * RAD_TO_DEG;

        vqf_output.ang_acc_x_dps2 = ang_acc[0] * RAD_TO_DEG;
        vqf_output.ang_acc_y_dps2 = ang_acc[1] * RAD_TO_DEG;
        vqf_output.ang_acc_z_dps2 = ang_acc[2] * RAD_TO_DEG;

        next_tick += 1U;
        osDelayUntil(next_tick);
    }
}

static bool startup_ready(void)
{
#if CAL_ON_STARTUP != 0U
    if (!Calib_TaskStart()) return false;
    while (!Calib_IsReady() && !Calib_IsFailed()) osDelay(10U);
    return Calib_IsReady();
#else
    return Heater_Init();
#endif
}

static bool load_bias(void)
{
#if CAL_ON_STARTUP != 0U
    return Calib_GetBias(gyro_bias, &gyro_bias_sigma);
#else
    gyro_bias[0] = GYR_BIAS_X;
    gyro_bias[1] = GYR_BIAS_Y;
    gyro_bias[2] = GYR_BIAS_Z;
    gyro_bias_sigma = fmaxf(GYR_BIAS_SIGMA, GYRO_SIGMA_MIN);
    return true;
#endif
}

/* 从 VQF 取解算用的机体系角速度（rad/s），并由其差分得到角加速度（rad/s^2）。 */
static void body_rate_update(float ang_vel[3], float ang_acc[3])
{
    static float last_ang_vel[3];
    static float ang_acc_lpf[3];
    static bool has_last;

    getGyrNoBias(ang_vel);

    for (uint32_t axis = 0U; axis < 3U; ++axis)
    {
        if (has_last)
        {
            const float raw_acc = (ang_vel[axis] - last_ang_vel[axis]) / VQF_GYR_DT;
            ang_acc_lpf[axis] += ANG_ACC_LPF_ALPHA * (raw_acc - ang_acc_lpf[axis]);
        }
        last_ang_vel[axis] = ang_vel[axis];
        ang_acc[axis] = ang_acc_lpf[axis];
    }
    has_last = true;
}

static void quat_to_euler_deg(const float q[4], float euler[3])
{
    float sin_pitch;

    euler[0] = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]),
                      1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2])) * RAD_TO_DEG;

    sin_pitch = 2.0f * (q[0] * q[2] - q[3] * q[1]);
    if (sin_pitch > 1.0f)
    {
        sin_pitch = 1.0f;
    }
    else if (sin_pitch < -1.0f)
    {
        sin_pitch = -1.0f;
    }
    euler[1] = asinf(sin_pitch) * RAD_TO_DEG;

    euler[2] = atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]),
                      1.0f - 2.0f * (q[2] * q[2] + q[3] * q[3])) * RAD_TO_DEG;
}
