#ifndef __PITCH_FF_UPPER_0X303_H__
#define __PITCH_FF_UPPER_0X303_H__

#include <stdint.h>

/*
 * 新车上 Pitch 静态前馈（2027-01-02 辨识结果）
 *
 * 机械（按 user_init.h 的 pitch_min / pitch_max 定义行程）：
 *   raw 3900（抬起）～5797（放下），不跨 0/8191
 *   rel = wrap(raw - 7147)，向上为负
 *   定义行程 rel = [-3247, -1350]
 *
 * 归一化角度：
 *   x = (rel + 2298.5) / 948.5   （x=-1 对应 raw 3900，x=+1 对应 raw 5797）
 *
 * 输出单位：DM4310 0x3FE slot 2 电流指令
 *           （与 Can_Msg_Tx.Gimbal_Msg_Tx[2] 相同）
 *
 * 拟合质量（Sentry_Gimbal_identify_0x301 静态正反扫，2027-01-02）：
 *   正向 R^2 = 0.3787，反向 R^2 = 0.2791（样本 1870 / 1916）
 *   动态拟合 R^2 = -0.4408 且阻尼项为负，动态辨识结果不可用；
 *   本文件只含静态前馈，速度环需另行整定。
 */

#define PITCH_UP_303_REF_RAW        7147
#define PITCH_UP_303_CENTER_COUNT   (-2298.5f)
#define PITCH_UP_303_HALF_RANGE     948.5f

/* u_eq(x) = c0 + c1*x + c2*x^2 + c3*x^3 */
#define PITCH_UP_303_EQ_C0          (-1008.4929f)
#define PITCH_UP_303_EQ_C1          (-133.0289f)
#define PITCH_UP_303_EQ_C2          (199.8905f)
#define PITCH_UP_303_EQ_C3          (141.2614f)

/* u_coulomb(x) = c0 + c1*x + c2*x^2 + c3*x^3 */
#define PITCH_UP_303_COULOMB_C0     (223.7905f)
#define PITCH_UP_303_COULOMB_C1     (-30.6136f)
#define PITCH_UP_303_COULOMB_C2     (4.6291f)
#define PITCH_UP_303_COULOMB_C3     (-30.5131f)

/* 原始编码值 -> 展开角（count），向上为负。 */
static inline float PitchUp303_RelCount(uint16_t raw_count)
{
    int32_t rel = (int32_t)raw_count - PITCH_UP_303_REF_RAW;
    if (rel > 4096)
    {
        rel -= 8192;
    }
    else if (rel < -4096)
    {
        rel += 8192;
    }
    return (float)rel;
}

/*
 * 完整静态前馈。
 *   velocity_reference 为目标速度（rad/s，正方向为 rel 增大/向下）
 *   返回值单位与 DM4310 0x3FE 电流指令一致
 */
static inline float PitchUp303_StaticFF(uint16_t raw_count,
                                        float velocity_reference)
{
    float x = (PitchUp303_RelCount(raw_count) -
               PITCH_UP_303_CENTER_COUNT) / PITCH_UP_303_HALF_RANGE;

    float equilibrium = PITCH_UP_303_EQ_C0 + x * (PITCH_UP_303_EQ_C1 +
                        x * (PITCH_UP_303_EQ_C2 + x * PITCH_UP_303_EQ_C3));
    float coulomb = PITCH_UP_303_COULOMB_C0 + x * (PITCH_UP_303_COULOMB_C1 +
                    x * (PITCH_UP_303_COULOMB_C2 +
                    x * PITCH_UP_303_COULOMB_C3));

    float command = equilibrium;
    if (velocity_reference > 0.005f)
    {
        command += coulomb;
    }
    else if (velocity_reference < -0.005f)
    {
        command -= coulomb;
    }
    return command;
}

#endif