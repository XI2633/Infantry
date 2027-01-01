#ifndef __PITCH_FF_UPPER_0X303_H__
#define __PITCH_FF_UPPER_0X303_H__

#include <stdint.h>

/*
 * 新车上 Pitch 静态前馈（2026-12-19 辨识结果）
 *
 * 机械：
 *   raw 最低 7147（上电/最低点），最高 4970（抬起），行程过 0/8191
 *   rel = wrap(raw - 7147)，向上为负
 *   全行程 rel = [-2177, 0]
 *
 * 归一化角度：
 *   x = (rel + 1088.5) / 1120.5
 *
 * 输出单位：DM4310 0x3FE slot 2 电流指令
 *           （与 Can_Msg_Tx.Gimbal_Msg_Tx[2] 相同）
 *
 * 拟合质量：正向 R^2 = 0.6326，反向 R^2 = 0.7411
 * 动态拟合 R^2 = 0.3077 且阻尼项为负，推导出的速度环增益不要直接使用；
 * 本文件只含静态前馈，速度环需另行整定。
 */

#define PITCH_UP_303_REF_RAW        7147
#define PITCH_UP_303_CENTER_COUNT   (-1088.5f)
#define PITCH_UP_303_HALF_RANGE     1120.5f

/* u_eq(x) = c0 + c1*x + c2*x^2 + c3*x^3 */
#define PITCH_UP_303_EQ_C0          (-963.3254f)
#define PITCH_UP_303_EQ_C1          (-296.1511f)
#define PITCH_UP_303_EQ_C2          (367.7962f)
#define PITCH_UP_303_EQ_C3          (91.8312f)

/* u_coulomb(x) = c0 + c1*x + c2*x^2 + c3*x^3 */
#define PITCH_UP_303_COULOMB_C0     (200.3516f)
#define PITCH_UP_303_COULOMB_C1     (67.0834f)
#define PITCH_UP_303_COULOMB_C2     (15.5367f)
#define PITCH_UP_303_COULOMB_C3     (-35.8848f)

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