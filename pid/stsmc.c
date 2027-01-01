#include "stsmc.h"
#include <math.h>

/* 边界层内的饱和函数：|x| > phi 输出 ±1，否则线性，压抖振。 */
static float STSMC_Sat(float x, float phi)
{
    if (phi <= 0.0f)
    {
        if (x > 0.0f)  return 1.0f;
        if (x < 0.0f)  return -1.0f;
        return 0.0f;
    }
    if (x > phi)   return 1.0f;
    if (x < -phi)  return -1.0f;
    return x / phi;
}

void STSMC_Reset(STSMC *c)
{
    if (c == 0)
    {
        return;
    }
    c->z   = 0.0f;
    c->out = 0.0f;
}

void STSMC_Init(STSMC *c, float k1, float k2, float phi, float limit, float dt)
{
    if (c == 0)
    {
        return;
    }
    c->k1    = k1;
    c->k2    = k2;
    c->phi   = phi;
    c->limit = limit;
    c->dt    = dt;
    STSMC_Reset(c);
}

float STSMC_Update(STSMC *c, float ref, float meas)
{
    float s;
    float sg;
    float u;
    float z_next;

    if (c == 0)
    {
        return 0.0f;
    }

    s  = ref - meas;
    sg = STSMC_Sat(s, c->phi);

    /* 本拍输出（用上一拍的 z） */
    u = c->k1 * sqrtf(fabsf(s)) * sg + c->z;

    /* z_dot = k2 * sign(s)，边界层内按 s/phi 线性 */
    z_next = c->z + c->k2 * sg * c->dt;

    /* 输出已经顶到限幅、误差还在往同方向推：冻结积分，避免 windup。 */
    if (((u >= c->limit) && (sg > 0.0f)) || ((u <= -c->limit) && (sg < 0.0f)))
    {
        z_next = c->z;
    }

    if (z_next > c->limit)   z_next = c->limit;
    if (z_next < -c->limit)  z_next = -c->limit;
    c->z = z_next;

    u = c->k1 * sqrtf(fabsf(s)) * sg + c->z;
    if (u > c->limit)   u = c->limit;
    if (u < -c->limit)  u = -c->limit;

    c->out = u;
    return u;
}
