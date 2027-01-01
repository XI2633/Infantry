#ifndef _STSMC_H_
#define _STSMC_H_

/* Super-twisting sliding-mode controller.
 *
 *   s = ref - meas
 *   u = k1 * sqrt(|s|) * sat(s / phi) + z
 *   z_dot = k2 * sat(s / phi)
 *
 * u 是电流指令，z 是扰动/积分项（等效控制），phi 是速度误差的边界层。
 * sat() 在 |s| <= phi 时线性，用来压抖振；输出饱和时冻结 z（抗饱和）。 */
typedef struct {
    float k1;      /* 电流 / sqrt(RPM) */
    float k2;      /* 电流 / s */
    float phi;     /* 边界层（RPM） */
    float z;       /* 扰动/积分状态（电流） */
    float out;     /* 上一拍输出 */
    float limit;   /* 输出限幅（电流） */
    float dt;      /* 控制周期（s） */
} STSMC;

void STSMC_Init(STSMC *c, float k1, float k2, float phi, float limit, float dt);
void STSMC_Reset(STSMC *c);
float STSMC_Update(STSMC *c, float ref, float meas);

#endif
