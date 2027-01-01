/**
 * @file    pitch_ident.c
 * @brief   上 pitch（DM4310，0x303，命令走 0x3FE 槽位 2 = Gimbal_data[2]）机械限位辨识。
 *
 * 原理：开环速度指令 + Ramp_Step 慢慢拱向机械限位，用“位置不再变化”判定顶死
 *       （电流只作弱确认，不依赖电流标定），记录限位后反向回退，再扫另一侧。
 *       全程结果放全局 pitch_ident，VOFA+ 输出，由人抄回正常控制参数，
 *       代码里不出现任何写死的机械限位数值。
 *
 * 调用：Pitch_Ident_Init() 开始 → 每 2ms Pitch_Ident_Control()（之后 Gimbal_Send()）
 *       → FOUND 后读结果 / Pitch_Ident_Vofa_Report() → 需要时 Pitch_Ident_Reset() 交回输出权。
 *
 * 时间基准全部用 HAL_GetTick()（ms，uint32 差值回绕安全，与项目其他代码一致）。
 */

#include "pitch_ident.h"

PitchIdent_t pitch_ident;

#define _PITCH_ABS32(x) ((x) < 0 ? -(x) : (x))
#define _PITCH_ABSI16(x) ((x) < 0 ? -(x) : (x))

/* 归一化取模到 [0, max)，用于把连续位置折回原始编码区间 */
static uint16_t Pitch_Mod_Raw(int32_t v)
{
    int32_t m = (int32_t)PITCH_IDENT_ENCODER_MAX;
    int32_t r = v % m;
    if (r < 0)
        r += m;
    return (uint16_t)r;
}

/* 统一安全停机入口：进 ERROR，指令清零输出马上生效。
 * safety_stop 统一在这里置位，所有触发路径（超时/掉线/超温/大电流/会话丢失/间距异常）共用一个语义。 */
static void Pitch_Enter_Error(void)
{
    pitch_ident.state = PITCH_IDENT_ERROR;
    pitch_ident.speed_cmd = 0;
    pitch_ident.safety_stop = 1;
    Gimbal_data[2] = 0;
}

void Pitch_Ident_Init(void)
{
    uint32_t now = HAL_GetTick();

    pitch_ident.state          = PITCH_IDENT_SWEEP_A;
    pitch_ident.tick           = now;
    pitch_ident.last_ctrl_tick = now;
    pitch_ident.pos_cont       = 0;
    pitch_ident.window_pos_ref = 0;
    pitch_ident.window_tick    = 0;              /* 0 → 进入扫描后首次 Control 尽早开统计窗口 */
    pitch_ident.stall_cnt      = 0;
    pitch_ident.speed_cmd      = 0;
    pitch_ident.raw_last       = pitch_up_feedback.position;
    pitch_ident.raw_base       = pitch_up_feedback.position;   /* mid_raw 的绝对基准 */
    pitch_ident.backoff_ref    = 0;
    pitch_ident.limit_a        = 0;
    pitch_ident.limit_b        = 0;
    pitch_ident.raw_at_a       = 0;
    pitch_ident.raw_at_b       = 0;
    pitch_ident.limit_low      = 0;
    pitch_ident.limit_up       = 0;
    pitch_ident.mid            = 0;
    pitch_ident.mid_raw        = 0;
    pitch_ident.weak_a         = 0;
    pitch_ident.weak_b         = 0;
    pitch_ident.safety_stop    = 0;
}

void Pitch_Ident_Reset(void)
{
    pitch_ident.state     = PITCH_IDENT_IDLE;
    pitch_ident.speed_cmd = 0;
    pitch_ident.safety_stop = 0;
    Gimbal_data[2] = 0;
}

uint8_t Pitch_Ident_IsRunning(void)
{
    return (pitch_ident.state >= PITCH_IDENT_SWEEP_A &&
            pitch_ident.state <= PITCH_IDENT_BACKOFF_B) ? 1U : 0U;
}

uint8_t Pitch_Ident_IsDone(void)
{
    return (pitch_ident.state == PITCH_IDENT_FOUND) ? 1U : 0U;
}

void Pitch_Ident_Vofa_Report(void)
{
    vofa_send(7,
              (double)pitch_ident.state,
              (double)pitch_ident.pos_cont,
              (double)pitch_up_feedback.speed,
              (double)pitch_up_feedback.current,
              (double)pitch_ident.limit_low,
              (double)pitch_ident.limit_up,
              (double)pitch_ident.mid);
}

void Pitch_Ident_Control(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t dt  = now - pitch_ident.tick;  /* 当前状态已持续时长 */
    int32_t  travel, delta;
    int32_t  half;
    int16_t  tgt;
    static uint16_t overcurr_cnt = 0;   /* 电流连续超 ABSMAX 的周期计数（50ms 去抖） */

    _Static_assert(PITCH_IDENT_SPEED_RPM * 100.0f > -32767.0f &&
                   PITCH_IDENT_SPEED_RPM * 100.0f <  32767.0f,
                   "PITCH_IDENT_SPEED_RPM 超出 int16 指令量程（必须 |SPEED_RPM*100| < 32767）");

    /* ---- 非运行态 ---- */
    switch (pitch_ident.state)
    {
        case PITCH_IDENT_IDLE:
            return;                     /* 未启动：不碰 Gimbal_data，正常控制照常 */

        case PITCH_IDENT_ERROR:
        case PITCH_IDENT_FOUND:
            Gimbal_data[2] = 0;         /* 停机保持，等 Reset / 重新 Init */
            return;

        default:
            break;
    }

    /* ---- 会话保护：运行态必须每周期被调用 ----
     * 超过 PITCH_IDENT_GAP_MS 没被调用（任务分支丢了这个调用 / 忘记接线），
     * 立即停机，避免命令残留在 Gimbal_data[2] 里由 Gimbal_Send 一直发着顶限位。 */
    if ((now - pitch_ident.last_ctrl_tick) >= PITCH_IDENT_GAP_MS)
    {
        Pitch_Enter_Error();
        return;
    }
    pitch_ident.last_ctrl_tick = now;

    /* ---- 全局安全兜底：掉线 / 超温 / 堵转电流超标，任何状态立即停机 ----
     * 在线判定与 Motor_Check_All() 同口径：last_tick == 0 视为上电未收到过反馈。
     * 电流超标需要连续 PITCH_IDENT_CURR_ABSMAX_CYCLES 个周期（50ms），
     * 滤掉顶死瞬间的单帧冲击电流尖峰，避免第一次撞限位就误停进 ERROR。 */
    if (MotorCheck.pitch_up.last_tick == 0U ||
        (now - MotorCheck.pitch_up.last_tick) > MOTOR_TIMEOUT_MS)
    {
        Pitch_Enter_Error();
        return;
    }
    if (pitch_up_feedback.temperature >= PITCH_IDENT_TEMP_MAX)
    {
        Pitch_Enter_Error();
        return;
    }
    if (_PITCH_ABSI16(pitch_up_feedback.current) >= PITCH_IDENT_CURR_RAW_ABSMAX)
    {
        if (++overcurr_cnt >= PITCH_IDENT_CURR_ABSMAX_CYCLES)
        {
            Pitch_Enter_Error();
            return;
        }
    }
    else
    {
        overcurr_cnt = 0;
    }

    /* ---- 连续位置解缠（增量法，对 PITCH_IDENT_ENCODER_MAX（65536 或 8192）都成立） ----
     * 直接算 int32 差分，再用“实际满量程”回绕取最短路径。
     * 不要先 (int16_t) 截断再按 65536 校正：int16 截断已经把差分压到 [-32768,32767]，
     * 对 65536 是模运算没错，但满量程换成 8192 时跨过回绕点会产生 ±8192 的假跳变，
     * 会让 pos_cont / 行程 / 限位数值整体错掉一圈（旧版已修正）。 */
    delta = (int32_t)pitch_up_feedback.position - (int32_t)pitch_ident.raw_last;
    half  = (int32_t)(PITCH_IDENT_ENCODER_MAX * 0.5f);
    if (delta > half)
        delta -= (int32_t)PITCH_IDENT_ENCODER_MAX;
    else if (delta < -half)
        delta += (int32_t)PITCH_IDENT_ENCODER_MAX;
    pitch_ident.pos_cont += delta;
    pitch_ident.raw_last  = pitch_up_feedback.position;

    /* ---- 状态机 ---- */
    switch (pitch_ident.state)
    {
        /* ---------- 扫描段：朝 dir 方向拱，等堵转 ---------- */
        case PITCH_IDENT_SWEEP_A:
        case PITCH_IDENT_SWEEP_B:
        {
            int16_t dir = (pitch_ident.state == PITCH_IDENT_SWEEP_A)
                          ? (int16_t)PITCH_IDENT_DIR
                          : -(int16_t)PITCH_IDENT_DIR;

            if (dt >= PITCH_IDENT_PHASE_TIMEOUT_MS)
            {
                Pitch_Enter_Error();
                return;
            }

            tgt = (int16_t)((int32_t)dir * (int32_t)PITCH_IDENT_SPEED_CMD);
            pitch_ident.speed_cmd = Ramp_Step(tgt, pitch_ident.speed_cmd, PITCH_IDENT_RAMP_CMD);

            /* 堵转统计：一个窗口内位置几乎不动 + 实测速度≈0 + 指令已爬满 90%（斜坡起步不算） */
            if ((now - pitch_ident.window_tick) >= PITCH_IDENT_STALL_WINDOW_MS)
            {
                travel = _PITCH_ABS32(pitch_ident.pos_cont - pitch_ident.window_pos_ref);

                if (_PITCH_ABSI16(pitch_ident.speed_cmd) >= ((int)PITCH_IDENT_SPEED_CMD * 9) / 10 &&
                    travel <= (int32_t)PITCH_IDENT_STALL_POS_TOL &&
                    pitch_up_feedback.speed <  PITCH_IDENT_SPEED_STALL_RPM &&
                    pitch_up_feedback.speed > -PITCH_IDENT_SPEED_STALL_RPM)
                {
                    pitch_ident.stall_cnt++;
                    if (pitch_ident.stall_cnt >= PITCH_IDENT_STALL_CNT_N)
                    {
                        /* 确认顶死：记录限位（原始编码 + 连续位置 + 弱标记），指令清零，进回退 */
                        if (pitch_ident.state == PITCH_IDENT_SWEEP_A)
                        {
                            pitch_ident.limit_a   = pitch_ident.pos_cont;
                            pitch_ident.raw_at_a  = pitch_up_feedback.position;
                            pitch_ident.weak_a    =
                                (_PITCH_ABSI16(pitch_up_feedback.current) < PITCH_IDENT_CURR_RAW_TOL) ? 1U : 0U;
                            pitch_ident.state     = PITCH_IDENT_BACKOFF_A;
                        }
                        else
                        {
                            pitch_ident.limit_b   = pitch_ident.pos_cont;
                            pitch_ident.raw_at_b  = pitch_up_feedback.position;
                            pitch_ident.weak_b    =
                                (_PITCH_ABSI16(pitch_up_feedback.current) < PITCH_IDENT_CURR_RAW_TOL) ? 1U : 0U;
                            pitch_ident.state     = PITCH_IDENT_BACKOFF_B;
                        }
                        pitch_ident.tick        = now;
                        pitch_ident.backoff_ref = pitch_ident.pos_cont;
                        pitch_ident.speed_cmd   = 0;
                    }
                }
                else
                {
                    pitch_ident.stall_cnt = 0;
                }
                pitch_ident.window_tick    = now;
                pitch_ident.window_pos_ref = pitch_ident.pos_cont;
            }
            break;
        }

        /* ---------- 回退段：反方向退 BACKOFF_CNT，到位停稳再拐弯 ---------- */
        case PITCH_IDENT_BACKOFF_A:
        case PITCH_IDENT_BACKOFF_B:
        {
            int16_t dir = (pitch_ident.state == PITCH_IDENT_BACKOFF_A)
                          ? -(int16_t)PITCH_IDENT_DIR
                          : (int16_t)PITCH_IDENT_DIR;

            travel = _PITCH_ABS32(pitch_ident.pos_cont - pitch_ident.backoff_ref);
            if (travel >= (int32_t)PITCH_IDENT_BACKOFF_CNT)
            {
                /* 到位：直接从反方向指令硬切 0（回退区是自由空间，离限位已有余量，硬停安全；
                 * 若用斜坡慢慢回零，电机还会多冲几千计数，下一段扫描白白多走一段），
                 * 并以此刻为停稳计时起点，SETTLE_MS 后再拐弯进下一段。 */
                if (pitch_ident.speed_cmd != 0)
                {
                    pitch_ident.speed_cmd = 0;
                    pitch_ident.tick      = now;
                }
                if ((now - pitch_ident.tick) >= PITCH_IDENT_SETTLE_MS)
                {
                    if (pitch_ident.state == PITCH_IDENT_BACKOFF_A)
                    {
                        pitch_ident.state = PITCH_IDENT_SWEEP_B;
                    }
                    else
                    {
                        /* 两个限位都拿到了：排序、求中点，做间距校验 */
                        pitch_ident.limit_low = (pitch_ident.limit_a < pitch_ident.limit_b)
                                                ? pitch_ident.limit_a : pitch_ident.limit_b;
                        pitch_ident.limit_up  = (pitch_ident.limit_a < pitch_ident.limit_b)
                                                ? pitch_ident.limit_b : pitch_ident.limit_a;
                        pitch_ident.mid       = (pitch_ident.limit_low + pitch_ident.limit_up) / 2;
                        /* 中点是 Init 相对坐标，必须加上 Init 时的绝对基准 raw_base 折回原始编码区间，
                         * 否则抄进 pitch_up_center 会偏一整段，驱动到错误角度。 */
                        pitch_ident.mid_raw   = Pitch_Mod_Raw((int32_t)pitch_ident.raw_base + pitch_ident.mid);

                        if ((pitch_ident.limit_up - pitch_ident.limit_low) <
                            (int32_t)PITCH_IDENT_MIN_SPAN_CNT)
                        {
                            /* 间距太小：两次顶到的可能是同一个卡点，结果不可信 */
                            Pitch_Enter_Error();
                            return;
                        }
                        pitch_ident.state = PITCH_IDENT_FOUND;
                    }
                    pitch_ident.tick           = now;
                    pitch_ident.stall_cnt      = 0;
                    pitch_ident.window_tick    = 0;
                    pitch_ident.window_pos_ref = pitch_ident.pos_cont;
                }
            }
            else
            {
                /* 还在退：有超时兜底（退不动说明机械卡死） */
                if (dt >= PITCH_IDENT_BACKOFF_TIMEOUT_MS)
                {
                    Pitch_Enter_Error();
                    return;
                }
                tgt = (int16_t)((int32_t)dir * (int32_t)PITCH_IDENT_BACKOFF_CMD);
                pitch_ident.speed_cmd = Ramp_Step(tgt, pitch_ident.speed_cmd, PITCH_IDENT_RAMP_CMD);
            }
            break;
        }

        default:
            break;
    }

    /* 运行态统一写入指令（FOUND/ERROR/IDLE 已在上面各自处理） */
    Gimbal_data[2] = pitch_ident.speed_cmd;
}