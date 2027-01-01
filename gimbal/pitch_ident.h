#ifndef _PITCH_IDENT_H_
#define _PITCH_IDENT_H_

#include <stdint.h>
#include "user_init.h"    /* pitch_up_feedback 类型 / MotorCheck / MOTOR_TIMEOUT_MS / Ramp_Step / vofa_send */

#ifdef __cplusplus
extern "C" {
#endif

/* =====================================================================
 * 上 pitch（0x303，速度命令走 0x3FE 槽位 2 = Gimbal_data[2]）机械限位辨识
 *
 * 设计要点：
 * - 代码里不写死任何限位数值，本模块上电后实测并把结果放进 `pitch_ident` 结构体，
 *   VOFA+ 输出，由人抄回正常的瞄准控制参数（如 pitch_up_center）。
 * - 堵转判定以【位置不再变化】为主（不依赖电流标定精度），电流只做弱确认；
 *   位置解缠用增量法，对 65536 与 8192 两种单圈量程都不需要知道真实量程。
 * - 扫描用开环速度指令 + Ramp_Step 爬坡，不用位置/速度 PID：
 *   位置式 PID 积分会对着限位越顶越狠，堵转辨识期开环反而安全。
 * - 假堵转提醒：若 pitch 臂在自由空间被重力托住（不平衡），也可能满足“位置不动”判据，
 *   只会记录一个 weak / 间距过小的假限位，不会造成危险；触发前建议把臂手动挪到行程中间，
 *   并用 VOFA 看两端曲线、检查 weak 标记，MIN_SPAN 校验会把“同一卡点顶两次”判为 ERROR。
 *
 * 接入方式（不改 gimbal.c 的版本）：
 *   1) CMake 的 USER_SRC_DIRS 递归 glob + CONFIGURE_DEPENDS 自动编译本文件，不用改构建脚本。
 *   2) 任意触发源（遥控按键 / 上位机）沿沿调用 Pitch_Ident_Init() 开始辨识。
 *   3) 云台任务每 2ms：辨识过程/完成后都要继续调 Control（FOUND/ERROR 靠它持续输出 0 停机）：
 *        if (pitch_ident.state != PITCH_IDENT_IDLE)  { Gimbal_Stop(); Pitch_Ident_Control(); }
 *        else                                        { 原来的 gimbal_mode 分发不变; }
 *      之后再照常 Gimbal_Send()。IDLE 态本模块不碰 Gimbal_data[2]，正常控制不受影响。
 *      不要用 Pitch_Ident_IsRunning() 做门控（FOUND/ERROR 时它返回 0，会跳过 Control）。
 *   4) 完成后读 pitch_ident.limit_low / limit_up / mid / mid_raw，
 *      用 Pitch_Ident_Vofa_Report() 在 VOFA+ 里看全过程；
 *      FOUND/ERROR 后调 Pitch_Ident_Reset() 把输出权交回。
 * ===================================================================== */

/* ---- 调用周期：与 Gimbal_Task 的 vTaskDelay(2) 一致，2ms ---- */
#define PITCH_IDENT_PERIOD_MS          2U

/* ---- 编码器满量程 ----
 * pitch_up_feedback.position 是 uint16，原始 0~65535（16bit 单圈）。
 * 注意 gimbal.c 的 Gimbal_Center()/lay_control() 给 PID_Encoder_Control 传的是 8192.0f
 * （疑似从 M3508 惯例抄来，M3508_encoder = 8192.0f），而 DM4310 编码器位宽未确认。
 * 上电后先用本默认值跑一次，若 VOFA 里原始 position 只在 0~8191 内变化再改成 8192.0f。
 * 本模块的堵转判定与限位记录（差值法）不依赖这个值，只有"连续位置累加"的口径依赖它。 */
#define PITCH_IDENT_ENCODER_MAX        65536.0f

/* ---- 方向翻转 ----
 * 认为 +PITCH_IDENT_DIR 方向是第一段扫描（SWEEP_A）方向。
 * 走线接反了整体乘 -1，两个限位照样能测到，只是 limit_low/limit_up 的机械对应关系对调。 */
#define PITCH_IDENT_DIR                1

/* ---- 扫描速度 ----
 * 与反馈同口径：pitch_up_feedback.speed = int16/100.0f → RPM。
 * 速度指令按“指令/100 = RPM”换算（协议未证实，实测对不上就调 PITCH_IDENT_SPEED_RPM）。
 * 开环只是让它慢慢拱到限位，堵转判定不看速度指令大小，所以误差无碍。
 * 首次上电实测建议先把 SPEED_RPM 调到 20~50 试跑一段，确认方向、指令口径、爬坡正常后再还原。
 * SPEED_RPM 必须 ≤ 327（×100 后超出 int16 量程会溢出成反向），pitch_ident.c 里有 _Static_assert 兜底。 */
#define PITCH_IDENT_SPEED_RPM          200.0f
#define PITCH_IDENT_SPEED_CMD          ((int16_t)(PITCH_IDENT_SPEED_RPM * 100.0f))
#define PITCH_IDENT_RAMP_CMD           ((int16_t)40)   /* 每周期（2ms）指令爬升量，40→1s 爬满 20000 */

/* ---- 堵转判定（位置变化为主） ----
 * 每 PITCH_IDENT_STALL_WINDOW_MS 统计一次窗口内累计位移：
 *   位移 ≤ PITCH_IDENT_STALL_POS_TOL 且 |实际速度| ≤ SPEED_STALL_RPM 且指令已爬满 90%，
 *   连续 PITCH_IDENT_STALL_CNT_N 个窗口不动 → 确认顶死。
 * 位移阈值取大放小：满速下每窗口至少移动上万计数（65536 满量程 x 200RPM ≈ 13k），
 * 40 计数 ≈ 0.22°，既能容忍减速箱/编码回差抖动，又远小于满速位移。 */
#define PITCH_IDENT_STALL_WINDOW_MS    60U
#define PITCH_IDENT_STALL_POS_TOL      40.0f
#define PITCH_IDENT_STALL_CNT_N        2U
#define PITCH_IDENT_SPEED_STALL_RPM    30.0f

/* ---- 电流（仅辅助，不依赖标定精度） ----
 * raw int16，LSB 未标定（DM 协议疑似 0.01A/LSB）。
 * 堵转确认时 |电流| < CURR_RAW_TOL → 该限位标 weak（可能只是磨擦挡 / 卡涩，不是硬限位，
 * 记录但弱标记，用户看在 VOFA 上自行判断）。
 * 任何时候 |电流| ≥ CURR_RAW_ABSMAX 且持续 CURR_ABSMAX_CYCLES 那么久 → 立即停机进 ERROR
 * （滤掉顶死瞬间的单帧冲击电流尖峰；防长时间堵转发热）。
 * CURR_RAW_ABSMAX 首次上电先用默认值跑，看 VOFA 里真实顶死电流再校准。 */
#define PITCH_IDENT_CURR_RAW_TOL       500
#define PITCH_IDENT_CURR_RAW_ABSMAX    2000
#define PITCH_IDENT_CURR_ABSMAX_CYCLES 25U      /* 超限持续周期数（×2ms = 50ms）才判故障 */

/* ---- 顶到限位后的回退与安全兜底 ---- */
#define PITCH_IDENT_BACKOFF_CNT        500.0f     /* 回退位移（编码计数，16bit 下约 2.7°），松掉才拐弯 */
#define PITCH_IDENT_BACKOFF_CMD        ((int16_t)(PITCH_IDENT_SPEED_CMD / 4))  /* 回退用 1/4 扫描速度，减小到位惯性过冲 */
#define PITCH_IDENT_BACKOFF_TIMEOUT_MS 1500U      /* 回退超时：卡死退不出来 → ERROR */
#define PITCH_IDENT_SETTLE_MS          200U       /* 回退到位后停稳再反向扫描 */
#define PITCH_IDENT_PHASE_TIMEOUT_MS   8000U      /* 单段扫描总超时 → ERROR */
#define PITCH_IDENT_TEMP_MAX           70U        /* 电机温度 ℃，超了 → ERROR */
#define PITCH_IDENT_MIN_SPAN_CNT       2000.0f    /* 两限位间距 < 此值视为异常（16bit 约 11°；换 8192 满量程需同步缩小） */
#define PITCH_IDENT_GAP_MS             500U       /* Control 两次被调用的最大间隔：运行态超过此值=调用方丢失，立即停机 */

/* ---- 状态机 ---- */
typedef enum {
    PITCH_IDENT_IDLE = 0,    /* 未启动；本模块不碰 Gimbal_data，正常控制照常 */
    PITCH_IDENT_SWEEP_A,     /* 沿 +PITCH_IDENT_DIR 扫描，找第一个限位 */
    PITCH_IDENT_BACKOFF_A,   /* 顶到 A：反向回退、停稳 */
    PITCH_IDENT_SWEEP_B,     /* 沿 -PITCH_IDENT_DIR 扫描，找第二个限位 */
    PITCH_IDENT_BACKOFF_B,   /* 顶到 B：反向回退、停稳 */
    PITCH_IDENT_FOUND,       /* 完成：limit_low/limit_up/mid/mid_raw 有效，输出 0 */
    PITCH_IDENT_ERROR        /* 超时/掉线/超温/大电流：输出 0，需 Reset */
} PitchIdentState;

typedef struct {
    PitchIdentState state;
    uint32_t  tick;             /* 当前状态进入时刻（ms，HAL_GetTick） */
    uint32_t  last_ctrl_tick;   /* 上次调用 Control 的时刻（ms）；间隔 > PITCH_IDENT_GAP_MS 自动停机 */
    int32_t   pos_cont;         /* 连续展开位置（以 Init 时刻为 0，编码计数，不受单圈回绕影响） */
    int32_t   window_pos_ref;   /* 堵转统计窗口起点 pos_cont（内部） */
    uint32_t  window_tick;      /* 堵转统计窗口起点时刻（内部） */
    uint32_t  stall_cnt;        /* 连续“不动窗口”计数（内部） */
    int16_t   speed_cmd;        /* 当前速度指令（写 Gimbal_data[2] 前的值，可放 VOFA 观察） */
    uint16_t  raw_last;         /* 上次原始 position，解缠用（内部） */
    uint16_t  raw_base;         /* Init 时刻的原始 position：mid_raw 的绝对基准（内部） */
    int32_t   backoff_ref;      /* 回退起点 pos_cont（内部） */
    int32_t   limit_a, limit_b; /* 两次顶到的限位（连续位置，机械高低顺序未定） */
    uint16_t  raw_at_a, raw_at_b;   /* 对应时刻的原始编码（人看 VOFA 用） */
    int32_t   limit_low, limit_up;  /* FOUND 后排序：limit_low <= limit_up（连续位置） */
    int32_t   mid;                  /* 两限位中点（连续位置） */
    uint16_t  mid_raw;              /* 中点绝对原始编码 = (raw_base + mid) mod 满量程，可直接当正常控制的位置目标 */
    uint8_t   weak_a, weak_b;       /* 1 = 该限位堵转时电流不足，疑似磨擦挡而非硬限位 */
    uint8_t   safety_stop;          /* 1 = 因掉线/超温/大电流中断过 */
} PitchIdent_t;

extern PitchIdent_t pitch_ident;

/* pitch_up_feedback 与 Gimbal_data 定义在 gimbal/gimbal.c，但项目里没有任何头文件 extern 过
 * 它们（gimbal.h 只有函数声明），本模块跨 .c 使用必须在自己的头文件里补声明。 */
extern DM4310_FeedbackTypeDef pitch_up_feedback;
extern int16_t Gimbal_data[3];

/**
 * @brief 开始辨识：清零上次结果并进入 SWEEP_A。
 *        掉线状态也会直接启动，但 Control 里会随时兜底停机（safety_stop）。
 * @note  调用后本模块接管 Gimbal_data[2]；辨识期间不要再调 Gimbal_Common_Control 等写槽位2的函数。
 */
void Pitch_Ident_Init(void);

/**
 * @brief 每 2ms 调用一次：执行状态机并写 Gimbal_data[2]。
 *        IDLE 态不碰任何输出；FOUND/ERROR 态写 0（停机保持）；运行态写爬坡指令。
 *        调用后照常调 Gimbal_Send() 发送即可。
 */
void Pitch_Ident_Control(void);

/**
 * @brief 停止辨识回到 IDLE，写 Gimbal_data[2] = 0，把输出权交回正常控制。
 */
void Pitch_Ident_Reset(void);

uint8_t Pitch_Ident_IsRunning(void);   /* SWEEP/BACKOFF 任意阶段为 1 */
uint8_t Pitch_Ident_IsDone(void);      /* FOUND 为 1 */

/**
 * @brief VOFA+ (JustFloat) 输出 7 通道：
 *        state / pos_cont / speed(RPM) / current(raw) / limit_low / limit_up / mid
 * @note  vofa_send 内部是带阻塞的 HAL_UART_Transmit(huart1, MAX_DELAY)，
 *        建议 20~50Hz 调用（20~50ms 一次），别每 2ms 发，会拖垮云台任务。
 */
void Pitch_Ident_Vofa_Report(void);

#ifdef __cplusplus
}
#endif

#endif /* _PITCH_IDENT_H_ */