#ifndef USER_INIT_H
#define USER_INIT_H


#include "main.h"
#include "can_init.h"
#include "pid.h"
#include <stdint.h>


#define vofa_count 30

/* PID 输出限幅：与原 PID 模块内置限幅保持一致，按实车情况调整。 */
#define FRICTION_PID_LIMIT 5000.0f
#define SHOOT_PID_LIMIT    8000.0f



#define yaw_center 0.0f
#define pitch_down_center 0.0f
#define pitch_up_center 0.0f
#define pitch_under_lay 265.0f
#define pitch_under_left 7705.0f
#define pitch_max 7150.0f
#define pitch_min 4970.0f
#define SingleShot  19456.0f    //  单发编码值 电机一圈编码值*减速比/齿轮数


/* ---------------- 单发参数（按实车调整） ---------------- */
/* 一个弹位 = SingleShot。起始位置不再假设成编码值整数倍：
 * 进单发后摩擦轮一直开，拨弹盘慢转；两个摩擦轮的转速同时突变（弹被
 * 轮子咬住）时停住拨弹盘，当前位置就是起始位，与上电机械位置无关。
 * 首发走 1.5 个弹位，之后每发 1 个弹位；每发都从上一发实际位置出发。 */

/* 拨弹盘送弹方向：正常为 +1；实车方向相反时改成 -1（位置和速度同号）。 */
#define SINGLE_SHOT_DIR              (+1.0f)

/* 旧回零的退让量；新回零在转速突变点直接停住，不再退让。 */
#define SINGLE_SHOT_IDLE_GAP         (SingleShot * 0.10f)

/* 起始位是弹刚被轮子咬住的位置，那颗弹会被常转的轮子带走；
 * 第一发从当前位置走 1.3 个弹位，把下一颗送过轮隙并留下余量。
 * 之后每发走完整 SingleShot。 */
#define SINGLE_SHOT_FIRST_ANGLE      (SingleShot * 1.1f)

/* ---- 回零（摩擦轮常开，检测两轮转速突变找起始位） ---- */
#define SINGLE_SHOT_HOME_SPEED         500.0f   /* 回零转速（电机轴 RPM），越低越温柔 */
#define SINGLE_SHOT_HOME_LIMIT         2000.0f  /* 回零输出限幅（C620 电流单位），避免把弹硬挤过轮隙 */
#define SINGLE_SHOT_HOME_WHEEL_JUMP_DELTA       100.0f  /* 轮速相邻周期变化阈值（RPM）；掉速小就降，误触发就升 */
#define SINGLE_SHOT_HOME_WHEEL_JUMP_HOLD_CYCLES 5U      /* 两轮各自突变的保持窗口（2ms/拍） */
#define SINGLE_SHOT_HOME_SETTLE_TIMEOUT_MS      2000U   /* 等拨弹盘停稳、两轮到速的超时 */
#define SINGLE_SHOT_HOME_MAX_TRAVEL    (SingleShot * 1.2f) /* 最大回零行程，超过判空仓/卡链 */
#define SINGLE_SHOT_HOME_TIMEOUT_MS    800U     /* 回零超时（兜底） */

/* 旧的堵转判据，已不用。 */
#define SINGLE_SHOT_HOME_STALL_SPEED   120.0f
#define SINGLE_SHOT_HOME_STALL_CYCLES  25U

/* ---- 回零前停稳判定 ---- */
#define SINGLE_SHOT_FEED_STOP_SPEED    200.0f   /* 拨弹盘停转阈值（电机轴 RPM） */
#define SINGLE_SHOT_WHEEL_STOP_SPEED   100.0f   /* 两轮转速都低于此值才允许开始回零 */
#define SINGLE_SHOT_WHEEL_STOP_TIMEOUT_MS 2000U /* 从连发/单动切进来时等三路停稳的超时 */
#define SINGLE_SHOT_SPINUP_TIMEOUT_MS  500U     /* 开火前摩擦轮起转超时 */

/* 走位到位判定：位置误差(编码值)和速度(RPM)都小于阈值，或等待超时。 */
#define SINGLE_SHOT_POS_TOL          200.0f
#define SINGLE_SHOT_SPEED_TOL        200.0f
#define SINGLE_SHOT_TIMEOUT_MS       600U    /* 一发走位超时 */

/* 单发走位限幅：位置环输出是速度目标，速度环输出是电流。
 * 不要再用 SHOOT_PID_LIMIT=8000；单发一次只走一个弹位，不需要连发那么大。 */
#define SINGLE_SHOT_MOVE_SPEED_LIMIT   2000.0f  /* 走位速度目标上限（电机轴 RPM） */
#define SINGLE_SHOT_MOVE_CURRENT_LIMIT 5000.0f  /* 走位电流上限（C620 单位，约 6 A） */
/* 函数超过这个时间没被调用，就认为已经退出单发模式；
 * 下次再被调用时重新回零。任务周期 2 ms，100 ms 足够区分。 */
#define SINGLE_SHOT_SESSION_GAP_MS   100U

/* ---- 单发信号（shoot_signal）：遥控通道 2（ch2） ----
 * 以 1024 为中位：离开中位（超过死区）就发一发，按住不重复；
 * 回到中位并连续 SETTLE_CYCLES 拍保持在中位，才允许下一次拨动。 */
#define SINGLE_SHOT_TRIGGER_DEADZONE      20    /* 中位 1024 附近 ±20 视为 0 */
#define SINGLE_SHOT_TRIGGER_SETTLE_CYCLES 20U   /* 回中后连续 20 拍（40ms）算停稳 */

/* 单发状态机 */
typedef enum {
    SINGLE_SHOT_HOMING = 0,  /* 进单发：摩擦轮常开，拨弹盘慢转，等两轮转速突变 */
    SINGLE_SHOT_ALIGN,       /* 旧回零退让，已不用 */
    SINGLE_SHOT_READY,       /* 停在起始位，等开火命令；摩擦轮常开 */
    SINGLE_SHOT_SPINUP,      /* 旧起转等待，已不用 */
    SINGLE_SHOT_MOVING,      /* 拨弹盘走一发（首发 1.5 格，之后 1 格） */
    SINGLE_SHOT_ERROR        /* 回零/走位超时，锁存到下次重新进入单发 */
} SingleShotState;

#define DM4310_encoder  0.0f
#define M3508_encoder  8192.0f


/**
 * @brief 计算电机转速与弹频的关系
 * @param target_freq 目标弹频 (Hz)，默认 20Hz
 * @return uint32_t 计算后的转速限制值 (RPM) * 
 * @note 转速最大为5400RPM时，弹频即可达到20Hz reduction_ratio 减速比 caliper 拨齿数 shoot_speed 弹频
 * @see SHOOT.Ref[2006] / 36 / 60 * 8 <= 20  转速 = 期望弹频 * 减速比 * 60s / 拨齿数
 * @warning 输入参数超出范围可能导致电机失控
 */
 
#define M3508_20HZ 2850 //不考虑齿轮传动比
#define M2006_20HZ 5400

typedef struct {
    uint16_t position;      // 位置反馈
    int16_t  speed;          // 速度反馈
    int16_t  current;        // 电流反馈
    uint8_t  temperature;    // 温度反馈
    uint8_t  status;   	// 状态标志
    int32_t  position_continue;
    int16_t  number;
    float angle;
    float angle_edg;  
	
} Motor_FeedbackTypeDef;

/* DM4310 速度一阶低通：speed += alpha * (raw - speed)。
 * 反馈约 1 kHz，alpha=0.1 对应截止约 16 Hz；越小越平滑、相位滞后越大。
 * 还抖可以降到 0.05，嫌响应慢就升到 0.2。 */
#define DM4310_SPEED_FILTER_ALPHA 0.1f

typedef struct {
    uint16_t position;      // 位置反馈
    float speed;          // 速度反馈（一阶低通后，控制使用）
    float speed_raw;      // 原始速度（调试/辨识用）
    int16_t current;        // 电流反馈
    uint8_t temperature;    // 温度反馈
    uint8_t status;         // 状态标志
} DM4310_FeedbackTypeDef;

/* 电机反馈超时检测：超过 20 ms 没收到反馈即判定该电机离线。 */
#define MOTOR_TIMEOUT_MS 20U

typedef struct
{
    uint32_t last_tick;   /* 最近一次收到反馈的时刻（HAL_GetTick，ms） */
    uint8_t  online;      /* 1：在线；0：超时 */
} MotorCheckTypeDef;

/* 6 路电机各自的检测变量，顺序和 CAN ID 对应。 */
typedef struct
{
    MotorCheckTypeDef yaw;            /* DM4310 0x301 */
    MotorCheckTypeDef pitch_up;       /* DM4310 0x303 */
    MotorCheckTypeDef pitch_down;     /* DM4310 0x302 */
    MotorCheckTypeDef feeding;        /* M3508  0x201 */
    MotorCheckTypeDef friction_left;  /* M3508  0x202 */
    MotorCheckTypeDef friction_right; /* M3508  0x203 */
} MotorCheckGroupTypeDef;

extern MotorCheckGroupTypeDef MotorCheck;

void Motor_Check_Update(MotorCheckTypeDef *motor);
uint8_t Motor_Check_All(void);

typedef struct{
	int16_t x;
	int16_t y;
	int16_t w;
	uint8_t gimbal_mode;
    uint8_t shoot_mode;
}RC;

typedef struct{
    uint8_t singleshoot;
    uint8_t gimbal_online;
    uint8_t shoot_online;
    uint8_t all_online;
    uint8_t lay;
    uint8_t remote_timeout;
    uint8_t can_timeout;
    uint8_t aim_fire;
}efalg;

typedef enum{
    INIT = 0,
    GYRO = 1,
    AIM = 2,
	FOLLOW = 3,  
    GIMBAL_MODE = 4
}eGimbalPidMode;

typedef struct{

    uint8_t  online;
    uint8_t  start;
    uint8_t  fire;
    uint8_t  singlefire;

}eaim;

extern eaim Aim;

typedef struct{

   uint8_t yaw;
   uint8_t pitch;
   uint8_t under_pitch;
   uint8_t friction_left;
   uint8_t friction_right;
   uint8_t feeding;
   uint8_t chassis;
   uint8_t remote;
}estatus;


typedef enum {
    gimbal_common  = 1,
    gimbal_aim     = 2,
    gimbal_follow  = 3,
    gimbal_stop    = 4,
    gimbal_disable = 5,
    gimbal_gyro    = 6,
    gimbal_lay     =7
}eGIMBALMODE;


typedef enum {
    shoot_common       = 1,
    shoot_aim          = 2,
    shoot_stop         = 3,
    shoot_disable      = 4,
    shoot_onlyfriction =5,
    shoot_feeding      =6,
    shoot_signal       =7

}eSHOOTMODE;


extern eGimbalPidMode GimbalPidMode;
extern estatus status;
extern efalg Flag;
extern RC Rc;
extern eGIMBALMODE Gimbal_Mode;
extern eSHOOTMODE  Shoot_Mode;

void CAN_FEEDBACK(CAN_HandleTypeDef *hcan,uint32_t id,Motor_FeedbackTypeDef *motor_fb,uint8_t can_rx_data[8]);
void tx_data_deal(uint8_t data[8],int16_t data1,int16_t data2,int16_t data3,int16_t data4);

void DM4310_FEEDBACK(CAN_HandleTypeDef *hcan,DM4310_FeedbackTypeDef *motor_fb,uint8_t can_rx_data[8]);
void DM4310_tx_data_deal(uint8_t data[8],int16_t data1,int16_t data2,int16_t data3,int16_t data4);
void CAN_FEEDBACK_feeding(CAN_HandleTypeDef *hcan,uint32_t id,Motor_FeedbackTypeDef *motor_fb,uint8_t can_rx_data[8]);
void vofa_send(int count, ...);
void all_motor_status_clear(void);
void remote_mode(void);
void PID_gimbal_init(void);
void PID_shoot_init(void);
void Flag_Clear(void);
float Encoded_to_Angle(float encoded, float max_encoded); 


extern PID pid_shoot_fedding;
extern PID pid_shoot_Friction_left;
extern PID pid_shoot_Friction_right;
extern PID pid_gimbal_position_underpitch[GIMBAL_MODE];
extern PID pid_gimbal_speed_underpitch[GIMBAL_MODE];
extern PID pid_gimbal_position_pitch[GIMBAL_MODE]; 
extern PID pid_gimbal_speed_pitch[GIMBAL_MODE];
extern PID pid_gimbal_position_yaw[GIMBAL_MODE];
extern PID pid_gimbal_speed_yaw[GIMBAL_MODE];
// 单发的两个pid 
extern PID pid_shoot_speed;
extern PID pid_shoot_position;

int16_t Ramp_Step(int16_t Expected, int16_t Current, int16_t Step);

#endif