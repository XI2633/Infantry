/**
 * @file    PID.h
 * @author  yao
 * @date    1-May-2020
 * @brief   PID模块头文件
 */

#ifndef _PID_H_
#define _PID_H_

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 限幅宏函数
 * @param IN 限幅变量
 * @param MAX 最大值
 * @param MIN 最小值
 */
#define limit(IN, MAX, MIN) \
    if (IN < MIN)           \
        IN = MIN;           \
    if (IN > MAX)           \
        IN = MAX

/**
 * @brief 标准位置式PID参数
 */
typedef struct {
    float Kp;           //!<@brief 比例系数
    float Ki;           //!<@brief 积分系数
    float Kd;           //!<@brief 微分系数
    float iout_limit;   //!<@brief 积分限幅
    float error_now;    //!<@brief 当前误差
    float error_last;   //!<@brief 上一次误差
    float error_inter;  //!<@brief 误差积分
    float pid_out;      //!<@brief PID输出
    float d_deadband;   //!<@brief 微分软死区（误差单位/拍）：|Δe|<=该值时 D=0，超过时按 |Δe|-该值 计 D；0 关闭
} PID;

/**
 * @brief 前馈PID参数
 */
typedef struct {
    float Kp;           //!<@brief 比例系数
    float Ki;           //!<@brief 积分系数
    float Kd;           //!<@brief 微分系数
	float Kf;			//!<@brief 前馈系数
    float iout_limit;        //!<@brief 积分限幅
    float error_now;    //!<@brief 当前误差
    float error_last;   //!<@brief 上一次误差
    float error_inter;  //!<@brief 误差积分
	float expected_last;//!<@brief 上一次期望值
    float pid_out;      //!<@brief PID输出
} PID_FFB;



/**
 * @brief 带史密斯预估器的位置式PID参数
 */
typedef struct {
    float Kp;           //!<@brief 比例系数
    float Ki;           //!<@brief 积分系数
    float Kd;           //!<@brief 微分系数
    float iout_limit;        //!<@brief 积分限幅
    float error_now;    //!<@brief 当前误差
    float error_inter;  //!<@brief 误差积分
    float pid_out;      //!<@brief PID输出
} PID_Smis;

/**
 * @brief 增量式PID参数
 */
typedef struct {
    float Kp;           //!<@brief 比例系数
    float Ki;           //!<@brief 积分系数
    float Kd;           //!<@brief 微分系数
    float error_now;    //!<@brief 当前误差
    float error_next;   //!<@brief 上一次误差
    float error_last;   //!<@brief 上上次误差
    float increament;   //!<@brief PID增量
} PID_ADD;

/**
 * @brief 标准位置式PID
 * @param[in] current 实际值
 * @param[in] expected 期望值
 * @param[in] parameter PID参数
 */
void PID_Control(float current, float expected, PID *data, float pidout_limit);

/**
 * @brief 带前馈的位置式PID
 * @param[in] current 实际值
 * @param[in] expected 期望值
 * @param[in] parameter PID参数
 */
void PID_Control_FFB(float current, float expected, PID_FFB *parameter);

/**
 * @brief 带史密斯预估器的位置式PID
 * @param[in] current 实际值
 * @param[in] expected 期望值
 * @param[in] parameter PID参数
 * @param[in] speed 实际速度
 */
void PID_Control_Smis(float current, float expected, PID_Smis *data, float speed);

/**
 * @brief 增量式PID
 * @param[in] current 实际值
 * @param[in] expect 期望值
 * @param[in] parameter PID参数
 * @return PID增量
 */
float PID_Increment(float current, float expect, PID_ADD *parameter);

/**
 * @brief 标准位置式PID初始化
 * @param[in] parameter PID参数
 * @param[in] kp 比例系数
 * @param[in] ki 积分系数
 * @param[in] kd 微分系数
 * @param[in] limit 积分限幅
 */
void Pid_Init(PID *parameter, float kp, float ki, float kd, float i_limit);


/**
 * @brief 带前馈的位置式PID初始化
 * @param[in] parameter PID参数
 * @param[in] kp 比例系数
 * @param[in] ki 积分系数
 * @param[in] kd 微分系数
 * @param[in] kf 前馈系数
 * @param[in] i_limit 积分限幅
 */
void Pid_FFB_Init(PID_FFB *parameter, float kp, float ki, float kd, float kf, float i_limit);


/**
 * @brief 带史密斯预估器的位置式PID初始化
 * @param[in] parameter PID参数
 * @param[in] kp 比例系数
 * @param[in] ki 积分系数
 * @param[in] kd 微分系数
 * @param[in] i_limit 积分限幅
 */
void Pid_Smis_Init(PID_Smis *parameter, float kp, float ki, float kd, float i_limit);



void PID_Angle_Control(float current, float expected, PID *data, float pidout_limit);

/**
 * @brief 编码值位置式PID：误差按一圈编码值回绕，取最短路径
 * @param[in] current 实际编码值
 * @param[in] expected 期望编码值
 * @param[in] parameter PID参数
 * @param[in] max_encoder 一圈对应的编码值总数（如 8192、65536）
 * @param[in] pidout_limit PID输出限幅
 * @note max_encoder <= 0 时不回绕，退化为普通 PID_Control
 */
void PID_Encoder_Control(float current, float expected, PID *parameter, float max_encoder, float pidout_limit);

void PID_Control_shoot(float current, float expected, PID *parameter, float pidout_limit);
void PID_Control_DM4310(float current, float expected, PID *parameter, float pidout_limit);

#ifdef __cplusplus
}
#endif

#endif
