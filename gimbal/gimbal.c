#include "gimbal.h"
#include "PID.h"
#include "gimbal_task.h"
#include "pid.h"
#include "user_init.h"
#include "can.h"
#include "can_init.h"
#include "shoot.h"
#include "remote.h"
#include "ins_task.h"
#include "Pitch_FF_Upper_0x303.h"
#include <stdint.h>
#include <string.h>
#ifdef PITCH_RTT
#include "pitch_rtt.h"
static float trace_ff;
static uint8_t trace_common;
#endif


// 整个文档的下pitch控制待完善

/* 前馈阻尼系数（和 Sentry 纯前馈测试一致）：u = u_ff - Kd * Speed。
 * 速度单位与 pitch_up_feedback.speed 一致（raw/100）；
 * 以后把速度环 Kp/Kd 填上后，这个固定阻尼可以适当减小，避免和速度环重复。 */
#define PITCH_FF_KD 50.0f

/* 库仑前馈方向：跟摇杆，不跟位置误差。
 * 之前用位置误差符号 + 3/1 count 滞环：手按一下位置被推过 ±3，库仑方向翻转，
 * 输出会按 2*u_coulomb（约 ±430）来回跳，形成 2~3 Hz 的震。
 * 现在只有主动推杆时才加库仑：ch1>1050 -> 目标减小（rel 负方向），
 * ch1<1000 -> 目标增大（rel 正方向），摇杆回中 dir=0，只保留平衡前馈；
 * 手推/回弹时不会再因为位置误差翻方向。 */
#define PITCH_FF_DIR_SCALE  0.02f   /* 传给 StaticFF 的假速度参考，只用来取符号（>0.005） */


/* CAN2 上的 DM4310 云台电机反馈（0x301 偏航 / 0x302 下俯仰 / 0x303 上俯仰）。 */
DM4310_FeedbackTypeDef Yaw_feedback;
DM4310_FeedbackTypeDef pitch_up_feedback;
DM4310_FeedbackTypeDef pitch_down_feedback;
int16_t Gimbal_data[3];
uint8_t Gimbal_send[8];
float pitch_target_encoder;

/* 库仑前馈方向（跟摇杆，0 = 摇杆回中，不加库仑） */
static int8_t pitch_ff_dir = 0;
/* 1 = pitch_target_encoder 已经用当前位置初始化过（每次进 common 重置） */
static uint8_t pitch_target_valid = 0;

/* 单个 PID 的历史清零（不动 Kp/Ki/Kd 和积分限幅）。 */
static void Gimbal_Pid_Clear(PID *pid)
{
    pid->error_now   = 0.0f;
    pid->error_last  = 0.0f;
    pid->error_inter = 0.0f;
    pid->pid_out     = 0.0f;
}

/* 模式切换时调用：清掉上一个模式留下的全部控制状态。
 * 和发射的 Shoot_State_Reset() 一样，每进一个新模式清一次：
 * 云台 PID 的历史全部清零，输出清零由本周期模式分支重写。 */
void Gimbal_State_Reset(void)
{
    uint8_t i;

    /* 上 pitch / yaw：按云台模式（INIT/GYRO/AIM/FOLLOW）分区 */
    for (i = 0; i < (uint8_t)GIMBAL_MODE; i++)
    {
        Gimbal_Pid_Clear(&pid_gimbal_position_yaw[i]);
        Gimbal_Pid_Clear(&pid_gimbal_speed_yaw[i]);
        Gimbal_Pid_Clear(&pid_gimbal_position_pitch[i]);
        Gimbal_Pid_Clear(&pid_gimbal_speed_pitch[i]);
    }

    /* 下 pitch：按 lay/left/lay_static/left_static 分区 */
    for (i = 0; i < (uint8_t)pitch_mode; i++)
    { 
        Gimbal_Pid_Clear(&pid_gimbal_position_underpitch[i]);
        Gimbal_Pid_Clear(&pid_gimbal_speed_underpitch[i]);
    }

    Gimbal_data[0] = 0;
    Gimbal_data[1] = 0;
    Gimbal_data[2] = 0;

    pitch_ff_dir = 0;
    pitch_target_valid = 0;
}



void Gimbal_Common_Control(void)
{
    // float yaw_angle_target =angle_cal_yaw(vqf_output.yaw_deg,remote.ch0);
    // float pitch_angle_target = angle_cal_pitch(vqf_output.pitch_deg,remote.ch1);
    // PID_Angle_Control(vqf_output.yaw_deg, yaw_angle_target, &pid_gimbal_position_yaw[INIT],10000);
    // PID_Control(Yaw_feedback.speed,pid_gimbal_position_yaw[INIT].pid_out, &pid_gimbal_speed_yaw[INIT], 10000);
    // PID_Angle_Control(vqf_output.pitch_deg, pitch_angle_target, &pid_gimbal_position_pitch[INIT],10000);
    // PID_Control(pitch_up_feedback.speed,pid_gimbal_position_pitch[INIT].pid_out, &pid_gimbal_speed_pitch[INIT], 10000);
    /* 第一次进 common：目标从当前位置起步，避免 target=0 把 pitch 往编码 0 拉。 */
    if (pitch_target_valid == 0)
    {
        pitch_target_encoder = (float)pitch_up_feedback.position;
        pitch_target_valid = 1;
    }

    if(remote.ch1>1050||remote.ch1<1000)   
    {
        pitch_target_encoder = pitch_up_feedback.position - (remote.ch1-1024)*0.01;
    }
    PID_Encoder_Control(pitch_up_feedback.position, pitch_target_encoder, &pid_gimbal_position_pitch[INIT], 8192, 4000);
    PID_Control(pitch_up_feedback.speed, pid_gimbal_position_pitch[INIT].pid_out, &pid_gimbal_speed_pitch[INIT], 4000);

    /* 辨识结果静态前馈（平衡重力 + 库仑摩擦），输出单位与 0x3FE slot 2 指令一致。
     * 库仑方向只看摇杆：推杆才加，回中不加；手按/回弹不会被位置误差带着翻方向。 */
    if (remote.ch1 > 1050)
    {
        pitch_ff_dir = -1;   /* 目标减小：rel 负方向 */
    }
    else if (remote.ch1 < 1000)
    {
        pitch_ff_dir = 1;    /* 目标增大：rel 正方向 */
    }
    else
    {
        pitch_ff_dir = 0;    /* 摇杆回中：只保留平衡前馈 */
    }

    float pitch_ff = PitchUp303_StaticFF(pitch_up_feedback.position,
                                         (float)pitch_ff_dir * PITCH_FF_DIR_SCALE);
    /* 阻尼项：速度越快给的反向电流越大，帮它在任意位置停住。 */
    pitch_ff -= PITCH_FF_KD * pitch_up_feedback.speed;
#ifdef PITCH_RTT
    trace_ff = pitch_ff;
    trace_common = 1U;
#endif

    /* 只写输出值，发送统一在 Gimbal_Send() 里做。 */
    // Gimbal_data[0] = (int16_t)pid_gimbal_speed_yaw[INIT].pid_out;    /* 0x301 偏航 */
    Gimbal_data[2] = (int16_t)(pitch_ff + pid_gimbal_speed_pitch[INIT].pid_out);  /* 0x303 上俯仰 */
    Gimbal_data[1] = 0;                                              /* 0x302 下俯仰不控 */

}

void Gimbal_Aim_Control()
{
    float yaw_angle_target =angle_cal_yaw(vqf_output.yaw_deg,remote.ch0);
    float pitch_angle_target = angle_cal_pitch(vqf_output.pitch_deg,remote.ch1);
    PID_Angle_Control(vqf_output.yaw_deg, yaw_angle_target, &pid_gimbal_position_yaw[AIM],10000);
    PID_Control(Yaw_feedback.speed,pid_gimbal_position_yaw[AIM].pid_out, &pid_gimbal_speed_yaw[AIM], 10000);
    PID_Angle_Control(vqf_output.pitch_deg, pitch_angle_target, &pid_gimbal_position_pitch[AIM],10000);
    PID_Control(pitch_up_feedback.speed,pid_gimbal_position_pitch[AIM].pid_out, &pid_gimbal_speed_pitch[AIM], 10000);

    /* 只写输出值，发送统一在 Gimbal_Send() 里做。 */
    Gimbal_data[0] = (int16_t)pid_gimbal_speed_yaw[AIM].pid_out;    /* 0x301 偏航 */
    Gimbal_data[2] = (int16_t)pid_gimbal_speed_pitch[AIM].pid_out;  /* 0x303 上俯仰 */
    Gimbal_data[1] = 0;                                              /* 0x302 下俯仰不控 */
}

void Gimbal_Gyro_Control()
{
    float yaw_angle_target =angle_cal_yaw(vqf_output.yaw_deg,remote.ch0);
    float pitch_angle_target = angle_cal_pitch(vqf_output.pitch_deg,remote.ch1);
    PID_Angle_Control(vqf_output.yaw_deg, yaw_angle_target, &pid_gimbal_position_yaw[GYRO],10000);
    PID_Control(Yaw_feedback.speed,pid_gimbal_position_yaw[GYRO].pid_out, &pid_gimbal_speed_yaw[GYRO], 10000);
    PID_Angle_Control(vqf_output.pitch_deg, pitch_angle_target, &pid_gimbal_position_pitch[GYRO],10000);
    PID_Control(pitch_up_feedback.speed,pid_gimbal_position_pitch[GYRO].pid_out, &pid_gimbal_speed_pitch[GYRO], 10000);

    /* 只写输出值，发送统一在 Gimbal_Send() 里做。 */
    Gimbal_data[0] = (int16_t)pid_gimbal_speed_yaw[GYRO].pid_out;    /* 0x301 偏航 */
    Gimbal_data[2] = (int16_t)pid_gimbal_speed_pitch[GYRO].pid_out;  /* 0x303 上俯仰 */
    Gimbal_data[1] = 0;                                              /* 0x302 下俯仰不控 */
}

void Gimbal_Follow_Control()
{
    float yaw_angle_target =angle_cal_yaw(vqf_output.yaw_deg,remote.ch0);
    float pitch_angle_target = angle_cal_pitch(vqf_output.pitch_deg,remote.ch1);
    PID_Angle_Control(vqf_output.yaw_deg, yaw_angle_target, &pid_gimbal_position_yaw[FOLLOW],10000);
    PID_Control(Yaw_feedback.speed,pid_gimbal_position_yaw[FOLLOW].pid_out, &pid_gimbal_speed_yaw[FOLLOW], 10000);
    PID_Angle_Control(vqf_output.pitch_deg, pitch_angle_target, &pid_gimbal_position_pitch[FOLLOW],10000);
    PID_Control(pitch_up_feedback.speed,pid_gimbal_position_pitch[FOLLOW].pid_out, &pid_gimbal_speed_pitch[FOLLOW], 10000);

    /* 只写输出值，发送统一在 Gimbal_Send() 里做。 */
    Gimbal_data[0] = (int16_t)pid_gimbal_speed_yaw[FOLLOW].pid_out;    /* 0x301 偏航 */
    Gimbal_data[2] = (int16_t)pid_gimbal_speed_pitch[FOLLOW].pid_out;  /* 0x303 上俯仰 */
    Gimbal_data[1] = 0;                                              /* 0x302 下俯仰不控 */
}


/* lay 一次性动作：1 = 本次动作已完成（或未触发），0 = 正在走向本次目标。
 * 进入 gimbal_lay 时由 Lay_OnSwitch() 按当前位姿选目标并清 0，到位后置 1。 */
uint8_t lay_done = 1U;
uint32_t lay_start_tick = 0U;

/* 本次动作的目标：进 lay 时根据当前位置选，趴着(275)就去立起(7705)，反之亦然。 */
static float lay_target = pitch_under_lay;

/* 本次动作用的 PID 组：立起用 left 组，趴下用 lay 组。 */
static eUnderPitchPidMode lay_pid_idx = lay;

#define LAY_ARRIVE_TOL   5.0f   /* 到位位置死区（counts） */
#define LAY_SPEED_TOL    10.0f   /* 到位速度死区（raw/100，上台再调） */
#define LAY_TIMEOUT_MS   1500U   /* 单次动作超时（ms） */

/* 进入 gimbal_lay 时调用一次：用下 pitch 反馈判断现在更靠近哪个位姿，
 * 本次动作就去另一个位置（回绕后比较距离，两个目标只差 752 counts）。 */
void Lay_OnSwitch(void)
{
    float d_lay = pitch_under_lay - (float)pitch_down_feedback.position;
    float d_up  = pitch_under_left - (float)pitch_down_feedback.position;

    if (d_lay >  4096.0f) d_lay -= 8192.0f;
    if (d_lay < -4096.0f) d_lay += 8192.0f;
    if (d_up  >  4096.0f) d_up  -= 8192.0f;
    if (d_up  < -4096.0f) d_up  += 8192.0f;

    if (d_lay < 0.0f) d_lay = -d_lay;
    if (d_up  < 0.0f) d_up  = -d_up;

    /* 现在更靠近 275（趴着）就去 7705（立起，用 left 组），
       反之去 275（趴下，用 lay 组）。 */
    if (d_lay < d_up)
    {
        lay_target  = pitch_under_left;   /* 立起（起身） */
        lay_pid_idx = left;
    }
    else
    {
        lay_target  = pitch_under_lay;    /* 趴下 */
        lay_pid_idx = lay;
    }

    lay_done = 0U;
    lay_start_tick = HAL_GetTick();
}

void lay_control(void)
{
    if (lay_done == 0U)
    {
        if (status.under_pitch == 0U)   /* 下 pitch 无反馈：放弃本次动作 */
        {
            lay_done = 1U;
            Gimbal_data[1] = 0;
            return;
        }

        if ((HAL_GetTick() - lay_start_tick) > LAY_TIMEOUT_MS)   /* 超时：强制结束 */
        {
            lay_done = 1U;
            Gimbal_data[1] = 0;
            return;
        }

        /* 去本次选定的目标；上下各用一组 PID。 */
        PID_Encoder_Control(pitch_down_feedback.position, lay_target,
                            &pid_gimbal_position_underpitch[lay_pid_idx], 8192.0f, 10000);
        PID_Control(pitch_down_feedback.speed,
                    pid_gimbal_position_underpitch[lay_pid_idx].pid_out,
                    &pid_gimbal_speed_underpitch[lay_pid_idx], 10000);
        Gimbal_data[1] = (int16_t)pid_gimbal_speed_underpitch[lay_pid_idx].pid_out;

        /* 到位判定：位置进入死区且速度足够小，才结束本次动作。 */
        {
            float err = lay_target - (float)pitch_down_feedback.position;
            float spd = pitch_down_feedback.speed;

            if (err >  4096.0f) err -= 8192.0f;
            if (err < -4096.0f) err += 8192.0f;
            if (spd < 0.0f) spd = -spd;

            if (err < LAY_ARRIVE_TOL && err > -LAY_ARRIVE_TOL && spd < LAY_SPEED_TOL)
            {
                lay_done = 1U;
            }
        }
    }
    else
    {
        Gimbal_data[1] = 0;
    }
}


void Gimbal_Center(void)
{
    
   PID_Encoder_Control(Yaw_feedback.position, yaw_center, &pid_gimbal_position_yaw[INIT], 8192.0f, 10000);
   PID_Control(Yaw_feedback.speed,pid_gimbal_position_yaw[INIT].pid_out, &pid_gimbal_speed_yaw[INIT], 10000);
   PID_Encoder_Control(pitch_up_feedback.position, pitch_up_center, &pid_gimbal_position_pitch[INIT], 8192.0f, 10000);
   PID_Control(pitch_up_feedback.speed,pid_gimbal_position_pitch[INIT].pid_out, &pid_gimbal_speed_pitch[INIT],10000);
   PID_Encoder_Control(pitch_down_feedback.position, pitch_down_center, &pid_gimbal_position_underpitch[lay], 8192.0f, 10000);
   PID_Control(pitch_down_feedback.speed,pid_gimbal_position_underpitch[lay].pid_out, &pid_gimbal_speed_underpitch[lay],10000);

   Gimbal_data[0] = (int16_t)pid_gimbal_speed_yaw[INIT].pid_out;
   Gimbal_data[2] = (int16_t)pid_gimbal_speed_pitch[INIT].pid_out;  /* 0x303 上俯仰 */
   Gimbal_data[1] = (int16_t)pid_gimbal_speed_underpitch[lay].pid_out;
}

void Gimbal_Stop()
{
    // 后续加入下pitch控制
    PID_Angle_Control(vqf_output.yaw_deg, vqf_output.yaw_deg,&pid_gimbal_position_yaw[INIT], 10000.0f);
    PID_Control(Yaw_feedback.speed,pid_gimbal_position_yaw[INIT].pid_out, &pid_gimbal_speed_yaw[INIT], 10000);
    PID_Angle_Control(vqf_output.pitch_deg, vqf_output.pitch_deg, &pid_gimbal_position_pitch[INIT],10000);
    PID_Control(pitch_up_feedback.speed,pid_gimbal_position_pitch[INIT].pid_out, &pid_gimbal_speed_pitch[INIT], 10000);

    Gimbal_data[0] = (int16_t)pid_gimbal_speed_yaw[INIT].pid_out;
    Gimbal_data[2] = (int16_t)pid_gimbal_speed_pitch[INIT].pid_out;  /* 0x303 上俯仰 */
    Gimbal_data[1] = 0;                                              /* 0x302 下俯仰不控 */
}

/* 0x3FE 一帧统一发送：4 个 int16 槽位，依次为偏航 / 下俯仰 / 上俯仰 / 备用。 */
void Gimbal_Send(void)
{
    DM4310_tx_data_deal(Gimbal_send, Gimbal_data[0], Gimbal_data[1], Gimbal_data[2], 0);
    CAN_SEND(&hcan2, 0x3FE, Gimbal_send);
#ifdef PITCH_RTT
    PitchRtt_Log(&pitch_up_feedback, pitch_target_encoder, pitch_ff_dir,
                 trace_common, trace_ff, Gimbal_data[2]);
    trace_common = 0U;
#endif
}

void Gimbal_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    uint8_t rx_data[8] = {0};
    CAN_RxHeaderTypeDef RX;

     if (hcan == &hcan2)
    {
        HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &RX, rx_data);
        switch (RX.StdId)
        {
            case 0x301:
                DM4310_FEEDBACK(&hcan2, &Yaw_feedback, rx_data);
                Motor_Check_Update(&MotorCheck.yaw);
                status.yaw=1;
                break;

            case 0X303:
                DM4310_FEEDBACK(&hcan2, &pitch_up_feedback, rx_data);
                Motor_Check_Update(&MotorCheck.pitch_up);
                status.pitch=1;
                break;     

            case 0X302:
                DM4310_FEEDBACK(&hcan2, &pitch_down_feedback, rx_data);
                Motor_Check_Update(&MotorCheck.pitch_down);
                status.under_pitch=1;
                break;

            default:
                break;
        }
    }
}

void  Gimbal_online_check()
{
    status.yaw         = MotorCheck.yaw.online;
    status.pitch       = MotorCheck.pitch_up.online;
    status.under_pitch = MotorCheck.pitch_down.online;

    // Flag.gimbal_online = (status.yaw && status.pitch && status.under_pitch) ? 1U : 0U;
    Flag.gimbal_online = (status.pitch ) ? 1U : 0U;
}


void Gimbal_Disable()
{
    Gimbal_data[0] = 0;
    Gimbal_data[1] = 0;
    Gimbal_data[2] = 0;
}
