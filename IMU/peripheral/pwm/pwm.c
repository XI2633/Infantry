#include "pwm.h"

#include <math.h>

#include "bias_config.h"
#include "cmsis_os2.h"
#include "../../algorithm/pid/pid_imu.h"

/* TIM4_CH3(PD14) 已在 CubeMX 中配置，默认启用；如需关闭可在编译选项中定义 FC_IMU_BUZZER=0。 */
#ifndef FC_IMU_BUZZER
#define FC_IMU_BUZZER 1
#endif

static PID_t heater_pid;
static bool heater_fault;
volatile float heater_temperature_c;
volatile float heater_pid_demand;
volatile uint16_t heater_pwm_ccr;
volatile uint32_t heater_update_tick_ms;
volatile uint32_t heater_update_count;

#if FC_IMU_BUZZER
static osTimerId_t buzzer_timer;
static volatile pwm_buzzer_result_t buzzer_result;
static volatile uint32_t buzzer_pulse_count;
static volatile uint32_t buzzer_pulse_index;
static volatile uint32_t buzzer_long_ticks;
static volatile bool buzzer_on;

static void buzzer_timer_callback(void *argument);
static void buzzer_start(pwm_buzzer_result_t result);
#endif

void TIM_Set_PWM(TIM_HandleTypeDef *tim_pwmHandle,
                 uint32_t channel,
                 uint16_t value)
{
    uint32_t arr;

    if (tim_pwmHandle == NULL || tim_pwmHandle->Instance == NULL)
    {
        return;
    }

    arr = tim_pwmHandle->Instance->ARR;
    if (value > arr)
    {
        value = (uint16_t) arr;
    }

    switch (channel)
    {
        case TIM_CHANNEL_1:
            tim_pwmHandle->Instance->CCR1 = value;
            break;
        case TIM_CHANNEL_2:
            tim_pwmHandle->Instance->CCR2 = value;
            break;
        case TIM_CHANNEL_3:
            tim_pwmHandle->Instance->CCR3 = value;
            break;
        case TIM_CHANNEL_4:
            tim_pwmHandle->Instance->CCR4 = value;
            break;
        default:
            break;
    }
}

bool Heater_Init(void)
{
    PID_Init(&heater_pid, HEATER_OUT_MAX,
             HEATER_OUT_MAX * HEATER_INTEGRAL_LIMIT_RATIO, 0.0f,
             HEATER_KP, HEATER_KI, HEATER_KD);
    heater_fault = false;
    heater_temperature_c = 0.0f;
    heater_pid_demand = 0.0f;
    heater_pwm_ccr = 0U;
    heater_update_tick_ms = 0U;
    heater_update_count = 0U;
    if (HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1) != HAL_OK)
    {
        heater_fault = true;
        return false;
    }
    TIM_Set_PWM(&htim10, TIM_CHANNEL_1, 0U);
    return true;
}

bool Heater_Update(float temperature_c, float sample_period_s)
{
    float output;
    float compare_value;

    if (!isfinite(temperature_c) || temperature_c < -40.0f || temperature_c > 125.0f
        || temperature_c >= TEMP_LIMIT_C || !isfinite(sample_period_s) || sample_period_s <= 0.0f)
    {
        heater_fault = true;
        PID_Reset(&heater_pid);
        Heater_Stop();
        return false;
    }
    if (heater_fault) return false;
    /* 单向执行器的 PID 输出范围为 0..max，下限饱和参与抗积分饱和。 */
    output = PID_Calculate_Range_Dt(&heater_pid, temperature_c, TEMP_TARGET_C,
                                    sample_period_s, 0.0f, HEATER_OUT_MAX);
    heater_pid_demand = output;

#if HEATER_TARGET_HARD_CUTOFF
    /* 可选硬门控：若启用，外部零输出通过反算跟踪反馈给积分器。 */
    if (temperature_c >= TEMP_TARGET_C)
    {
        PID_TrackOutput_Dt(&heater_pid, 0.0f, sample_period_s,
                           HEATER_TRACKING_TIME_S);
        output = 0.0f;
    }
#else
    /*
     * 软目标模式：不在目标点额外强制归零，PI 输出仅受 0..max 限制，
     * 负误差会逐渐减小加热；TEMP_LIMIT_C 仍保留独立故障硬断热。
     */
#endif

    compare_value = output / HEATER_OUT_MAX * (float)htim10.Instance->ARR;
    TIM_Set_PWM(&htim10, TIM_CHANNEL_1, (uint16_t)float_rounding(compare_value));
    heater_temperature_c = temperature_c;
    heater_pwm_ccr = (uint16_t)htim10.Instance->CCR1;
    heater_update_tick_ms = osKernelGetTickCount();
    heater_update_count++;
    return true;
}

void Heater_Stop(void)
{
    TIM_Set_PWM(&htim10, TIM_CHANNEL_1, 0U);
    heater_pwm_ccr = (uint16_t)htim10.Instance->CCR1;
}

#if FC_IMU_BUZZER
bool Pwm_BuzzerInit(void)
{
    if (HAL_TIM_Base_Start(&htim4) != HAL_OK)
    {
        return false;
    }
    if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3) != HAL_OK)
    {
        (void)HAL_TIM_Base_Stop(&htim4);
        return false;
    }
    TIM_Set_PWM(&htim4, TIM_CHANNEL_3, 0U);
    buzzer_on = false;
    buzzer_timer = osTimerNew(buzzer_timer_callback, osTimerPeriodic, NULL, NULL);
    if (buzzer_timer == NULL)
    {
        (void)HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_3);
        (void)HAL_TIM_Base_Stop(&htim4);
        return false;
    }
    return true;
}

static void buzzer_start(pwm_buzzer_result_t result)
{
    if (buzzer_timer == NULL)
    {
        return;
    }

    (void)osTimerStop(buzzer_timer);
    buzzer_result = result;
    buzzer_pulse_index = 0U;
    if (result == PWM_BUZZER_CALIBRATION_WARMUP_DONE)
    {
        buzzer_pulse_count = 2U;
    }
    else if (result == PWM_BUZZER_CALIBRATION_SUCCESS)
    {
        buzzer_pulse_count = 3U;
    }
    else
    {
        buzzer_pulse_count = 1U;
    }
    buzzer_long_ticks = 10U;
    buzzer_on = true;
    TIM_Set_PWM(&htim4, TIM_CHANNEL_3, 250U);
    if (osTimerStart(buzzer_timer, 100U) != osOK)
    {
        TIM_Set_PWM(&htim4, TIM_CHANNEL_3, 0U);
        buzzer_on = false;
    }
}

static void buzzer_timer_callback(void *argument)
{
    (void)argument;

    if (buzzer_result == PWM_BUZZER_CALIBRATION_FAILURE)
    {
        if (--buzzer_long_ticks == 0U)
        {
            TIM_Set_PWM(&htim4, TIM_CHANNEL_3, 0U);
            buzzer_on = false;
            (void)osTimerStop(buzzer_timer);
        }
        return;
    }

    if (buzzer_on)
    {
        TIM_Set_PWM(&htim4, TIM_CHANNEL_3, 0U);
        buzzer_on = false;
        buzzer_pulse_index++;
        if (buzzer_pulse_index >= buzzer_pulse_count)
        {
            (void)osTimerStop(buzzer_timer);
        }
        return;
    }

    TIM_Set_PWM(&htim4, TIM_CHANNEL_3, 250U);
    buzzer_on = true;
}

void Pwm_BuzzerPlay(pwm_buzzer_result_t result)
{
    buzzer_start(result);
}
#else
/* TIM4_CH3 未配置时保留空实现，保证校准流程可编译。 */
bool Pwm_BuzzerInit(void)
{
    return true;
}

void Pwm_BuzzerPlay(pwm_buzzer_result_t result)
{
    (void) result;
}
#endif
