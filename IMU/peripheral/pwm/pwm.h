#ifndef VQF_PWM_H
#define VQF_PWM_H

#include <stdbool.h>
#include <stdint.h>

#include "tim.h"

void TIM_Set_PWM(TIM_HandleTypeDef *tim_pwmHandle,
                 uint32_t channel,
                 uint16_t value);

typedef enum
{
    PWM_BUZZER_CALIBRATION_START = 0,
    PWM_BUZZER_CALIBRATION_WARMUP_DONE,
    PWM_BUZZER_CALIBRATION_SUCCESS,
    PWM_BUZZER_CALIBRATION_FAILURE
} pwm_buzzer_result_t;

bool Heater_Init(void);
bool Heater_Update(float temperature_c, float sample_period_s);
void Heater_Stop(void);

/* Live heater diagnostics for EmberProbe/field tuning. */
extern volatile float heater_temperature_c;
extern volatile float heater_pid_demand;
extern volatile uint16_t heater_pwm_ccr;
extern volatile uint32_t heater_update_tick_ms;
extern volatile uint32_t heater_update_count;

bool Pwm_BuzzerInit(void);
void Pwm_BuzzerPlay(pwm_buzzer_result_t result);

#endif /* VQF_PWM_H */
