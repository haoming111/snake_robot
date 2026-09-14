#include "music.h"
#include "tim.h"

void Buzzer_PWMSet(uint16_t freq)
{
    static uint8_t pwm_started = 0;

    if (!pwm_started)
    {
        HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_1);
        pwm_started = 1;
    }

    if (freq <= 1)
    {
        __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_1, 0);
        return;
    }

    uint32_t arr_value = 1000000U / freq - 1U;
    uint32_t ccr_value = (arr_value + 1U) / 2U;

    __HAL_TIM_SET_AUTORELOAD(&htim12, arr_value);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_1, ccr_value);
}

void Music_Play(uint8_t flag)
{
    if (flag == 1)
    {
        Buzzer_PWMSet(NOTE_DH1);
        HAL_Delay(250);
        Buzzer_PWMSet(NOTE_DH2);
        HAL_Delay(250);
        Buzzer_PWMSet(NOTE_DH3);
        HAL_Delay(300);
        Buzzer_PWMSet(0);
        HAL_Delay(300);
    }
}
