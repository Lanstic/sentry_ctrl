#include "bsp_fric.h"
#include "main.h"
extern TIM_HandleTypeDef htim1;
void fric_off(void)
{
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, FRIC_OFF);
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3, FRIC2_PWM_NEUTRAL);
}
void fric1_on(uint16_t cmd)
{
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, cmd);
}
void fric2_on(uint16_t cmd)
{
    uint16_t pwm = FRIC2_PWM_NEUTRAL;

    /*
     * The left C620 receives the same 1000-1600 throttle ramp as fric1,
     * but uses a bidirectional PWM range centered at 1500 us.
     */
    if (cmd > FRIC_OFF)
    {
        uint16_t span = (uint16_t)((cmd - FRIC_OFF) / 2U);
        if (span > 500U)
        {
            span = 500U;
        }

#if FRIC2_DIRECTION_INVERT
        pwm -= span;
#else
        pwm += span;
#endif
    }

    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3, pwm);
}


