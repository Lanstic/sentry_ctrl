#ifndef BSP_FRIC_H
#define BSP_FRIC_H
#include "struct_typedef.h"

#define FRIC_UP 1800
#define FRIC_DOWN 1600
#define FRIC_OFF 1000
#define FRIC2_PWM_NEUTRAL 1500U
#define FRIC2_DIRECTION_INVERT 1U

/* fric1: Pin-C1 -> TIM1_CH1 -> PE9. */
/* fric2: Pin-C3 -> TIM1_CH3 -> PE13, C620 bidirectional PWM. */
extern void fric_off(void);
extern void fric1_on(uint16_t cmd);
extern void fric2_on(uint16_t cmd);
#endif
