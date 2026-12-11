#ifndef LED_PWM_SIM_H
#define LED_PWM_SIM_H

#include "motor_mixer.h"

#include <stdbool.h>

bool LED_PWM_SIM_Init(void);
void LED_PWM_SIM_ShowStatus(bool red, bool green, bool blue);
void LED_PWM_SIM_ShowMotors(const motor_outputs_t *motors);

#endif
