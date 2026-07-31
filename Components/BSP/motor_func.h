#ifndef __MOTOR_FUNC_H
#define __MOTOR_FUNC_H

#include "main.h"

void set_PWM(int16_t motor_1_right,int16_t motor_2_left);
void set_step_motor_angle(float target_angle);

#endif
