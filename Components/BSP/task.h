#ifndef __TASK_H
#define __TASK_H

#include "main.h"


extern uint8_t shine_flag;
extern volatile uint8_t balance_flag;
extern volatile uint8_t run_mode;

void task2(void);
void task2_reset(void);
void task2_set_manual_target(float target_cm);
void task2_start_auto(void);



#endif
