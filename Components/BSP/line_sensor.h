#ifndef __LINE_SENSOR_H
#define __LINE_SENSOR_H

#include "main.h"
#define LINE_SENSOR_COUNT 8U

extern int8_t line_state[LINE_SENSOR_COUNT];
extern float last_line_bias;

void get_line_state(void);
void show_line(void);
uint8_t check_line_state(void);
uint8_t check_white_state(void);
float line_bias_turn_calculate(void);
uint8_t Line_GetActiveCount(void);

#endif
