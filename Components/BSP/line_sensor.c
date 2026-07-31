#include "line_sensor.h"
#include "OLED.h"
#include <stdio.h>

#define P1		HAL_GPIO_ReadPin(P1_GPIO_Port, P1_Pin);
#define P2		HAL_GPIO_ReadPin(P2_GPIO_Port, P2_Pin);
#define P3		HAL_GPIO_ReadPin(P3_GPIO_Port, P3_Pin);
#define P4		HAL_GPIO_ReadPin(P4_GPIO_Port, P4_Pin);
#define P5		HAL_GPIO_ReadPin(P5_GPIO_Port, P5_Pin);
#define P6		HAL_GPIO_ReadPin(P6_GPIO_Port, P6_Pin);
#define P7		HAL_GPIO_ReadPin(P7_GPIO_Port, P7_Pin);
#define P8		HAL_GPIO_ReadPin(P8_GPIO_Port, P8_Pin);
//#define P9		HAL_GPIO_ReadPin(P9_GPIO_Port, P9_Pin);
//#define P10		HAL_GPIO_ReadPin(P10_GPIO_Port, P10_Pin);
//#define P11		HAL_GPIO_ReadPin(P11_GPIO_Port, P11_Pin);
//#define P12		HAL_GPIO_ReadPin(P12_GPIO_Port, P12_Pin);

int8_t line_state[LINE_SENSOR_COUNT];
float last_line_bias;



void get_line_state(void)
{
	line_state[0] = P1;
	line_state[1] = P2;
	line_state[2] = P3;
	line_state[3] = P4;
	line_state[4] = P5;
	line_state[5] = P6;
	line_state[6] = P7;
	line_state[7] = P8;
//	line_state[8] = P9;
//	line_state[9] = P10;
//	line_state[10] = P11;
//	line_state[11] = P12;
}

uint8_t check_line_state(void)
{
	uint8_t flag = 0;
	for (int i = 0; i < LINE_SENSOR_COUNT; i ++)
	{
		if(line_state[i] == 1){
			flag = 1;
		}
	}
	return flag;
}

uint8_t check_white_state(void)
{
	uint8_t flag = 1;
	for (int i = 0; i < LINE_SENSOR_COUNT; i ++)
	{
		if(line_state[i] == 1){
			flag = 0;
		}
	}
	return flag;
}


void show_line(void)
{
	for(int i = 0; i < LINE_SENSOR_COUNT; i ++)
	{
		OLED_ShowNum(i*6, 24, line_state[LINE_SENSOR_COUNT - 1 - i], 1, OLED_6X8);
	}	
}

float line_bias_turn_calculate(void)
{
	float bias;
//	// 定义12个传感器的权重分布（左正右负）
//    const float weights[LINE_SENSOR_COUNT] = {13,  10,  7,  4,  1.5,  0,  -1,  -3,  -5.5,  -8,  -10.5, -13}; 
	// 定义12个传感器的权重分布（左正右负）
    const float weights[LINE_SENSOR_COUNT] = {11,  8,  4,  1.5,  -1.5,  -4,  -8,  -11}; 
    int sum = 0;        // 权重总和
    int active_count = 0; // 识别到黑线的传感器数量
	// 用于记录触发的传感器下标
    int first_index = -1;  
    int second_index = -1;

    // 遍历传感器数组
    for (int i = 0; i < LINE_SENSOR_COUNT; i++) {
        if (line_state[i] == 1) {
            sum += weights[i];
            active_count++;
			
			// 记录触发的下标
            if (first_index == -1) {
                first_index = i;
            } else if (second_index == -1) {
                second_index = i;
            }
        }
    }

	// 异常状态拦截 1：脱线（没有任何传感器识别到）
    if (active_count == 0) {
        return last_line_bias; 
    }
    // 异常状态拦截 2：识别到2个点，但不相邻 (误触噪点)
    if (active_count == 2) {
        if ((second_index - first_index) != 1) {
            return last_line_bias;
        }
    }
//    // 异常状态拦截 3：识别到3个及以上的点 (严重干扰或遇到十字路口，通常不应该用普通寻线逻辑处理)
//    if (active_count > 2) {
//        return last_line_bias;
//    }

    // 计算并返回平均偏差
	bias = (float)sum / active_count;
	last_line_bias = bias;
	return bias;
}

float line_bias_turn_left()
{
	float bias;
	
	return bias;
}

float line_bias_turn_right()
{
	float bias;
	
	return bias;
}

uint8_t Line_GetActiveCount(void)
{
    uint8_t count = 0;
    uint8_t i;

    for (i = 0; i < LINE_SENSOR_COUNT; i++)
    {
        if (line_state[i] == 1)
        {
            count++;
        }
    }

    return count;
}




