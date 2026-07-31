/**
 *该文件用于存放控制电机运动的底层基本函数，像统一设定转速，转动方向等
 *
 */
#include "main.h"
#include "tim.h"
#include "usart.h"
 

void set_PWM(int16_t motor_1_right,int16_t motor_2_left)
{
	if(motor_1_right >= 0)
	{
        HAL_GPIO_WritePin(GPIOE, MOTOR1_REV_Pin, GPIO_PIN_RESET);		// 正转禁能，对应接PC5接AIN2
		HAL_GPIO_WritePin(GPIOE, MOTOR1_FWD_Pin, GPIO_PIN_SET); 	// 反转使能，对应接PC4接AIN1
		__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, motor_1_right);
	}
	else
	{
		HAL_GPIO_WritePin(GPIOE, MOTOR1_REV_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOE, MOTOR1_FWD_Pin, GPIO_PIN_RESET);		
		__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, -motor_1_right);
		
	}
	if(motor_2_left >= 0)
	{
        HAL_GPIO_WritePin(GPIOE, MOTOR2_FWD_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOE, MOTOR2_REV_Pin, GPIO_PIN_RESET);
		__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, motor_2_left);
	}
	else
	{
		HAL_GPIO_WritePin(GPIOE, MOTOR2_FWD_Pin, GPIO_PIN_RESET);   	// 反转使能，对应接PB0接AIN1
		HAL_GPIO_WritePin(GPIOE, MOTOR2_REV_Pin, GPIO_PIN_SET); 	// 正转禁能，对应接PB1接AIN1
		__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, -motor_2_left);
	}
}


//编写一些与不进电机有关的控制程序
//这些程序主要是将计算完成的结果，通过串口发送给步进电机，主要任务是设计串口逻辑
//target_angle沿用原有名称，实际含义为带符号脉冲命令；-80~80个脉冲对应约-9~9度
void set_step_motor_angle(float target_angle)
{
    uint8_t direction;
    uint8_t pulse_count;
    float absolute_value;
    /*
     * target_angle < 0：第三个字节为0x00
     * target_angle >= 0：第三个字节为0x01
     */
    if (target_angle < 0.0f){
        direction = 0x00;
        absolute_value = -target_angle;
    }else{
        direction = 0x01;
        absolute_value = target_angle;
    }
    /* 不进行角度换算，直接将输入限制为±150个脉冲。 */
    if (absolute_value > 150.0f){absolute_value = 150.0f;}
    /* 四舍五入转换为整数脉冲数 */
    pulse_count = (uint8_t)(absolute_value + 0.5f);

    uint8_t command[13] = {
        0x01,           /* 电机地址 */
        0xFD,           /* 位置模式控制 */
        direction,      /* target_angle负数为00，否则为01 */
        0x00, 0x42,     /* 固定速度：30 RPM *///在只有杆子控制时也可以是10
        0xF6,           /* 固定加速度 */
        0x00, 0x00,
        0x00,
        pulse_count,    /* 倒数第4字节：target_angle绝对值 */
        0x01,           /* 绝对位置模式 */
        0x00,           /* 不启用多机同步 */
        0x6B            /* 固定校验字节 */
    };

    HAL_UART_Transmit(&huart4, command, sizeof(command), 10);
}





