/**
  ****************************(C) COPYRIGHT 2021 Boring_TECH*********************
  * @file       BSP_USART.c/h
  * @brief      将HAL库串口函数进行二次封装，并在串口中断中接收数据
  * @note      	
  * @history
  *  Version    Date            Author          Modification
  *  V3.0.0     2020.7.14     	              	1. done
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2021 Boring_TECH*********************
  */
#include "BSP_USART.h"
#include "control.h"
#include "pid.h"
#include "task.h"


struct __FILE 
{ 
	int handle; 
}; 
  FILE __stdout;     
int fputc(int ch, FILE *f)
{ 	
	while((USART1->SR&0X40)==0);//循环发送,直到发送完毕   
	USART1->DR=(uint8_t)ch;      
	return ch;
}


uint8_t rx1_buf;

/**
	* @brief          串口接收中断回调函数
  * @param[in]     	huart 串口序号
  * @retval         none
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	
	if(huart->Instance==USART1)
	{
		static char command_buffer[32];
		static uint8_t command_length = 0;
		static uint8_t command_overflow = 0;
		uint8_t received_byte = rx1_buf;

		/* 先重新开启单字节接收，避免后续字节丢失 */
		HAL_UART_Receive_IT(&huart1, &rx1_buf, 1);

		/*
		 * VOFA+ command formats:
		 * kp:%.2f\n, ki:%.2f\n, kd:%.2f\n,
		 * om:%.2f\n, tg:%.2f\n
		 */
		if ((received_byte == '\r') || (received_byte == '\n'))
		{
			if ((command_overflow == 0) && (command_length >= 4))
			{
				uint8_t index = 3;
				uint8_t digit_received = 0;
				uint8_t decimal_point_received = 0;
				uint8_t command_valid = 1;
				int8_t sign = 1;
				float value = 0.0f;
				float decimal_scale = 0.1f;

				if (command_buffer[2] != ':')
				{
					command_valid = 0;
				}

				if ((command_buffer[index] == '+') ||
				    (command_buffer[index] == '-'))
				{
					if (command_buffer[index] == '-')
					{
						sign = -1;
					}
					index++;
				}

				for (; index < command_length; index++)
				{
					char character = command_buffer[index];

					if ((character >= '0') && (character <= '9'))
					{
						digit_received = 1;
						if (decimal_point_received == 0)
						{
							value = value * 10.0f + (float)(character - '0');
						}
						else
						{
							value += (float)(character - '0') * decimal_scale;
							decimal_scale *= 0.1f;
						}
					}
					else if ((character == '.') &&
					         (decimal_point_received == 0))
					{
						decimal_point_received = 1;
					}
					else
					{
						command_valid = 0;
						break;
					}
				}

				if ((command_valid != 0) && (digit_received != 0) &&
				    ((command_buffer[0] == 'k') ||
				     (command_buffer[0] == 'K')))
				{
					value *= (float)sign;

					if ((command_buffer[1] == 'p') ||
					    (command_buffer[1] == 'P'))
					{
						pid_angle.Kp = value;
					}
					else if ((command_buffer[1] == 'i') ||
					         (command_buffer[1] == 'I'))
					{
						pid_angle.Ki = value;
					}
					else if ((command_buffer[1] == 'd') ||
					         (command_buffer[1] == 'D'))
					{
						pid_angle.Kd = value;
					}
				}
				if ((command_valid != 0) && (digit_received != 0) &&
				    ((command_buffer[0] == 'o') ||
				     (command_buffer[0] == 'O')))
				{
					value *= (float)sign;
					if (((command_buffer[1] == 'm') ||
					     (command_buffer[1] == 'M')) &&
					    (value >= 0.0f))
					{
						uint32_t interrupt_state;

						if (value > 150.0f)
						{
							value = 150.0f;
						}

						/*
						 * TIM6 has a higher interrupt priority than USART1.
						 * Update the three related limits atomically.
						 * The stepper command itself is limited to 150 pulses.
						 */
						interrupt_state = __get_PRIMASK();
						__disable_irq();
						pid_angle.OutMax = value;
						pid_angle.OutMin = -value;
						ball_max_control_pulse_count = value;
						__set_PRIMASK(interrupt_state);
					}
				}
				if ((command_valid != 0) && (digit_received != 0) &&
				    ((command_buffer[0] == 't') ||
				     (command_buffer[0] == 'T')))
				{
					value *= (float)sign;
					if ((command_buffer[1] == 'g') ||
					    (command_buffer[1] == 'G'))
					{
						task2_set_manual_target(value);
					}
				}
			}

			command_length = 0;
			command_overflow = 0;
		}
		else if (command_overflow == 0)
		{
			if (command_length < sizeof(command_buffer))
			{
				command_buffer[command_length++] = (char)received_byte;
			}
			else
			{
				/* 超长命令丢弃到下一个换行符，防止缓冲区越界 */
				command_overflow = 1;
			}
		}
	}
//	else if(huart->Instance==USART2)
//	{
//		HAL_UART_Receive_IT(&huart2, &uartdata, 1);	
//		switch (RxState) {
//		case WAIT_HEADER1:
//			if (uartdata == 0x55) {
//				RxState = WAIT_HEADER2;
//			}
//			break;
//		case WAIT_HEADER2:
//			if (uartdata == 0x53) {
//				RxState = RECEIVE_DATA;
//				dataIndex = 0;
//			} else {
//				RxState = WAIT_HEADER1; // 如果不是期望的第二个头，重置状态
//			}
//			break;
//		case RECEIVE_DATA:
//			receivedData[dataIndex++] = uartdata;
//			if (dataIndex == 9) {
//				// 数据接收完毕，分配给具体的变量
//				RollL = receivedData[0];
//				RollH = receivedData[1];
//				PitchL = receivedData[2];
//				PitchH = receivedData[3];
//				YawL = receivedData[4];
//				YawH = receivedData[5];
//				VL = receivedData[6];
//				VH = receivedData[7];
//				SUM = receivedData[8];

//				// 校验SUM是否正确
//				uint8_t calculatedSum = 0x55 + 0x53 + RollH + RollL + PitchH + PitchL + YawH + YawL + VH + VL;
//				if (calculatedSum == SUM) {
//					// 校验成功，可以进行后续处理
//					if((float)(((uint16_t)RollH << 8) | RollL)/32768*180>180){
//						Roll = (float)(((uint16_t)RollH << 8) | RollL)/32768*180 - 360;
//					}else{
//						Roll = (float)(((uint16_t)RollH << 8) | RollL)/32768*180;
//					}

//					if((float)(((uint16_t)PitchH << 8) | PitchL)/32768*180>180){
//						Pitch = (float)(((uint16_t)PitchH << 8) | PitchL)/32768*180 - 360;
//					}else{
//						Pitch = (float)(((uint16_t)PitchH << 8) | PitchL)/32768*180;
//					}

//					if((float)(((uint16_t)YawH << 8) | YawL)/32768*180 >180){
//						Yaw = (float)(((uint16_t)YawH << 8) | YawL)/32768*180 - 360;
//					}else{
//						Yaw = (float)(((uint16_t)YawH << 8) | YawL)/32768*180;
//					}
//				} else {
//					// 校验失败，处理错误
//				}
//				RxState = WAIT_HEADER1; // 重置状态以等待下一个数据包
//			}
//			break;
//		}
//	} 
}

//void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) 
//{
//	if (huart->Instance == USART2)
//	{
//		// 发生 ORE 等错误后，重新使能中断接收
//		HAL_UART_Receive_IT(&huart2, &uartdata, 1);
//	}
//}



