/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2022 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define RED_Pin GPIO_PIN_0
#define RED_GPIO_Port GPIOC
#define GREEN_Pin GPIO_PIN_1
#define GREEN_GPIO_Port GPIOC
#define BLUE_Pin GPIO_PIN_2
#define BLUE_GPIO_Port GPIOC
#define STBY_Pin GPIO_PIN_3
#define STBY_GPIO_Port GPIOC
#define SPI1_CS_Pin GPIO_PIN_4
#define SPI1_CS_GPIO_Port GPIOA
#define SPI1_SCK_Pin GPIO_PIN_5
#define SPI1_SCK_GPIO_Port GPIOA
#define SPI1_MISO_Pin GPIO_PIN_6
#define SPI1_MISO_GPIO_Port GPIOA
#define SPI1_MOSI_Pin GPIO_PIN_7
#define SPI1_MOSI_GPIO_Port GPIOA
#define K1_Pin GPIO_PIN_4
#define K1_GPIO_Port GPIOC
#define K2_Pin GPIO_PIN_5
#define K2_GPIO_Port GPIOC
#define K3_Pin GPIO_PIN_0
#define K3_GPIO_Port GPIOB
#define OLED_SCL_Pin GPIO_PIN_1
#define OLED_SCL_GPIO_Port GPIOB
#define OLED_SDA_Pin GPIO_PIN_2
#define OLED_SDA_GPIO_Port GPIOB
#define MOTOR1_FWD_Pin GPIO_PIN_7
#define MOTOR1_FWD_GPIO_Port GPIOE
#define MOTOR1_REV_Pin GPIO_PIN_8
#define MOTOR1_REV_GPIO_Port GPIOE
#define MOTOR2_FWD_Pin GPIO_PIN_10
#define MOTOR2_FWD_GPIO_Port GPIOE
#define MOTOR2_REV_Pin GPIO_PIN_12
#define MOTOR2_REV_GPIO_Port GPIOE
#define P7_Pin GPIO_PIN_13
#define P7_GPIO_Port GPIOE
#define P9_Pin GPIO_PIN_14
#define P9_GPIO_Port GPIOE
#define P6_Pin GPIO_PIN_15
#define P6_GPIO_Port GPIOE
#define P8_Pin GPIO_PIN_10
#define P8_GPIO_Port GPIOB
#define P5_Pin GPIO_PIN_11
#define P5_GPIO_Port GPIOB
#define P10_Pin GPIO_PIN_12
#define P10_GPIO_Port GPIOB
#define P4_Pin GPIO_PIN_13
#define P4_GPIO_Port GPIOB
#define P11_Pin GPIO_PIN_14
#define P11_GPIO_Port GPIOB
#define P3_Pin GPIO_PIN_15
#define P3_GPIO_Port GPIOB
#define P2_Pin GPIO_PIN_8
#define P2_GPIO_Port GPIOD
#define P12_Pin GPIO_PIN_9
#define P12_GPIO_Port GPIOD
#define P1_Pin GPIO_PIN_10
#define P1_GPIO_Port GPIOD
#define K4_Pin GPIO_PIN_11
#define K4_GPIO_Port GPIOD

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
