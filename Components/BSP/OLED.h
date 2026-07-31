/**
 * @file    OLED.h
 * @brief   OLED Display Driver (Portable Version)
 * @author  (original author), Refactored by Gemini
 * @version 2.0
 * @date    2025-07-21
 *
 * @note
 * This is a refactored, portable version of the OLED driver.
 * All hardware-specific configurations (GPIO pins, I2C address) are defined
 * in the "User Configuration" section for easy migration.
 * Ensure the corresponding GPIOs are initialized by STM32CubeMX before use.
 */

#ifndef __BSP_OLED_H
#define __BSP_OLED_H

#include <stdint.h>
#include "main.h"
#include "OLED_Data.h" // 依赖字库文件, 请确保此文件存在且路径正确

// =================================================================================
// ============================= 用户配置区域 START ================================
// =================================================================================

/* 1. I2C 地址定义 */
// 根据你的OLED模块设置, 通常是 0x78 (对于7针模块，如果CS接地)
#define OLED_I2C_ADDRESS	    0x78

/* 2. 软件I2C引脚宏定义 */
// 在CubeMX中将这两个引脚配置为推挽输出(Push-Pull)模式, 无上下拉, 高速
#define OLED_SCL_PORT      OLED_SCL_GPIO_Port       // SCL 引脚的 GPIO 端口
#define OLED_SCL_PIN       OLED_SCL_Pin  // SCL 引脚的 Pin

#define OLED_SDA_PORT      OLED_SDA_GPIO_Port       // SDA 引脚的 GPIO 端口
#define OLED_SDA_PIN       OLED_SDA_Pin  // SDA 引脚的 Pin

/* 3. OLED驱动芯片选择 */
// 如果你的OLED是 SH1106 驱动, 请将此宏设置为 1 (常见于1.3寸OLED)
// 如果你的OLED是 SSD1306 驱动, 请将此宏设置为 0 (常见于0.96寸OLED)
#define OLED_DRIVER_SH1106      1

// =================================================================================
// ============================= 用户配置区域 END ==================================
// =================================================================================


/* 参数宏定义 */
#define OLED_8X16				8
#define OLED_6X8				6

#define OLED_UNFILLED			0
#define OLED_FILLED				1

/* 函数声明 */

/* 初始化函数 */
void OLED_Init(void);

/* 更新函数 */
void OLED_Update(void);
void OLED_UpdateArea(int16_t X, int16_t Y, uint8_t Width, uint8_t Height);

/* 显存控制函数 */
void OLED_Clear(void);
void OLED_ClearArea(int16_t X, int16_t Y, uint8_t Width, uint8_t Height);
void OLED_Reverse(void);
void OLED_ReverseArea(int16_t X, int16_t Y, uint8_t Width, uint8_t Height);

/* 显示函数 */
void OLED_ShowChar(int16_t X, int16_t Y, char Char, uint8_t FontSize);
void OLED_ShowString(int16_t X, int16_t Y, char *String, uint8_t FontSize);
void OLED_ShowNum(int16_t X, int16_t Y, uint32_t Number, uint8_t Length, uint8_t FontSize);
void OLED_ShowSignedNum(int16_t X, int16_t Y, int32_t Number, uint8_t Length, uint8_t FontSize);
void OLED_ShowHexNum(int16_t X, int16_t Y, uint32_t Number, uint8_t Length, uint8_t FontSize);
void OLED_ShowBinNum(int16_t X, int16_t Y, uint32_t Number, uint8_t Length, uint8_t FontSize);
void OLED_ShowFloatNum(int16_t X, int16_t Y, double Number, uint8_t IntLength, uint8_t FraLength, uint8_t FontSize);
void OLED_ShowImage(int16_t X, int16_t Y, uint8_t Width, uint8_t Height, const uint8_t *Image);
void OLED_Printf(int16_t X, int16_t Y, uint8_t FontSize, char *format, ...);

/* 绘图函数 */
void OLED_DrawPoint(int16_t X, int16_t Y);
uint8_t OLED_GetPoint(int16_t X, int16_t Y);
void OLED_DrawLine(int16_t X0, int16_t Y0, int16_t X1, int16_t Y1);
void OLED_DrawRectangle(int16_t X, int16_t Y, uint8_t Width, uint8_t Height, uint8_t IsFilled);
void OLED_DrawTriangle(int16_t X0, int16_t Y0, int16_t X1, int16_t Y1, int16_t X2, int16_t Y2, uint8_t IsFilled);
void OLED_DrawCircle(int16_t X, int16_t Y, uint8_t Radius, uint8_t IsFilled);
void OLED_DrawEllipse(int16_t X, int16_t Y, uint8_t A, uint8_t B, uint8_t IsFilled);
void OLED_DrawArc(int16_t X, int16_t Y, uint8_t Radius, int16_t StartAngle, int16_t EndAngle, uint8_t IsFilled);

#endif


