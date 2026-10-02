/*
 * oled.h
 *
 *  Created on: Sep 29, 2026
 *      Author: 123
 */

#ifndef INC_OLED_H_
#define INC_OLED_H_



#endif /* INC_OLED_H_ */
#ifndef __OLED_H
#define __OLED_H

#include "main.h"

/* OLED尺寸 */
#define OLED_WIDTH      128
#define OLED_HEIGHT     64

/* SSD1306 I2C地址
 * 7位地址：0x3C
 * HAL使用：0x3C << 1 = 0x78
 */
#define OLED_ADDR       0x78

/* OLED函数 */
void OLED_Init(void);
void OLED_Clear(void);
void OLED_Update(void);

void OLED_SetCursor(uint8_t x, uint8_t y);
void OLED_ShowChar(uint8_t x, uint8_t y, char ch);
void OLED_ShowString(uint8_t x, uint8_t y, char *str);
void OLED_ShowNum(uint8_t x, uint8_t y, int num, uint8_t len);

#endif
