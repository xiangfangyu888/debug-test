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
 * 若模块是 0x3D 则改成 0x7A
 */
#define OLED_ADDR       0x78

/* I2C通信超时（毫秒） */
#define OLED_I2C_TIMEOUT    100

/* 地址探测的重试次数 */
#define OLED_PROBE_TRIALS   3

/* 总线扫描时每个地址的超时，比正常通信短，否则扫描太慢 */
#define OLED_SCAN_TIMEOUT   10

/* OLED函数 */
HAL_StatusTypeDef OLED_Init(void);
void OLED_Clear(void);
void OLED_Update(void);

void OLED_SetCursor(uint8_t x, uint8_t y);
void OLED_ShowChar(uint8_t x, uint8_t y, char ch);
void OLED_ShowString(uint8_t x, uint8_t y, char *str);
void OLED_Number(uint8_t x, uint8_t y, int32_t number);

/* I2C自检：排查接线/地址问题用 */
uint32_t          OLED_GetErrorCount(void);
HAL_StatusTypeDef OLED_GetLastStatus(void);
uint8_t           OLED_Probe(uint8_t address7);
uint8_t           OLED_ScanBus(uint8_t *found, uint8_t max);
void              OLED_ReportUart(void);
uint8_t           OLED_Diagnose(void);

#endif
