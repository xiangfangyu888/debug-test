/**
  ******************************************************************************
  * @file    remote.h
  * @brief   USART1 遥控接收接口（中断接收 + 环形缓冲区）
  *
  * 使用方式：
  *   1. 调用 Remote_Init(&huart1) 启动中断接收；
  *   2. 在主循环里反复调用 Remote_ReadByte() 取字节，直到返回 0；
  *   3. 取到的字节交给 CarFSM_EventFromChar() 解析成状态机事件。
  ******************************************************************************
  */
#ifndef REMOTE_H
#define REMOTE_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 启动 USART1 中断接收 */
void Remote_Init(UART_HandleTypeDef *huart);

/**
  * @brief  从接收缓冲区取一个字节
  * @param  byte 输出参数，取出成功时写入
  * @retval 1 = 取到数据，0 = 缓冲区为空
  */
uint8_t Remote_ReadByte(uint8_t *byte);

/* 通过 USART1 发送字符串（阻塞方式，仅用于调试回传） */
void Remote_SendString(const char *str);

#ifdef __cplusplus
}
#endif

#endif /* REMOTE_H */
