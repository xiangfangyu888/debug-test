/**
  ******************************************************************************
  * @file    remote.c
  * @brief   USART1 遥控接收实现
  *
  * 中断里只做两件事：把收到的字节放进环形缓冲区、重新开启下一次接收，
  * 真正的命令解析和电机控制都放在 main 循环里执行，避免中断执行时间过长。
  ******************************************************************************
  */

#include "main.h"
#include "remote.h"

#include <string.h>

#define REMOTE_RX_BUFFER_SIZE   32U

static UART_HandleTypeDef *s_huart = NULL;
static uint8_t s_rx_byte = 0U;

static volatile uint8_t s_rx_buffer[REMOTE_RX_BUFFER_SIZE];
static volatile uint8_t s_rx_head = 0U;   /* 中断写入位置 */
static volatile uint8_t s_rx_tail = 0U;   /* 主循环读取位置 */

/* 重新开启单字节中断接收 */
static void Remote_StartReceive(void)
{
  if (s_huart != NULL)
  {
    (void)HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1U);
  }
}

void Remote_Init(UART_HandleTypeDef *huart)
{
  s_huart = huart;
  s_rx_head = 0U;
  s_rx_tail = 0U;
  Remote_StartReceive();
}

uint8_t Remote_ReadByte(uint8_t *byte)
{
  if ((byte == NULL) || (s_rx_tail == s_rx_head))
  {
    return 0U;
  }

  *byte = s_rx_buffer[s_rx_tail];
  s_rx_tail = (uint8_t)((s_rx_tail + 1U) % REMOTE_RX_BUFFER_SIZE);
  return 1U;
}

void Remote_SendString(const char *str)
{
  if ((s_huart == NULL) || (str == NULL))
  {
    return;
  }

  (void)HAL_UART_Transmit(s_huart, (uint8_t *)str, (uint16_t)strlen(str), 100U);
}

/**
  * @brief  串口接收完成回调（HAL 弱函数的重定义）
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == s_huart)
  {
    uint8_t next_head = (uint8_t)((s_rx_head + 1U) % REMOTE_RX_BUFFER_SIZE);

    /* 缓冲区满时丢弃最新字节，保留旧数据 */
    if (next_head != s_rx_tail)
    {
      s_rx_buffer[s_rx_head] = s_rx_byte;
      s_rx_head = next_head;
    }

    Remote_StartReceive();
  }
}

/**
  * @brief  串口错误回调（溢出/帧错误等），清标志后重新开启接收
  *
  * 原代码只在接收成功时重新调用 HAL_UART_Receive_IT，一旦发生 ORE 溢出，
  * 接收就会永久停止。这里补上了错误恢复。
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart == s_huart)
  {
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);
    Remote_StartReceive();
  }
}
