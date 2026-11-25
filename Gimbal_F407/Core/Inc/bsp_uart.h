/**
  ******************************************************************************
  * @file    bsp_uart.h
  * @brief   BSP 层: USART1 调试串口 (非阻塞发送)
  *
  * 分层说明:
  *   BSP 层负责"把 STM32 的外设包装成一个统一的、与芯片无关的接口"。
  *   上层 (Module / Application) 只能调用本文件的函数, 不允许直接调用
  *   HAL_UART_xxx, 这样换芯片时只改 BSP 层。
  ******************************************************************************
  */
#ifndef BSP_UART_H
#define BSP_UART_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  初始化发送缓冲。必须在 MX_USART1_UART_Init() 之后调用。
  *         内部把 stdout 设为无缓冲, 保证 printf 立刻进队列。
  */
void BspUart_Init(void);

/**
  * @brief  非阻塞写。数据进入 2KB 环形缓冲后立即返回。
  * @retval 实际入队的字节数 (<= len)。缓冲满时多余部分被丢弃并计数。
  */
size_t BspUart_Write(const uint8_t *data, size_t len);

/**
  * @brief  累计因缓冲满而丢弃的字节数, 用于诊断"打印丢数据"。
  */
uint32_t BspUart_DroppedBytes(void);

/**
  * @brief  取一个收到的字节(非阻塞)。
  * @retval 0~255, 或 -1 表示当前没有数据。
  */
int BspUart_GetByte(void);

/**
  * @brief  接收缓冲里还有多少字节可读。
  */
uint32_t BspUart_RxAvailable(void);

/**
  * @brief  打印互斥锁: 包住 printf, 防止多个任务同时打印把 newlib 状态踩坏。
  *         用 LOGF() 宏即可, 不要直接调这两个函数。
  */
void BspUart_InitMutex(void);
void BspUart_Lock(void);
void BspUart_Unlock(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_UART_H */
