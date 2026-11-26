/**
  ******************************************************************************
  * @file    bsp_bt.h
  * @brief   BSP 层: HC-05 蓝牙串口 (USART2, 9600)
  *
  * 只做"接收": 手机发来的命令进环形缓冲, 由命令行任务解析。
  * 回复仍然走调试串口(USART1), 避免 9600 下被日志刷爆。
  ******************************************************************************
  */
#ifndef BSP_BT_H
#define BSP_BT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化 USART2 (PA2=TX, PA3=RX, 9600 8N1) 并开始接收。 */
void BspBt_Init(void);

/** 取一个收到的字节, 没有返回 -1。 */
int BspBt_GetByte(void);

/** HAL 接收完成后的分发入口(由 bsp_uart.c 调用) */
void BspBt_OnRxComplete(void);

/** 中断入口(由 USART2_IRQHandler 调用) */
void BspBt_IrqHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_BT_H */
