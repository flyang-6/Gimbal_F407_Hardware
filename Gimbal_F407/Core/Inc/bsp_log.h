/**
  ******************************************************************************
  * @file    bsp_log.h
  * @brief   BSP 层: 线程安全日志 + 蓝牙回显
  *
  * 为什么需要它:
  *   1. newlib 的 printf 用全局状态, 多任务同时调用会踩坏缓冲 -> 必须串行化
  *   2. 命令从蓝牙来时, 回复也要能发回蓝牙(手机上看得到 OK)
  *
  * 所有打印统一走 LOGF(), 内部:
  *   格式化 -> 加锁写调试串口 -> 若处于"蓝牙回显"状态, 再写一份到蓝牙
  ******************************************************************************
  */
#ifndef BSP_LOG_H
#define BSP_LOG_H

#include <stdio.h>

#include "bsp_uart.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 格式化并输出一行(内部加锁, 多任务安全)。 */
void LogPrintf(const char *fmt, ...);

#ifdef __cplusplus
}
#endif

#define LOGF(...) LogPrintf(__VA_ARGS__)

#endif /* BSP_LOG_H */
