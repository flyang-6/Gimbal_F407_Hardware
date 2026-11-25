/**
  ******************************************************************************
  * @file    bsp_log.h
  * @brief   BSP 层: 线程安全的日志输出
  *
  * 为什么需要它:
  *   newlib 的 printf 使用全局 _impure_ptr / stdout FILE 结构, 不是线程安全的。
  *   两个任务同时 printf 会互相踩坏缓冲, 表现是: 两行拼在一起、字符丢失,
  *   严重时直接死机(本项目踩过)。
  *
  *   所以所有打印统一走 LOGF(), 用互斥量串行化。
  ******************************************************************************
  */
#ifndef BSP_LOG_H
#define BSP_LOG_H

#include <stdio.h>

#include "bsp_uart.h"

#define LOGF(...)              \
    do {                       \
        BspUart_Lock();        \
        printf(__VA_ARGS__);   \
        BspUart_Unlock();      \
    } while (0)

#endif /* BSP_LOG_H */
