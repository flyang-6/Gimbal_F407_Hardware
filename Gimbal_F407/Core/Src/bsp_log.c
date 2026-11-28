/**
  ******************************************************************************
  * @file    bsp_log.c
  * @brief   日志输出: 串行化 + 蓝牙回显
  ******************************************************************************
  */

#include "bsp_log.h"

#include "bsp_bt.h"
#include "bsp_uart.h"

#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>

void LogPrintf(const char *fmt, ...)
{
    char buf[160];
    va_list ap;

    if (fmt == NULL) {
        return;
    }

    va_start(ap, fmt);
    const int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    if (n <= 0) {
        return;
    }

    size_t len = (n < (int)sizeof(buf)) ? (size_t)n : (sizeof(buf) - 1u);

    /* 串口: 加锁 + 环形缓冲, 任务不阻塞 */
    BspUart_Lock();
    (void)BspUart_Write((const uint8_t *)buf, len);
    BspUart_Unlock();

    /* 如果这条命令来自蓝牙, 回复也发回蓝牙(手机端能看到) */
    if (BspBt_MirrorEnabled() != 0u) {
        BspBt_Send((const uint8_t *)buf, len);
    }
}
