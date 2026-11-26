/**
  ******************************************************************************
  * @file    log.h
  * @brief   统一日志接口 —— 任务一要求 4
  *
  * 特点:
  *   1. 分级(ERROR/WARN/INFO/DEBUG), 编译期可裁剪, 运行期可调等级
  *   2. 自动带文件名和行号, 方便定位
  *   3. 底层走 LOGF(互斥量保护), 多任务并发安全
  ******************************************************************************
  */
#ifndef LOG_H
#define LOG_H

#include <stdio.h>

#include "bsp_log.h"

typedef enum {
    LOG_LEVEL_ERROR = 0,
    LOG_LEVEL_WARN  = 1,
    LOG_LEVEL_INFO  = 2,
    LOG_LEVEL_DEBUG = 3
} LogLevel;

#ifdef __cplusplus
extern "C" {
#endif

void     LogSetLevel(LogLevel level);
LogLevel LogGetLevel(void);

#ifdef __cplusplus
}
#endif

/* 编译期总开关: 设为 0 可把 DEBUG 级彻底裁掉 */
#ifndef LOG_ENABLE_DEBUG
#define LOG_ENABLE_DEBUG 1
#endif

#define LOG_E(fmt, ...)                                                   \
    do {                                                                  \
        if (LogGetLevel() >= LOG_LEVEL_ERROR) {                           \
            LOGF("[E] %s:%d " fmt "\r\n", __FILE__, __LINE__,             \
                 ##__VA_ARGS__);                                          \
        }                                                                 \
    } while (0)

#define LOG_W(fmt, ...)                                                   \
    do {                                                                  \
        if (LogGetLevel() >= LOG_LEVEL_WARN) {                            \
            LOGF("[W] %s:%d " fmt "\r\n", __FILE__, __LINE__,             \
                 ##__VA_ARGS__);                                          \
        }                                                                 \
    } while (0)

#define LOG_I(fmt, ...)                                                   \
    do {                                                                  \
        if (LogGetLevel() >= LOG_LEVEL_INFO) {                            \
            LOGF("[I] " fmt "\r\n", ##__VA_ARGS__);                       \
        }                                                                 \
    } while (0)

#if LOG_ENABLE_DEBUG
#define LOG_D(fmt, ...)                                                   \
    do {                                                                  \
        if (LogGetLevel() >= LOG_LEVEL_DEBUG) {                           \
            LOGF("[D] " fmt "\r\n", ##__VA_ARGS__);                       \
        }                                                                 \
    } while (0)
#else
#define LOG_D(fmt, ...) do { } while (0)
#endif

#endif /* LOG_H */
