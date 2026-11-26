/**
  ******************************************************************************
  * @file    log.c
  * @brief   统一日志接口(等级管理)
  ******************************************************************************
  */

#include "log.h"

static LogLevel s_level = LOG_LEVEL_INFO;

void LogSetLevel(LogLevel level)
{
    s_level = level;
}

LogLevel LogGetLevel(void)
{
    return s_level;
}
