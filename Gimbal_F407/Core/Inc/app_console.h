/**
  ******************************************************************************
  * @file    app_console.h
  * @brief   App 层: 串口命令行 (调试 + 手动控制)
  ******************************************************************************
  */
#ifndef APP_CONSOLE_H
#define APP_CONSOLE_H

/** 命令行任务: 从 USART1 收字符, 解析命令并执行。 */
void ConsoleTask(void *argument);

#endif /* APP_CONSOLE_H */
