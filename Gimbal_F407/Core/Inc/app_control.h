/**
  ******************************************************************************
  * @file    app_control.h
  * @brief   App 层: 控制任务 (200Hz, 由 TIM6 节拍唤醒)
  ******************************************************************************
  */
#ifndef APP_CONTROL_H
#define APP_CONTROL_H

#include "FreeRTOS.h"
#include "task.h"

/** 控制任务: 睡到 TIM6 节拍, 算一次控制, 再睡。 */
void ControlTask(void *argument);

#endif /* APP_CONTROL_H */
