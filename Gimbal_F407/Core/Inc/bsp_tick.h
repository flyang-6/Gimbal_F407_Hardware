/**
  ******************************************************************************
  * @file    bsp_tick.h
  * @brief   BSP 层: 控制节拍 (TIM6, 200Hz)
  *
  * 作用: 用硬件定时器产生固定的控制节拍, 每 5ms 叫醒一次控制任务。
  *       周期由晶振决定, 不受任务调度影响, 所以不会抖。
  ******************************************************************************
  */
#ifndef BSP_TICK_H
#define BSP_TICK_H

#include "FreeRTOS.h"
#include "task.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  启动 200Hz 节拍, 并把要唤醒的任务句柄传进来。
  *         必须在调度器启动之后调用(在控制任务里调用最方便)。
  */
void BspTick_Init(TaskHandle_t control_task);

/** 中断入口, 由 TIM6_DAC_IRQHandler 调用 */
void BspTick_IrqHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_TICK_H */
