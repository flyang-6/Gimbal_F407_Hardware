/**
  ******************************************************************************
  * @file    bsp_tick.c
  * @brief   BSP 层: 控制节拍 (TIM6, 200Hz)
  *
  * 参数怎么来的 (答辩会问, 记住这条链):
  *   TIM6 挂 APB1, 定时器时钟 = 84MHz
  *   计数频率 = 84MHz / (PSC+1) = 84MHz / 84 = 1MHz   -> 1 个数 = 1us
  *   周期     = (ARR+1) / 1MHz  = 5000 / 1MHz = 5ms    -> 200Hz
  *   所以 PSC = 83, ARR = 4999
  ******************************************************************************
  */

#include "bsp_tick.h"
#include "tim.h"

static TIM_HandleTypeDef s_htim6;
static TaskHandle_t      s_control_task = NULL;

void BspTick_Init(TaskHandle_t control_task)
{
    s_control_task = control_task;

    /* 我们自己配 TIM6, 没走 CubeMX, 所以时钟要手动开 */
    __HAL_RCC_TIM6_CLK_ENABLE();

    s_htim6.Instance               = TIM6;
    s_htim6.Init.Prescaler         = 83;    /* 84MHz / 84 = 1MHz */
    s_htim6.Init.CounterMode       = TIM_COUNTERMODE_UP;
    s_htim6.Init.Period            = 4999;  /* 5000 个数 = 5ms = 200Hz */
    s_htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    (void)HAL_TIM_Base_Init(&s_htim6);

    /* 优先级 6 >= 5: 只有 >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 的
       中断里才允许调用 vTaskNotifyGiveFromISR 这类 FreeRTOS API */
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);

    (void)HAL_TIM_Base_Start_IT(&s_htim6);
}

void BspTick_IrqHandler(void)
{
    HAL_TIM_IRQHandler(&s_htim6);
}

/**
  * @brief  更新中断回调 (5ms 一次)。只做一件事: 叫醒控制任务。
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    BaseType_t woken = pdFALSE;

    if (htim->Instance != TIM6) {
        return;
    }

    /* 任务通知是最轻的同步方式: 不用队列、不用分配内存 */
    vTaskNotifyGiveFromISR(s_control_task, &woken);

    /* 如果被唤醒的任务优先级更高, 中断返回时立刻切过去 */
    portYIELD_FROM_ISR(woken);
}
