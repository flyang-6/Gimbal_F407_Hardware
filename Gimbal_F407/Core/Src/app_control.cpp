/**
  ******************************************************************************
  * @file    app_control.cpp
  * @brief   App 层: 控制任务 (200Hz)
  *
  * 本块只做两件事:
  *   1) 证明控制节拍是稳的 (用 DWT 周期计数器测微秒级间隔)
  *   2) 留好 ControlStep() 的位置, 下一块在里面写 PID
  *
  * 为什么用 DWT 而不是 HAL_GetTick():
  *   SysTick 只有 1ms 分辨率, 而 5ms 周期上的抖动是几十微秒级,
  *   1ms 的尺子量不出 50us 的差别。DWT->CYCCNT 是 CPU 周期计数器,
  *   168MHz 下一个计数 ≈ 5.95ns, 足够精确。
  ******************************************************************************
  */

#include "app_control.h"

#include "bsp_tick.h"

extern "C" {
#include "main.h"
}

#include <cstdio>

namespace {

uint32_t s_cycles_per_us = 168u;   /* 运行期按 SystemCoreClock 修正 */

uint32_t s_ticks       = 0u;
uint32_t s_max_gap_us  = 0u;
uint32_t s_sum_gap_us  = 0u;

void EnableDwtCounter(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    s_cycles_per_us = SystemCoreClock / 1000000u;
    if (s_cycles_per_us == 0u) {
        s_cycles_per_us = 1u;
    }
}

/**
  * @brief  一次控制计算。下一块在这里写:
  *         读 IMU 角度 -> PID -> ServoSetAngle()
  */
void ControlStep(void)
{
    /* 目前留空: 节拍通路先跑通并测稳 */
}

}  // namespace

void ControlTask(void *argument)
{
    (void)argument;

    EnableDwtCounter();

    /* 在任务里启动节拍: 调度器已经跑起来了, 中断里才能安全地发任务通知 */
    BspTick_Init(xTaskGetCurrentTaskHandle());

    uint32_t last = DWT->CYCCNT;
    uint32_t window_start = HAL_GetTick();

    for (;;) {
        /* 睡到下一拍; 返回时说明 TIM6 又来了 */
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        const uint32_t now = DWT->CYCCNT;
        const uint32_t gap_us = (now - last) / s_cycles_per_us;
        last = now;

        if (s_ticks > 0u) {  /* 第一个间隔不可信, 跳过 */
            s_sum_gap_us += gap_us;
            if (gap_us > s_max_gap_us) {
                s_max_gap_us = gap_us;
            }
        }
        s_ticks++;

        ControlStep();

        /* 每秒统计一次: 实际频率 + 间隔平均/最大 */
        const uint32_t elapsed_ms = HAL_GetTick() - window_start;

        if (elapsed_ms >= 1000u) {
            const float hz = static_cast<float>(s_ticks) * 1000.0f /
                             static_cast<float>(elapsed_ms);
            const uint32_t avg = (s_ticks > 0u) ? (s_sum_gap_us / s_ticks) : 0u;

            printf("[CTRL] hz=%.1f gap_avg=%uus gap_max=%uus\r\n",
                   static_cast<double>(hz),
                   static_cast<unsigned>(avg),
                   static_cast<unsigned>(s_max_gap_us));

            s_ticks      = 0u;
            s_sum_gap_us = 0u;
            s_max_gap_us = 0u;
            window_start = HAL_GetTick();
        }
    }
}
