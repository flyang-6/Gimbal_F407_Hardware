/**
  ******************************************************************************
  * @file    app_control.cpp
  * @brief   App 层: 200Hz 控制任务 + 姿态闭环
  *
  * 控制结构(为什么这样):
  *   SG90 内部已经有位置环, 我们做的是"外环"——用 IMU 测到的姿态误差,
  *   去修正给舵机的角度指令:
  *
  *       目标角度 ──►(+)──► PID ──►(+)──► 舵机角度指令
  *                    ▲-                          │
  *                    │                           ▼
  *                 姿态角 ◄──── IMU ◄──── 机械结构转动
  *
  *   即: servo_cmd = target + PID(target - measured)
  *   这是最直观的单环方案; 后面加陀螺阻尼就是在外环里叠加角速度反馈。
  *
  * 安全保护:
  *   误差超过 45 度 -> 判定失控(接线反了/传感器没装好), 立刻退出闭环。
  ******************************************************************************
  */

#include "app_control.h"

#include "app_attitude.h"
#include "app_servo_test.h"
#include "bsp_tick.h"
#include "pid.h"

extern "C" {
#include "main.h"
}

#include <cmath>
#include <cstdio>

namespace {

constexpr float kDt        = 0.005f;   /* 200Hz -> 5ms */
constexpr float kErrLimit  = 45.0f;    /* 误差保护阈值(度) */

Pid  s_pid_yaw;
Pid  s_pid_pitch;

volatile bool  s_pid_on      = false;
volatile float s_target_yaw   = 0.0f;
volatile float s_target_pitch = 0.0f;

float s_kp = 2.0f;
float s_ki = 0.05f;
float s_kd = 0.3f;

uint32_t s_cycles_per_us = 168u;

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
  * @brief  一次控制计算 (200Hz 调用)。
  */
void ControlStep(void)
{
    if (!s_pid_on) {
        return;
    }

    const Attitude att = AttitudeGet();

    if (!att.valid) {
        return;   /* 还没收到 IMU 数据, 先不动 */
    }

    const float err_yaw   = s_target_yaw   - att.yaw;
    const float err_pitch = s_target_pitch - att.pitch;

    /* 安全: 误差过大说明符号反了/装反了, 立刻退出, 别让它一路顶到限位 */
    if (std::fabs(err_yaw) > kErrLimit || std::fabs(err_pitch) > kErrLimit) {
        s_pid_on = false;
        printf("[PID] safety stop: err y=%.1f p=%.1f\r\n",
               static_cast<double>(err_yaw), static_cast<double>(err_pitch));
        return;
    }

    const float u_yaw   = s_pid_yaw.Update(err_yaw, kDt);
    const float u_pitch = s_pid_pitch.Update(err_pitch, kDt);

    /* 软限位夹紧后再下发 */
    const ServoStatus lim = ServoGetStatus();

    float cmd_yaw   = s_target_yaw   + u_yaw;
    float cmd_pitch = s_target_pitch + u_pitch;

    if (cmd_yaw < lim.min_deg)   { cmd_yaw = lim.min_deg; }
    if (cmd_yaw > lim.max_deg)   { cmd_yaw = lim.max_deg; }
    if (cmd_pitch < lim.min_deg) { cmd_pitch = lim.min_deg; }
    if (cmd_pitch > lim.max_deg) { cmd_pitch = lim.max_deg; }

    (void)ServoSetAngle(cmd_yaw, cmd_pitch);
}

}  // namespace

bool PidSetEnabled(bool on)
{
    if (on) {
        const Attitude att = AttitudeGet();

        if (!att.valid) {
            return false;   /* 没有姿态数据, 不能闭环 */
        }

        ServoSetSweep(false);   /* 闭环接管, 停掉自动扫角 */
        s_pid_yaw.Reset();
        s_pid_pitch.Reset();
    }

    s_pid_on = on;
    return true;
}

void PidSetGains(float kp, float ki, float kd)
{
    s_kp = kp;
    s_ki = ki;
    s_kd = kd;

    s_pid_yaw.SetGains(kp, ki, kd);
    s_pid_pitch.SetGains(kp, ki, kd);
}

bool PidSetTarget(float yaw_deg, float pitch_deg)
{
    const ServoStatus lim = ServoGetStatus();

    if (yaw_deg < lim.min_deg || yaw_deg > lim.max_deg ||
        pitch_deg < lim.min_deg || pitch_deg > lim.max_deg) {
        return false;
    }

    s_target_yaw   = yaw_deg;
    s_target_pitch = pitch_deg;
    return true;
}

PidInfo PidGetInfo(void)
{
    PidInfo info;

    info.on           = s_pid_on;
    info.kp           = s_kp;
    info.ki           = s_ki;
    info.kd           = s_kd;
    info.target_yaw   = s_target_yaw;
    info.target_pitch = s_target_pitch;

    return info;
}

void ControlTask(void *argument)
{
    (void)argument;

    EnableDwtCounter();

    /* 在任务里启动节拍: 调度器已经跑起来了, 中断里的通知才安全 */
    BspTick_Init(xTaskGetCurrentTaskHandle());

    uint32_t last = DWT->CYCCNT;
    uint32_t window_start = HAL_GetTick();

    uint32_t ticks       = 0u;
    uint32_t max_gap_us  = 0u;
    uint32_t sum_gap_us  = 0u;

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        const uint32_t now = DWT->CYCCNT;
        const uint32_t gap_us = (now - last) / s_cycles_per_us;
        last = now;

        if (ticks > 0u) {
            sum_gap_us += gap_us;
            if (gap_us > max_gap_us) {
                max_gap_us = gap_us;
            }
        }
        ticks++;

        ControlStep();

        const uint32_t elapsed_ms = HAL_GetTick() - window_start;

        if (elapsed_ms >= 1000u) {
            const float hz = static_cast<float>(ticks) * 1000.0f /
                             static_cast<float>(elapsed_ms);
            const uint32_t avg = (ticks > 0u) ? (sum_gap_us / ticks) : 0u;

            printf("[CTRL] hz=%.1f gap_avg=%uus gap_max=%uus pid=%d\r\n",
                   static_cast<double>(hz),
                   static_cast<unsigned>(avg),
                   static_cast<unsigned>(max_gap_us),
                   s_pid_on ? 1 : 0);

            ticks      = 0u;
            sum_gap_us = 0u;
            max_gap_us = 0u;
            window_start = HAL_GetTick();
        }
    }
}
