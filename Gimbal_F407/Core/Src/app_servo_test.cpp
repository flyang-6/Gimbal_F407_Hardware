/**
  ******************************************************************************
  * @file    app_servo_test.cpp
  * @brief   App �? 舵机管理 (扫角测试 + 命令控制)
  ******************************************************************************
  */

#include "app_servo_test.h"

#include "bsp_servo.h"

#include "FreeRTOS.h"
#include "task.h"

#include <cstdio>
#include "bsp_log.h"

namespace {

Servo g_yaw(Servo::Id::kYaw);
Servo g_pitch(Servo::Id::kPitch);

/* 共享状�? 单字段更�? Cortex-M4 �?32 位对齐读写是原子�? 够用 */
volatile float g_cmd_yaw   = 90.0f;
volatile float g_cmd_pitch = 90.0f;
volatile float g_min_deg   = 30.0f;
volatile float g_max_deg   = 150.0f;
volatile bool  g_sweep     = false;  /* 上电不扫�? 停在 90 度待�?*/
volatile bool  g_enabled   = true;
volatile uint32_t g_cmd_count = 0u;

constexpr float kStepDeg     = 0.6f;  /* 20ms �?0.6 �?= 30 �?�?*/

}  // namespace

bool ServoAppInit(void)
{
    bool ok = true;

    ok = g_yaw.Init() && ok;
    ok = g_pitch.Init() && ok;

    return ok;
}

bool ServoSetAngle(float yaw_deg, float pitch_deg)
{
    const float lo = g_min_deg;
    const float hi = g_max_deg;

    if (yaw_deg < lo || yaw_deg > hi || pitch_deg < lo || pitch_deg > hi) {
        return false;
    }

    g_cmd_yaw   = yaw_deg;
    g_cmd_pitch = pitch_deg;
    g_sweep     = false;   /* 手动控制优先, 停掉自动扫角 */
    g_cmd_count++;
    return true;
}

bool ServoSetYawDeg(float yaw_deg)
{
    if (yaw_deg < g_min_deg || yaw_deg > g_max_deg) {
        return false;
    }

    g_cmd_yaw = yaw_deg;
    g_sweep   = false;
    g_cmd_count++;
    return true;
}

float ServoGetYawDeg(void)
{
    return g_cmd_yaw;
}

void ServoSetSweep(bool on)
{
    g_sweep = on;
}

bool ServoSetEnabled(bool on)
{
    if (on == g_enabled) {
        return true;
    }

    if (on) {
        /* 重新�?PWM; Init() 会把该轴拉回中位, 属于已知副作�?*/
        const bool ok_yaw   = g_yaw.Init();
        const bool ok_pitch = g_pitch.Init();

        g_cmd_yaw   = 90.0f;
        g_cmd_pitch = 90.0f;
        g_enabled   = (ok_yaw && ok_pitch);
        return g_enabled;
    }

    g_yaw.Disable();
    g_pitch.Disable();
    g_enabled = false;
    return true;
}

bool ServoSetLimits(float min_deg, float max_deg)
{
    if (min_deg < 0.0f || max_deg > 180.0f || min_deg >= max_deg) {
        return false;
    }

    g_min_deg = min_deg;
    g_max_deg = max_deg;

    /* 当前目标若越�? 夹回范围�?*/
    if (g_cmd_yaw < min_deg)   { g_cmd_yaw = min_deg; }
    if (g_cmd_yaw > max_deg)   { g_cmd_yaw = max_deg; }
    if (g_cmd_pitch < min_deg) { g_cmd_pitch = min_deg; }
    if (g_cmd_pitch > max_deg) { g_cmd_pitch = max_deg; }

    return true;
}

ServoStatus ServoGetStatus(void)
{
    ServoStatus st;

    st.yaw_deg   = g_cmd_yaw;
    st.pitch_deg = g_cmd_pitch;
    st.min_deg   = g_min_deg;
    st.max_deg   = g_max_deg;
    st.sweep     = g_sweep;
    st.enabled   = g_enabled;

    return st;
}

void ServoTestTask(void *argument)
{
    (void)argument;

    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(20);  /* 50Hz 更新 */

    float sweep_deg = 90.0f;
    int   dir = 1;
    uint32_t tick = 0;

    while (1) {
        if (g_sweep) {
            sweep_deg += kStepDeg * static_cast<float>(dir);

            if (sweep_deg >= g_max_deg) {
                sweep_deg = g_max_deg;
                dir = -1;
            } else if (sweep_deg <= g_min_deg) {
                sweep_deg = g_min_deg;
                dir = 1;
            }

            g_cmd_yaw   = sweep_deg;
            g_cmd_pitch = sweep_deg;
        }

        if (g_enabled) {
            (void)g_yaw.SetAngleDeg(g_cmd_yaw);
            (void)g_pitch.SetAngleDeg(g_cmd_pitch);
        }

        /* 2 秒打印一次状�?*/
        if ((tick++ % 100u) == 0u) {
            LOGF("[SERVO] y=%.1f p=%.1f sweep=%d en=%d\r\n",
                   static_cast<double>(g_cmd_yaw),
                   static_cast<double>(g_cmd_pitch),
                   g_sweep ? 1 : 0,
                   g_enabled ? 1 : 0);
        }

        vTaskDelayUntil(&last_wake, period);
    }
}
