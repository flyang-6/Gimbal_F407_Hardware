/**
  ******************************************************************************
  * @file    app_servo_test.cpp
  * @brief   App 层: 舵机开环扫角测试 (不接 IMU, 只看舵机动得对不对)
  ******************************************************************************
  */

#include "app_servo_test.h"

#include "bsp_servo.h"

#include "FreeRTOS.h"
#include "task.h"

#include <cstdio>

namespace {

Servo g_yaw(Servo::Id::kYaw);
Servo g_pitch(Servo::Id::kPitch);

constexpr float kSweepMinDeg = 30.0f;   /* 先不给到 0/180, 留机械余量 */
constexpr float kSweepMaxDeg = 150.0f;
constexpr float kStepDeg     = 0.6f;    /* 20ms 走 0.6 度 = 30 度/秒 */
constexpr float kStartDeg    = 90.0f;

}  // namespace

bool ServoAppInit(void)
{
    bool ok = true;

    ok = g_yaw.Init() && ok;
    ok = g_pitch.Init() && ok;

    return ok;
}

void ServoTestTask(void *argument)
{
    (void)argument;

    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(20);  /* 50Hz 更新 */

    float deg = kStartDeg;
    int   dir = 1;
    std::uint32_t tick = 0;

    while (1) {
        deg += kStepDeg * static_cast<float>(dir);

        if (deg >= kSweepMaxDeg) {
            deg = kSweepMaxDeg;
            dir = -1;
        } else if (deg <= kSweepMinDeg) {
            deg = kSweepMinDeg;
            dir = 1;
        }

        (void)g_yaw.SetAngleDeg(deg);
        (void)g_pitch.SetAngleDeg(deg);

        /* 1 秒打印一次, 不刷屏 */
        if ((tick++ % 50u) == 0u) {
            printf("servo deg=%.1f pulse=%uus\r\n",
                   static_cast<double>(deg),
                   static_cast<unsigned>(g_yaw.GetPulseUs()));
        }

        vTaskDelayUntil(&last_wake, period);
    }
}