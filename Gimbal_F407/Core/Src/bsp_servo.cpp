/**
  ******************************************************************************
  * @file    bsp_servo.cpp
  * @brief   BSP 层: SG90 舵机驱动 (TIM1 CH1/CH2, 50Hz)
  *
  * 时序: PSC=167 -> 1MHz(1计数=1us); ARR=19999 -> 20ms = 50Hz
  *       所以 CCR 的值就是脉宽微秒数: CCR=1500 -> 1.5ms 中位
  ******************************************************************************
  */

#include "bsp_servo.h"

extern "C" {
#include "tim.h"
}

namespace {

/* 物理安全范围: 任何情况下都不许超过, 否则舵机顶到机械限位堵转烧毁 */
constexpr std::uint16_t kPulseMinUs = 500;
constexpr std::uint16_t kPulseMidUs = 1500;
constexpr std::uint16_t kPulseMaxUs = 2500;

/* 角度映射: SG90 常见标定为 0~180 度对应 1000~2000us */
constexpr float         kAngleMinDeg = 0.0f;
constexpr float         kAngleMaxDeg = 180.0f;
constexpr std::uint16_t kAngleMinUs  = 1000;
constexpr std::uint16_t kAngleMaxUs  = 2000;

}  // namespace

Servo::Servo(Id id) : id_(id), pulse_us_(kPulseMidUs), started_(false) {}

std::uint32_t Servo::Channel() const
{
    return (id_ == Id::kYaw) ? TIM_CHANNEL_1 : TIM_CHANNEL_2;
}

bool Servo::Init()
{
    if (HAL_TIM_PWM_Start(&htim1, Channel()) != HAL_OK) {
        return false;
    }
    started_ = true;

    /* 上电先回中位, 避免舵机停在未知角度后被第一个指令猛然拉过去 */
    return SetPulseUs(kPulseMidUs);
}

bool Servo::SetPulseUs(std::uint16_t pulse_us)
{
    if (!started_) {
        return false;
    }
    if (pulse_us < kPulseMinUs || pulse_us > kPulseMaxUs) {
        return false;
    }

    __HAL_TIM_SET_COMPARE(&htim1, Channel(), pulse_us);
    pulse_us_ = pulse_us;
    return true;
}

bool Servo::SetAngleDeg(float deg)
{
    if (deg < kAngleMinDeg || deg > kAngleMaxDeg) {
        return false;
    }

    const float us = static_cast<float>(kAngleMinUs) +
                     static_cast<float>(kAngleMaxUs - kAngleMinUs) * (deg / kAngleMaxDeg);

    return SetPulseUs(static_cast<std::uint16_t>(us + 0.5f));
}

void Servo::Disable()
{
    if (!started_) {
        return;
    }
    (void)HAL_TIM_PWM_Stop(&htim1, Channel());
    started_ = false;
}