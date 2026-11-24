/**
  ******************************************************************************
  * @file    bsp_servo.h
  * @brief   BSP 层: SG90 类舵机 (50Hz PWM, 500~2500us 脉宽)
  ******************************************************************************
  */
#ifndef BSP_SERVO_H
#define BSP_SERVO_H

#include <cstdint>

class Servo {
public:
    enum class Id : std::uint8_t {
        kYaw   = 0,   /* TIM1_CH1 -> PE9  */
        kPitch = 1    /* TIM1_CH2 -> PE11 */
    };

    explicit Servo(Id id);

    /** 启动该通道 PWM 并回到中位(1500us)。失败返回 false。 */
    bool Init();

    /** 直接给脉宽, 单位 us。超出 500~2500us 会被拒绝并返回 false。 */
    bool SetPulseUs(std::uint16_t pulse_us);

    /** 给角度, 单位度。超出 0~180 会被拒绝并返回 false。 */
    bool SetAngleDeg(float deg);

    /** 停止 PWM, 舵机失去保持力矩(手可以推动)。 */
    void Disable();

    std::uint16_t GetPulseUs() const { return pulse_us_; }

private:
    std::uint32_t Channel() const;

    Id            id_;
    std::uint16_t pulse_us_;
    bool          started_;
};

#endif /* BSP_SERVO_H */