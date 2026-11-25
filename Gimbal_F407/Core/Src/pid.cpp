/**
  ******************************************************************************
  * @file    pid.cpp
  * @brief   通用 PID
  *
  * 三个系数分别在做什么(答辩常问):
  *   Kp: 误差越大, 推得越狠。太大 -> 震荡/啸叫
  *   Ki: 消除稳态误差(比如舵机死区造成的残留偏差)。太大 -> 过冲、积分饱和
  *   Kd: 抑制变化速度, 相当于"阻尼"。太大 -> 放大噪声、舵机抖
  *
  * 抗积分饱和: 输出顶到限幅时, 不再继续累加积分项, 否则误差消失后
  * 积分还要很久才能吐回去(表现: 冲过目标再慢慢爬回来)。
  ******************************************************************************
  */

#include "pid.h"

void Pid::SetGains(float kp, float ki, float kd)
{
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
}

void Pid::SetOutputLimit(float limit)
{
    out_limit_ = (limit < 0.0f) ? -limit : limit;
}

void Pid::Reset(void)
{
    integral_ = 0.0f;
    prev_err_ = 0.0f;
    first_    = true;
}

float Pid::Update(float error, float dt)
{
    if (dt <= 0.0f) {
        return 0.0f;
    }

    /* 微分项: 第一次没有历史, 记 0, 避免启动瞬间的冲击 */
    float derivative = 0.0f;
    if (!first_) {
        derivative = (error - prev_err_) / dt;
    }
    prev_err_ = error;
    first_    = false;

    const float p_term = kp_ * error;

    /* 积分项 */
    integral_ += ki_ * error * dt;

    float out = p_term + integral_ + kd_ * derivative;

    /* 输出限幅 + 抗积分饱和 */
    if (out > out_limit_) {
        out = out_limit_;
        integral_ -= ki_ * error * dt;          /* 回退这次积分 */
    } else if (out < -out_limit_) {
        out = -out_limit_;
        integral_ -= ki_ * error * dt;
    }

    /* 积分本身也限幅, 防止长时间偏置把它喂爆 */
    if (integral_ > out_limit_) {
        integral_ = out_limit_;
    } else if (integral_ < -out_limit_) {
        integral_ = -out_limit_;
    }

    return out;
}
