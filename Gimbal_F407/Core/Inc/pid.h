/**
  ******************************************************************************
  * @file    pid.h
  * @brief   通用 PID (带抗积分饱和 + 输出限幅)
  ******************************************************************************
  */
#ifndef PID_H
#define PID_H

class Pid {
public:
    Pid() = default;

    void SetGains(float kp, float ki, float kd);
    void SetOutputLimit(float limit);   /* 输出绝对值上限, 默认 30 */
    void Reset(void);

    /**
      * @param error 目标 - 测量
      * @param dt    采样间隔(秒)
      * @retval      控制量
      */
    float Update(float error, float dt);

private:
    float kp_ = 0.0f;
    float ki_ = 0.0f;
    float kd_ = 0.0f;

    float integral_  = 0.0f;
    float prev_err_  = 0.0f;
    float out_limit_ = 30.0f;
    bool  first_     = true;
};

#endif /* PID_H */
