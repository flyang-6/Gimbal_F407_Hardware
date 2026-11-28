/**
  ******************************************************************************
  * @file    app_control.h
  * @brief   App 层: 控制任务 + PID 在线调参接口
  ******************************************************************************
  */
#ifndef APP_CONTROL_H
#define APP_CONTROL_H

#include "FreeRTOS.h"
#include "task.h"

struct PidInfo {
    bool  on;
    float kp;
    float ki;
    float kd;
    float target_yaw;
    float target_pitch;
};

/** 控制任务: 睡到 TIM6 节拍, 算一次控制, 再睡。 */
void ControlTask(void *argument);

/** 开/关闭环。开启前必须有有效姿态数据。 */
bool PidSetEnabled(bool on);

/** 设置 PID 系数(三个轴共用一组, 后面可拆成每轴一组)。 */
void PidSetGains(float kp, float ki, float kd);

/** 设置保持目标角度(IMU 角度域)。 */
bool PidSetTarget(float yaw_deg, float pitch_deg);

/** 读取当前 PID 状态。 */
PidInfo PidGetInfo(void);

/** 角速度阻尼系数(秒): out -= damp * gyro_z。0 = 关闭阻尼。 */
void  PidSetDamping(float damp);
float PidGetDamping(void);

/** 在线翻转某个轴的修正方向(is_yaw=true 翻 yaw, false 翻 pitch)。 */
void  PidFlipSign(bool is_yaw);
int8_t PidGetYawSign(void);
int8_t PidGetPitchSign(void);

/** 开/关 50Hz 波形数据流(给上位机画图用)。 */
void StreamSetEnabled(bool on);

bool StreamGetEnabled(void);

#endif /* APP_CONTROL_H */
