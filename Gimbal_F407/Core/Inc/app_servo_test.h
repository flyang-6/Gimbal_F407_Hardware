/**
  ******************************************************************************
  * @file    app_servo_test.h
  * @brief   App 层: 舵机管理 (扫角测试 + 命令控制)
  *
  * 设计: 命令层(串口/以后蓝牙)只写"目标角度", 舵机任务按 50Hz 把目标角度
  *       写到 PWM。这样无论谁下命令, 输出时序都是稳定的 50Hz。
  ******************************************************************************
  */
#ifndef APP_SERVO_TEST_H
#define APP_SERVO_TEST_H

/** 当前舵机状态 */
struct ServoStatus {
    float yaw_deg;
    float pitch_deg;
    float min_deg;      /* 软限位下限 */
    float max_deg;      /* 软限位上限 */
    bool  sweep;        /* 是否在自动扫角 */
    bool  enabled;      /* 是否在输出(失能 = 松力, 手可推) */
};

/** 初始化两个舵机(回中位)。返回 false 表示 PWM 启动失败。 */
bool ServoAppInit(void);

/** 舵机任务: 50Hz 把目标角度写到 PWM。 */
void ServoTestTask(void *argument);

/** 设置双轴目标角度(度)。超出软限位返回 false 且不生效。 */
bool ServoSetAngle(float yaw_deg, float pitch_deg);

/** 只设 yaw(度), 不动 pitch。闭环用这个, 免得干扰另一轴。 */
bool ServoSetYawDeg(float yaw_deg);

/** 读当前 yaw 指令(度)。 */
float ServoGetYawDeg(void);

/** 开/关自动扫角。任何 SetAngle 调用都会自动关闭扫角。 */
void ServoSetSweep(bool on);

/** 使能/失能输出。失能后舵机松力。 */
bool ServoSetEnabled(bool on);

/** 设置软限位(度), 默认 30~150。 */
bool ServoSetLimits(float min_deg, float max_deg);

/** 读取当前状态。 */
ServoStatus ServoGetStatus(void);

#endif /* APP_SERVO_TEST_H */
