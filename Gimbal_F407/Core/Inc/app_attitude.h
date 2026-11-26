/**
  ******************************************************************************
  * @file    app_attitude.h
  * @brief   App 层: 姿态数据共享 (IMU 任务写, 控制任务读)
  *
  * 为什么单独一个模块:
  *   IMU 任务 100Hz 算完姿态, 控制任务 200Hz 要用。两者不能直接互相 include,
  *   需要一个"黑板"(共享数据)隔开, 以后换传感器只改发布方。
  ******************************************************************************
  */
#ifndef APP_ATTITUDE_H
#define APP_ATTITUDE_H

#include <cstdint>

struct Attitude {
    float roll;      /* 度 */
    float pitch;     /* 度 */
    float yaw;       /* 度 */
    float gyro_x;    /* 度/秒 */
    float gyro_y;
    float gyro_z;
    uint32_t tick;   /* 发布时间(HAL_GetTick), 用于判断数据是否过期 */
    bool  valid;     /* 收到过至少一帧有效数据 */
};

void AttitudePublish(float roll, float pitch, float yaw,
                     float gx, float gy, float gz);

Attitude AttitudeGet(void);

#endif /* APP_ATTITUDE_H */
