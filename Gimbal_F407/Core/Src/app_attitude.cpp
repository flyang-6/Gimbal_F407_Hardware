/**
  ******************************************************************************
  * @file    app_attitude.cpp
  * @brief   App 层: 姿态数据共享
  ******************************************************************************
  */

#include "app_attitude.h"

namespace {

volatile float g_roll;
volatile float g_pitch;
volatile float g_yaw;
volatile float g_gx;
volatile float g_gy;
volatile float g_gz;
volatile bool  g_valid;

}  // namespace

void AttitudePublish(float roll, float pitch, float yaw,
                     float gx, float gy, float gz)
{
    /* 单字段 32 位写入在 Cortex-M4 上是原子的, 不需要关中断;
       控制任务偶尔读到"半新半旧"的一帧, 对 200Hz 闭环没有影响 */
    g_roll  = roll;
    g_pitch = pitch;
    g_yaw   = yaw;
    g_gx    = gx;
    g_gy    = gy;
    g_gz    = gz;
    g_valid = true;
}

Attitude AttitudeGet(void)
{
    Attitude a;

    a.roll   = g_roll;
    a.pitch  = g_pitch;
    a.yaw    = g_yaw;
    a.gyro_x = g_gx;
    a.gyro_y = g_gy;
    a.gyro_z = g_gz;
    a.valid  = g_valid;

    return a;
}
