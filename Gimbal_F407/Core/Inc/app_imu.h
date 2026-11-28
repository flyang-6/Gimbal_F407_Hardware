/**
  ******************************************************************************
  * @file    app_imu.h
  * @brief   App 层: IMU 采集任务 + 滤波参数在线调整
  ******************************************************************************
  */
#ifndef APP_IMU_H
#define APP_IMU_H

/** IMU 采集任务 (100Hz): 读 MPU6050 -> Mahony -> 发布姿态 -> 打印 */
void ImuTestTask(void *argument);

/** 在线调整 Mahony 滤波器的加权系数 (kp: 加速度计权重, ki: 积分权重) */
void ImuSetFilterGains(float kp, float ki);

/** 读回当前系数 */
void ImuGetFilterGains(float *kp, float *ki);

/** 重新做陀螺零偏校准。必须在静止状态下调用。返回 false 表示没采样到足够数据。 */
bool ImuCalibrate(void);

#endif /* APP_IMU_H */
