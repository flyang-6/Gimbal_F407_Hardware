/**
  ******************************************************************************
  * @file    app_servo_test.h
  * @brief   App 层: 舵机开环扫角测试
  ******************************************************************************
  */
#ifndef APP_SERVO_TEST_H
#define APP_SERVO_TEST_H

/** 初始化两个舵机(回中位)。返回 false 表示 PWM 启动失败。 */
bool ServoAppInit(void);

/** FreeRTOS 任务: 30 <-> 150 度慢速往返 */
void ServoTestTask(void *argument);

#endif /* APP_SERVO_TEST_H */