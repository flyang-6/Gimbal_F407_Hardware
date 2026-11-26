/**
  ******************************************************************************
  * @file    bsp_i2c.h
  * @brief   BSP 层: I2C 统一接口 (任务一要求"至少封装 UART/USART、CAN、I2C")
  *
  * 设计要点:
  *   - 所有函数返回 ErrCode, 不允许静默失败
  *   - 上层(驱动/模块)不再直接调 HAL_I2C_xxx
  *   - 提供总线恢复, 处理从机把 SDA 拉死的情况
  ******************************************************************************
  */
#ifndef BSP_I2C_H
#define BSP_I2C_H

#include <stdint.h>

#include "err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化(当前用 CubeMX 生成的 MX_I2C1_Init, 这里只做状态检查) */
ErrCode BspI2c_Init(void);

/** 探测 7 位地址是否有应答 */
ErrCode BspI2c_IsReady(uint8_t addr7, uint32_t trials, uint32_t timeout_ms);

/** 读寄存器: 先写寄存器地址, 再读 len 字节 */
ErrCode BspI2c_ReadReg(uint8_t addr7, uint8_t reg,
                       uint8_t *buf, uint16_t len, uint32_t timeout_ms);

/** 写寄存器 */
ErrCode BspI2c_WriteReg(uint8_t addr7, uint8_t reg,
                        const uint8_t *buf, uint16_t len, uint32_t timeout_ms);

/** 总线恢复: 9 个时钟脉冲 + STOP, 用于从机拉死 SDA */
ErrCode BspI2c_Recover(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_I2C_H */
