/**
  ******************************************************************************
  * @file    bsp_i2c.c
  * @brief   BSP 层: I2C 统一接口
  ******************************************************************************
  */

#include "bsp_i2c.h"

#include "i2c.h"
#include "main.h"

/* HAL 状态 -> 统一错误码 */
static ErrCode to_err(HAL_StatusTypeDef st)
{
    switch (st) {
    case HAL_OK:      return ERR_OK;
    case HAL_TIMEOUT: return ERR_TIMEOUT;
    case HAL_BUSY:    return ERR_STATE;
    case HAL_ERROR:   return ERR_IO;      /* 含 NACK: 从机没应答 */
    default:          return ERR_IO;
    }
}

ErrCode BspI2c_Init(void)
{
    /* CubeMX 已在 MX_I2C1_Init 里初始化, 这里只确认句柄有效 */
    if (hi2c1.Instance == 0) {
        return ERR_STATE;
    }
    return ERR_OK;
}

ErrCode BspI2c_IsReady(uint8_t addr7, uint32_t trials, uint32_t timeout_ms)
{
    if (addr7 > 0x7Fu) {
        return ERR_PARAM;
    }

    const HAL_StatusTypeDef st = HAL_I2C_IsDeviceReady(
        &hi2c1, (uint16_t)(addr7 << 1), trials, timeout_ms);

    /* 无应答对"探测"来说是有意义的结论, 归成 NODEV 便于上层区分 */
    if (st == HAL_ERROR) {
        return ERR_NODEV;
    }
    return to_err(st);
}

ErrCode BspI2c_ReadReg(uint8_t addr7, uint8_t reg,
                       uint8_t *buf, uint16_t len, uint32_t timeout_ms)
{
    if (buf == 0 || len == 0u) {
        return ERR_PARAM;
    }

    return to_err(HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(addr7 << 1), reg,
                                   I2C_MEMADD_SIZE_8BIT, buf, len, timeout_ms));
}

ErrCode BspI2c_WriteReg(uint8_t addr7, uint8_t reg,
                        const uint8_t *buf, uint16_t len, uint32_t timeout_ms)
{
    if (buf == 0 || len == 0u) {
        return ERR_PARAM;
    }

    return to_err(HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(addr7 << 1), reg,
                                    I2C_MEMADD_SIZE_8BIT,
                                    (uint8_t *)buf, len, timeout_ms));
}

ErrCode BspI2c_Recover(void)
{
    GPIO_InitTypeDef g = {0};

    (void)HAL_I2C_DeInit(&hi2c1);

    __HAL_RCC_GPIOB_CLK_ENABLE();
    g.Pin   = GPIO_PIN_6 | GPIO_PIN_7;
    g.Mode  = GPIO_MODE_OUTPUT_OD;
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);

    for (int i = 0; i < 9; ++i) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        HAL_Delay(1);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        HAL_Delay(1);
    }

    /* STOP: SCL 高时 SDA 由低变高 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
    HAL_Delay(1);

    MX_I2C1_Init();
    return ERR_OK;
}
