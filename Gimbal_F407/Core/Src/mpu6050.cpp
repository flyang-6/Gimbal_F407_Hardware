/**
  ******************************************************************************
  * @file    mpu6050.cpp
  * @brief   MPU6050/MPU6500 驱动 (挂在 IIMU 接口下)
  *
  * 分层: 本文件属于 Module/驱动层, 只调 BspI2c_xxx, 不直接调 HAL_I2C_xxx,
  *       所有失败都返回明确错误码, 由调用者决定怎么处理。
  ******************************************************************************
  */

#include "i_imu.h"

#include "bsp_i2c.h"
#include "log.h"
#include "main.h"

#include <cmath>

namespace {

constexpr uint8_t  kAddr     = 0x68;   /* AD0 接 GND */
constexpr uint32_t kTimeout  = 100;    /* ms */

/* MPU6050 / MPU6500 / MPU9250 / MPU9255 的 WHO_AM_I 都接受 */
bool id_is_supported(uint8_t id)
{
    return (id == 0x68u || id == 0x70u || id == 0x71u ||
            id == 0x73u || id == 0x98u);
}

}  // namespace

bool MPU6050::Init()
{
    uint8_t  id = 0;
    ErrCode  e  = BspI2c_ReadReg(kAddr, 0x75u, &id, 1, kTimeout);

    if (e != ERR_OK) {
        LOG_W("mpu6050: read WHO_AM_I failed (%s)", ErrStr(e));
        return false;
    }

    if (!id_is_supported(id)) {
        LOG_W("mpu6050: unexpected id 0x%02X", id);
        return false;
    }

    LOG_I("mpu6050 ok, id=0x%02X", id);

    const uint8_t wake     = 0x00;   /* 退出睡眠 */
    const uint8_t gyro_cfg = 0x08;   /* ±500 dps -> 65.5 LSB/(deg/s) */
    const uint8_t acc_cfg  = 0x00;   /* ±2 g -> 16384 LSB/g */

    if ((e = BspI2c_WriteReg(kAddr, 0x6Bu, &wake, 1, kTimeout)) != ERR_OK ||
        (e = BspI2c_WriteReg(kAddr, 0x1Bu, &gyro_cfg, 1, kTimeout)) != ERR_OK ||
        (e = BspI2c_WriteReg(kAddr, 0x1Cu, &acc_cfg, 1, kTimeout)) != ERR_OK) {
        LOG_E("mpu6050: config write failed (%s)", ErrStr(e));
        return false;
    }

    return true;
}

void MPU6050::CalibrateGyro()
{
    int32_t sum[3] = {0, 0, 0};
    uint8_t buf[6];
    uint32_t good = 0;

    for (int i = 0; i < 200; ++i) {
        if (BspI2c_ReadReg(kAddr, 0x43u, buf, 6, kTimeout) != ERR_OK) {
            HAL_Delay(2);
            continue;
        }

        sum[0] += (int16_t)((buf[0] << 8) | buf[1]);
        sum[1] += (int16_t)((buf[2] << 8) | buf[3]);
        sum[2] += (int16_t)((buf[4] << 8) | buf[5]);
        good++;

        HAL_Delay(2);
    }

    if (good < 20u) {
        LOG_W("mpu6050: gyro calibration skipped (only %lu samples)",
              (unsigned long)good);
        gyro_bias[0] = gyro_bias[1] = gyro_bias[2] = 0.0f;
        return;
    }

    gyro_bias[0] = ((float)sum[0] / (float)good) / 65.5f;
    gyro_bias[1] = ((float)sum[1] / (float)good) / 65.5f;
    gyro_bias[2] = ((float)sum[2] / (float)good) / 65.5f;
}

bool MPU6050::ReadRaw(ImuData &data)
{
    uint8_t buf[14];

    if (BspI2c_ReadReg(kAddr, 0x3Bu, buf, 14, kTimeout) != ERR_OK) {
        return false;
    }

    const int16_t ax = (int16_t)((buf[0] << 8) | buf[1]);
    const int16_t ay = (int16_t)((buf[2] << 8) | buf[3]);
    const int16_t az = (int16_t)((buf[4] << 8) | buf[5]);
    const int16_t gx = (int16_t)((buf[8] << 8) | buf[9]);
    const int16_t gy = (int16_t)((buf[10] << 8) | buf[11]);
    const int16_t gz = (int16_t)((buf[12] << 8) | buf[13]);

    data.accel[0] = (float)ax / 16384.0f;
    data.accel[1] = (float)ay / 16384.0f;
    data.accel[2] = (float)az / 16384.0f;

    data.gyro[0] = ((float)gx / 65.5f) - gyro_bias[0];
    data.gyro[1] = ((float)gy / 65.5f) - gyro_bias[1];
    data.gyro[2] = ((float)gz / 65.5f) - gyro_bias[2];

    return true;
}
