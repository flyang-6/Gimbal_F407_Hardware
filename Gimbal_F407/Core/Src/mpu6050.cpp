#include "i_imu.h"
extern "C" {
    #include "i2c.h"
}
#include <cstdio>

// Implementation of MPU6050::Init
bool MPU6050::Init() {
    uint8_t check = 0;
    uint8_t data;

    // Check device ID (Register 0x75)
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c1, 0x68 << 1, 0x75, 1, &check, 1, 100);
    printf("[IMU] hal=%d id=0x%02X\r\n", (int)st, (unsigned)check);
    if (st != HAL_OK ||
        (check != 0x68 &&   /* MPU6050 */
         check != 0x70 &&   /* MPU6500 */
         check != 0x71 &&   /* MPU9250 */
         check != 0x73 &&   /* MPU9255 */
         check != 0x98)) {  /* MPU6500 (alt) */
        /* 调试用: 扫一遍 7 位地址, 把所有 ACK 的地址打出来 */
        for (uint16_t a = 0x08; a < 0x78; ++a) {
            if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(a << 1), 2, 5) == HAL_OK) {
                printf("[I2C] ack 0x%02X\r\n", (unsigned)a);
            }
        }
        return false; // Init failed
    }
    
    // Wake up MPU6050 (Register 0x6B)
    data = 0x00;
    HAL_I2C_Mem_Write(&hi2c1, 0x68 << 1, 0x6B, 1, &data, 1, 100);
    
    // Set Gyro range to +/- 500 deg/s (Register 0x1B)
    data = 0x08;
    HAL_I2C_Mem_Write(&hi2c1, 0x68 << 1, 0x1B, 1, &data, 1, 100);
    
    // Set Accel range to +/- 2g (Register 0x1C)
    data = 0x00;
    HAL_I2C_Mem_Write(&hi2c1, 0x68 << 1, 0x1C, 1, &data, 1, 100);
    
    return true;
}

// Implementation of MPU6050::CalibrateGyro
void MPU6050::CalibrateGyro() {
    int32_t sum[3] = {0, 0, 0};
    uint8_t buf[6];
    
    // Sample 200 times to get average bias
    for(int i = 0; i < 200; i++) {
        HAL_I2C_Mem_Read(&hi2c1, 0x68 << 1, 0x43, 1, buf, 6, 100);
        int16_t raw_gx = (buf[0] << 8) | buf[1];
        int16_t raw_gy = (buf[2] << 8) | buf[3];
        int16_t raw_gz = (buf[4] << 8) | buf[5];
        
        sum[0] += raw_gx;
        sum[1] += raw_gy;
        sum[2] += raw_gz;
        
        HAL_Delay(5);
    }
    
    // 65.5 LSB/(deg/s) for 500 deg/s range
    gyro_bias[0] = (sum[0] / 200.0f) / 65.5f;
    gyro_bias[1] = (sum[1] / 200.0f) / 65.5f;
    gyro_bias[2] = (sum[2] / 200.0f) / 65.5f;
}

// Implementation of MPU6050::ReadRaw
bool MPU6050::ReadRaw(ImuData& data) {
    uint8_t buf[14];
    // Read 14 bytes starting from Register 0x3B (Accel_XOUT_H)
    if (HAL_I2C_Mem_Read(&hi2c1, 0x68 << 1, 0x3B, 1, buf, 14, 100) != HAL_OK) {
        return false;
    }
    
    int16_t raw_ax = (buf[0] << 8) | buf[1];
    int16_t raw_ay = (buf[2] << 8) | buf[3];
    int16_t raw_az = (buf[4] << 8) | buf[5];
    
    // Skip temperature (buf[6], buf[7])
    
    int16_t raw_gx = (buf[8] << 8) | buf[9];
    int16_t raw_gy = (buf[10] << 8) | buf[11];
    int16_t raw_gz = (buf[12] << 8) | buf[13];

    // Convert to physical units (Accel: 16384 LSB/g)
    data.accel[0] = raw_ax / 16384.0f;
    data.accel[1] = raw_ay / 16384.0f;
    data.accel[2] = raw_az / 16384.0f;
    
    // Gyro: subtract bias
    data.gyro[0] = (raw_gx / 65.5f) - gyro_bias[0];
    data.gyro[1] = (raw_gy / 65.5f) - gyro_bias[1];
    data.gyro[2] = (raw_gz / 65.5f) - gyro_bias[2];
    
    return true;
}