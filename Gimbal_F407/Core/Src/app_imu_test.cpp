#include "FreeRTOS.h"
#include "task.h"
#include "i_imu.h"
#include "mahony.h"
#include "app_attitude.h"
#include <cstdio>
#include "bsp_log.h"

// Include HAL headers inside extern "C" for C++ compatibility
extern "C" {
    #include "i2c.h"
}

// Forward declaration of the hardware class
class MPU6050; 

// Define the global pointer exactly once here
IIMU* imu = nullptr; 

void HardwareInit() {
    imu = new MPU6050(); // Instantiate the real hardware
    imu->Init();
}

void ImuTestTask(void *argument) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    // Run at 100Hz (10ms period)
    const TickType_t xFrequency = pdMS_TO_TICKS(10); 
    
    ImuData raw_data;
    MahonyFilter ahrs(1.0f, 0.0f); // Pure P control for initial test
    uint32_t tick = 0;
    uint32_t fail_count = 0;

    while (1) {
        // 1. Read raw data (check for nullptr to prevent HardFault)
        if (imu != nullptr && imu->ReadRaw(raw_data)) {
            fail_count = 0;
            
            // 2. Update Mahony filter (dt = 0.01s)
            ahrs.Update(raw_data.gyro[0], raw_data.gyro[1], raw_data.gyro[2],
                        raw_data.accel[0], raw_data.accel[1], raw_data.accel[2], 0.01f);
            
            // 3. Get Euler angles
            float roll = ahrs.GetRoll();
            float pitch = ahrs.GetPitch();
            float yaw = ahrs.GetYaw();

            // 4. 发布给控制任务(200Hz 读), 与打印完全解耦
            AttitudePublish(roll, pitch, yaw,
                            raw_data.gyro[0], raw_data.gyro[1], raw_data.gyro[2]);

            // 5. 10Hz 打印足够看趋势; 100Hz 会把串口刷爆、也看不清
            if ((tick++ % 10u) == 0u) {
                LOGF("R:%.2f P:%.2f Y:%.2f\r\n",
                       static_cast<double>(roll),
                       static_cast<double>(pitch),
                       static_cast<double>(yaw));
            }
        } else {
            /* 连续读失败 = I2C 总线可能被从机拉死(SDA 一直低)。
               重新初始化外设能把总线恢复, 不用重启整板。 */
            if (++fail_count >= 20u) {   /* 20 * 10ms = 200ms */
                fail_count = 0;
                (void)MX_I2C1_Init();
                LOGF("[IMU] i2c bus recovery\r\n");
            }
        }

        // 5. Strict periodic delay
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}