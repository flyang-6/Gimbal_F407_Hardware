#include "FreeRTOS.h"
#include "task.h"
#include "i_imu.h"
#include "mahony.h"
#include <cstdio>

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

    while (1) {
        // 1. Read raw data (check for nullptr to prevent HardFault)
        if (imu != nullptr && imu->ReadRaw(raw_data)) {
            
            // 2. Update Mahony filter (dt = 0.01s)
            ahrs.Update(raw_data.gyro[0], raw_data.gyro[1], raw_data.gyro[2],
                        raw_data.accel[0], raw_data.accel[1], raw_data.accel[2], 0.01f);
            
            // 3. Get Euler angles
            float roll = ahrs.GetRoll();
            float pitch = ahrs.GetPitch();
            float yaw = ahrs.GetYaw();

            // 4. Print to serial port
            printf("Roll: %.2f, Pitch: %.2f, Yaw: %.2f\r\n", roll, pitch, yaw);
        }

        // 5. Strict periodic delay
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}