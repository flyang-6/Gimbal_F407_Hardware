#include "FreeRTOS.h"
#include "task.h"
#include "i_imu.h"
#include "mahony.h"
#include "app_attitude.h"
#include "bsp_i2c.h"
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

/* Mahony 滤波器做成文件级对象, 这样上位机/命令行能在线调它的加权系数 */
namespace {
MahonyFilter g_ahrs(1.0f, 0.0f);
volatile float g_ahrs_kp = 1.0f;
volatile float g_ahrs_ki = 0.0f;

}

void ImuSetFilterGains(float kp, float ki)
{
    g_ahrs_kp = kp;
    g_ahrs_ki = ki;
}

void ImuGetFilterGains(float *kp, float *ki)
{
    if (kp != nullptr) { *kp = g_ahrs_kp; }
    if (ki != nullptr) { *ki = g_ahrs_ki; }
}

bool ImuCalibrate(void)
{
    if (imu == nullptr) {
        return false;
    }

    imu->CalibrateGyro();
    return true;
}

void HardwareInit() {
    imu = new MPU6050(); // Instantiate the real hardware
    imu->Init();
}

void ImuTestTask(void *argument) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    // Run at 100Hz (10ms period)
    const TickType_t xFrequency = pdMS_TO_TICKS(10); 
    
    ImuData raw_data;
    uint32_t tick = 0;
    uint32_t fail_count = 0;
    uint32_t retry = 0;
    static bool imu_ready = false;

    g_ahrs.SetKp(g_ahrs_kp);
    g_ahrs.SetKi(g_ahrs_ki);

    while (1) {
        /* 自愈: 上电时 IMU 可能还没准备好(或 I2C 被拉死), 每 0.5s 重试初始化,
           一旦通了就自动校准并开始发布, 不需要重启整板。 */
        if (!imu_ready) {
            if ((retry++ % 50u) == 0u) {
                /* 先做一次总线恢复(I2C 可能卡在 BUSY/被从机拉死), 再尝试初始化 */
                (void)BspI2c_Recover();

                if (imu != nullptr && imu->Init()) {
                    imu_ready = true;
                    imu->CalibrateGyro();
                    LOGF("[IMU] ready, calibrated\r\n");
                }
            }
            vTaskDelayUntil(&xLastWakeTime, xFrequency);
            continue;
        }

        // 1. Read raw data (check for nullptr to prevent HardFault)
        if (imu != nullptr && imu->ReadRaw(raw_data)) {
            fail_count = 0;
            
            // 2. Update Mahony filter (dt = 0.01s)
            g_ahrs.Update(raw_data.gyro[0], raw_data.gyro[1], raw_data.gyro[2],
                        raw_data.accel[0], raw_data.accel[1], raw_data.accel[2], 0.01f);
            
            // 3. Get Euler angles
            float roll = g_ahrs.GetRoll();
            float pitch = g_ahrs.GetPitch();
            float yaw = g_ahrs.GetYaw();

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
                imu_ready = false;       /* 交给上面的自愈重试 */
                LOGF("[IMU] bus recovery\r\n");
            }
        }

        // 5. Strict periodic delay
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}