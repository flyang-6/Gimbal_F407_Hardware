#pragma once
#include <cstdint>

// 1. Structure for IMU raw data
struct ImuData {
    float accel[3]; // x, y, z (g)
    float gyro[3];  // x, y, z (deg/s)
};

// 2. Pure virtual interface for IMU
class IIMU {
public:
    virtual ~IIMU() = default;
    virtual bool Init() = 0;
    virtual bool ReadRaw(ImuData& data) = 0;
    virtual void CalibrateGyro() = 0; 
};

// 3. Declaration of the concrete MPU6050 class
class MPU6050 : public IIMU {
public:
    bool Init() override;
    void CalibrateGyro() override;
    bool ReadRaw(ImuData& data) override;
    
private:
    float gyro_bias[3];
};