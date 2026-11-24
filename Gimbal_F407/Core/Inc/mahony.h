#pragma once

class MahonyFilter {
public:
    // Default kp and ki values
    MahonyFilter(float kp = 2.0f, float ki = 0.005f);
    ~MahonyFilter() = default;

    // Input: gyro in deg/s, accel in g, dt in seconds
    void Update(float gx, float gy, float gz, float ax, float ay, float az, float dt);

    // Get Euler angles in degrees
    float GetRoll() const;
    float GetPitch() const;
    float GetYaw() const;

    // Dynamic parameter tuning
    void SetKp(float kp) { kp_ = kp; }
    void SetKi(float ki) { ki_ = ki; }

private:
    float kp_, ki_;
    
    // Quaternion states
    float q0, q1, q2, q3; 
    // Integral error for PI correction
    float exInt, eyInt, ezInt;
    
    // Fast inverse square root
    float invSqrt(float x);
    
    // Convert quaternion to Euler angles
    void QuaternionToEuler(float& roll, float& pitch, float& yaw) const;
};