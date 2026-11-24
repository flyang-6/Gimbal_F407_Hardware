#include "mahony.h"
#include <cmath>
#include <cstdint>
#include <cstring>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

MahonyFilter::MahonyFilter(float kp, float ki) : kp_(kp), ki_(ki) {
    // Initialize quaternion to identity
    q0 = 1.0f; q1 = 0.0f; q2 = 0.0f; q3 = 0.0f;
    exInt = 0.0f; eyInt = 0.0f; ezInt = 0.0f;
}

// Fast inverse square root (from original Mahony implementation)
// 原写法 *(long*)&y 违反严格别名规则(strict aliasing), -O2 下可能被优化坏,
// 改用 memcpy 按位复制, 语义等价且合法。
float MahonyFilter::invSqrt(float x) {
    float halfx = 0.5f * x;
    float y = x;
    int32_t i;
    std::memcpy(&i, &y, sizeof(i));
    i = 0x5f3759df - (i >> 1);
    std::memcpy(&y, &i, sizeof(y));
    y = y * (1.5f - (halfx * y * y));
    return y;
}

void MahonyFilter::Update(float gx, float gy, float gz, float ax, float ay, float az, float dt) {
    // 1. Convert gyro from deg/s to rad/s
    float gx_rad = gx * M_PI / 180.0f;
    float gy_rad = gy * M_PI / 180.0f;
    float gz_rad = gz * M_PI / 180.0f;

    float norm;
    float vx, vy, vz;
    float ex, ey, ez;

    // 2. Normalize accelerometer data
    norm = sqrt(ax * ax + ay * ay + az * az);
    if (norm == 0.0f) return;
    ax /= norm; ay /= norm; az /= norm;

    // 3. Estimated direction of gravity
    vx = 2 * (q1 * q3 - q0 * q2);
    vy = 2 * (q0 * q1 + q2 * q3);
    vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

    // 4. Error is sum of cross products between measured and estimated gravity
    ex = (ay * vz - az * vy);
    ey = (az * vx - ax * vz);
    ez = (ax * vy - ay * vx);

    // 5. Integral feedback
    if (ki_ > 0.0f) {
        exInt += ex * ki_ * dt;
        eyInt += ey * ki_ * dt;
        ezInt += ez * ki_ * dt;
    } else {
        exInt = 0; eyInt = 0; ezInt = 0;
    }

    // 6. Apply PI correction to gyro data
    gx_rad += kp_ * ex + exInt;
    gy_rad += kp_ * ey + eyInt;
    gz_rad += kp_ * ez + ezInt;

    // 7. Integrate quaternion rate
    //    注意: 四个微分方程必须同时用"积分前"的四元数, 否则 q0 被更新后
    //    又被当成旧值参与 q1/q2/q3 的计算, 会引入额外误差(静止时表现为缓慢漂移)。
    float halfT  = 0.5f * dt;
    float q0_old = q0, q1_old = q1, q2_old = q2, q3_old = q3;
    q0 += (-q1_old * gx_rad - q2_old * gy_rad - q3_old * gz_rad) * halfT;
    q1 += ( q0_old * gx_rad + q2_old * gz_rad - q3_old * gy_rad) * halfT;
    q2 += ( q0_old * gy_rad - q1_old * gz_rad + q3_old * gx_rad) * halfT;
    q3 += ( q0_old * gz_rad + q1_old * gy_rad - q2_old * gx_rad) * halfT;

    // 8. Normalize quaternion
    norm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= norm; q1 *= norm; q2 *= norm; q3 *= norm;
}

void MahonyFilter::QuaternionToEuler(float& roll, float& pitch, float& yaw) const {
    roll = atan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2)) * 180.0f / M_PI;
    pitch = asin(2 * (q0 * q2 - q3 * q1)) * 180.0f / M_PI;
    yaw = atan2(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 * q2 + q3 * q3)) * 180.0f / M_PI;
}

float MahonyFilter::GetRoll() const { float r, p, y; QuaternionToEuler(r, p, y); return r; }
float MahonyFilter::GetPitch() const { float r, p, y; QuaternionToEuler(r, p, y); return p; }
float MahonyFilter::GetYaw() const { float r, p, y; QuaternionToEuler(r, p, y); return y; }