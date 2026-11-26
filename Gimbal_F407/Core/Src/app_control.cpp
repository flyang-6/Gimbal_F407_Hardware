/**
  ******************************************************************************
  * @file    app_control.cpp
  * @brief   App 层: 200Hz 控制任务 + 姿态闭环
  *
  * 控制结构(为什么这样):
  *   SG90 内部已经有位置环, 我们做的是"外环"——用 IMU 测到的姿态误差,
  *   去修正给舵机的角度指令:
  *
  *       目标角度 ──►(+)──► PID ──►(+)──► 舵机角度指令
  *                    ▲-                          │
  *                    │                           ▼
  *                 姿态角 ◄──── IMU ◄──── 机械结构转动
  *
  *   即: servo_cmd = target + PID(target - measured)
  *   这是最直观的单环方案; 后面加陀螺阻尼就是在外环里叠加角速度反馈。
  *
  * 安全保护:
  *   误差超过 45 度 -> 判定失控(接线反了/传感器没装好), 立刻退出闭环。
  ******************************************************************************
  */

#include "app_control.h"

#include "app_attitude.h"
#include "app_servo_test.h"
#include "bsp_tick.h"
#include "pid.h"

extern "C" {
#include "main.h"
}

#include <cmath>
#include <cstdio>
#include "bsp_log.h"

namespace {

constexpr float kDt        = 0.005f;   /* 200Hz -> 5ms */
constexpr float kErrLimit  = 45.0f;    /* 误差保护阈值(度) */
constexpr float kOutLimit  = 30.0f;    /* PID 输出限幅(度) */

uint32_t s_sat_ticks = 0u;

Pid  s_pid_yaw;
Pid  s_pid_pitch;

volatile bool  s_pid_on      = false;
volatile bool  s_target_captured = false;  /* 是否已把上电姿态记为目标 */
volatile float s_target_yaw   = 0.0f;
volatile float s_target_pitch = 0.0f;

float s_kp = 0.8f;
float s_ki = 0.0f;
float s_kd = 0.0f;
float s_damp = 0.0f;   /* 角速度阻尼系数(秒) */

volatile bool s_stream_on = false;
uint32_t s_stream_tick = 0u;

uint32_t s_print_tick = 0u;

uint32_t s_cycles_per_us = 168u;

void EnableDwtCounter(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    s_cycles_per_us = SystemCoreClock / 1000000u;
    if (s_cycles_per_us == 0u) {
        s_cycles_per_us = 1u;
    }
}

/**
  * @brief  一次控制计算 (200Hz 调用)。
  */
void ControlStep(void)
{
    const Attitude att = AttitudeGet();

    if (!att.valid) {
        return;   /* 还没收到 IMU 数据, 先不动 */
    }

    /* 传感器失效保护: 数据超过 100ms 没更新 -> 认为传感器掉线,
       立刻停止修正(否则会拿着过期姿态一直推舵机)。 */
    if ((HAL_GetTick() - att.tick) > 100u) {
        if (s_pid_on) {
            s_pid_on = false;
            LOGF("[YAW] imu data stale -> loop off\r\n");
        }
        return;
    }

    /* 上电第一次拿到有效姿态: 把当前 yaw 记成目标。
       这样上电时舵机不会因为"目标是 0 度"而猛转一下。 */
    if (!s_target_captured) {
        s_target_yaw      = att.yaw;
        s_target_pitch    = att.pitch;
        s_target_captured = true;
        s_pid_on          = true;
        ServoSetSweep(false);

        LOGF("[YAW] target captured: tgt=%.2f\r\n",
               static_cast<double>(s_target_yaw));
    }

    if (!s_pid_on) {
        return;
    }

    const float err = s_target_yaw - att.yaw;

    /* 安全: 误差过大说明符号反了/装反了, 立刻退出, 别一路顶到限位 */
    if (std::fabs(err) > kErrLimit) {
        s_pid_on = false;
        LOGF("[YAW] safety stop: err=%.1f\r\n", static_cast<double>(err));
        return;
    }

    float out = s_pid_yaw.Update(err, kDt);

    /* 附加2: 角速度阻尼(内环思想)。
       gyro_z 是绕竖轴的角速度(度/秒), 乘一个阻尼系数当作"反向力矩":
       转得越快, 反向修正越大, 等效于给系统加阻尼, 抑制过冲和震荡。 */
    out -= s_damp * att.gyro_z;

    const float cmd_lim = kOutLimit;
    if (out > cmd_lim)  { out = cmd_lim; }
    if (out < -cmd_lim) { out = -cmd_lim; }

    /* 舵机中位是 90 度。
       实测: 舵机角度增大 -> IMU 的 yaw 变小(更负), 所以修正量要取负号,
       否则形成正反馈, 误差越修越大。 */
    float cmd = 90.0f - out;

    const ServoStatus lim = ServoGetStatus();
    if (cmd < lim.min_deg) { cmd = lim.min_deg; }
    if (cmd > lim.max_deg) { cmd = lim.max_deg; }

    /* 输出饱和检测: 持续顶到限幅说明"怎么推都不够",
       机械卡死/舵盘打滑/装反都会这样。继续推只会烧舵机, 所以直接退出。 */
    if (std::fabs(out) >= (kOutLimit - 0.5f)) {
        if (++s_sat_ticks > 400u) {   /* 400 * 5ms = 2s */
            s_pid_on = false;
            s_sat_ticks = 0u;
            LOGF("[YAW] out saturated 2s -> mechanical fault, loop off\r\n");
        }
    } else {
        s_sat_ticks = 0u;
    }

    (void)ServoSetYawDeg(cmd);

    /* 波形数据流: 200Hz 里每 4 拍打一行 = 50Hz
       格式: S,n,tgt,meas,out,cmd,roll,pitch */
    if (s_stream_on && ((s_stream_tick++ % 4u) == 0u)) {
        LOGF("S,%lu,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\r\n",
             (unsigned long)(s_stream_tick / 4u),
             static_cast<double>(s_target_yaw),
             static_cast<double>(att.yaw),
             static_cast<double>(out),
             static_cast<double>(cmd),
             static_cast<double>(att.roll),
             static_cast<double>(att.pitch));
    }

    /* 200Hz 下每 200 拍 = 1 秒打印一次 */
    if ((s_print_tick++ % 200u) == 0u) {
        LOGF("[YAW] tgt=%.2f meas=%.2f err=%.2f out=%.2f cmd=%.1f\r\n",
               static_cast<double>(s_target_yaw),
               static_cast<double>(att.yaw),
               static_cast<double>(err),
               static_cast<double>(out),
               static_cast<double>(cmd));
    }
}

}  // namespace

bool PidSetEnabled(bool on)
{
    if (on) {
        const Attitude att = AttitudeGet();

        if (!att.valid) {
            return false;   /* 没有姿态数据, 不能闭环 */
        }

        ServoSetSweep(false);   /* 闭环接管, 停掉自动扫角 */
        s_pid_yaw.Reset();
        s_pid_pitch.Reset();

        /* 重新捕获目标: "从现在这个姿态开始保持"。
           否则失控保护触发后, 只要没转回旧目标就永远开不起来。 */
        s_target_captured = false;
    }

    s_pid_on = on;
    return true;
}

void PidSetGains(float kp, float ki, float kd)
{
    s_kp = kp;
    s_ki = ki;
    s_kd = kd;

    s_pid_yaw.SetGains(kp, ki, kd);
    s_pid_pitch.SetGains(kp, ki, kd);
}

bool PidSetTarget(float yaw_deg, float pitch_deg)
{
    const ServoStatus lim = ServoGetStatus();

    if (yaw_deg < lim.min_deg || yaw_deg > lim.max_deg ||
        pitch_deg < lim.min_deg || pitch_deg > lim.max_deg) {
        return false;
    }

    s_target_yaw   = yaw_deg;
    s_target_pitch = pitch_deg;
    return true;
}

void  PidSetDamping(float damp) { s_damp = damp; }
float PidGetDamping(void)       { return s_damp; }

void StreamSetEnabled(bool on){
    s_stream_on   = on;
    s_stream_tick = 0u;
}

bool StreamGetEnabled(void)
{
    return s_stream_on;
}

PidInfo PidGetInfo(void){
    PidInfo info;

    info.on           = s_pid_on;
    info.kp           = s_kp;
    info.ki           = s_ki;
    info.kd           = s_kd;
    info.target_yaw   = s_target_yaw;
    info.target_pitch = s_target_pitch;

    return info;
}

void ControlTask(void *argument)
{
    (void)argument;

    /* 调度器已经跑起来了, 这里创建互斥量才安全。
       绝不能在 main() 里创建: 调度器启动前 uxCriticalNesting 初值是
       0xAAAAAAAA, 临界区退出不会清 BASEPRI, 中断会被永久屏蔽,
       SysTick 进不来, HAL_Delay 直接死等。 */
    BspUart_InitMutex();

    EnableDwtCounter();

    /* 把默认参数推进 PID 对象(限幅 ±30 度) */
    s_pid_yaw.SetOutputLimit(30.0f);
    s_pid_pitch.SetOutputLimit(30.0f);
    s_pid_yaw.SetGains(s_kp, s_ki, s_kd);
    s_pid_pitch.SetGains(s_kp, s_ki, s_kd);

    /* 在任务里启动节拍: 调度器已经跑起来了, 中断里的通知才安全 */
    BspTick_Init(xTaskGetCurrentTaskHandle());

    uint32_t last = DWT->CYCCNT;
    uint32_t window_start = HAL_GetTick();

    uint32_t ticks       = 0u;
    uint32_t max_gap_us  = 0u;
    uint32_t sum_gap_us  = 0u;

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        const uint32_t now = DWT->CYCCNT;
        const uint32_t gap_us = (now - last) / s_cycles_per_us;
        last = now;

        if (ticks > 0u) {
            sum_gap_us += gap_us;
            if (gap_us > max_gap_us) {
                max_gap_us = gap_us;
            }
        }
        ticks++;

        ControlStep();

        const uint32_t elapsed_ms = HAL_GetTick() - window_start;

        if (elapsed_ms >= 1000u) {
            const float hz = static_cast<float>(ticks) * 1000.0f /
                             static_cast<float>(elapsed_ms);
            const uint32_t avg = (ticks > 0u) ? (sum_gap_us / ticks) : 0u;

            LOGF("[CTRL] hz=%.1f gap_avg=%uus gap_max=%uus pid=%d\r\n",
                   static_cast<double>(hz),
                   static_cast<unsigned>(avg),
                   static_cast<unsigned>(max_gap_us),
                   s_pid_on ? 1 : 0);

            ticks      = 0u;
            sum_gap_us = 0u;
            max_gap_us = 0u;
            window_start = HAL_GetTick();
        }
    }
}
