/**
  ******************************************************************************
  * @file    app_console.cpp
  * @brief   App 层: 串口命令行
  *
  * 为什么先做这个:
  *   硬件还没装完, 但用键盘就能让舵机去任何角度、改限位、看状态,
  *   后面蓝牙只是把这个入口换成"从 HC-05 收命令", 解析逻辑完全复用。
  *
  * 命令:
  *   ?            帮助
  *   s            状态
  *   y <deg>      设置 yaw 角度
  *   p <deg>      设置 pitch 角度
  *   a <y> <p>    两轴一起设
  *   c            两轴回中(90)
  *   sw           开/关自动扫角
  *   on / off     使能 / 失能输出(失能=松力)
  *   l <min> <max> 设置软限位
  ******************************************************************************
  */

#include "app_console.h"

#include "app_servo_test.h"
#include "app_control.h"
#include "app_imu.h"
#include "bsp_uart.h"
#include "bsp_bt.h"
#include "bsp_i2c.h"

extern "C" {
#include "i2c.h"
}
#include "bsp_log.h"

#include "FreeRTOS.h"
#include "task.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

constexpr size_t kLineMax = 64u;

void print_help(void)
{
    LOGF("\r\n---- gimbal console ----\r\n");
    LOGF("  ?            帮助\r\n");
    LOGF("  s            状态\r\n");
    LOGF("  y <deg>      yaw 角度   例: y 120\r\n");
    LOGF("  p <deg>      pitch 角度 例: p 45\r\n");
    LOGF("  a <y> <p>    两轴一起设 例: a 90 120\r\n");
    LOGF("  c            回中 90/90\r\n");
    LOGF("  sw           开/关自动扫角\r\n");
    LOGF("  on/off       使能/失能(松力)\r\n");
    LOGF("  l <min> <max> 软限位 例: l 20 160\r\n");
    LOGF("  t <yaw> <pitch> 闭环目标角 例: t 90 100\r\n");
    LOGF("  pid on/off   开/关姿态闭环\r\n");
    LOGF("  k <kp> <ki> <kd> 设 PID 系数 例: k 2.0 0.05 0.3\r\n");
    LOGF("  pi           看 PID 状态\r\n");
    LOGF("  i2c          扫描 I2C 总线(0x68/0x69/0x70)\r\n");
    LOGF("  imu          读 WHO_AM_I, 看芯片 ID\r\n");
    LOGF("  rec          I2C 总线恢复(SDA 被拉死时用)\r\n");
    LOGF("  stream on/off 50Hz 波形数据流(上位机用)\r\n");
    LOGF("  mk <kp> <ki>  调 Mahony 加权系数\r\n");
    LOGF("  mi            读回 Mahony 系数\r\n");
    LOGF("  d <damping>   角速度阻尼系数 例: d 0.05\r\n");
    LOGF("  cal           重新校准陀螺零偏(需静止)\r\n");
    LOGF("  sign y|p      翻转某轴的修正方向\r\n");
    LOGF("------------------------\r\n");
}

void print_status(void)
{
    const ServoStatus st = ServoGetStatus();

    LOGF("[STATUS] yaw=%.1f pitch=%.1f lim=%.0f~%.0f sweep=%d en=%d\r\n",
           static_cast<double>(st.yaw_deg),
           static_cast<double>(st.pitch_deg),
           static_cast<double>(st.min_deg),
           static_cast<double>(st.max_deg),
           st.sweep ? 1 : 0,
           st.enabled ? 1 : 0);

    LOGF("[SYS   ] heap_free=%u stack_min=%u uart_drop=%u\r\n",
           static_cast<unsigned>(xPortGetFreeHeapSize()),
           static_cast<unsigned>(uxTaskGetStackHighWaterMark(NULL)),
           static_cast<unsigned>(BspUart_DroppedBytes()));
}

/* 解析一个浮点参数; 成功返回 true */
bool parse_float(char *tok, float *out)
{
    if (tok == nullptr) {
        return false;
    }

    char *end = nullptr;
    const float v = std::strtof(tok, &end);

    if (end == tok || *end != '\0') {
        return false;
    }

    *out = v;
    return true;
}

/**
  * @brief  I2C 总线恢复: 从机把 SDA 拉死时, 给 9 个时钟脉冲让它把数据吐完,
  *         再补一个 STOP, 然后重新初始化外设。
  */
static void i2c_bus_recover(void)
{
    (void)HAL_I2C_DeInit(&hi2c1);

    GPIO_InitTypeDef g = {0};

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

    /* 补一个 STOP: SCL 高时 SDA 由低变高 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
    HAL_Delay(1);

    MX_I2C1_Init();
    LOGF("[I2C] bus recovered\r\n");
}

void handle_line(char *line)
{
    char *cmd = std::strtok(line, " \t");
    if (cmd == nullptr) {
        return;
    }

    if (std::strcmp(cmd, "?") == 0 || std::strcmp(cmd, "h") == 0) {
        print_help();
        return;
    }

    if (std::strcmp(cmd, "s") == 0) {
        print_status();
        return;
    }

    if (std::strcmp(cmd, "c") == 0) {
        LOGF(ServoSetAngle(90.0f, 90.0f) ? "OK center\r\n" : "ERR range\r\n");
        return;
    }

    if (std::strcmp(cmd, "sw") == 0) {
        const ServoStatus st = ServoGetStatus();
        ServoSetSweep(!st.sweep);
        LOGF("OK sweep=%d\r\n", ServoGetStatus().sweep ? 1 : 0);
        return;
    }

    if (std::strcmp(cmd, "on") == 0) {
        LOGF(ServoSetEnabled(true) ? "OK on\r\n" : "ERR pwm start\r\n");
        return;
    }

    if (std::strcmp(cmd, "off") == 0) {
        (void)ServoSetEnabled(false);
        LOGF("OK off\r\n");
        return;
    }

    if (std::strcmp(cmd, "l") == 0) {
        float lo = 0.0f;
        float hi = 0.0f;

        if (!parse_float(std::strtok(nullptr, " \t"), &lo) ||
            !parse_float(std::strtok(nullptr, " \t"), &hi)) {
            LOGF("ERR usage: l <min> <max>\r\n");
            return;
        }

        if (!ServoSetLimits(lo, hi)) {
            LOGF("ERR limits (0<=min<max<=180)\r\n");
            return;
        }

        LOGF("OK lim=%.0f~%.0f\r\n",
               static_cast<double>(lo), static_cast<double>(hi));
        return;
    }

    if (std::strcmp(cmd, "y") == 0 || std::strcmp(cmd, "p") == 0) {
        float deg = 0.0f;

        if (!parse_float(std::strtok(nullptr, " \t"), &deg)) {
            LOGF("ERR usage: y|p <deg>\r\n");
            return;
        }

        const ServoStatus st = ServoGetStatus();
        const bool is_yaw = (std::strcmp(cmd, "y") == 0);
        const float y = is_yaw ? deg : st.yaw_deg;
        const float p = is_yaw ? st.pitch_deg : deg;

        LOGF(ServoSetAngle(y, p) ? "OK\r\n" : "ERR range (see 'l')\r\n");
        return;
    }

    if (std::strcmp(cmd, "a") == 0) {
        float y = 0.0f;
        float p = 0.0f;

        if (!parse_float(std::strtok(nullptr, " \t"), &y) ||
            !parse_float(std::strtok(nullptr, " \t"), &p)) {
            LOGF("ERR usage: a <yaw> <pitch>\r\n");
            return;
        }

        LOGF(ServoSetAngle(y, p) ? "OK\r\n" : "ERR range (see 'l')\r\n");
        return;
    }

    if (std::strcmp(cmd, "t") == 0) {
        float y = 0.0f;
        float p = 0.0f;

        if (!parse_float(std::strtok(nullptr, " \t"), &y) ||
            !parse_float(std::strtok(nullptr, " \t"), &p)) {
            LOGF("ERR usage: t <yaw> <pitch>\r\n");
            return;
        }

        LOGF(PidSetTarget(y, p) ? "OK target\r\n" : "ERR range (see 'l')\r\n");
        return;
    }

    if (std::strcmp(cmd, "pid") == 0) {
        char *arg = std::strtok(nullptr, " \t");

        if (arg == nullptr) {
            LOGF("ERR usage: pid on|off\r\n");
            return;
        }

        if (std::strcmp(arg, "on") == 0) {
            if (!PidSetEnabled(true)) {
                LOGF("ERR no attitude data (IMU 还没数据)\r\n");
                return;
            }
        } else {
            (void)PidSetEnabled(false);
        }

        LOGF("OK pid=%d\r\n", PidGetInfo().on ? 1 : 0);
        return;
    }

    if (std::strcmp(cmd, "k") == 0) {
        float kp = 0.0f;
        float ki = 0.0f;
        float kd = 0.0f;

        if (!parse_float(std::strtok(nullptr, " \t"), &kp) ||
            !parse_float(std::strtok(nullptr, " \t"), &ki) ||
            !parse_float(std::strtok(nullptr, " \t"), &kd)) {
            LOGF("ERR usage: k <kp> <ki> <kd>\r\n");
            return;
        }

        PidSetGains(kp, ki, kd);
        LOGF("OK kp=%.3f ki=%.3f kd=%.3f\r\n",
               static_cast<double>(kp),
               static_cast<double>(ki),
               static_cast<double>(kd));
        return;
    }

    if (std::strcmp(cmd, "pi") == 0) {
        const PidInfo info = PidGetInfo();

        LOGF("[PID] on=%d kp=%.2f ki=%.3f kd=%.2f target=%.1f/%.1f\r\n",
               info.on ? 1 : 0,
               static_cast<double>(info.kp),
               static_cast<double>(info.ki),
               static_cast<double>(info.kd),
               static_cast<double>(info.target_yaw),
               static_cast<double>(info.target_pitch));
        return;
    }

    if (std::strcmp(cmd, "sign") == 0) {
        char *arg = std::strtok(nullptr, " \t");

        if (arg == nullptr) {
            LOGF("ERR usage: sign y|p\r\n");
            return;
        }

        PidFlipSign(std::strcmp(arg, "y") == 0);
        LOGF("OK sign y=%d p=%d\r\n",
             (int)PidGetYawSign(), (int)PidGetPitchSign());
        return;
    }

    if (std::strcmp(cmd, "cal") == 0) {
        LOGF("[IMU] calibrating, keep still...\r\n");
        const bool ok = ImuCalibrate();
        LOGF(ok ? "[IMU] calibration done\r\n" : "[IMU] calibration failed\r\n");
        return;
    }

    if (std::strcmp(cmd, "d") == 0) {
        float damp = 0.0f;

        if (!parse_float(std::strtok(nullptr, " \t"), &damp)) {
            LOGF("ERR usage: d <damping>  例: d 0.05\r\n");
            return;
        }

        PidSetDamping(damp);
        LOGF("OK damping=%.3f\r\n", static_cast<double>(damp));
        return;
    }

    if (std::strcmp(cmd, "mk") == 0) {
        float kp = 0.0f;
        float ki = 0.0f;

        if (!parse_float(std::strtok(nullptr, " \t"), &kp) ||
            !parse_float(std::strtok(nullptr, " \t"), &ki)) {
            LOGF("ERR usage: mk <kp> <ki>\r\n");
            return;
        }

        ImuSetFilterGains(kp, ki);
        LOGF("OK mahony kp=%.3f ki=%.4f\r\n",
             static_cast<double>(kp), static_cast<double>(ki));
        return;
    }

    if (std::strcmp(cmd, "mi") == 0) {
        float kp = 0.0f;
        float ki = 0.0f;

        ImuGetFilterGains(&kp, &ki);
        LOGF("[MAHONY] kp=%.3f ki=%.4f\r\n",
             static_cast<double>(kp), static_cast<double>(ki));
        return;
    }

    if (std::strcmp(cmd, "stream") == 0) {
        char *arg = std::strtok(nullptr, " \t");

        if (arg == nullptr) {
            LOGF("ERR usage: stream on|off\r\n");
            return;
        }

        const bool on = (std::strcmp(arg, "on") == 0);
        StreamSetEnabled(on);
        LOGF("OK stream=%d\r\n", on ? 1 : 0);
        return;
    }

    if (std::strcmp(cmd, "rec") == 0) {
        i2c_bus_recover();
        return;
    }

    if (std::strcmp(cmd, "imu") == 0) {
        uint8_t id = 0u;
        const HAL_StatusTypeDef st =
            HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(0x68 << 1), 0x75u, 1u, &id, 1u, 100u);

        LOGF("[IMU] who_am_i st=%d id=0x%02X\r\n", (int)st, id);
        return;
    }

    if (std::strcmp(cmd, "i2c") == 0) {        static const uint8_t kAddrs[] = {0x68, 0x69, 0x70};

        for (uint8_t a : kAddrs) {
            const HAL_StatusTypeDef st =
                HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(a << 1), 3, 50);
            LOGF("[I2C] 0x%02X -> %s\r\n", a, (st == HAL_OK) ? "ACK" : "no");
        }
        return;
    }

    LOGF("ERR unknown: %s ('?' for help)\r\n", cmd);
}

}  // namespace

void ConsoleTask(void *argument)
{
    (void)argument;

    char line[kLineMax];
    size_t len = 0;
    bool   line_from_bt = false;

    LOGF("\r\n[CONSOLE] ready, type '?' for help\r\n");

    while (1) {
        int c = BspUart_GetByte();   /* 调试串口 */
        bool from_bt = false;

        if (c < 0) {
            c = BspBt_GetByte();     /* 蓝牙 HC-05 */
            from_bt = true;
        }

        if (c < 0) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        if (from_bt) {
            line_from_bt = true;
        }

        if (c == '\r' || c == '\n') {
            if (len > 0u) {
                line[len] = '\0';

                /* 命令来自蓝牙时, 把回复也回显到蓝牙 */
                BspBt_SetMirror(line_from_bt ? 1u : 0u);
                handle_line(line);
                BspBt_SetMirror(0u);

                len = 0u;
                line_from_bt = false;
            }
            continue;
        }

        if (len < (kLineMax - 1u)) {
            line[len++] = static_cast<char>(c);
        } else {
            len = 0u;  /* 超长行: 整行丢弃 */
            LOGF("ERR line too long\r\n");
        }
    }
}
