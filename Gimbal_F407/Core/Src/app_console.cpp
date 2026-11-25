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
#include "bsp_uart.h"

#include "FreeRTOS.h"
#include "task.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

constexpr size_t kLineMax = 64u;

void print_help(void)
{
    printf("\r\n---- gimbal console ----\r\n");
    printf("  ?            帮助\r\n");
    printf("  s            状态\r\n");
    printf("  y <deg>      yaw 角度   例: y 120\r\n");
    printf("  p <deg>      pitch 角度 例: p 45\r\n");
    printf("  a <y> <p>    两轴一起设 例: a 90 120\r\n");
    printf("  c            回中 90/90\r\n");
    printf("  sw           开/关自动扫角\r\n");
    printf("  on/off       使能/失能(松力)\r\n");
    printf("  l <min> <max> 软限位 例: l 20 160\r\n");
    printf("  t <yaw> <pitch> 闭环目标角 例: t 90 100\r\n");
    printf("  pid on/off   开/关姿态闭环\r\n");
    printf("  k <kp> <ki> <kd> 设 PID 系数 例: k 2.0 0.05 0.3\r\n");
    printf("  pi           看 PID 状态\r\n");
    printf("------------------------\r\n");
}

void print_status(void)
{
    const ServoStatus st = ServoGetStatus();

    printf("[STATUS] yaw=%.1f pitch=%.1f lim=%.0f~%.0f sweep=%d en=%d\r\n",
           static_cast<double>(st.yaw_deg),
           static_cast<double>(st.pitch_deg),
           static_cast<double>(st.min_deg),
           static_cast<double>(st.max_deg),
           st.sweep ? 1 : 0,
           st.enabled ? 1 : 0);

    printf("[SYS   ] heap_free=%u stack_min=%u uart_drop=%u\r\n",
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
        printf(ServoSetAngle(90.0f, 90.0f) ? "OK center\r\n" : "ERR range\r\n");
        return;
    }

    if (std::strcmp(cmd, "sw") == 0) {
        const ServoStatus st = ServoGetStatus();
        ServoSetSweep(!st.sweep);
        printf("OK sweep=%d\r\n", ServoGetStatus().sweep ? 1 : 0);
        return;
    }

    if (std::strcmp(cmd, "on") == 0) {
        printf(ServoSetEnabled(true) ? "OK on\r\n" : "ERR pwm start\r\n");
        return;
    }

    if (std::strcmp(cmd, "off") == 0) {
        (void)ServoSetEnabled(false);
        printf("OK off\r\n");
        return;
    }

    if (std::strcmp(cmd, "l") == 0) {
        float lo = 0.0f;
        float hi = 0.0f;

        if (!parse_float(std::strtok(nullptr, " \t"), &lo) ||
            !parse_float(std::strtok(nullptr, " \t"), &hi)) {
            printf("ERR usage: l <min> <max>\r\n");
            return;
        }

        if (!ServoSetLimits(lo, hi)) {
            printf("ERR limits (0<=min<max<=180)\r\n");
            return;
        }

        printf("OK lim=%.0f~%.0f\r\n",
               static_cast<double>(lo), static_cast<double>(hi));
        return;
    }

    if (std::strcmp(cmd, "y") == 0 || std::strcmp(cmd, "p") == 0) {
        float deg = 0.0f;

        if (!parse_float(std::strtok(nullptr, " \t"), &deg)) {
            printf("ERR usage: y|p <deg>\r\n");
            return;
        }

        const ServoStatus st = ServoGetStatus();
        const bool is_yaw = (std::strcmp(cmd, "y") == 0);
        const float y = is_yaw ? deg : st.yaw_deg;
        const float p = is_yaw ? st.pitch_deg : deg;

        printf(ServoSetAngle(y, p) ? "OK\r\n" : "ERR range (see 'l')\r\n");
        return;
    }

    if (std::strcmp(cmd, "a") == 0) {
        float y = 0.0f;
        float p = 0.0f;

        if (!parse_float(std::strtok(nullptr, " \t"), &y) ||
            !parse_float(std::strtok(nullptr, " \t"), &p)) {
            printf("ERR usage: a <yaw> <pitch>\r\n");
            return;
        }

        printf(ServoSetAngle(y, p) ? "OK\r\n" : "ERR range (see 'l')\r\n");
        return;
    }

    if (std::strcmp(cmd, "t") == 0) {
        float y = 0.0f;
        float p = 0.0f;

        if (!parse_float(std::strtok(nullptr, " \t"), &y) ||
            !parse_float(std::strtok(nullptr, " \t"), &p)) {
            printf("ERR usage: t <yaw> <pitch>\r\n");
            return;
        }

        printf(PidSetTarget(y, p) ? "OK target\r\n" : "ERR range (see 'l')\r\n");
        return;
    }

    if (std::strcmp(cmd, "pid") == 0) {
        char *arg = std::strtok(nullptr, " \t");

        if (arg == nullptr) {
            printf("ERR usage: pid on|off\r\n");
            return;
        }

        if (std::strcmp(arg, "on") == 0) {
            if (!PidSetEnabled(true)) {
                printf("ERR no attitude data (IMU 还没数据)\r\n");
                return;
            }
        } else {
            (void)PidSetEnabled(false);
        }

        printf("OK pid=%d\r\n", PidGetInfo().on ? 1 : 0);
        return;
    }

    if (std::strcmp(cmd, "k") == 0) {
        float kp = 0.0f;
        float ki = 0.0f;
        float kd = 0.0f;

        if (!parse_float(std::strtok(nullptr, " \t"), &kp) ||
            !parse_float(std::strtok(nullptr, " \t"), &ki) ||
            !parse_float(std::strtok(nullptr, " \t"), &kd)) {
            printf("ERR usage: k <kp> <ki> <kd>\r\n");
            return;
        }

        PidSetGains(kp, ki, kd);
        printf("OK kp=%.3f ki=%.3f kd=%.3f\r\n",
               static_cast<double>(kp),
               static_cast<double>(ki),
               static_cast<double>(kd));
        return;
    }

    if (std::strcmp(cmd, "pi") == 0) {
        const PidInfo info = PidGetInfo();

        printf("[PID] on=%d kp=%.2f ki=%.3f kd=%.2f target=%.1f/%.1f\r\n",
               info.on ? 1 : 0,
               static_cast<double>(info.kp),
               static_cast<double>(info.ki),
               static_cast<double>(info.kd),
               static_cast<double>(info.target_yaw),
               static_cast<double>(info.target_pitch));
        return;
    }

    printf("ERR unknown: %s ('?' for help)\r\n", cmd);
}

}  // namespace

void ConsoleTask(void *argument)
{
    (void)argument;

    char line[kLineMax];
    size_t len = 0;

    printf("\r\n[CONSOLE] ready, type '?' for help\r\n");

    while (1) {
        const int c = BspUart_GetByte();

        if (c < 0) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        if (c == '\r' || c == '\n') {
            if (len > 0u) {
                line[len] = '\0';
                handle_line(line);
                len = 0u;
            }
            continue;
        }

        if (len < (kLineMax - 1u)) {
            line[len++] = static_cast<char>(c);
        } else {
            len = 0u;  /* 超长行: 整行丢弃 */
            printf("ERR line too long\r\n");
        }
    }
}
