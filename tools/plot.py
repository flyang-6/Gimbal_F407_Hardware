#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
上位机：三轴姿态波形 + 闭环波形 + 在线调滤波系数（任务二 基础要求 3）

用法:
    python plot.py COM4
    python plot.py COM4 --mahony 2.0 0.01     # 下发 Mahony kp/ki
    python plot.py COM4 --step 20 --csv log.csv

窗口内容:
    上图: 三轴角度 roll / pitch / yaw
    中图: yaw 目标 vs 实测
    下图: PID 输出 vs 舵机指令
退出: 关窗口或 Ctrl+C（会自动发 stream off）
"""

import argparse
import sys
import time
from collections import deque

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print("缺少 pyserial: python -m pip install pyserial")
    sys.exit(1)

import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt

WINDOW = 800  # 50Hz 下约 16 秒


def pick_port() -> str:
    ports = list(list_ports.comports())
    if len(ports) == 1:
        return ports[0].device
    for i, p in enumerate(ports):
        print(f"[{i}] {p.device} {p.description}")
    return ports[int(input("选哪个? "))].device


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?")
    ap.add_argument("-b", "--baud", type=int, default=115200)
    ap.add_argument("--csv", help="把 S 行另存为 CSV")
    ap.add_argument("--step", type=float, help="3 秒后给目标一个阶跃(度)")
    ap.add_argument("--mahony", nargs=2, type=float, metavar=("KP", "KI"),
                    help="下发 Mahony 滤波加权系数")
    args = ap.parse_args()

    port = args.port or pick_port()

    ser = serial.Serial(port, args.baud, timeout=0.02)
    ser.reset_input_buffer()

    if args.mahony:
        cmd = f"mk {args.mahony[0]} {args.mahony[1]}\r\n".encode()
        ser.write(cmd)
        print(f"下发 Mahony: kp={args.mahony[0]} ki={args.mahony[1]}")

    # 波形数据只在闭环运行时输出, 所以先开闭环再开数据流
    ser.write(b"pid on\r\n")
    time.sleep(0.2)
    ser.write(b"stream on\r\n")

    csv_file = open(args.csv, "w", encoding="utf-8") if args.csv else None
    if csv_file:
        csv_file.write("n,target,meas,out,cmd,roll,pitch\n")

    tgt, meas, out, cmd = (deque(maxlen=WINDOW) for _ in range(4))
    roll, pitch, yaw = (deque(maxlen=WINDOW) for _ in range(3))

    plt.ion()
    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, sharex=True, figsize=(10, 8))
    fig.suptitle(f"Gimbal @ {port}")

    (l_roll,) = ax1.plot([], [], label="roll")
    (l_pitch,) = ax1.plot([], [], label="pitch")
    (l_yaw,) = ax1.plot([], [], label="yaw")
    ax1.set_ylabel("deg")
    ax1.legend(loc="upper right", ncol=3, fontsize=8)
    ax1.grid(True, alpha=0.3)

    (l_tgt,) = ax2.plot([], [], "b--", label="target")
    (l_meas,) = ax2.plot([], [], "r-", label="meas")
    ax2.set_ylabel("yaw deg")
    ax2.legend(loc="upper right", fontsize=8)
    ax2.grid(True, alpha=0.3)

    (l_out,) = ax3.plot([], [], "g-", label="pid out")
    (l_cmd,) = ax3.plot([], [], "m-", label="servo cmd")
    ax3.set_xlabel("samples")
    ax3.set_ylabel("deg")
    ax3.legend(loc="upper right", fontsize=8)
    ax3.grid(True, alpha=0.3)

    n = 0
    last_draw = time.time()
    t_start = time.time()
    step_done = False

    # 先把空坐标系画出来, 避免窗口一片空白
    fig.canvas.draw()
    plt.show(block=False)

    try:
        while plt.fignum_exists(fig.number):
            if args.step is not None and not step_done and (time.time() - t_start) > 3.0:
                ser.write(f"t {args.step:.1f} 90.0\r\n".encode())
                print(f"发送阶跃: t {args.step}")
                step_done = True

            line = ser.readline().decode("utf-8", errors="ignore").strip()

            if line.startswith("S,"):
                p = line.split(",")
                if len(p) == 8:
                    try:
                        _, _n, t, m, o, c, r, pi = p
                        tgt.append(float(t))
                        meas.append(float(m))
                        out.append(float(o))
                        cmd.append(float(c))
                        roll.append(float(r))
                        pitch.append(float(pi))
                        yaw.append(float(m))
                        n += 1
                        if csv_file:
                            csv_file.write(f"{n},{t},{m},{o},{c},{r},{pi}\n")
                    except ValueError:
                        pass

            if time.time() - last_draw > 0.05:
                last_draw = time.time()
                x = range(len(tgt))
                l_roll.set_data(x, roll)
                l_pitch.set_data(x, pitch)
                l_yaw.set_data(x, yaw)
                l_tgt.set_data(x, tgt)
                l_meas.set_data(x, meas)
                l_out.set_data(x, out)
                l_cmd.set_data(x, cmd)
                for ax in (ax1, ax2, ax3):
                    ax.relim()
                    ax.autoscale_view()
                fig.canvas.draw_idle()
                fig.canvas.flush_events()

    except KeyboardInterrupt:
        pass
    finally:
        try:
            ser.write(b"stream off\r\n")
        except Exception:
            pass
        if csv_file:
            csv_file.close()
        ser.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
