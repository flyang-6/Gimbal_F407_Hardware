#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
上位机波形（任务二 基础要求 3 的最小可用版）

用法:
    python plot.py COM4
    python plot.py COM4 --csv log.csv     # 同时存数据

它会自动给板子发 "stream on"，然后实时画：
    上图: target（目标） vs meas（IMU 实测）
    下图: out（PID 输出） vs cmd（舵机指令）

退出: 关掉窗口或 Ctrl+C（会自动发 stream off）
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

WINDOW = 800  # 保留最近 800 个点（50Hz 下约 16 秒）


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
    ap.add_argument("--step", type=float, help="3 秒后给目标一个阶跃(度), 例如 --step 20")
    args = ap.parse_args()

    port = args.port or pick_port()

    ser = serial.Serial(port, args.baud, timeout=0.05)
    ser.reset_input_buffer()
    ser.write(b"stream on\r\n")

    csv_file = open(args.csv, "w", encoding="utf-8") if args.csv else None
    if csv_file:
        csv_file.write("n,target,meas,out,cmd\n")

    tgt = deque(maxlen=WINDOW)
    meas = deque(maxlen=WINDOW)
    out = deque(maxlen=WINDOW)
    cmd = deque(maxlen=WINDOW)

    plt.ion()
    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(10, 6))
    fig.suptitle(f"Gimbal Yaw Loop @ {port}")

    (l_tgt,) = ax1.plot([], [], "b--", label="target")
    (l_meas,) = ax1.plot([], [], "r-", label="meas")
    ax1.set_ylabel("yaw / deg")
    ax1.legend(loc="upper right")
    ax1.grid(True, alpha=0.3)

    (l_out,) = ax2.plot([], [], "g-", label="pid out")
    (l_cmd,) = ax2.plot([], [], "m-", label="servo cmd")
    ax2.set_xlabel("samples")
    ax2.set_ylabel("deg")
    ax2.legend(loc="upper right")
    ax2.grid(True, alpha=0.3)

    n = 0
    last_draw = time.time()
    t_start = time.time()
    step_done = False

    try:
        while plt.fignum_exists(fig.number):
            # 3 秒后发一次阶跃, 用于测阶跃响应
            if args.step is not None and not step_done and (time.time() - t_start) > 3.0:
                ser.write(f"t {args.step:.1f} {90.0:.1f}\r\n".encode())
                print(f"发送阶跃: t {args.step}")
                step_done = True

            line = ser.readline().decode("utf-8", errors="ignore").strip()

            if line.startswith("S,"):
                parts = line.split(",")
                if len(parts) == 6:
                    try:
                        _, _n, t, m, o, c = parts
                        tgt.append(float(t))
                        meas.append(float(m))
                        out.append(float(o))
                        cmd.append(float(c))
                        n += 1
                        if csv_file:
                            csv_file.write(f"{n},{t},{m},{o},{c}\n")
                    except ValueError:
                        pass

            if time.time() - last_draw > 0.05 and n > 0:
                last_draw = time.time()
                x = range(len(tgt))
                l_tgt.set_data(x, tgt)
                l_meas.set_data(x, meas)
                l_out.set_data(x, out)
                l_cmd.set_data(x, cmd)

                for ax in (ax1, ax2):
                    ax.relim()
                    ax.autoscale_view()

                plt.pause(0.001)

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
