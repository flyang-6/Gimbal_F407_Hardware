#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
串口监视器 —— 云台调试用（也是任务二"上位机"的起点）

用法:
    python serial_monitor.py              自动找串口
    python serial_monitor.py COM5         指定串口
    python serial_monitor.py COM5 --csv log.csv   同时存 CSV

退出: Ctrl+C
"""

import argparse
import sys
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print("缺少 pyserial: python -m pip install pyserial")
    sys.exit(1)


def pick_port() -> str:
    ports = list(list_ports.comports())
    if not ports:
        print("没找到任何串口。检查 USB 线 / 驱动。")
        sys.exit(1)

    if len(ports) == 1:
        print(f"自动选择: {ports[0].device} ({ports[0].description})")
        return ports[0].device

    print("检测到多个串口:")
    for i, p in enumerate(ports):
        print(f"  [{i}] {p.device}  {p.description}")
    idx = int(input("选哪个? 输入序号: ").strip())
    return ports[idx].device


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", help="串口号, 如 COM5")
    ap.add_argument("-b", "--baud", type=int, default=921600)
    ap.add_argument("--csv", help="把每行原始数据另存为 CSV")
    args = ap.parse_args()

    port = args.port or pick_port()

    csv_file = open(args.csv, "w", encoding="utf-8") if args.csv else None

    with serial.Serial(port, args.baud, timeout=1) as ser:
        print(f"已连接 {port} @ {args.baud} 8N1, Ctrl+C 退出\n")
        ser.reset_input_buffer()

        t0 = time.time()
        try:
            while True:
                raw = ser.readline()
                if not raw:
                    continue

                line = raw.decode("utf-8", errors="replace").strip()
                if not line:
                    continue

                print(f"[{time.time() - t0:7.2f}s] {line}")
                if csv_file:
                    csv_file.write(line + "\n")
                    csv_file.flush()
        except KeyboardInterrupt:
            print("\n已退出")
        finally:
            if csv_file:
                csv_file.close()


if __name__ == "__main__":
    main()
