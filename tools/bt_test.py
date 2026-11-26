#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
蓝牙链路测试：往蓝牙口发一条命令，同时从调试串口看板子有没有响应。

用法:
    python bt_test.py COM5 COM4
    python bt_test.py COM5 COM4 "y 120"

默认命令是 "y 120"。蓝牙口打不开时会明确报错，不会一直卡住。
"""

import sys
import time

import serial


def main() -> int:
    if len(sys.argv) < 3:
        print(__doc__)
        return 1

    bt_port = sys.argv[1]
    dbg_port = sys.argv[2]
    cmd = sys.argv[3] if len(sys.argv) > 3 else "y 120"

    print(f"打开调试口 {dbg_port} ...", flush=True)
    dbg = serial.Serial(dbg_port, 115200, timeout=0.2)

    print(f"打开蓝牙口 {bt_port} ...", flush=True)
    try:
        bt = serial.Serial(bt_port, 9600, timeout=1.0, write_timeout=2.0)
    except Exception as exc:
        print(f"蓝牙口打不开: {exc}")
        dbg.close()
        return 1

    bt.write((cmd + "\r\n").encode())
    print(f"已发送: {cmd}", flush=True)

    t0 = time.time()
    hit = False
    while time.time() - t0 < 3.0:
        line = dbg.readline().decode("utf-8", "replace").strip()
        if not line:
            continue
        if "SERVO" in line or line.startswith("OK"):
            print("DEBUG>", line)
            hit = True

    bt.close()
    dbg.close()

    print("结果:", "OK: bluetooth command works" if hit else "FAIL: no response")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
