#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
偷看芯片内部状态（不打断程序运行）

用法: python peek.py <地址1> [地址2] ...
      地址用十六进制, 例如 0x20000B34

会先短暂暂停 CPU 读一次寄存器(PC/LR/PRIMASK/BASEPRI), 再让它继续跑,
然后每秒读一次内存变量, 共 4 次。
"""

import sys
import time

from pyocd.probe.pydapaccess.interface import hidapi_backend

_orig_open = hidapi_backend.HidApiUSB.open


def _patched_open(self):
    try:
        return _orig_open(self)
    except RuntimeError as exc:
        if "already open" in str(exc):
            return None
        raise


hidapi_backend.HidApiUSB.open = _patched_open

from pyocd.core.helpers import ConnectHelper  # noqa: E402


def main() -> int:
    addrs = [int(a, 16) for a in sys.argv[1:]]
    if not addrs:
        print(__doc__)
        return 1

    options = {"frequency": 500_000, "connect_mode": "attach"}

    with ConnectHelper.session_with_chosen_probe(
        target_override="stm32f407ve", options=options
    ) as session:
        try:
            session.target.halt()
            regs = {}
            for name in ("pc", "lr", "primask", "basepri", "ipsr"):
                try:
                    regs[name] = session.target.read_core_register(name)
                except Exception:
                    regs[name] = None
            print(
                "PC=0x{pc:08X} LR=0x{lr:08X} PRIMASK={primask} BASEPRI={baspri} IPSR={ipsr}".format(
                    pc=regs["pc"] or 0,
                    lr=regs["lr"] or 0,
                    primask=regs["primask"],
                    baspri=regs["basepri"],
                    ipsr=regs["ipsr"],
                )
            )
        except Exception as exc:
            print("read core regs failed:", exc)

        session.target.resume()
        time.sleep(0.5)

        for i in range(4):
            values = [session.target.read32(a) for a in addrs]
            print(
                f"[{i}] "
                + "  ".join(f"0x{a:08X}=0x{v:08X}({v})" for a, v in zip(addrs, values))
            )
            time.sleep(1.0)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
