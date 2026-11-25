#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
烧录脚本（绕过 pyocd 命令行在 Windows 上的 "already open" bug）

用法:
    python flash.py <固件.hex 或 .bin>
    python flash.py build\\gimbal_f407_check.hex

原理:
    pyocd 在 Windows 上会先把 HID 设备打开一次读信息，关闭逻辑有缺陷，
    第二次 open_path 时 hidapi 抛 RuntimeError("already open")。
    这里把 HidApiUSB.open 包一层：遇到 "already open" 就认为设备已经开好了，
    直接继续，不再报错。
"""

import sys

from pyocd.probe.pydapaccess.interface import hidapi_backend

_orig_open = hidapi_backend.HidApiUSB.open


def _patched_open(self):
    try:
        return _orig_open(self)
    except RuntimeError as exc:
        if "already open" in str(exc):
            # 设备其实已经打开，继续用
            return None
        raise


hidapi_backend.HidApiUSB.open = _patched_open

from pyocd.core.helpers import ConnectHelper          # noqa: E402
from pyocd.flash.file_programmer import FileProgrammer  # noqa: E402


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 1

    path = sys.argv[1]
    target = sys.argv[2] if len(sys.argv) > 2 else "stm32f407ve"

    # SWD 时钟降到 500kHz, 并在复位状态下连接: 对付线长/接触不良/目标跑飞的情况
    options = {
        "frequency": 500_000,
        "connect_mode": "under-reset",
    }

    with ConnectHelper.session_with_chosen_probe(
        target_override=target, options=options
    ) as session:
        print(f"已连接: {session.board}")
        FileProgrammer(session).program(path, chip_erase="chip")

        # 烧完必须复位并让 CPU 跑起来, 否则会停在复位/异常状态,
        # 表现为"烧录成功但串口没输出"
        session.target.reset_and_halt()
        session.target.resume()
        print("烧录完成, 已复位运行")

    return 0


if __name__ == "__main__":
    sys.exit(main())
