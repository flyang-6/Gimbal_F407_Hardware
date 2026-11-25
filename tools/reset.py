#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
复位并让目标跑起来（烧录后如果串口没输出，先跑这个）

用法: python reset.py
"""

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
    options = {"frequency": 500_000, "connect_mode": "under-reset"}

    with ConnectHelper.session_with_chosen_probe(
        target_override="stm32f407ve", options=options
    ) as session:
        session.target.reset_and_halt()
        session.target.resume()
        print("已复位并运行")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
