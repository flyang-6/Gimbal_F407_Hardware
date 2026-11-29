#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""把 DSH 会话日志导出为可提交的 Markdown 对话记录"""

import glob
import json
import os
from datetime import datetime

import zstandard

SESSION_GLOB = os.path.expanduser("~/.dsh/sessions/*/*/session.v4.jsonl.zstd")
OUT = r"D:\Gimbal_F407_Hardware\docs\12_AI协作记录.md"


def load_newest():
    files = sorted(glob.glob(SESSION_GLOB), key=os.path.getmtime, reverse=True)
    if not files:
        raise SystemExit("no session found")
    path = files[0]
    data = zstandard.ZstdDecompressor().stream_reader(open(path, "rb")).read()
    recs = [json.loads(line) for line in data.decode("utf-8", "replace").splitlines() if line.strip()]
    return path, recs


def text_of(content):
    """把 content 数组里 text 部分拼起来, 图片用 [图片] 代替"""
    out = []
    for part in content or []:
        t = part.get("type")
        if t == "text":
            out.append(part.get("text", ""))
        elif t == "image":
            out.append("[图片]")
    return "\n".join(out).strip()


def main():
    path, recs = load_newest()
    users = [r for r in recs if r.get("type") == "user/message"]
    bots = [r for r in recs if r.get("type") == "assistant/message"]
    tools = [r for r in recs if r.get("type") == "tool/call"]
    turns = [r for r in recs if r.get("type") == "turn/start"]

    timed = [r for r in recs if "time" in r]
    t0 = datetime.fromtimestamp(timed[0]["time"] / 1000)
    t1 = datetime.fromtimestamp(timed[-1]["time"] / 1000)

    lines = []
    A = lines.append

    A("# 12 · 任务二 AI 协作记录\n")
    A("> 姓名：周飞洋　学号：2026111213　题目：任务二（Gimbal Master）\n>\n> 本文件只包含**任务二**相关的协作记录，随任务二单独提交。\n")
    A("## 一、使用的工具\n")
    A("| 项 | 内容 |")
    A("|---|---|")
    A("| 工具 | DeepSeek Harness（DSH）命令行/Web 会话 |")
    A("| 模型 | deepseek 系列 |")
    A("| 会话 ID | `%s` |" % os.path.basename(os.path.dirname(path)))
    A("| 时间跨度 | %s ～ %s |" % (t0.strftime("%Y-%m-%d %H:%M"), t1.strftime("%Y-%m-%d %H:%M")))
    A("| 对话轮数 | %d |" % len(turns))
    A("| 我的提问 | %d 条 |" % len(users))
    A("| AI 回复 | %d 条 |" % len(bots))
    A("| 工具调用（读写文件/编译/烧录/串口） | %d 次 |" % len(tools))
    A("")
    A("## 二、协作方式\n")
    A("整个过程是「提问 → AI 给方案 → 我执行 → 用实测数据反馈 → 迭代」的循环，不是让 AI 一次性写完代码。\n")
    A("典型模式：")
    A("")
    A("1. 我贴现象（截图/串口日志），AI 定位原因并给出改动方案")
    A("2. 我负责硬件接线、烧录、上电测试，把结果反馈回去")
    A("3. 关键参数（kp、符号、限幅）全部由实测数据决定，AI 不凭空给值")
    A("4. AI 用 SWD 读芯片内存（`tools/peek.py`）来诊断问题，而不是靠猜")
    A("5. 每一步改动都提交 Git，历史可追溯")
    A("")
    A("**分工边界**：AI 不接触硬件，不代替我做物理接线和观察；我负责判断「现象是否真实」，")
    A("AI 负责从现象推到根因（例如通过读 BASEPRI 定位中断被屏蔽）。")
    A("")

    A("## 三、关键阶段与产出\n")
    A("| 阶段 | 我的问题 | 最终产出 |")
    A("|---|---|---|")
    A("| 需求理解 | 贴出任务一/任务二原文，问「看懂了吗」 | 需求拆解、硬件清单映射 |")
    A("| 工程搭建 | 现有代码编不过 | 定位 2 处错误（缺 include、C/C++ 链接），编译打通 |")
    A("| 串口通信 | printf 一调就死机 | 环形缓冲 + 中断发送 + 互斥量，115200 稳定 |")
    A("| 姿态解算 | 静止时角度缓慢漂移 | 四元数积分顺序错误，用旧值修复 |")
    A("| 控制节拍 | 控制周期会抖 | TIM6 200Hz + 任务通知，抖动 <10µs |")
    A("| 闭环调试 | 一开就顶死/不转 | 符号标定、基准角接管、饱和保护 |")
    A("| 硬件排障 | 串口没数据/IMU 掉线 | 定位 8 个坑（见 03_调试记录） |")
    A("| 上位机 | 需要实时波形 | plot.py 三轴波形 + 在线调滤波系数 |")
    A("| 文档 | 需要提交材料 | 12 份文档 + 答辩准备 + 视频 |")
    A("")

    A("## 四、代表性对话摘录\n")
    for i, r in enumerate(users[:6] + users[len(users) // 2: len(users) // 2 + 4], 1):
        t = text_of(r["data"].get("content"))
        t = " ".join(t.split())
        A("**我（%s）**：%s\n" % (datetime.fromtimestamp(r["time"] / 1000).strftime("%m-%d %H:%M"),
                                 t[:200] + ("…" if len(t) > 200 else "")))

    A("## 五、完整提问时间线（自动导出）\n")
    A("> 共 %d 条，按时间顺序，长文本已截断。\n" % len(users))
    A("| 时间 | 提问（截断） |")
    A("|---|---|")
    for r in users:
        t = text_of(r["data"].get("content"))
        t = " ".join(t.split())
        if not t:
            t = "（仅图片）"
        t = t[:110].replace("|", "\\|")
        A("| %s | %s |" % (datetime.fromtimestamp(r["time"] / 1000).strftime("%m-%d %H:%M"), t))
    A("")
    A("---\n")
    A("原始会话日志：`~/.dsh/sessions/…/%s/session.v4.jsonl.zstd`（zstd 压缩）" %
      os.path.basename(os.path.dirname(path)))

    with open(OUT, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines) + "\n")

    print("written:", OUT)
    print("users:", len(users), "bots:", len(bots), "tools:", len(tools))
    print("size KB:", round(os.path.getsize(OUT) / 1024))


if __name__ == "__main__":
    main()
