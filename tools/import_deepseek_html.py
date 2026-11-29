#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""把 DeepSeek 网页导出的 HTML 转成 Markdown 片段, 追加到 AI 协作记录"""

import io
import re

from bs4 import BeautifulSoup

SRC = r"D:\deepseek导出\work2 main - DeepSeek.html"
OUT = r"D:\Gimbal_F407_Hardware\docs\12_AI协作记录_附录A_网页对话.md"


def to_md(node):
    """先把行内 code 换成反引号, 再整体取文本"""
    # 行内代码: 替换成 `xxx` (pre 内部的跳过)
    for code in node.find_all("code"):
        if code.find_parent("pre") is None:
            code.replace_with("`" + code.get_text() + "`")

    # pre 块前后加围栏
    for pre in node.find_all("pre"):
        pre.replace_with("\n```\n" + pre.get_text() + "\n```\n")

    text = node.get_text("\n")
    text = re.sub(r"[ \t]+\n", "\n", text)
    text = re.sub(r"\n{3,}", "\n\n", text)

    # 代码块外的单换行拼回段落, 代码块内保留
    parts = text.split("```")
    for i in range(0, len(parts), 2):
        parts[i] = re.sub(r"(?<!\n)\n(?!\n)", "", parts[i])
    text = "```".join(parts)
    text = re.sub(r"[ \t]{2,}", " ", text)
    return text.strip()


def main():
    html = io.open(SRC, encoding="utf-8", errors="replace").read()
    soup = BeautifulSoup(html, "html.parser")

    # 只取"所有回复块"的共同祖先, 避开左侧会话列表
    blocks = soup.select(".ds-markdown")
    node = blocks[0]
    while node.parent is not None and not all((b is node) or (node in b.parents) for b in blocks):
        node = node.parent
    if node.parent is not None and node.name in ("body", "html"):
        node = node.parent
    md = to_md(node)
    # 压缩连续空行
    md = re.sub(r"\n{3,}", "\n\n", md)

    lines = []
    lines.append("# 附录 A · DeepSeek 网页对话导出（work2 main）\n")
    lines.append("> 来源：`work2 main - DeepSeek.html`（2026-11-20 导出）")
    lines.append("> 说明：网页版导出只保留了部分渲染内容，作为协作过程的补充材料。\n")
    lines.append("---\n")
    lines.append(md)

    with io.open(OUT, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines) + "\n")

    print("written:", OUT)
    print("chars:", len(md))


if __name__ == "__main__":
    main()
