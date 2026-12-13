#!/usr/bin/env python3
"""打印 ai-docs 知识页的写作规则: lint 的 article 规则 (E 和 W) 加 lint 查不到的内容规则。"""
from __future__ import annotations

import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "scripts" / "notes"))

from voice.voice_rules import E, PARA_LIMIT, RULES, W  # noqa: E402

PROFILE = "article"
CONTENT_RULES = [
    "代码块只放真跑过的命令和输出, 或从固定版本来源原样摘的代码, 块前一句写出处. 没有真代码就不放, 不为示意编一段",
    "语气对标作者 docs/ 里的技术笔记, 手法见 ai-docs/.hx-voice-profile.md 的 docs 体一节, 不借 blog 随笔的口吻",
    "开头用 <Hook>: scene 用第一人称写我遇到的事, 或直接陈述一件真实发生的事, 问题是读者也会问的那个. 不对读者寒暄, 不写 \"你有没有想过\" 这类空反问, 不放 > [!NOTE] 钩子",
    "总览后面一节一行列结论, 读者扫完开头就知道全篇讲什么, 要点是哪几条",
    "每节先给结论, 再拿读者熟悉的东西类比, 写清哪里一样, 哪里不一样. 找不到贴切的类比就不硬凑",
    "机制节的正文写出 场景, 朴素做法, 为什么坏, 怎么修 四拍. 结论, 类比和正文各说各的, 不换个说法再讲一遍",
    "每张图, 视频和 HTML 演示都过删除测试: 删掉它读者少知道什么, 说不出就删. 它要讲的是这一节的具体内容, 让人一眼有直观感受; 不放装饰图, 头图和生成插画",
    "标题写结论, 不写 0xNN 编号, 不写「介绍」「概述」",
]


def lint_rules(sev: str) -> list[str]:
    out = []
    for rule in RULES:
        if rule.sev == sev and PROFILE in rule.profiles:
            why = rule.why
            if rule.checker == "long_para":
                why = f"{why} (上限 {PARA_LIMIT[PROFILE]} 字)"
            out.append(why)
    return out


def main() -> int:
    n = 0
    print("[lint] 第 4 步 hx_voice.py lint --profile article 会查, 报出来必须改:")
    for why in lint_rules(E):
        n += 1
        print(f"{n}. {why}")
    print("[lint 警告] 同一个 lint 会报, 逐处看过再决定改不改:")
    for why in lint_rules(W):
        n += 1
        print(f"{n}. {why}")
    print("[自查] lint 查不到, 第 2 步过关前逐条对:")
    for why in CONTENT_RULES:
        n += 1
        print(f"{n}. {why}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
