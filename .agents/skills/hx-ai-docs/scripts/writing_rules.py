#!/usr/bin/env python3
"""打印 ai-docs 知识页的写作规则: lint 的 article E 级规则加 lint 查不到的内容规则。"""
from __future__ import annotations

import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "scripts" / "notes"))

from voice.voice_rules import E, PARA_LIMIT, RULES  # noqa: E402

PROFILE = "article"
CONTENT_RULES = [
    "代码块只放真跑过的命令和输出, 或从固定版本来源原样摘的代码, 块前一句写出处. 没有真代码就不放, 不为示意编一段",
    "语气对标作者 docs/ 里的技术笔记, 手法见 ai-docs/.hx-voice-profile.md 的 docs 体一节, 不借 blog 随笔的口吻",
    "开头用 <Hook>: 读者自己遇到过的真实需求或痛点加一个具体问题, 接一句定位和架构总览. 不写 \"你有没有想过\" 这类空反问, 不放 > [!NOTE] 钩子",
    "每节先给结论, 再拿读者熟悉的东西类比, 写清哪里一样, 哪里不一样. 找不到贴切的类比就不硬凑",
    "每张图过删除测试: 删掉它读者少知道什么, 说不出就删. 不放装饰图, 头图和生成插画",
    "标题写结论, 不写 0xNN 编号, 不写「介绍」「概述」",
]


def lint_rules() -> list[str]:
    out = []
    for rule in RULES:
        if rule.sev == E and PROFILE in rule.profiles:
            why = rule.why
            if rule.checker == "long_para":
                why = f"{why} (上限 {PARA_LIMIT[PROFILE]} 字)"
            out.append(why)
    return out


def main() -> int:
    n = 0
    print("[lint] 第 4 步 hx_voice.py lint --profile article 会查:")
    for why in lint_rules():
        n += 1
        print(f"{n}. {why}")
    print("[自查] lint 查不到, 第 2 步过关前逐条对:")
    for why in CONTENT_RULES:
        n += 1
        print(f"{n}. {why}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
