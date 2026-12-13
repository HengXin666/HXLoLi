"""叠词与同节复述两个 checker: 输入掩码后的正文, 返回 [(行号, 说明)]。"""
from __future__ import annotations

import re

from voice.voice_rules import REDUP_AA, REDUP_ALLOW, RESTATE_TEXT_PROPS

CJK = "\u4e00-\u9fff"
AABB_RE = re.compile(rf"([{CJK}])\1([{CJK}])\2")
AA_RE = re.compile(rf"([{CJK}])\1")
RUN_RE = re.compile(rf"[{CJK}]+")
# 掩码会把 ](目标) 换成空格, 链接只剩 "[文字" 加一串空格
LINK_TEXT_RE = re.compile(r"\[[^\[\]\n]*?(?:\]|(?= {2,}|$))")
JSX_OPEN_RE = re.compile(r"^\s*<([A-Z]\w*)")
PROP_RE = re.compile(r"""(\w+)=(?:"([^"]*)"|'([^']*)'|\{<>(.*?)</>\})""", re.S)


def check_redup(masked: str, _limit: int) -> list[tuple[int, str]]:
    """AABB 除 REDUP_ALLOW 外都报; AA 只报 REDUP_AA 里的语素, 前面是「一」的量词重叠 (一条条) 放过"""
    out: list[tuple[int, str]] = []
    for lineno, ln in enumerate(masked.splitlines(), 1):
        if ln.lstrip().startswith("#"):
            continue
        spans: list[tuple[int, int]] = []
        for m in AABB_RE.finditer(ln):
            if m.group(1) != m.group(2) and m.group(0) not in REDUP_ALLOW:
                spans.append((m.start(), m.end()))
                out.append((lineno, f"叠词「{m.group(0)}」"))
        for m in AA_RE.finditer(ln):
            word = m.group(0)
            if word not in REDUP_AA:
                continue
            if any(a <= m.start() < b for a, b in spans):
                continue
            if m.start() > 0 and ln[m.start() - 1] == "一":
                continue
            ctx = ln[max(0, m.start() - 4):m.end() + 4].strip()
            out.append((lineno, f"叠词「{word}」: {ctx}"))
    return out


def _jsx_text(chunk: str) -> str:
    """一段 JSX 只留读者读得到的文字 props (RESTATE_TEXT_PROPS), 数据 props 丢掉。"""
    m = JSX_OPEN_RE.match(chunk)
    if not m:
        return ""
    keep = RESTATE_TEXT_PROPS.get(m.group(1))
    if not keep:
        return ""
    parts = [next(v for v in g[1:] if v) for g in PROP_RE.findall(chunk) if g[0] in keep and any(g[1:])]
    if "children" in keep:
        body = re.search(rf"^\s*<{m.group(1)}\b[^>]*>(.*)</{m.group(1)}>\s*$", chunk, re.S)
        if body:
            parts.append(body.group(1))
    return " ".join(parts)


def _section_lines(masked: str) -> list[list[tuple[int, str]]]:
    """按 ## 切节, 每节给 (行号, 可读文字); 标题行不算, JSX 只取文字 props, 容器组件的子内容按正文算。"""
    sections: list[list[tuple[int, str]]] = [[]]
    lines = masked.splitlines()
    i = 0
    while i < len(lines):
        ln = lines[i]
        if re.match(r"^#{1,2}\s", ln):
            sections.append([])
            i += 1
            continue
        if ln.lstrip().startswith("#"):
            i += 1
            continue
        if JSX_OPEN_RE.match(ln):
            start, chunk = i, ln
            name = JSX_OPEN_RE.match(ln).group(1)
            single = re.search(rf"(/>|</{name}>)\s*$", ln)
            container = re.search(r"[^/]>\s*$", ln) and not single
            while not single and not container and i + 1 < len(lines):
                i += 1
                chunk += "\n" + lines[i]
                if re.search(r"/>\s*$", lines[i]) or re.match(rf"^\s*</{name}>", lines[i]):
                    break
            sections[-1].append((start + 1, _jsx_text(chunk)))
            i += 1
            continue
        if re.match(r"^\s*</[A-Z]\w*>\s*$", ln):
            i += 1
            continue
        sections[-1].append((i + 1, ln))
        i += 1
    return sections


def _longest_common(xs: list[str], ys: list[str], n: int) -> str:
    best = ""
    for a in xs:
        for b in ys:
            for i in range(len(a)):
                for j in range(i + max(n, len(best) + 1), len(a) + 1):
                    if a[i:j] not in b:
                        break
                    best = a[i:j]
    return best


def check_restate(masked: str, limit: int) -> list[tuple[int, str]]:
    """同一节里两处 (不同行) 出现同一个连续 limit 个以上汉字的短语, 每对行报一次, 报最长的那段; 链接文字是引用的标题, 不比"""
    out: list[tuple[int, str]] = []
    for sec in _section_lines(masked):
        runs = {no: RUN_RE.findall(LINK_TEXT_RE.sub(" ", t)) for no, t in sec}
        seen: dict[str, int] = {}
        pairs: dict[tuple[int, int], None] = {}
        for no, line_runs in runs.items():
            for run in line_runs:
                for k in range(len(run) - limit + 1):
                    g = run[k:k + limit]
                    first = seen.setdefault(g, no)
                    if first != no:
                        pairs.setdefault((first, no), None)
        for a, b in pairs:
            phrase = _longest_common(runs[a], runs[b], limit)
            out.append((b, f"和第 {a} 行重复「{phrase}」"))
    return out
