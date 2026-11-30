#!/usr/bin/env python3
"""Shared vocabulary for the prose gate: the mark tables, the line-role analysis, and path expansion."""
from __future__ import annotations

import re
from pathlib import Path

# Every fullwidth or CJK punctuation mark is banned except 。「」 (U+3002, U+300C, U+300D)
BANNED_RE = re.compile('[\u3000\u3001\u3003\u3004\u3008-\u300B\u300E-\u3011\u3013-\u301F\u3030\u303D'
                       '\u30FB\u2013-\u2015\u2018-\u201F\u2025-\u2027\uFE10-\uFE1F\uFE30-\uFE6F'
                       '\uFF01-\uFF0F\uFF1A-\uFF20\uFF3B-\uFF40\uFF5B-\uFF64]')
# The banned marks --fix rewrites; the rest (dashes, ellipsis, title marks) are reported only
FULLWIDTH_TO_ASCII = {
    '\uFF0C': ',', '\u3001': ',', '\uFF1F': '?', '\uFF01': '!', '\uFF1A': ':', '\uFF1B': ';',
    '\u201C': '"', '\u201D': '"', '\u2018': "'", '\u2019': "'", '\uFF08': '(', '\uFF09': ')',
    '\u3010': '[', '\u3011': ']', '\uFF5E': '~', '\u3000': ' ',
}
TERMINAL_BANNED = set('.,;:!') | {chr(0xFF0C), chr(0xFF1B), chr(0xFF1A), chr(0xFF01), chr(0x3001)}
# 。 和 ? 一样可以收句, 行末出现不算折行也不算 P3
TERMINAL_ALLOWED = {'?', chr(0xFF1F), chr(0x3002)}
NEEDS_SPACE = set(',.?!:;')
LIST_RE = re.compile(r'^\s*(?:[-*+]|\d+[.)])\s')
SKIP_RE = re.compile(r'^\s*(?:```|~~~|    |\t|<)')
INDENT_RE = re.compile(r'^(?:    |\t)')
CJK_RE = re.compile(r'[\u3000-\u303f\u4e00-\u9fff\uff00-\uffef]')


def code_spans(line: str) -> list[tuple[int, int]]:
    """Inline code spans; a run of n backticks closes on the next run of exactly n."""
    runs: list[tuple[int, int]] = []
    index = 0
    while index < len(line):
        if line[index] != '`':
            index += 1
            continue
        end = index
        while end < len(line) and line[end] == '`':
            end += 1
        runs.append((index, end))
        index = end
    spans: list[tuple[int, int]] = []
    used = [False] * len(runs)
    for i, (start, stop) in enumerate(runs):
        if used[i]:
            continue
        width = stop - start
        for j in range(i + 1, len(runs)):
            other_start, other_stop = runs[j]
            if used[j] or other_stop - other_start != width:
                continue
            used[i] = used[j] = True
            spans.append((start, other_stop))
            break
    return sorted(spans)


# A relative path is an identifier, not prose: its dots and dashes take no spaces.
PATH_RE = re.compile(r'(?<![\w/])(?:\.{1,2}/)?[\w.*\-]*[\w\-/*]+\.(?:md|ts|mjs|py|json|ya?ml|sh|html)')
# `.agents`, `.tsx`, `.hx-info.md`: a dot that opens a word is part of a name, not a clause mark.
# A trailing sentence dot is not swallowed, and a dot right after a word, `**`, or a quote is prose.
DOT_IDENT_RE = re.compile(r'(?<![\w.*)\]"\'`\u201d\u2019])\.[A-Za-z][\w-]*(?:\.[a-z0-9][\w-]*)*')
URL_RE = re.compile(r'https?://\S+')
IMAGE_BANG_RE = re.compile(r'!(?=\[)')


def mask_code(line: str, filler: str = ' ') -> str:
    """Blank inline code spans and URLs only. Used where bold and path shapes must stay visible."""
    out = line
    for start, stop in reversed(code_spans(line)):
        out = out[:start] + filler * (stop - start) + out[stop:]
    return URL_RE.sub(lambda m: filler * len(m.group(0)), out)


def mask_identifiers(line: str, filler: str = ' ') -> str:
    """Blank code, link targets, URLs, paths, and dot-led names; bold stays visible."""
    # Match the original line, not a blanked copy, so a dot right after a path stays prose
    chars = list(line)
    protected = [False] * len(line)

    def blank(start: int, stop: int) -> None:
        for index in range(start, stop):
            chars[index] = filler
            protected[index] = True

    for start, stop in code_spans(line):
        blank(start, stop)
    for pattern in (URL_RE, re.compile(r'\]\([^)]*\)'), IMAGE_BANG_RE, PATH_RE):
        for match in pattern.finditer(line):
            blank(match.start(), match.end())
    for match in DOT_IDENT_RE.finditer(line):
        if not any(protected[match.start():match.end()]):
            blank(match.start(), match.end())
    return ''.join(chars)


def mask_inline(line: str, filler: str = ' ') -> str:
    """Blank identifiers and bold runs for the line-end checks, keeping the length aligned."""
    out = mask_identifiers(line, filler)
    return re.sub(r'\*\*([^*]*)\*\*', lambda m: '**' + 'x' * len(m.group(1)) + '**', out)


GLOB_MARK_RE = re.compile(r'(?<=/)\*\*|\*\*(?=/)')


def bold_marks(view: str) -> list[int]:
    """Start index of every `**` that can delimit bold; glob and operator `**` are skipped."""
    marks = []
    for match in re.finditer(r'\*\*', view):
        pos = match.start()
        if GLOB_MARK_RE.match(view, pos):
            continue
        before = view[pos - 1] if pos else ' '
        after = view[pos + 2] if pos + 2 < len(view) else ' '
        if before.isspace() and after.isspace():
            continue
        marks.append(pos)
    return marks


def bold_closers(view: str) -> list[int]:
    """Start index of every `**` that closes a bold run (the 2nd, 4th, ... on the line)."""
    return bold_marks(view)[1::2]


SPLIT_PATH_RE = re.compile(r'/\. (?=[a-z])')
SPLIT_IDENT_RE = re.compile(r'(?:(?<=\s)|^)\. (?=[a-z][\w-]*\.[A-Za-z])')
CJK_GAP_RE = re.compile(CJK_RE.pattern + r' {2,}(?=' + CJK_RE.pattern + ')')


def split_bold_spaces(view: str) -> list[int]:
    """Index of the space in `X. **` where that `**` closes bold: the space kills the closer."""
    out = []
    for pos in bold_closers(view):
        if pos >= 3 and view[pos - 1] == ' ' and view[pos - 2] in NEEDS_SPACE and not view[pos - 3].isspace():
            out.append(pos - 1)
    return out


def damage(line: str) -> list[str]:
    """P6: shapes only an earlier bad respace leaves behind. Code spans and URLs are not inspected."""
    view = mask_code(line, 'x')  # a blanked code span must not read as a gap between CJK
    found = ['space between a mark and its closing ** at col ' + str(i + 1) for i in split_bold_spaces(view)]
    found += ['path split after /. at col ' + str(m.start() + 1) for m in SPLIT_PATH_RE.finditer(view)]
    found += ['dot-led name split at col ' + str(m.start() + 1) for m in SPLIT_IDENT_RE.finditer(view)]
    # A double space between CJK is a deliberate pause, not damage
    return found


def heal(line: str) -> str:
    """Undo the respace damage P6 reports by dropping inserted spaces only."""
    # Same non-space filler as damage(): a space filler makes code look like ` . build.sh`
    view = mask_code(line, 'x')
    drop = set(split_bold_spaces(view))
    drop |= {m.end() - 1 for m in SPLIT_PATH_RE.finditer(view)}
    drop |= {m.end() - 1 for m in SPLIT_IDENT_RE.finditer(view)}
    add = {i + 3 for i in split_bold_spaces(view)}
    out: list[str] = []
    for pos, char in enumerate(line):
        if pos in add and not char.isspace() and char not in ')]}.,;:!?"\'':
            out.append(' ')
        if pos not in drop:
            out.append(char)
    return ''.join(out)


# A line that opens with `**Term**:` starts its own block, like a list item.
DEFINITION_RE = re.compile(r'^\s*\*\*[^*]+\*\*\s*:')


def role_of(line: str, in_list: bool = False) -> str:
    """Line role; an indented line inside a list is a nested item, not indented code."""
    if in_list and INDENT_RE.match(line):
        line = line.lstrip()
    if SKIP_RE.match(line):
        return 'skip'
    if line[:1] in ('#', '|', '>'):
        return 'shallow'
    return 'prose'


def prose_blocks(roles: list[str], lines: list[str]) -> list[tuple[int, int]]:
    """Index ranges of each run of prose lines; a list item starts a new run."""
    blocks: list[tuple[int, int]] = []
    start: int | None = None
    for idx, role in enumerate(roles):
        if role == 'prose' and start is None:
            start = idx
            continue
        if role == 'prose' and (LIST_RE.match(lines[idx]) or DEFINITION_RE.match(lines[idx])):
            blocks.append((start, idx))
            start = idx
            continue
        if role != 'prose' and start is not None:
            blocks.append((start, idx))
            start = None
    if start is not None:
        blocks.append((start, len(roles)))
    return blocks


def analyze(text: str) -> tuple[list[str], list[str], list[str], int]:
    """Return (masked line, role, raw line, body start index)."""
    lines = text.split('\n')
    roles: list[str] = ['skip'] * len(lines)
    masked: list[str] = [''] * len(lines)
    start = 0
    if lines and lines[0].strip() == '---':
        for idx in range(1, len(lines)):
            if lines[idx].strip() == '---':
                start = idx + 1
                break
    fence = False
    in_list = False
    for idx in range(start, len(lines)):
        raw = lines[idx]
        if raw.lstrip().startswith(('```', '~~~')):
            fence = not fence
            continue
        if fence or not raw.strip():
            continue
        if LIST_RE.match(raw):
            in_list = True
        elif not INDENT_RE.match(raw):
            in_list = False
        roles[idx] = role_of(raw, in_list)
        masked[idx] = mask_identifiers(raw, ' ')
    return masked, roles, lines, start

# A clause mark must be followed by a space -- except before a closing mark, a path
# separator, a digit (3.14), or `.` (a range or an ellipsis: `01..03`, `../assets`).
MARK_FOLLOWED_BY = r'[,\.\?!:;](?=[^\s\d\)\]\}/\-*_~."\'\u201d\u2019]|[\u4e00-\u9fff])'

def expand(paths: list[str]) -> tuple[list[Path], list[str]]:
    """Markdown files under the paths, and one problem line per path that is missing or not .md."""
    files: list[Path] = []
    problems: list[str] = []
    for name in paths:
        path = Path(name)
        if path.is_dir():
            files.extend(sorted(p for p in path.rglob('*.md') if p.is_file()))
        elif path.is_file() and path.suffix == '.md':
            files.append(path)
        else:
            problems.append(('not markdown: ' if path.is_file() else 'missing: ') + name)
    return files, problems


def needs_space_at(text: str, index: int) -> bool:
    """True when the clause mark at `index` needs a space; the gate and the fixer both ask here."""
    mark = text[index]
    before = text[index - 1] if index > 0 else ''
    after = text[index + 1] if index + 1 < len(text) else ''
    if mark == '.':
        # `a.mjs`, `1.5`, `v2.0`: an ASCII word character on both sides. CJK is `isalnum()` too,
        # so the guard must be ASCII-only or every Chinese sentence break is silently skipped.
        if before.isascii() and after.isascii() and before.isalnum() and after.isalnum():
            return False
        if '..' in text[max(0, index - 1):index + 2]:
            return False
        if re.search(r'\d\.\d', text[max(0, index - 1):index + 2]):
            return False
    return True


def group_violations(names: list[str], rows: list[tuple[str, int, str, str]]) -> list[str]:
    """
    .agents/notes/implemented/process/2026-10-06-prose-gate-groups-violations-by-file-and-rule.md
    Collapse one row per violation into one row per file, with line numbers grouped by rule.
    """
    by_file: dict[str, dict[str, list[int]]] = {}
    for name, line, rule, _message in rows:
        by_file.setdefault(name, {}).setdefault(rule, []).append(line)
    out: list[str] = []
    for name in names:
        groups = by_file.get(name)
        if not groups:
            continue
        out.append(name)
        for rule, lines in groups.items():
            shown = ', '.join(str(n) for n in lines[:12])
            extra = '' if len(lines) <= 12 else ' (+' + str(len(lines) - 12) + ')'
            out.append('  ' + rule + ' x' + str(len(lines)) + ' @ ' + shown + extra)
    return out