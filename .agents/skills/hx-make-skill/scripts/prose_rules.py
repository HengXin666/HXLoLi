#!/usr/bin/env python3
"""Prose gate for skill text: check or fix punctuation, line ends, and wrapped sentences (rules P1 to P6)."""
from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

from prose_core import (BANNED_RE, CJK_RE, FULLWIDTH_TO_ASCII, MARK_FOLLOWED_BY, NEEDS_SPACE, TERMINAL_ALLOWED,
                        TERMINAL_BANNED, analyze, bold_closers, code_spans, damage, expand,
                        group_violations, heal, mask_code, mask_identifiers, mask_inline,
                        needs_space_at, prose_blocks)


def check_spacing(body: str, lineno: int, out: list[tuple[int, str, str]]) -> None:
    """
    .agents/notes/implemented/process/2026-10-05-skill-artifacts-obey-prose-and-size-gates.md
    P2: a mark that ends a clause must be followed by one space.
    """
    for match in re.finditer(MARK_FOLLOWED_BY, body):
        if needs_space_at(body, match.start()):
            out.append((lineno, 'P2', 'no space after ' + repr(match.group(0))))


def _in_frozen_dir(path: Path, root: Path) -> bool:
    """True when a directory between path and root declares frozen."""
    current = path.resolve()
    anchor = root.resolve()
    while True:
        if _frozen_here(current):
            return True
        if current == anchor or current.parent == current:
            return False
        current = current.parent


def _frozen_here(directory: Path) -> bool:
    declaration = directory / 'layout.json'
    if not declaration.is_file():
        return False
    try:
        data = json.loads(declaration.read_text(encoding='utf-8'))
    except (OSError, json.JSONDecodeError):
        return False
    return bool(isinstance(data, dict) and data.get('frozen'))


def _under(path: Path, root: Path) -> bool:
    try:
        path.resolve().relative_to(root.resolve())
        return True
    except ValueError:
        return False


def vendored_reason(root: Path) -> str | None:
    """The upstream that owns this skill's text, when the skill root declares itself vendored."""
    if not root.is_dir():
        return None
    declaration = root / 'layout.json'
    if not declaration.is_file():
        return None
    try:
        data = json.loads(declaration.read_text(encoding='utf-8'))
    except (OSError, json.JSONDecodeError):
        return None
    if isinstance(data, dict) and data.get('vendored') and data.get('reason'):
        return str(data['reason'])
    return None


def scan(text: str) -> list[tuple[int, str, str]]:
    """Return (line number, rule id, message) for every violation in `text`."""
    out: list[tuple[int, str, str]] = []
    masked, roles, lines, _ = analyze(text)
    for idx, role in enumerate(roles):
        if role == 'skip':
            continue
        body = masked[idx]
        for char in sorted(set(BANNED_RE.findall(body))):
            ascii_form = FULLWIDTH_TO_ASCII.get(char)
            hint = ' -> ' + repr(ascii_form) if ascii_form else '; rewrite it with English punctuation'
            out.append((idx + 1, 'P1', 'fullwidth ' + char + hint))
        check_spacing(body, idx + 1, out)
        out.extend((idx + 1, 'P6', message) for message in damage(lines[idx]))
    tail_view = [mask_inline(line, 'x') for line in lines]
    for begin, end in prose_blocks(roles, lines):
        for idx in range(begin, end):
            tail = tail_view[idx].rstrip()
            if not tail:
                continue
            last = tail[-1]
            if idx < end - 1:
                # A paragraph is one line. Every continuation line is a hard wrap unless it
                # legitimately closes a sentence of its own, which only `?` or `。` can do.
                if last not in TERMINAL_ALLOWED:
                    out.append((idx + 1, 'P4', 'hard wrap: the paragraph continues on the next line'))
            elif last in TERMINAL_BANNED:
                out.append((idx + 1, 'P3', 'line ends with ' + repr(last) + '; only ? or 。 may close a sentence'))
            if tail.lstrip()[:1] in TERMINAL_BANNED:
                out.append((idx + 1, 'P5', 'line starts with a break mark; merge it into the previous line'))
    return sorted(out)

def _respace(line: str) -> str:
    """Insert the missing space after a clause mark, judged on the same masked view as P2."""
    masked = mask_identifiers(line, ' ')
    cuts = [m.start() + 1 for m in re.finditer(MARK_FOLLOWED_BY, masked)
            if needs_space_at(masked, m.start())]
    for cut in reversed(cuts):
        line = line[:cut] + ' ' + line[cut:]
    return line


def normalize(text: str) -> str:
    """Rewrite `text` into the gate's shape: halfwidth marks, one space after, no hard wraps."""
    _, roles, lines, _ = analyze(text)
    for idx, role in enumerate(roles):
        if role != 'skip' and lines[idx].strip():
            lines[idx] = _respace(_convert(heal(lines[idx])))
    for begin, end in reversed(prose_blocks(roles, lines)):
        lines[begin:end] = [_merge(lines[begin:end])]
    return '\n'.join(lines)


def _convert(line: str) -> str:
    """Halfwidth marks, one space after each. Code spans are located the same way the judge does."""
    spans = code_spans(line)
    protected = [False] * len(line)
    for start, stop in spans:
        for index in range(start, stop):
            protected[index] = True
    # A mark right before a closing `**` takes its space after the `**`: `X. **` kills the closer.
    closers = set(bold_closers(mask_code(line)))
    space_before: set[int] = set()
    # The space moved past a closing ** still cannot land in front of punctuation.
    no_lead = set('.,;:!?)]}') | {chr(0xFF0C), chr(0x3002), chr(0xFF1B), chr(0xFF1A), chr(0xFF01)}
    out: list[str] = []
    for pos, char in enumerate(line):
        if pos in space_before and not char.isspace() and char not in no_lead:
            out.append(' ')
        if protected[pos]:
            out.append(char)
            continue
        ascii_form = FULLWIDTH_TO_ASCII.get(char)
        if ascii_form is None:
            out.append(char)
            continue
        nxt = line[pos + 1] if pos + 1 < len(line) else ''
        if ascii_form in NEEDS_SPACE and pos + 1 in closers:
            out.append(ascii_form)
            space_before.add(pos + 3)
        elif ascii_form in NEEDS_SPACE and nxt and not nxt.isspace():
            out.append(ascii_form + ' ')
        else:
            out.append(ascii_form)
    return ''.join(out)


def _merge(block: list[str]) -> str:
    """Join a paragraph into one line. No mark is dropped: P3 and P5 stay for a hand edit."""
    merged = block[0].rstrip()
    for piece in block[1:]:
        nxt = piece.strip()
        if _needs_space(merged, nxt):
            merged += ' '
        merged += nxt
    return merged


def _needs_space(left: str, right: str) -> bool:
    """A mark's trailing space (rule 2) is mandatory; two CJK runs join bare."""
    if not left or not right:
        return False
    if left[-1] == chr(0x3002):
        return False  # 中文句号后不补空格
    if left[-1] in TERMINAL_BANNED or left[-1] in TERMINAL_ALLOWED:
        return True
    if CJK_RE.search(left[-1]) is not None:
        return False
    return right[:1] not in '、。，：；）」』】》?!'



def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description='Skill artifact prose gate')
    parser.add_argument('paths', nargs='*', help='markdown files or directories; default reads stdin')
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--check', action='store_true', help='report violations and exit 1 on any (the default)')
    group.add_argument('--fix', action='store_true', help='rewrite files in place')
    parser.add_argument('--list', action='store_true', dest='list_only', help='print violations without failing')
    args = parser.parse_args(argv)

    if not args.paths:
        data = sys.stdin.read()
        if args.fix:
            sys.stdout.write(normalize(data))
            return 0
        hits = scan(data)
        for line, rule, message in hits:
            print('stdin:' + str(line) + ': ' + rule + ' ' + message)
        return 1 if hits and not args.list_only else 0

    files, problems = expand(args.paths)
    status = 0
    for problem in problems:
        print('[prose_rules] ' + problem, file=sys.stderr)
        status = 2
    skips = [name for name in args.paths if vendored_reason(Path(name)) is not None]
    for name in skips:
        print('VENDORED ' + name + ': upstream owns this text — ' + str(vendored_reason(Path(name))))
    total = 0
    rows: list[tuple[str, int, str, str]] = []
    order: list[str] = []
    for path in files:
        if any(_under(path, Path(name)) for name in skips):
            continue
        if any(_under(path, Path(n)) and _in_frozen_dir(path, Path(n)) for n in args.paths if Path(n).is_dir()):
            continue
        original = path.read_text(encoding='utf-8')
        if args.fix:
            fixed = normalize(original)
            left = len(scan(fixed))
            if fixed != original:
                path.write_text(fixed, encoding='utf-8')
            if fixed != original or left:
                print('[prose_rules] ' + ('fixed' if fixed != original else 'unchanged') + ': ' + str(path)
                      + (' (' + str(left) + ' left for a hand edit, see --check)' if left else ''))
            continue
        hits = scan(original)
        if not hits:
            continue
        order.append(str(path))
        total += len(hits)
        rows.extend((str(path), line, rule, message) for line, rule, message in hits)
    if args.fix:
        return status
    if rows:
        for row in group_violations(order, rows):
            print(row)
    if total:
        print('[prose_rules] ' + str(total) + ' violation(s) in ' + str(len(files)) + ' file(s)', file=sys.stderr)
        if not args.list_only:
            status = 1
    return status


if __name__ == '__main__':
    raise SystemExit(main())
