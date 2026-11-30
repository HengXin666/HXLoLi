#!/usr/bin/env python3
"""Code gate for a skill: files per directory, lines per file, banned extensions, comment length and content."""
from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

MAX_FILES_PER_DIR = 6
MAX_LINES = 300
MAX_COMMENT_BLOCK = 10
BANNED_SUFFIXES = {'.js', '.mjs', '.cjs'}
SOURCE_SUFFIXES = {'.ts', '.tsx', '.py', '.sh', '.lua'}
IGNORED_DIRS = {'node_modules', '.git', 'vendor', '__pycache__', '.venv', 'venv', 'dist', 'build'}
IGNORED_SUFFIXES = {'.pyc', '.pyo', '.pyd'}
# Running data under assets/, not source: fonts, wasm, images, and recorded fixtures
ASSET_SUFFIXES = {
    '.ttf', '.otf', '.woff', '.woff2', '.wasm', '.png', '.jpg', '.jpeg', '.webp', '.gif', '.svg',
    '.mp3', '.wav', '.mp4', '.webm', '.json', '.yaml', '.yml', '.toml', '.csv', '.lock',
}
BUDGET_FILE = 'layout.json'


def interesting(path: Path, root: Path) -> bool:
    rel = path.relative_to(root)
    if any(part in IGNORED_DIRS for part in rel.parts):
        return False
    if path.suffix in IGNORED_SUFFIXES:
        return False
    return not any(part.startswith('.') for part in rel.parts)


def budget_of(directory: Path) -> dict:
    path = directory / BUDGET_FILE
    if not path.is_file():
        return {}
    try:
        data = json.loads(path.read_text(encoding='utf-8'))
    except (OSError, json.JSONDecodeError):
        return {}
    return data if isinstance(data, dict) else {}


def vendored_reason(root: Path) -> str | None:
    """The upstream that owns this skill's layout, when the root declares itself vendored."""
    data = budget_of(root)
    if data.get('vendored') and data.get('reason'):
        return str(data['reason'])
    return None


def check_directories(root: Path, files: list[Path], inherited: dict) -> list[str]:
    """C1: files per directory, not counting dotfiles or running data under assets/."""
    problems: list[str] = []
    groups: dict[Path, list[Path]] = {}
    for path in files:
        if path.suffix in ASSET_SUFFIXES and 'assets' in path.relative_to(root).parts:
            continue
        groups.setdefault(path.parent, []).append(path)
    for directory, members in sorted(groups.items()):
        limit = int({**inherited, **budget_of(directory)}.get('maxFiles', MAX_FILES_PER_DIR))
        if len(members) <= limit:
            continue
        rel = directory.relative_to(root).as_posix() or '.'
        reason = budget_of(directory).get('reason')
        suffix = '' if reason else '  -> split the directory, or declare a budget in ' + BUDGET_FILE
        problems.append(rel + ': ' + str(len(members)) + ' files (limit ' + str(limit) + '): '
                        + ', '.join(p.name for p in members[:8]) + suffix)
    return problems


def check_files(root: Path, files: list[Path], inherited: dict) -> list[str]:
    problems: list[str] = []
    for path in files:
        rel = path.relative_to(root).as_posix()
        if path.suffix in BANNED_SUFFIXES:
            problems.append(rel + ': banned extension ' + path.suffix + '; write .ts (see references/code-quality.md)')
        if path.suffix not in SOURCE_SUFFIXES:
            continue
        try:
            count = len(path.read_text(encoding='utf-8', errors='replace').splitlines())
        except OSError:
            continue
        limit = int({**inherited, **budget_of(path.parent)}.get('maxLines', MAX_LINES))
        if count > limit:
            problems.append(rel + ': ' + str(count) + ' lines (limit ' + str(limit) + ')  -> split the module')
    return problems


COMMENT_PREFIXES = {'.py': ('#',), '.sh': ('#',), '.lua': ('--',), '.ts': ('//', '/*', '*'), '.tsx': ('//', '/*', '*')}
DOCSTRING_RE = re.compile(r'''^[rbuRBUfF]{0,2}("""|\'\'\')''')
# C5: Markdown bold or links, and ISO dates; a note path is the redline anchor, not history
MARKDOWN_RE = re.compile(r'\*\*[^*\s][^*]*\*\*|\[[^\]]+\]\([^)]+\)')
DATE_RE = re.compile(r'(?<!\d)\d{4}-\d{2}-\d{2}(?!\d)')
NOTE_PATH_RE = re.compile(r'\.agents/notes/\S+')


def comment_lines(path: Path) -> list[tuple[int, str]]:
    """(line number, text) of every comment line, Python docstring lines included."""
    try:
        lines = path.read_text(encoding='utf-8', errors='replace').split('\n')
    except OSError:
        return []
    prefixes = COMMENT_PREFIXES.get(path.suffix, ('#',))
    found: list[tuple[int, str]] = []
    in_doc = ''
    for index, line in enumerate(lines, 1):
        stripped = line.strip()
        opener = DOCSTRING_RE.match(stripped) if path.suffix == '.py' and not in_doc else None
        inside = bool(in_doc)
        if opener:
            quote = opener.group(1)
            rest = stripped[opener.end():]
            in_doc = '' if rest.endswith(quote) else quote
            inside = True
        elif in_doc and in_doc in stripped:
            in_doc = ''
        if inside or stripped.startswith(prefixes):
            found.append((index, stripped))
    return found


def comment_blocks(path: Path) -> list[tuple[int, int]]:
    """Runs of consecutive comment lines as (start line, length)."""
    blocks: list[tuple[int, int]] = []
    for number, _text in comment_lines(path):
        if blocks and blocks[-1][0] + blocks[-1][1] == number:
            blocks[-1] = (blocks[-1][0], blocks[-1][1] + 1)
        else:
            blocks.append((number, 1))
    return blocks


def check_comments(root: Path, files: list[Path], inherited: dict) -> list[str]:
    """C4 block length and C5 comment content: a one-line file head, no Markdown, no dates."""
    problems: list[str] = []
    for path in files:
        if path.suffix not in SOURCE_SUFFIXES:
            continue
        limit = int({**inherited, **budget_of(path.parent)}.get('maxCommentBlock', MAX_COMMENT_BLOCK))
        rel = path.relative_to(root).as_posix()
        for start, length in comment_blocks(path):
            if length > limit:
                problems.append(rel + ':' + str(start) + ': ' + str(length) + '-line comment block (limit '
                                + str(limit) + ')  -> state what it does; move the reasoning to an Agent Note')
        problems.extend(rel + ':' + item for item in comment_content(path))
    return problems


def comment_content(path: Path) -> list[str]:
    """C5 findings for one file as `line: message`."""
    found: list[str] = []
    lines = comment_lines(path)
    head = [n for n, text in lines if not text.startswith('#!')]
    first = 2 if lines and lines[0][0] == 1 and lines[0][1].startswith('#!') else 1
    run = 0
    while run < len(head) and head[run] == first + run:
        run += 1
    if run > 1:
        found.append(str(first) + ': ' + str(run) + '-line file head comment (limit 1)  -> say what the file does in one line')
    for number, text in lines:
        plain = NOTE_PATH_RE.sub('', re.sub(r'`[^`]*`', '', text))
        if MARKDOWN_RE.search(plain):
            found.append(str(number) + ': Markdown in a comment  -> plain text only')
        if DATE_RE.search(plain):
            found.append(str(number) + ': date in a comment  -> history belongs in git or an Agent Note')
    return found


def run(roots: list[Path]) -> tuple[list[str], list[str]]:
    """Return (problems, notes). A vendored skill contributes a note instead of problems."""
    problems: list[str] = []
    notes: list[str] = []
    for root in roots:
        upstream = vendored_reason(root)
        if upstream is not None:
            notes.append(root.name + ': vendored, layout owned by upstream — ' + upstream)
            continue
        inherited = {k: v for k, v in budget_of(root).items() if k != 'vendored'}
        files = [p for p in sorted(root.rglob('*')) if p.is_file() and interesting(p, root)]
        problems.extend(check_directories(root, files, inherited))
        problems.extend(check_files(root, files, inherited))
        problems.extend(check_comments(root, files, inherited))
    return problems, notes


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description='Skill code-quality gate')
    parser.add_argument('paths', nargs='+', help='skill directories')
    args = parser.parse_args(argv)
    roots = []
    for name in args.paths:
        path = Path(name).resolve()
        if not path.is_dir():
            print('error: ' + str(path) + ' is not a directory', file=sys.stderr)
            return 2
        roots.append(path)
    problems, notes = run(roots)
    for note in notes:
        print('VENDORED ' + note)
    for problem in problems:
        print('ERROR ' + problem)
    if problems:
        print('[check_layout] ' + str(len(problems)) + ' violation(s)')
        return 1
    print('[check_layout] PASS (' + ', '.join(r.name for r in roots) + ')')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
