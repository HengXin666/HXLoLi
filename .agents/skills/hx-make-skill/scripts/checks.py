#!/usr/bin/env python3
"""Budget, information-architecture, and L3 reference-integrity checks for a skill directory."""
from __future__ import annotations

import re
from pathlib import Path

from frontmatter import frontmatter, mentions, outside_fences, policy_allows_implicit, pointer_text

MAX_NAME = 64
MAX_DESC = 1024
MAX_COMPAT = 500
MAX_BODY_LINES = 500
BIG_REFERENCE_WORDS = 10_000

IGNORED_DIRS = {'__pycache__', 'node_modules', '.git', '.venv', 'venv'}
IGNORED_SUFFIXES = {'.pyc', '.pyo', '.pyd'}
BANNED_FILES = {
    'README.md', 'CHANGELOG.md', 'INSTALLATION_GUIDE.md',
    'QUICK_REFERENCE.md', 'CONTRIBUTING.md',
}
NAME_RE = re.compile(r'^[a-z0-9]+(-[a-z0-9]+)*$')
RESERVED_NAME_RE = re.compile(r'anthropic|claude', re.IGNORECASE)
# Arrows stay WARN by default
ARROW_RE = re.compile(r'(?:-+|=)>')
FIRST_PERSON_RE = re.compile(r'^\s*(?:i|you|we|my|our)\b|^\s*\u6211', re.IGNORECASE)
POINTER_ROOTS = {'references', 'scripts', 'assets', 'templates', 'steps', 'entries', 'shared'}
INDEX_PATH_RE = re.compile(r'\b(?:' + '|'.join(sorted(POINTER_ROOTS)) + r')/[A-Za-z0-9_./-]+')
# Directories whose every file needs a pointer from SKILL.md or from its entry page
INDEXED_DIRS = ('references', 'scripts', 'assets', 'steps', 'shared', 'entries')
WORD_RE = re.compile(r'[\u4e00-\u9fff]|[A-Za-z0-9_]+')
# Escaped so the prose fixer cannot rewrite them: dashes, both colons, and two Chinese cue words
DESC_MARKERS = ('\u2014', '\u2013', ' - ', '--', ':', '\uff1a', '\u4ec0\u4e48\u65f6\u5019\u8bfb', '\u7528\u4e8e')
DESC_TEXT_RE = re.compile(r'[A-Za-z\u4e00-\u9fff]')
TRIGGER_RE = re.compile(r'\buse when\b|\buse this\b|用于|当用户|在用户|时使用', re.IGNORECASE)
# A sentence end with more text after it: `.` `!` `?` and their CJK forms
SENTENCE_END_RE = re.compile(r'[.!?\u3002\uff01\uff1f](?=\s*\S)(?![A-Za-z0-9_])')
WHEN_TO_USE_RE = re.compile(r'^#{1,6}\s*(when\s+to\s+use|何时使用|什么时候用|使用时机)', re.IGNORECASE | re.MULTILINE)
# DSH enforces only the layout, a parseable name and description, and the name pattern; the rest is WARN
STRICT = False


def soft(errors: list[str], warns: list[str], message: str) -> None:
    (errors if STRICT else warns).append(message)


def is_noise(path: Path, root: Path) -> bool:
    rel = path.relative_to(root)
    if any(part in IGNORED_DIRS for part in rel.parts):
        return True
    if any(part.startswith('.') for part in rel.parts):
        return True
    return path.suffix in IGNORED_SUFFIXES


def check_name(fm: dict, skill_dir: Path, errors: list[str], warns: list[str]) -> None:
    name = fm.get('name')
    if not name or not isinstance(name, str):
        errors.append('frontmatter: `name` is required')
        return
    if '<' in name or '>' in name:
        errors.append('name must not contain `<` or `>` (got ' + repr(name) + ')')
    if RESERVED_NAME_RE.search(name):
        errors.append('name must not contain the reserved words `anthropic` or `claude` (got ' + repr(name) + ')')
    if len(name) > MAX_NAME:
        soft(errors, warns, 'name is ' + str(len(name)) + ' chars; the spec suggests <= ' + str(MAX_NAME))
    if not NAME_RE.match(name):
        errors.append(
            'name must be lowercase alphanumeric words joined by single hyphens '
            '(got ' + repr(name) + '); no uppercase, no leading/trailing hyphen, no consecutive hyphens'
        )
    if name != skill_dir.name:
        soft(errors, warns, 'name ' + repr(name) + ' and directory ' + repr(skill_dir.name) + ' differ; the spec suggests they match')


def user_invoked(fm: dict) -> bool:
    return str(fm.get('disable-model-invocation', '')).strip().lower() == 'true'


def check_description(fm: dict, errors: list[str], warns: list[str]) -> None:
    desc = fm.get('description')
    if not desc or not isinstance(desc, str) or not desc.strip():
        errors.append('frontmatter: `description` is required')
        return
    if len(desc) > MAX_DESC:
        errors.append('description is ' + str(len(desc)) + ' chars; the limit is ' + str(MAX_DESC))
    if '<' in desc or ARROW_RE.sub('', desc).count('>'):
        errors.append('description must not contain `<` or `>`; they can inject markup into the system prompt')
    elif '>' in desc:
        soft(errors, warns, 'description uses an arrow such as `->`; the official rule bans `>` outright, so prefer words')
    if FIRST_PERSON_RE.match(desc):
        warns.append('description opens in first or second person (`I can` / `You can`); write it in third person or as an imperative')
    has_trigger = TRIGGER_RE.search(desc) is not None
    if user_invoked(fm):
        if has_trigger or SENTENCE_END_RE.search(desc.strip()):
            soft(errors, warns, 'a user-invoked description is one sentence for humans; drop the trigger phrases')
        return
    if not has_trigger:
        soft(errors, warns, 'description has no `Use when ...` trigger phrase; the model only sees name+description, so triggering info must live here')
    if len(desc) < 40:
        warns.append('description is very short; add concrete keywords')


def check_invocation(fm: dict, skill_dir: Path, errors: list[str], warns: list[str]) -> None:
    """
    .agents/notes/implemented/process/2026-11-30-skill-trigger-mode-agrees-across-harnesses.md
    Require the frontmatter switch and agents/openai.yaml to pick the same trigger mode.
    """
    yaml_path = skill_dir / 'agents' / 'openai.yaml'
    text = yaml_path.read_text(encoding='utf-8') if yaml_path.is_file() else ''
    implicit = policy_allows_implicit(text)
    if user_invoked(fm) and implicit:
        soft(errors, warns, 'disable-model-invocation is true but Codex may still invoke it implicitly; '
             'set policy.allow_implicit_invocation: false in agents/openai.yaml')
    elif not user_invoked(fm) and not implicit:
        soft(errors, warns, 'agents/openai.yaml sets allow_implicit_invocation: false but the frontmatter leaves '
             'model invocation on; set disable-model-invocation: true or drop the policy')


def check_optional(fm: dict, errors: list[str], warns: list[str]) -> None:
    compat = fm.get('compatibility')
    if compat is not None and (not isinstance(compat, str) or len(compat) > MAX_COMPAT):
        soft(errors, warns, 'compatibility must be a string of at most ' + str(MAX_COMPAT) + ' chars')
    metadata = fm.get('metadata')
    if metadata is not None and not isinstance(metadata, dict):
        soft(errors, warns, 'metadata must be a YAML mapping')


def check_entry_page(skill_dir: Path, child: Path, text: str, errors: list[str], warns: list[str]) -> None:
    """Each file under a directory with an entry page is named by SKILL.md or by that page."""
    rel = child.relative_to(skill_dir).as_posix()
    pages = [p for p in (skill_dir / (rel + '.md'), child / 'index.md') if p.is_file()]
    seen = text + ''.join(pointer_text(p.read_text(encoding='utf-8', errors='replace')) for p in pages)
    for path in sorted(child.rglob('*')):
        if not path.is_file() or is_noise(path, skill_dir) or path in pages:
            continue
        names = (path.relative_to(skill_dir).as_posix(), path.relative_to(child).as_posix(),
                 path.relative_to(child.parent).as_posix())
        if not any(mentions(name, seen) for name in names):
            soft(errors, warns, names[0] + ' exists but neither SKILL.md nor its entry page points to it')


def check_references(skill_dir: Path, text: str, errors: list[str], warns: list[str]) -> None:
    """Every L3 file must be reachable from SKILL.md, directly or through a directory entry page."""
    for dirname in INDEXED_DIRS:
        directory = skill_dir / dirname
        if not directory.is_dir():
            continue
        for child in sorted(directory.iterdir()):
            rel = child.relative_to(skill_dir).as_posix()
            if child.is_dir():
                if is_noise(child, skill_dir):
                    continue
                has_entry = any(mentions(name, text) for name in (rel + '.md', rel + '/index.md'))
                if has_entry:
                    check_entry_page(skill_dir, child, text, errors, warns)
                    continue
                for path in sorted(p.relative_to(skill_dir).as_posix() for p in child.rglob('*')
                                   if p.is_file() and not is_noise(p, skill_dir)):
                    if not mentions(path, text):
                        soft(errors, warns, path + ' exists but is never referenced from SKILL.md')
                continue
            if not child.is_file() or is_noise(child, skill_dir):
                continue
            if not mentions(rel, text):
                soft(errors, warns, rel + ' exists but is never referenced from SKILL.md')


def check_dangling(skill_dir: Path, errors: list[str], warns: list[str]) -> None:
    """
    .agents/notes/implemented/process/2026-11-30-skill-gates-close-blind-review-holes.md
    A path into a top directory this skill has must exist, in SKILL.md and in every L3 page
    except assets/, whose templates name paths in the project they produce.
    """
    pages = [p for p in sorted(skill_dir.rglob('*.md'))
             if p.is_file() and not is_noise(p, skill_dir) and p.relative_to(skill_dir).parts[0] != 'assets']
    for page in pages:
        raw = page.read_text(encoding='utf-8', errors='replace')
        text = pointer_text(frontmatter(raw)[1] if raw.startswith('---') else raw)
        where = '' if page.name == 'SKILL.md' and page.parent == skill_dir else page.relative_to(skill_dir).as_posix() + ': '
        for match in INDEX_PATH_RE.finditer(text):
            before = match.string[match.start() - 1:match.start()]
            path = match.group(0).rstrip('.')
            top = path.split('/', 1)[0]
            if before == '/' or set(path.strip('/').split('/')) <= POINTER_ROOTS or not (skill_dir / top).is_dir():
                continue
            if not (skill_dir / path).exists() and not (page.parent / path).exists():
                soft(errors, warns, where + path + ' is referenced but does not exist')


def check_body(body: str, skill_dir: Path, errors: list[str], warns: list[str]) -> None:
    lines = body.splitlines()
    if len(lines) > MAX_BODY_LINES:
        soft(errors, warns, 'SKILL.md body is ' + str(len(lines)) + ' lines; the budget is under ' + str(MAX_BODY_LINES))
    if WHEN_TO_USE_RE.search(body):
        soft(errors, warns, 'the body carries a When-to-use section; that information only works in `description`')
    for child in sorted(skill_dir.iterdir()):
        if child.name in BANNED_FILES:
            soft(errors, warns, child.name + ' inside a skill; skills are for agents, not for human READMEs')


def has_words(text: str) -> bool:
    """True when the text carries a description, not just punctuation between two paths."""
    return len(DESC_TEXT_RE.findall(text)) >= 2


def path_described(line: str, matches: list[re.Match], index: int) -> bool:
    """A path is described when real words follow it before the next path."""
    end = matches[index + 1].start() if index + 1 < len(matches) else len(line)
    tail = line[matches[index].end():end]
    stripped = tail.lstrip()
    if stripped.startswith(('(', '\uff08')):
        close = max(stripped.find(')'), stripped.find('\uff09'))
        return has_words(stripped[1:close] if close > 0 else stripped[1:])
    after = -1
    for marker in DESC_MARKERS:
        pos = tail.find(marker)
        if pos >= 0:
            after = max(after, pos + len(marker))
    return after >= 0 and has_words(tail[after:])


def check_index_style(body: str, errors: list[str], warns: list[str]) -> None:
    """Bare paths beat markdown links in an index; a bare path still needs a description."""
    raw_lines = outside_fences(body).splitlines()
    # A path in a link label and the same path as a link target are one path, not two
    scan_lines = [re.sub(r'\]\(([^)]*)\)', lambda m: '](' + ' ' * len(m.group(1)) + ')', line) for line in raw_lines]
    links = [
        m.group(0) for m in re.finditer(r'\[([^\]]+)\]\(([^)]+)\)', chr(10).join(raw_lines))
        if not m.group(2).startswith(('http://', 'https://', '#'))
    ]
    if links:
        warns.append(
            'index has ' + str(len(links)) + " markdown link(s); a bare path costs one copy instead of two. Example: " + links[0]
        )
    for line in scan_lines:
        stripped = line.strip()
        # Inline code is kept: index paths are written in backticks
        matches = list(INDEX_PATH_RE.finditer(stripped))
        if len(matches) < 3:
            continue
        bare = [m.group(0) for i, m in enumerate(matches) if not path_described(stripped, matches, i)]
        if bare:
            soft(
                errors, warns,
                'one line lists ' + str(len(matches)) + ' paths, ' + str(len(bare)) + ' with no description: '
                + stripped[:60] + ' ...; add what each one is and when to read it',
            )
    for match in re.finditer(r'\]\(([^)]+)\)', body):
        target = match.group(1).strip()
        if target.startswith(('http://', 'https://', '#', 'mailto:')):
            continue
        depth = len([part for part in Path(target).parts if part not in ('.', '..')])
        if depth > 2:
            warns.append('reference ' + repr(target) + ' nests more than one level deep; the spec suggests flattening')


def check_reference_size(skill_dir: Path, body: str, warns: list[str]) -> None:
    directory = skill_dir / 'references'
    if not directory.is_dir():
        return
    for path in sorted(directory.rglob('*.md')):
        if is_noise(path, skill_dir):
            continue
        words = len(WORD_RE.findall(path.read_text(encoding='utf-8', errors='replace')))
        if words > BIG_REFERENCE_WORDS:
            rel = path.relative_to(skill_dir).as_posix()
            if any(mentions(rel, line) and 'grep' in line for line in body.splitlines()):
                continue
            warns.append(rel + ' is ~' + str(words) + ' words; add a grep hint in SKILL.md so the agent can locate the right part')


def run(skill_dir: Path) -> tuple[list[str], list[str]]:
    errors: list[str] = []
    warns: list[str] = []
    skill_md = skill_dir / 'SKILL.md'
    if not skill_md.is_file():
        return ['SKILL.md not found in ' + str(skill_dir)], warns
    text = skill_md.read_text(encoding='utf-8')
    fm, body, error = frontmatter(text)
    if error:
        return [error], warns
    assert fm is not None
    check_name(fm, skill_dir, errors, warns)
    check_description(fm, errors, warns)
    check_optional(fm, errors, warns)
    check_invocation(fm, skill_dir, errors, warns)
    check_body(body, skill_dir, errors, warns)
    check_references(skill_dir, pointer_text(body), errors, warns)
    check_dangling(skill_dir, errors, warns)
    check_reference_size(skill_dir, body, warns)
    check_index_style(body, errors, warns)
    return errors, warns
