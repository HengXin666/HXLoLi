#!/usr/bin/env python3
"""Readers for SKILL.md frontmatter, its pointer view, and agents/openai.yaml; YAML when available."""
from __future__ import annotations

import re

BLOCK_SCALAR_RE = re.compile(r'[|>][+-]?\d?$')
IMPLICIT_RE = re.compile(r'''allow_implicit_invocation\s*:\s*['"]?(true|false|yes|no)\b''', re.IGNORECASE)
POLICY_RE = re.compile(r'^policy\s*:(.*)$')
BAD_EXAMPLE_RE = re.compile(r'^\s*(?:坏|错误|bad|wrong)\s*:', re.IGNORECASE)


class MiniYamlError(ValueError):
    """Raised by the no-PyYAML fallback when the frontmatter is not valid YAML."""


def mini_yaml(raw: str) -> dict:
    """Top-level key: value parser for when PyYAML is missing; rejects what YAML rejects."""
    lines = raw.splitlines()
    out: dict = {}
    i = 0
    while i < len(lines):
        line = lines[i]
        i += 1
        if not line.strip() or line.lstrip().startswith('#'):
            continue
        if line.startswith((' ', '\t', '-')):
            continue
        if ':' not in line:
            continue
        key, _, val = line.partition(':')
        val = val.strip()
        if BLOCK_SCALAR_RE.match(val):
            # A block scalar carries its value on the following indented lines, not on this one.
            block: list[str] = []
            while i < len(lines) and (not lines[i].strip() or lines[i][:1] in (' ', '\t')):
                block.append(lines[i].strip())
                i += 1
            if val.startswith('>'):
                text = ' '.join(part for part in block if part)
            else:
                text = chr(10).join(block)
            # Keep the key even when the block is empty: a dropped key skips its type check.
            out[key.strip()] = text
            continue
        val = scalar(val, line)
        if val:
            out[key.strip()] = val
    return out


def scalar(val: str, line: str) -> str:
    """One flow scalar: a quoted value must close and be followed by nothing but a comment."""
    shown = ' (got: ' + line.strip()[:60] + ')'
    quote = val[:1]
    if quote in ('"', "'"):
        close = closing_quote(val, quote)
        if close < 0:
            raise MiniYamlError('unterminated ' + quote + ' string' + shown)
        rest = val[close + 1:].strip()
        if rest and not rest.startswith('#'):
            raise MiniYamlError('text after the closing quote' + shown)
        return val[1:close]
    val = val.split(' #', 1)[0].rstrip() if not val.startswith('#') else ''
    if ': ' in val:
        raise MiniYamlError("bare scalar contains ': '; quote the whole value" + shown)
    return val


def closing_quote(val: str, quote: str) -> int:
    """Index of the quote that closes val[0], or -1; '' and \\" are escapes, not closers."""
    index = 1
    while index < len(val):
        char = val[index]
        if quote == '"' and char == '\\':
            index += 2
            continue
        if char == quote:
            if quote == "'" and val[index + 1:index + 2] == "'":
                index += 2
                continue
            return index
        index += 1
    return -1


def frontmatter(text: str) -> tuple[dict | None, str, str]:
    """Return (frontmatter mapping, body, error)."""
    if not text.startswith('---'):
        return None, '', 'SKILL.md does not start with YAML frontmatter'
    match = re.match(r'^---\r?\n(.*?)\r?\n---\r?\n?(.*)$', text, re.DOTALL)
    if not match:
        return None, '', 'frontmatter is not closed with a --- line'
    raw, body = match.group(1), match.group(2)
    try:
        import yaml  # type: ignore

        data = yaml.safe_load(raw)
    except ImportError:
        try:
            data = mini_yaml(raw)
        except MiniYamlError as exc:
            return None, body, 'frontmatter is not valid YAML: ' + str(exc)
    except Exception as exc:  # noqa: BLE001
        return None, body, 'frontmatter is not valid YAML: ' + str(exc)
    if not isinstance(data, dict):
        return None, body, 'frontmatter must be a YAML mapping'
    return data, body, ''


def policy_allows_implicit(text: str) -> bool:
    """Read policy.allow_implicit_invocation from openai.yaml text; a missing key means true."""
    try:
        import yaml  # type: ignore
    except ImportError:
        return policy_fallback(text)
    try:
        data = yaml.safe_load(text)
    except yaml.YAMLError:
        return policy_fallback(text)
    policy = data.get('policy') if isinstance(data, dict) else None
    value = policy.get('allow_implicit_invocation', True) if isinstance(policy, dict) else True
    return str(value).strip().lower() not in ('false', 'no')


def policy_fallback(text: str) -> bool:
    """The same read without PyYAML: comment lines are dropped and the last key wins."""
    lines = [line for line in text.splitlines() if not line.lstrip().startswith('#')]
    for index, line in enumerate(lines):
        head = POLICY_RE.match(line)
        if not head:
            continue
        block = [head.group(1)]
        for child in lines[index + 1:]:
            if child.strip() and not child[0].isspace():
                break
            block.append(child)
        found = IMPLICIT_RE.findall('\n'.join(block))
        return not found or found[-1].lower() in ('true', 'yes')
    return True


def outside_fences(body: str) -> str:
    """The body with fenced code blocks removed, so a path in a code sample points nowhere."""
    kept: list[str] = []
    in_fence = False
    for line in body.splitlines():
        if line.lstrip().startswith(('```', '~~~')):
            in_fence = not in_fence
            continue
        if not in_fence:
            kept.append(line)
    return chr(10).join(kept)


def without_bad_examples(text: str) -> str:
    """The text minus lines marked as a bad example, which point at nothing on purpose."""
    return chr(10).join(line for line in text.splitlines() if not BAD_EXAMPLE_RE.match(line))


def pointer_text(text: str) -> str:
    """The part of a page that can carry a pointer: no fenced code, no bad examples."""
    return without_bad_examples(outside_fences(text))


def mentions(rel: str, text: str) -> bool:
    """True when `rel` appears as a whole path: `a.md` is not mentioned by `a.md.bak`."""
    return re.search(r'(?<![A-Za-z0-9_/])' + re.escape(rel) + r'(?![A-Za-z0-9_.]*[A-Za-z0-9_])', text) is not None
