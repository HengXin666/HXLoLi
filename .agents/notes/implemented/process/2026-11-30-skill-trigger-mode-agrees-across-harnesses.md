# Agent Note: skill 的触发方式在两家 harness 里必须一致

Status: implemented

Decision-ID: skill-trigger-mode-agrees-across-harnesses

## Code

- `.agents/skills/hx-make-skill/scripts/checks.py`

## Problem

一个 skill 是用户触发还是模型触发, 由两处开关决定: frontmatter 的 `disable-model-invocation` (DSH 与 Claude Code 读) 和 `agents/openai.yaml` 的 `policy.allow_implicit_invocation` (Codex 读). 没有 `openai.yaml` 时 Codex 按默认允许隐式调用

2026-11-30 扫描 HXLoLis 与子仓: 写了 `disable-model-invocation: true` 的 8 个 skill 里, 只有 `hx-tdd` 与 `hx-agent-code` 在 `openai.yaml` 里写了 `false`. `hx-make-skill` 自己写的是 `true`, 在 Codex 里是模型触发, 在另两家是用户触发. 校验器不看这一对开关, 所以一直 PASS

同时, 校验器对每个 skill 都要求 description 带 `Use when`. 用户触发时 description 不进模型上下文, 只给人看, 照规范写一句人话摘要反而被报 WARN

## Decision

`checks.py` 加 `check_invocation`: 读 `agents/openai.yaml` 的 `allow_implicit_invocation`, 缺失按 `true` 处理. 读取放在 `frontmatter.py`: 有 PyYAML 时用它解析, 没有时回落到正则, 回落先丢掉注释行再取最后一个匹配. frontmatter 为用户触发而 Codex 允许隐式调用, 或反过来, 默认档报 WARN, `--strict` 报 ERROR. 用 `soft()` 是因为这是约定, loader 不强制

`check_description` 在用户触发时不要求 `Use when`, 也不报过短; 反过来要求 description 只有一句且不含触发词, 模型触发缺触发词时用 `soft()` (这两条随 skill-gates-close-blind-review-holes 加入)

## Alternatives considered

- **什么都不做**: 最强理由是 SKILL.md 和 spec-checklist 已经写了两处开关. 否决: 本仓实际 8 个里错了 6 个, 包括规则的真身 hx-make-skill 自己, 说明靠文字没人记得住
- **复用现有方案, 只改文档**: 在 SKILL.md 第三步写清两处都要设. 否决: 和上一条同理, 校验器的价值就在于不靠人读
- **让 Codex 侧以 frontmatter 为准, 自动生成 openai.yaml**: 否决: openai.yaml 还有 interface 字段要人写, 生成会覆盖人的内容; 且这会把一个检查变成一个写文件的副作用
- **只用正则, 不用 PyYAML**: 最强理由是校验器无第三方依赖, 这个字段只是一行 `key: value`. 否决: 盲审复现了正则读到注释掉的那一行, 两家不一致也报 PASS. 改成有 PyYAML 就用, 没有才回落, 依旧不是硬依赖

## Consequences

- hx-make-skill 的 `openai.yaml` 改为 `false`, strict 全绿
- hx-note, hx-ai-docs, hx-code-quality, hx-anime-karaoke-ass, hx-kfx 在 strict 下会报这一条, 默认档只报 WARN, 不阻断现有流程. 是否给它们补 `openai.yaml`, 逐个决定
- 依据: mattpocock/skills 提交 9d775f4 的 `.agents/invocation.md`, 以及它 CHANGELOG 1.2.2 修过的同类问题 (writing-for-agents 在 Codex 里被过滤掉)
