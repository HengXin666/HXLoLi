# Agent Skills 规范速查 (validation source)

本文是 `scripts/validate_skill.py` 每一条检查的规范依据. 规范来自公开的 Agent Skills 标准与 Anthropic 官方说明

## 1. 目录形态

A skill 是一个目录, 至少含一个 `SKILL.md`

```
skill-name/
├── SKILL.md          # 必需: metadata + instructions
├── scripts/          # 可选: 可执行代码
├── references/       # 可选: 按需读入上下文的文档
├── assets/           # 可选: 只用于产出, 不进上下文
└── ...               # 任意其他文件
```

## 2. Frontmatter 字段

`默认` 是 DSH 真正强制的最小集合, `--strict` 才是社区约定. 两者都要看: 默认档决定"装得上", strict 决定"写得好"

| 字段 | 必需 | 约束 | 默认 | `--strict` |
|---|---|---|---|---|
| `name` | 是 | 1-64 字符; 只允许 `a-z` `0-9` `-`; 不能以 `-` 开头或结尾; 不能有连续 `--`; 必须与父目录名一致; 不含 `<` `>` 与保留词 `anthropic` `claude` | ERROR (缺失, 形态, 尖括号, 保留词) / WARN (超长, 与目录名不一致) | ERROR (全部) |
| `description` | 是 | 1-1024 字符; 不含 `<` `>`; 写法按触发方式, 见 SKILL.md 第三步 | ERROR (缺失, 超长, 尖括号) / WARN (箭头写法, 第一人称, 过短; 模型触发缺触发词; 用户触发含触发词或多于一句) | 箭头写法, 模型触发缺触发词, 用户触发含触发词或多于一句升为 ERROR, 其余同默认 |
| `license` | 否 | 许可证名或指向 bundle 内 license 文件 | - | - |
| `compatibility` | 否 | 1-500 字符; 只在有特定环境要求时才写 | WARN (类型, 超长) | ERROR (类型, 超长) |
| `metadata` | 否 | string -> string 映射 (作者, 版本等) | WARN (非映射) | ERROR (非映射) |
| `disable-model-invocation` | 否 | `true` 即用户触发 | - | - |
| `allowed-tools` | 否 | 空格分隔的预授权工具; **实验性**, 各家支持不一 | - | - |

触发词指 `Use when` `use this` `用于` `当用户` `在用户` `时使用` 之一

### `agents/openai.yaml`

Codex 读这份文件, 别的 loader 不读. 字段含义写在注释里

```yaml
interface:
  display_name: "HX Make Skill"                   # 界面上显示的名字
  short_description: "一句话说明"                  # 列表里显示的一句话
  default_prompt: "Use $hx-make-skill to ..."     # 选中时预填的提示词, $name 指本 skill
policy:
  allow_implicit_invocation: false                # 用户触发写 false; 模型触发删掉整个 policy
```

### 易踩的命名坑

```yaml
name: PDF-Processing   # 大写, 无效
name: -pdf             # 以连字符开头, 无效
name: pdf--processing  # 连续连字符, 无效
name: pdf-processing   # 有效
```

## 3. 三级渐进式披露与预算

| 级别 | 内容 | 何时进上下文 | 预算 | 默认 | `--strict` |
|---|---|---|---|---|---|
| L1 | `name` + `description` | 所有已安装 skill 启动时预载 | 约 100 词 | - | - |
| L2 | `SKILL.md` body | 触发时整篇读入 | 少于 5000 token, 少于 500 行 | WARN (>500 行) | ERROR (>500 行) |
| L3+ | `scripts/` `references/` `assets/` | 按需读取 | 基本无上限 | WARN (>10k 词的 reference) | 同默认 |


## 4. 信息架构规则

| 规则 | 依据 | 默认 | `--strict` |
|---|---|---|---|
| "什么时候用"只能写在 `description`, **不能写在 body** | 官方: body 只在触发后才加载, 所以 body 里的 "When to Use" 段永远不会被读到 | WARN | ERROR |
| 不放 `README.md` / `CHANGELOG.md` / `INSTALLATION_GUIDE.md` / `QUICK_REFERENCE.md` / `CONTRIBUTING.md` | 官方明确禁止: skill 目录是给 agent 用的, 额外文档只增加混乱 | WARN | ERROR |
| `references/` `scripts/` `assets/` `steps/` `shared/` `entries/` 下每个文件都要有指针 (SKILL.md 硬约定一). 校验器在 SKILL.md 与入口页 (`<dir>.md` 或 `<dir>/index.md`) 的围栏外找完整路径, `a.md.bak` 不算指到 `a.md`, 以 `坏:` `错误:` `bad:` 开头的反例行不算; 是否写明何时读靠人工 | 官方: 模型必须知道它存在, 以及什么时候用 | WARN | ERROR |
| 信息不能同时在 SKILL.md 和 `references/` 里重复 | 官方: 二者只能存一份 | 人工检查 | 人工检查 |
| 文件引用用相对路径, 且**不超过一层**; 流程型 skill 的 SKILL.md 到 `steps/<n>/index.md` 再到 `impl/` 例外 | 规范原文: keep file references one level deep, avoid deeply nested chains | WARN (只查 markdown 链接) | WARN |
| SKILL.md 与 `assets/` 以外每个 L3 `.md` 的围栏外, 指向本 skill 已有顶层目录 (如 `references/`) 的路径必须存在, 相对 skill 根或该文件所在目录都算; `<MS>/` 一类前缀后的路径, 以及本 skill 没有的顶层目录不算 | 指针悬空等于没写 | WARN | ERROR |
| 一行列出三个以上裸路径且没有描述 | 本仓约定: 索引写"路径 + 一句这是什么, 什么时候读" | WARN | ERROR |
| 索引用 markdown 链接而不是裸路径 | 本仓约定: 链接把路径付两遍 | WARN | WARN |
| 大 reference 文件 (>10k 词, 一个汉字算一词) 应在 SKILL.md 给出 grep 提示; SKILL.md 里提到该路径的同一行含 `grep` 即算 | 官方建议 | WARN | WARN |
| 触发方式两家一致: `disable-model-invocation: true` 当且仅当 `agents/openai.yaml` 的 `allow_implicit_invocation: false` | 只写一处时, 另一家把它当另一种触发方式 (见第 5 节) | WARN | ERROR |

### 为什么默认档这么松

默认档只对齐 loader 真正强制的集合: 一个一级目录, 可解析的 `name` 与 `description`, `name` 形态合法. 其余全是社区约定, loader 从不检查, 所以默认只报 WARN 且退出码为 0. 反过来, 给外部或 vendored skill 跑 `--strict` 会把上游的写法报成 ERROR, 那没有意义

## 5. 三家 loader 对照

| 维度 | DSH | Claude Code | Codex |
|---|---|---|---|
| 扫描根 | `<project>/.dsh/skills`, `<project>/.agents/skills`, `~/.dsh/skills`, `~/.agents/skills` | `.claude/skills` | 从当前目录逐级向上到仓库根, 每级看 `.agents/skills` |
| 嵌套 `**/SKILL.md` | 不发现, 必须放在扫描根的一级目录下 | 不发现 | 不发现 |
| 目录名与 `name` 不一致 | 仍加载 | 仍加载 | 仍加载 |
| frontmatter 解析失败 | 整个 skill 被静默丢弃, 只打一行 `logger.warn`, 调用时得到 unknown skill | 以空元数据继续加载 body | 跳过该 skill |
| 隐式调用开关 | `disable-model-invocation` | `disable-model-invocation` (为 true 时 description 不进模型上下文) | `agents/openai.yaml` 的 `allow_implicit_invocation` |
| 符号链接目录 | 支持 | 支持 | - |

## 6. 校验器

命令见 SKILL.md 第五步, 另有 `--json` 输出. 退出码: `0` = 通过 (可能有 WARN), `1` = 有 ERROR, `2` = 参数错误

无 PyYAML 时用内置回落解析器, 比 YAML 更严: 拒绝含 `: ` 的裸标量, 没闭合的引号, 闭合引号后的多余文本
