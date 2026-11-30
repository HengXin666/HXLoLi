---
name: hx-make-skill
description: "按 Agent Skills 规范与四查 (触发, 结构, 引导, 剪枝) 编写, 拆分或审计一个 skill, 并跑三条门禁"
license: MIT
disable-model-invocation: true
metadata:
  author: Heng_Xin
  version: "2.2"
---

# hx-make-skill

把一次对话, 一套流程或一份草稿变成**符合规范**的 Agent Skill. 产出的是一个目录: `SKILL.md` 加可选的 `agents/openai.yaml` `references/` `scripts/` `assets/`. 下文 `<MS>` 指本 skill 的目录, 在本仓是 `.agents/skills/hx-make-skill`

## 两条不可违反的原则

1. **规范优先.** 字段与约束查 `references/spec-checklist.md`
2. **超长不是压缩问题, 是拆分问题.** 按 "每个分支都要" 与 "只有部分分支要" 把内容分到 L2 (SKILL.md) 和 L3 (`references/` `scripts/` `assets/`)

## 三条硬约定

### 一. 索引写**裸路径 + 一句描述**, 不要写链接

每个路径后面跟一句 "这是什么 / 什么时候读", 这是索引的唯一价值. `references/` `scripts/` `assets/` `steps/` `shared/` `entries/` 下的每个文件都要有这样一根指针: 直接从 SKILL.md 指到, 或由它所在步骤的 `index.md` 指到. 围栏代码里的路径不算指针. L3 文件里的路径一律相对 skill 根目录

```
坏: - [references/spec.md](references/spec.md)  字段约束
坏: - 见 references/spec.md / references/patterns.md / references/anti.md
好: - `references/spec.md`: 写 frontmatter 前, 查字段约束与预算表
```

流程型 skill (有顺序步骤, 或一步有多种做法): 目录按 `references/patterns.md` 第六节建

### 二. 产物文本必须过标点门禁

本 skill 和它创建的 skill 写进自己目录的每一份 Markdown 都受 `references/prose-rules.md` 约束. 新 skill 的 SKILL.md 只写门禁命令, 用 `prose_rules.py` 的真实路径, 不指向本 skill 的文件, 也不复制规则正文: 门禁输出自带规则 id 与说明

新 skill 运行时写进别的仓库的文本 (例如往已有的 AGENTS.md 加一行), 只要求新写的部分过门禁: `printf '%s\n' "<新文本>" | uv run <MS>/scripts/prose_rules.py --check`

### 三. 代码质量是硬上限

skill 若带 `scripts/`, 按代码算. 目录文件数, 单文件行数, `.js`/`.mjs` 禁令, 注释长度与内容见 `references/code-quality.md`, 门禁命令见第五步

## 工作流

新写一个 skill 走第一到第六步. 改造或审计已有 skill: 跳过第一, 二步; 先跑第五步, 把三道门禁的输出和第四步四查发现的问题逐条列给用户, 用户确认后逐条改, 再跑第五, 六步. 拆分是改造的一种, 拆分前先按原则二把每段内容标成 "每个分支都要" 或 "只有部分分支要"

改造与审计的完成条件: 第五步三条全绿, 列给用户的每一条都已改好或由用户明确放弃

### 第一步: 先问清楚

拿到**具体用例**再动笔. 一次只问一个问题, 附推荐答案

- 用户会说什么话来用它? 是用户自己敲名字, 还是要 Agent 自己找到它?
- 典型任务长什么样? 给一个真实例子
- 有反复重写的代码吗 (-> `scripts/`)? 要查的资料 (-> `references/`)? 产出里复用的文件 (-> `assets/`)?

完成条件: 把触发方式, 一句用户原话, 一个真实任务例子, 全部分支 (每个分支一行) 复述给用户, 用户确认后才进第二步; 还有没答的问题就继续问

### 第二步: 先写 L3, 再写 L2

先落 `scripts/` `references/` `assets/`, 最后写 `SKILL.md`: SKILL.md 的职责是指路, 得先知道有哪些东西

完成条件: 第一步列出的每个只有部分分支要的参考都已落成文件, `scripts/` 里每个脚本都对真实输入跑过一次, 退出码和输出符合预期; 这时还没有 SKILL.md

### 第三步: 写 frontmatter, 先定触发方式

- **用户触发**: `disable-model-invocation: true`, 同时 `agents/openai.yaml` 写 `policy.allow_implicit_invocation: false` (模板见 `references/spec-checklist.md` 第 2 节). description 是一句给人看的摘要
- **模型触发**: 两处都不写. description 写 "[做什么] + [什么时候用]", 上限 1024 字符, 写法见 `references/patterns.md` 第一节

判据: 只有 Agent 必须自己找到它, 或别的 skill 要调用它, 才选模型触发. 用户触发的 skill 多到记不住时, 加一个路由 skill, 而不是改成模型触发

要用另一个 skill 时写 `Call the Skill tool with "<name>"`, 一次叫一个. 只有模型触发的 skill 能这样被叫到; 用户触发的只能请用户去敲它的名字. 只按路径读别的 skill 里的文件, 不算调用

完成条件: 两处开关一致 (第五步会查); 用户触发时 description 只有一句, 不含触发词; 模型触发时第一步列出的每个分支在 description 里都有一个触发词, 同义词已经合并, 引导词放在最前面

### 第四步: 写 body, 再做四查

触发已在第三步查过. 剩下三查来自 Matt Pocock 的 writing-for-agents: 上下文负担是常驻窗口的内容每轮都付费, 认知负担是人要记住有哪些 skill, 把东西从一边挪走就是记到另一边

- **结构**: 内容只有两种, 步骤 (按顺序做什么) 和参考 (做的时候要查的定义, 规则, 模板). 每次运行都要的留在 SKILL.md, 只有部分分支要的放到指针后面. 同一个概念的定义, 规则和例外放在同一个标题下
- **引导词**: 一个预训练里本来就有完整含义的词, 顶一段解释, 并在全文重复它. 例: 用 vertical slice 顶 "先做一个小的能跑的完整切片, 不要按层写"; 用 tight 顶 "快, 确定, 开销低". 被测 agent 的思考轨迹里没复述它, 就换一个更强的
- **正面目标**: 用祈使句写想要的行为. "不要 X" 会把 X 拉进上下文, 禁止句只留给没法正面说的硬护栏, 并配上正面目标
- **完成条件**: 每个步骤以完成条件收尾, 既能检查 (分得清做完没有), 又够苛刻. "每个改过的文件都交代到了" 逼出的苦功远多于 "列一个改动清单". Agent 问两三个问题就赶着往下写时, 先收紧完成条件; 仍然赶, 再把后续步骤拆到真正的上下文边界之后 (新会话, 子 Agent, 下一个用户触发的 skill)
- **剪枝**: 同一个意思只留一个出处, 重复的那份会过期; 环境里查得到的 (`--help`, 目录, 配置) 不抄, 只写查不到的约定, 理由和坑; 会过期的状态不写; 每句做删除测试, 删掉后模型行为不变就整句删

完成条件: 每个步骤都有完成条件; 每句都做过删除测试; 全文找不到说了两遍的意思; 能指出至少一个在全文重复出现的引导词; 每个 L3 文件都有一根写明何时读的指针

### 第五步: 校验

```bash
uv run <MS>/scripts/validate_skill.py <skill-dir> --strict # 新写或这次改造的 hx skill
uv run <MS>/scripts/validate_skill.py <skill-dir>          # 没动过的存量, 外部或 vendored skill
uv run <MS>/scripts/prose_rules.py --check <skill-dir>
uv run <MS>/scripts/check_layout.py <skill-dir>
```

校验按档选一条, 加另外两道门禁. 每条检查的规范依据与 "默认 / --strict" 等级见 `references/spec-checklist.md`

完成条件: 三道门禁都退出码 0

### 第六步: forward-test (带 `scripts/` 或不止一个分支的 skill 必做)

开一个新鲜的, 不知道自己在被测的 agent 去用这个 skill. 当前环境派不出子 agent 时, 把测试提示词交给用户在新会话里跑, 这一步记为未完成. 提示词写法, 去污染清单与判定规则见 `references/patterns.md` 第四节

完成条件: 被测 agent 只凭这个 skill 做完了真实任务, 它卡住或做偏的每一处都已改回 skill 并重跑过

## 参考文件

- `references/spec-checklist.md`: 写 frontmatter 与 `agents/openai.yaml` 前, 查字段约束, 预算表, 每条校验的规范依据与等级
- `references/patterns.md`: 写模型触发的 description, 定自由度, 建流程型目录, 做 forward-test 时
- `references/prose-rules.md`: 写或改任何 Markdown 产物前后
- `references/code-quality.md`: skill 带 `scripts/` 时
- `references/troubleshooting.md`: skill 不触发, 加载不了, 或要确认三家 loader 的扫描位置时
- `references/legacy-audit.md`: 改造存量 hx skill 前, 查哪些改动不能顺手做

## 脚本

三道门禁都在第五步跑, 参数看 `--help`

- `scripts/validate_skill.py`: 规范校验门禁
- `scripts/prose_rules.py`: 标点门禁, `--fix` 能改掉一部分
- `scripts/check_layout.py`: 代码体量与注释门禁
- `scripts/checks.py`: 规范形态的检查主体, 要改某条校验规则时读
- `scripts/frontmatter.py`: frontmatter, 指针视图与 `agents/openai.yaml` 的读取及无 PyYAML 回落, 排查解析问题时读
- `scripts/prose_core.py`: 文本门禁的标点表与行角色分析, 要改标点判据时读
