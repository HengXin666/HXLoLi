# Agent Note: ai-docs 文风 lint 查叠词和同节复述, 对比表放开为警告

Status: implemented

Decision-ID: voice-redup-restate

## Code

- `scripts/notes/voice/hx_voice.py`

## Problem

用户对 ai-docs 的要求里有一条: 没有大段文字, 没有叠词, 同一个意思不换个说法再说一遍. 2026-12-12 的对照优先实验稿里, Takeaway, AnalogyCard 和 Recall 反复讲同一句 ("没人说话时睡着不花钱"), 门禁一处都没报. 同时 voice lint 的 `table` 还是 2026-11-08 定的 E 级 "禁用表格", 而 #248 已经允许对比表, check-kb-note 也放开了, 按 skill 第 4 步写的带表笔记一定过不了 lint

## Decision

- `redup` (E, article): AABB 全报 (除 `REDUP_ALLOW`); AA 只报 `REDUP_AA` 里的语素 (尝试态动词, 形容词重叠, ABB 后缀). 不做通用 AA 检测, 因为 "时间间隔" "最大大小" "学生生活" 这类跨词边界的相邻字会误报; 常常, 渐渐, 往往这类副词不在表里, 照常用; "一条条" 这类量词重叠放过
- `restate` (W, article): 同一个 `##` 节里, 两行出现同一段连续 6 个以上汉字就报, 每对行报一次最长的那段. 只比读者读得到的文字: 正文行, 单行组件的子内容, 以及 `RESTATE_TEXT_PROPS` 里的文字 props (Takeaway, AnalogyCard, Hook, Lead); 标题, 代码, 链接文字和数据 props (矩阵格子, 图表标签) 不比. 定为 W, 因为引用同一个名字或数字的重复是正当的, 要人判断
- `table` 改成 W, 超过 10 行数据才报, 和 #248, check-kb-note 同口径; `--allow-table` 关掉它
- 检测在 `voice_repeat.py`, 词表和阈值在 `voice_rules.py`, `writing_rules.py` 把 article 的 W 规则也列出来

## Alternatives considered

- **什么都不做, 靠 skill 第 2 步自查** — 最强理由: 不加规则就没有误报. 否决: 实验稿就是自查过的, 复述还在; 判据写成一句话, 模型自评一定通过
- **复用现有 learned 规则 (在 .hx-voice.toml 里加正则)** — 最强理由: 不改代码. 否决: 叠词要按字重复匹配并带例外, 复述要按节比 n-gram, 单条正则写不出来
- **通用 AA 检测加允许表** — 最强理由: 覆盖所有叠词. 否决: 允许表要列尽跨词边界的组合, 在两篇现存笔记和实验稿上误报远多于真命中
- **restate 也定 E** — 最强理由: 用户要求是硬的. 否决: 节内重复一个专名 (如 "公开仓库的标准 runner") 有时是必要的, E 会逼着作者改写成更绕的说法

## Consequences

- 两篇现存 v1.5 前后的笔记 (oh-my-pi, Spark 省 CI) redup 零命中; Spark 有 1 处 restate 警告
- 叠词表要随语料补: 新的误报加进注释里的排除说明, 新的漏报加进 `REDUP_AA`
- 表格不再是 lint 的 E, 是否该用表靠 skill 第 2 步 "只做对比" 的自查
