# 2 write: 写正文

只做一件事: 按提纲写 `index.md`. 产物是 mdx 格式的笔记, 组件已全局注册, 不写 import. 组件用法看 `src/components/Explainer/CATALOG.md` 和 `src/components/KBNote/CATALOG.md`

## 先分支

- **照骨架写** (默认): 直接写全文
- **改写法**: 骨架或节内顺序要和下面不一样 (用户要求的, 或你认为该改的). 先只写开头, 核心模型节和一个机制节, 给用户看, 用户确认后再写其余. 没确认不往下写

## 骨架

```text
frontmatter
# 标题
<Hook scene question answer lead />   真实需求或痛点, 引出这篇讲的东西
<Takeaway label="一句话" />           定位: 它像什么, 区别在哪
结论清单: 一节一行 "- 节名的短说法: 这节的结论"   读者扫完就知道全篇
![架构总览 ##w1100##](./overview.drawio.svg)   真结构, 可缩放
来源一句话, 带固定版本的来源链接
## 核心模型那一节 (标题就是模型本身)
## 机制一 ... 机制 N (标题是结论, 每节 结论 → 类比 → 正文和图 → 折叠细节)
## 和别的方案比 (CompareMatrix 或 Markdown 表格, 可选)
## 放到我的项目里 (用 <Apply>)
## 什么时候不成立 (用 <Boundary>)
## 留着查 (源码入口, 关键调用顺序, 可运行复现; 末尾 <Recall>, 必写)
```

- 钩子: `scene` 用第一人称写我遇到的事, 或直接陈述一件真实发生的事 (范文: "12 月 9 日起, 我博客的 CDN 同步 PR 一个都没自动合并"); `question` 是读者也会问的那个问题. 不对读者寒暄 (你最近 / 如果你也 / 相信你), voice lint 的 `second-person-hook` 会报; 不写 "你有没有想过" 这类空反问
- `<Hook>` 顶替 `<Lead>`, 两个只能有一个. 核心模型节和最后三节不走节内四步
- 结论清单跟在定位一句后面 (总览图前后都行), 必须在第一个 `##` 之前, 每行一个 `- `. 行数不少于正文节数减一 (篇末三节不算), check-kb-note 会数
- `<Recall>` 每个裂缝一题: 题目是读者只记模型会答错的场景, 答案说为什么, 不把结论原句再抄一遍. 用 `<Hook>` 开头的笔记没有 Recall, check-kb-note 报错

## frontmatter

- 字段照范文抄: `title`, `created_at`, `model`, `skill: ["hx-ai-docs"]`, `authors`, `tags`, 以及 `mdx:` 下缩进的 `format: mdx`
- `model` 写当前实际模型在 `references/models.toml` 里的 id, 可带推理强度后缀. 表里没有就先加一个 `[[model]]` 块. 拿不准当前模型就问用户, 不写 `unknown` 占位
- 重写已有笔记: 在原文件上改, 原有的 `hxid` 和 `created_at` 原样保留
- 新建笔记: 不手写 `hxid`. 先跑 `python3 ./scripts/notes/identity/hx_docs_id.py assign` 看计划, 只列出这一篇才加 `--write` 再跑一次. 列出别的笔记就停下问用户

## 每一节怎么写

动笔前跑 `uv run .agents/skills/hx-ai-docs/scripts/writing_rules.py`, 打印的每一条都照做. 节内四步的写法见 `steps/2-write/impl/section.md`

- 代码块, 图和组件只在来源里有对应的东西时才放, 不为凑形式造示意代码. 图放几张由删除测试定, 不设上限也不凑数; 每个组件前后各一两句把它接住
- 对比用 `<CompareMatrix>` 或 Markdown 表格, 格子要带好坏色或 App 图标时用前者. 表格只做对比 (#248 起允许), 超过 10 行数据 voice lint 报警告, 就拆开或画成图
- 正文 (包括单行 `<Takeaway>` 的内容) 里的美元写成 `\$12`: 站点开了 remark-math, 成对的 `$` 会变成公式. 组件的字符串 props (如 AnalogyCard 的 `diff`) 不过 Markdown, 不用转义. check-kb-note 会查 `$` 后跟数字
- 图表 `<BarCompare>` `<Bullet>` 缩进两格放进 `<DiagramSlot>` 写图题和口径, 不顶格写; 顶格的图表 render_check 会多数一个面板, check-kb-note 也会报
- 叠词 (慢慢, 满满, 干干净净) voice lint 的 `redup` 报错, 必须改; 同一节里重复的短语 `restate` 报警告, 逐处看
- `<Red>` 或 `<Gold>` 每节最多一处, 不超过 30 字, 标读者最该带走的那句. 第 4 步的 check-kb-note 会查

## 过关条件

- 开头有 Hook, 定位一句, 架构总览和一节一行的结论清单; 只读开头就能说出全篇讲什么, 要点是哪几条
- 每个机制节的结论, 类比 (一样 / 不一样) 和裂缝都能指出来; 正文能指出场景, 朴素做法, 为什么坏, 怎么修四拍, 不只是 Takeaway 加 AnalogyCard
- 结论, 类比, 正文和 Recall 互相不复述同一句
- 篇末有 Recall, 每个裂缝一题
- 每个代码块都能在固定版本的来源里找到出处, 每张图都对应真结构
- 每个机制节都对上提纲里写的那条裂缝
- 对照 `references/anti-patterns.md`, 五种病一种都没有
- `writing_rules.py` 里标 [自查] 的几条逐条对过
- 新建笔记已经有 `hxid`
- 改写法分支: 用户已确认样稿
