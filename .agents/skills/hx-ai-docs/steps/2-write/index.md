# 2 write: 写正文

只做一件事: 按提纲写 `index.md`. 产物是 mdx 格式的笔记, 组件已全局注册, 不写 import. 组件用法看 `src/components/KBNote/CATALOG.md`

## 先分支

- **照骨架和五拍写** (默认): 直接写全文
- **改写法**: 骨架的节结构或五拍的顺序要和范文不一样 (用户要求的, 或你认为该改的). 先只写核心模型节和一个机制节, 给用户看, 用户确认后再写其余. 没确认不往下写

## 骨架

```text
frontmatter
# 标题
<Lead why claim use />
来源一句话, 带固定版本的来源链接
## 核心模型那一节 (标题就是模型本身)
## 机制一 ... 机制 N (标题是结论, 每节按五拍写)
## 放到我的项目里 (用 <Apply>)
## 什么时候不成立 (用 <Boundary>)
## 留着查 (源码入口, 关键调用顺序, 可运行复现)
```

核心模型节和最后三节不走五拍

## frontmatter

- 字段照范文抄: `title`, `created_at`, `model`, `skill: ["hx-ai-docs"]`, `authors`, `tags`, 以及 `mdx:` 下缩进的 `format: mdx`
- `model` 写当前实际模型在 `references/models.toml` 里的 id, 可带推理强度后缀. 表里没有就先加一个 `[[model]]` 块. 拿不准当前模型就问用户, 不写 `unknown` 占位
- 重写已有笔记: 在原文件上改, 原有的 `hxid` 和 `created_at` 原样保留
- 新建笔记: 不手写 `hxid`. 先跑 `python3 ./scripts/notes/identity/hx_docs_id.py assign` 看计划, 只列出这一篇才加 `--write` 再跑一次. 列出别的笔记就停下问用户

## 每一节怎么写

动笔前跑 `uv run .agents/skills/hx-ai-docs/scripts/writing_rules.py`, 打印的每一条都照做. 五拍的写法见 `steps/2-write/impl/section.md`

- 代码块, 图和组件只在来源里有对应的东西时才放, 不为凑形式造示意代码. 组件每节最多一个, 前后各一两句把它接住
- `<Red>` 或 `<Gold>` 每节最多一处, 不超过 30 字, 标读者最该带走的那句. 第 4 步的 check-kb-note 会查

## 过关条件

- 每个机制节的五拍都能指出来
- 每个代码块都能在固定版本的来源里找到出处, 每张图都对应真结构
- 每个机制节都对上提纲里写的那条裂缝
- 对照 `references/anti-patterns.md`, 三种病一种都没有
- `writing_rules.py` 里标 [自查] 的几条逐条对过
- 新建笔记已经有 `hxid`
- 改写法分支: 用户已确认样稿
