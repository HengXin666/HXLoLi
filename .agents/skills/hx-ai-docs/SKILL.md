---
name: hx-ai-docs
description: "写或重写一篇 HXLoLi ai-docs 知识页: 真实痛点开头, 对照熟悉事物讲核心模型和各机制的裂缝, 只放过了删除测试的图, 按节截图验教学效果"
license: MIT
disable-model-invocation: true
metadata:
  author: Heng_Xin
  version: "1.6"
---

# hx-ai-docs

命令都在 HXLoLi 仓库根运行, 代码块里的路径相对仓库根. 正文里以 `steps/` `scripts/` `references/` 开头的路径在本 skill 目录 `.agents/skills/hx-ai-docs/` 下, 其余路径相对仓库根

一篇 ai-docs 是一个 `index.md` (mdx 格式, 用 KBNote 和 Explainer 组件, 都已全局注册) 加同目录的图: `*.drawio.svg` 架构图和概念图, 少量 `fig-*.svg` 结构图

范文: `ai-docs/004-工具链/004-Spark省CI与个人仓库额度/index.md` (v1.5 起的对照优先写法), 照它的开头, 结论清单和节奏写. 旧的 Lead 写法看 `ai-docs/003-AI/003-Agent-Harness/001-oh-my-pi原生调试与代码审查/index.md`, 只学它的机制节怎么讲裂缝

每篇只讲两样东西: 一个核心模型 (记住它, 细节能自己推出来), 和每个机制的裂缝 (只记模型会想错的地方)

讲法是对照优先: 开头用真实需求或痛点做钩子, 接一句定位, 一张架构总览和一节一行的结论清单; 每节先给结论, 再拿读者熟悉的东西类比 (哪里一样, 哪里不一样), 正文讲裂缝, 只放需要的图, 细节折叠. 节的写法在 `steps/2-write/impl/section.md`

用户对每篇有三条要求, 第 2 步到第 4 步都对着它验

1. 读者一打开就知道这篇讲什么, 要点是哪几条; 重读还能有新收获 (正文的四拍, 折叠细节, Recall)
2. 图, 视频, HTML 演示都讲这一节的具体内容, 让人一眼有直观感受, 不是配图
3. 没有大段文字, 没有叠词, 同一个意思不换个说法再说一遍

## 四步

每步一个文件夹, `index.md` 是契约 (只做什么 / 产物 / 过关条件), 篇幅大的做法放在该步的 `impl/`. 一步的过关条件全满足才进下一步

- `steps/1-model/index.md`: 定落位, 读一手来源, 找出核心模型, 机制和裂缝. 新建和重写已有笔记在这一步分叉
- `steps/2-write/index.md`: 按骨架写 index.md, 开头列各节结论, 每节 结论 → 类比 → 正文和图 → 折叠细节, 篇末 Recall. 要改写法时先给用户看样稿
- `steps/3-figures/index.md`: 每张图过删除测试; 结构和流程优先画 drawio SVG 并留连线出处表, 数字用 Explainer 图表, 动态过程才用视频或 HTML 演示, 不放装饰图
- `steps/4-verify/index.md`: 跑门禁, 用 `pnpm preview` 只编译这一篇, 再用 `scripts/render_check.ts` 按 1440 亮 / 暗和 390 宽渲染, 逐节看截图: 讲清楚没有, 标签有没有被截断. 然后按交付一节提交, 开 PR

## 红线

- **只讲特色机制.** 别家也有的功能不讲, 能从核心模型推出来的细节不单独列, 功能清单, 版本比较, 安装步骤都不写
- **数字只留承载设计决定的.** 例如 "诊断等 500 ms 再转后台" 要留, 内部重试次数不留
- **不编.** 机制, 数字和代码都能在固定版本的来源里找到 (链接写法见第 1 步), 拿不准的标 [不确定]
- **图要有用.** 删掉一张图读者什么都不少, 就删. 不放头图, 氛围图和生成的插画; 生成图只在承载参考信息时用
- **不要一眼 AI.** 不堆徽章和 chip, 不套卡, 不处处灰边, 不用渐变; 博客粉只给当前项和主角

## 参考

- `references/anti-patterns.md`: 五种失败写法, 第 2 步和第 3 步的过关条件用它自查
- `src/components/Explainer/CATALOG.md` (仓库根下): Explainer 组件, drawio 嵌法, 图的规矩和观感底线. KBNote 的在 `src/components/KBNote/CATALOG.md`
- `references/models.toml`: frontmatter `model` 的取值表, 第 2 步写, 第 4 步查
- `scripts/writing_rules.py`: 写作规则清单, 第 2 步动笔前打印, 第 4 步的 lint 查同一份
- `scripts/render_check.ts`: 第 4 步的渲染检查入口. 按节截图和查截断标签在同目录 `scripts/render_sections.ts`, 只被它 import
- `scripts/transcribe/transcribe_cli.py`: 视频音频转写入口, 第 1 步用. 同目录其余模块只被它 import
  - `scripts/transcribe/transcribe_core.py`: 判定输入类型, 建工作目录
  - `scripts/transcribe/transcribe_flow.py`: 按输入类型选字幕或 ASR 链路
  - `scripts/transcribe/transcribe_media.py`: 调 yt-dlp, ffmpeg, FunASR
  - `scripts/transcribe/transcribe_subs.py`: 把 SRT, VTT, ASS 和 ASR 输出归一成 transcript

## 文本规范

本 skill 的文档和它生成的 index.md 遵守 `.agents/skills/hx-make-skill/references/prose-rules.md`, 门禁和允许的误报在第 4 步
