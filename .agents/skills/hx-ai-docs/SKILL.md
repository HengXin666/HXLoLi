---
name: hx-ai-docs
description: "写或重写一篇 HXLoLi ai-docs 知识页, 从核心模型和各机制的裂缝写到真实渲染截图"
license: MIT
disable-model-invocation: true
metadata:
  author: Heng_Xin
  version: "1.4"
---

# hx-ai-docs

命令都在 HXLoLi 仓库根运行, 代码块里的路径相对仓库根. 正文里以 `steps/` `scripts/` `references/` 开头的路径在本 skill 目录 `.agents/skills/hx-ai-docs/` 下, 其余路径相对仓库根

一篇 ai-docs 是一个 `index.md` (mdx 格式, 用 KBNote 组件) 加同目录的 `fig-*.svg` 结构图

范文: `ai-docs/003-AI/003-Agent-Harness/001-oh-my-pi原生调试与代码审查/index.md`, 照它的密度和节奏写

每篇只讲两样东西: 一个核心模型 (记住它, 细节能自己推出来), 和每个机制的裂缝 (只记模型会想错的地方). 每个机制节按固定的五拍写, 五拍定义在 `steps/2-write/impl/section.md`

## 四步

每步一个文件夹, `index.md` 是契约 (只做什么 / 产物 / 过关条件), 篇幅大的做法放在该步的 `impl/`. 一步的过关条件全满足才进下一步

- `steps/1-model/index.md`: 定落位, 读一手来源, 找出核心模型, 机制和裂缝. 新建和重写已有笔记在这一步分叉
- `steps/2-write/index.md`: 按骨架写 index.md, 机制节按五拍写. 要改写法时先给用户看样稿
- `steps/3-figures/index.md`: 用 `scripts/svgfig.py` 画结构图, 只画真结构
- `steps/4-verify/index.md`: 跑门禁, 用 `scripts/render_check.ts` 在用户的 dev server 上实际渲染两种主题, 亲眼看过每张截图再交

## 红线

- **只讲特色机制.** 别家也有的功能不讲, 能从核心模型推出来的细节不单独列, 功能清单, 版本比较, 安装步骤都不写
- **数字只留承载设计决定的.** 例如 "诊断等 500 ms 再转后台" 要留, 内部重试次数不留
- **不编.** 机制, 数字和代码都能在固定版本的来源里找到 (链接写法见第 1 步), 拿不准的标 [不确定]

## 参考

- `references/anti-patterns.md`: 三种失败写法, 第 2 步的过关条件用它自查
- `references/models.toml`: frontmatter `model` 的取值表, 第 2 步写, 第 4 步查
- `scripts/writing_rules.py`: 写作规则清单, 第 2 步动笔前打印, 第 4 步的 lint 查同一份
- `scripts/transcribe/transcribe_cli.py`: 视频音频转写入口, 第 1 步用. 同目录其余模块只被它 import
  - `scripts/transcribe/transcribe_core.py`: 判定输入类型, 建工作目录
  - `scripts/transcribe/transcribe_flow.py`: 按输入类型选字幕或 ASR 链路
  - `scripts/transcribe/transcribe_media.py`: 调 yt-dlp, ffmpeg, FunASR
  - `scripts/transcribe/transcribe_subs.py`: 把 SRT, VTT, ASS 和 ASR 输出归一成 transcript

## 文本规范

本 skill 的文档和它生成的 index.md 遵守 `.agents/skills/hx-make-skill/references/prose-rules.md`, 门禁和允许的误报在第 4 步
