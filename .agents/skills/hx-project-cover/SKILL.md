---
name: hx-project-cover
description: "给 HengXin666 的仓库画项目封面主视觉: 读 README 与代码提炼这个项目在做什么, 写成看板娘 (HX-AIOA 头图那位白大褂少女) 正在做这件事的画面, 用参考图生成 2:1 插画, 裁成 1200x600 webp 放进 HXLoLi 的 static/img/projects/art/, 由同步脚本叠上仓库名与近 30 天提交柱做成首页项目条带的封面. Use when 用户说 给这个项目画个封面, 新项目进了活跃前十没有主视觉, 封面不贴切要重画, 按项目特性生成封面, 或要给别处 (README 头图, 分享卡) 复用同一种项目主视觉的时候."
license: MIT
disable-model-invocation: false
metadata:
  author: Heng_Xin
  version: "1.0"
---

# hx-project-cover

一张封面要让人一眼看出这个仓库是干什么的。画面里永远是同一位看板娘, 她正在亲手做这个项目做的事, 道具全部来自项目本身的功能。

范例: `references/prompts.md` 里 2026-11-29 用户认可的 10 张 (HX-AIOA, HX-UI, HXLoLi 等), 照它们的密度写。

## 为什么这样画

2026-11-29 连着被否了三版, 每版都是一种病。

| 被否的做法 | 用户原话 | 病根 |
|---|---|---|
| 按仓库名首字母和语言色生成的几何卡 | 你生成的那些图不行 | 换个名字也成立, 和项目无关 |
| 项目图标套一个光环加提交柱 | 按项目特性去生成, 不然封面有什么用 | 图标太小, 看不出项目做什么 |
| 第四版: 看板娘在做项目的事 | 这个就好看多了, 这个图片我允许了 | 通过 |

判据只有一条: 把封面上的仓库名遮住, 熟悉这个项目的人仍能认出是哪个。

## 步骤

| 步骤 | 只关心 | 契约 |
|---|---|---|
| 1 调研 | 这个项目最有画面感的 3 到 5 个功能 | `steps/1-research/index.md` |
| 2 写提示词 | 把功能变成看板娘的动作与道具, 守住版式 | `steps/2-prompt/index.md` |
| 3 生成与自审 | 用参考图生成, 逐张看, 不合格重画 | `steps/3-generate/index.md` |
| 4 发布 | 裁图, 放进 art 目录, 跑同步, 看最终封面 | `steps/4-publish/index.md` |

一次画多个项目时, 每个项目各走完 1 到 3, 最后一起走 4。

## 固定不变的东西

- 参考图 `assets/ref-mascot.png`: HX-AIOA 的头图, 每次生成都要带上, 保证十几张是同一个人。
- 版式: 画面主体在右侧 60%, 左侧 40% 留暗色空白, 封面的字压在那里。
- 配色: 底色 `#0d1117` 深夜蓝, 光用站点粉 `#ff88ff`, 紫 `#bc8cff`, 青 `#58c4ff`, 项目自带品牌色时可以换一种 (CF-Drive 用了 Cloudflare 橙)。
- 画里不许有任何文字, 字母, 数字, logo 与水印, 字全部由同步脚本用 SVG 叠加。

## 产物位置

- 主视觉: HXLoLi 仓库 `static/img/projects/art/<仓库名小写>.webp`, 1200x600, 每张不超过 120 KB。
- 封面成品: `scripts/sync-github-profile.mjs` 读到主视觉后生成 `static/img/projects/<仓库名小写>.svg`, 不要手改。
- 封面优先级与活跃项目规则在 HXLoLi 的 `.agents/notes/implemented/feature/2026-11-29-github-sync-and-home-stats.md`。

## 门禁

本 skill 的文本受 hx-make-skill 的文本规范约束, 脚本受它的代码质量上限约束。

```bash
uv run .agents/skills/hx-make-skill/scripts/validate_skill.py .agents/skills/hx-project-cover
uv run .agents/skills/hx-make-skill/scripts/prose_rules.py --check .agents/skills/hx-project-cover
uv run .agents/skills/hx-make-skill/scripts/check_layout.py .agents/skills/hx-project-cover
```

## 参考文件

- `references/prompts.md`: 写提示词前读, 10 张已认可封面的完整提示词与各自抓住的功能点。
- `scripts/crop_art.py`: 第 4 步用, 把生成图裁成 2:1 并转成 1200x600 webp。
- `assets/ref-mascot.png`: 第 3 步生成时作为参考图传入。
