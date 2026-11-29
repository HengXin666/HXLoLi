# 第 4 步: 发布

只做一件事: 把合格的插画变成首页封面并亲眼确认。

## 做法

1. 裁图, 输出到 HXLoLi 的 art 目录, 文件名是仓库名小写。

```bash
uv run .agents/skills/hx-project-cover/scripts/crop_art.py <生成图.png> static/img/projects/art/<仓库名小写>.webp
```

2. 跑同步脚本, 它会把主视觉做成封面 SVG (叠仓库名, 简介, 近 30 天提交柱)。

```bash
GH_TOKEN=$(gh auth token) node scripts/sync-github-profile.mjs
```

3. 打开 `static/img/projects/<仓库名小写>.svg` 看两种尺寸: 原大 1200x600 与首页条带上的 240x120。

## 过关条件

- 脚本日志里 "主视觉 N 个" 的 N 包含这个仓库。
- 240x120 下仓库名清楚, 字没有压在人物脸上。
- webp 不超过 120 KB (脚本会打印大小)。
