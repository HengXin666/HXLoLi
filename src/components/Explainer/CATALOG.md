# Explainer 组件目录

给 "对照优先" 写法的 ai-docs 笔记用: 先讲读者熟悉的东西, 再说新东西哪里一样, 哪里不一样。组件已在 `src/theme/MDXComponents` 全局注册, 笔记里直接写, 不写 import; `scripts/check-kb-note.mjs` 从 `index.ts` 的 `explainerComponents` 读同一份名单。props 只收数据, 不收 style / className

样式令牌取自 HX-UI 2 (`HX-Home/infra/HX-UI/src/styles/theme.css`): OKLCH 中性色, 0.75rem 圆角, 250ms ease-out。强调色是博客粉, 亮暗跟 `html[data-theme]`。全部限定在 `.hxe` 下

## 图的规矩 (先读)

图不是背景图, 也不是配图。这里给人看重点, 看技术和业务, 每一张图都要有实际作用

- **每张图回答正文提出的一个问题**, 写得出 "看了这张图, 读者知道了 ___"。写不出就不放
- **删除测试**: 把它删掉, 读者少知道了什么? 什么都不少 (只是好看, 或者把旁边一句话画成了图), 就删
- 两张图回答同一个问题, 留一张。架构总览已经有 drawio, 就不再放一份交互版总览
- 只有两个数的对比, 写成一句话, 不画柱
- 不放装饰图, 头图, 氛围插画。生成图只在它承载参考信息时用 (例如照着真实界面重画的示意, 图里的每个元素都对得上来源)。组件也没有插图位, Hook 和 AnalogyCard 只收文字
- 概念图只画真结构或真流程, 优先 drawio SVG, 不手写内联 DOM 拼图
- 圆点, 图标, 徽章同理: 有含义 (状态色, 当前步, 指认 App) 才留
- 图题写成它回答的问题 (例: "5% 算低吗: 和常用 App 的后台耗电比"), caption 写口径和出处, [不确定] 照标

## 一篇的骨架

Hook (真实需求或痛点) → Takeaway (定位一句) → 一节一行的结论清单 → drawio 架构总览 → 每节 [Takeaway → AnalogyCard → 正文 (场景, 朴素做法, 为什么坏, 怎么修) 和过了删除测试的图 → Fold] → 对比 (CompareMatrix 或 Markdown 表格) → Recall

`<Hook>` 顶替 KBNote 的 `<Lead>`, 两个只能有一个。用 `<Hook>` 的笔记, check-kb-note 还要求第一个 `##` 前有结论清单, 篇末有 `<Recall>`。`## 什么时候不成立` 照旧必写

Markdown 表格允许, 只做对比 (#248); voice lint 对超过 10 行数据的表报警告

## drawio 图

架构总览和概念图画成 `<名字>.drawio.svg` (draw.io 导出时勾 "包含图表副本", 文件既是图也是可编辑的源), 放笔记同目录, 单独一行用 Markdown 图片引用

```mdx
![架构总览: 谁发, 谁收, 送不到时走哪 ##w1100##](./overview.drawio.svg)
```

- 走站点的图片组件 (`src/theme/MDXComponents/Img`): 点图放大, 滚轮缩放, 拖动平移, 右上 "编辑" 在 draw.io 里打开原图
- `##w1100##` 写在 alt 末尾, 设显示宽度, 正文栏放不下时按比例缩
- 单独成行, 前后空行. 夹在一行文字里会让图片的 div 落进 p, 控制台报嵌套警告
- 暗色主题下 drawio SVG 显示成一张白底卡片 (图本身是亮色画的)。画图时就按白底配色, 别用接近白的浅色字和浅灰线, 两种主题都截图看过

## 文字类

| 组件 | 用途 | 关键 props |
|---|---|---|
| `Hook` | 开头: 真实场景 (第一人称写我遇到的, 或直接陈述发生的事, 不对读者寒暄), 一个问题, 可揭晓的答案, 引出定位. 没有图位 | `scene` `question` `answer?` `chips?: ReactNode[]` (可放 `App`) `lead?` `eyebrow?` |
| `Takeaway` | 节首一句结论, 粗体加左竖线, 标签只给读屏 | `children` `label?` (默认 "结论") |
| `AnalogyCard` | 新概念 ≈ 熟悉事物, 一样 / 不一样两栏. 没有图位 | `part` `like` `same` `diff` |
| `Fold` | 节末折叠细节, 子内容是 Markdown, 开闭标签和正文之间各空一行 | `title` `meta?` `open?` |
| `Recall` | 篇末自测, 每题一张卡, 点开看答案 | `items: {q, a}[]` |
| `Src` | 出处小标签 `s="path:line"`. 给 `repo` (固定提交的 blob 根) 才链过去, 不给只显示文字 | `s` `repo?` |
| `Unsure` | [不确定] 标记 | `children?` |
| `App` | App 图标 + 名字, 用在对比 App 的格子, 行名, Hook 的 chips. 图标在 `icons/`, 来源与许可见 `icons/SOURCE.md` | `n: IconName \| IconName[]` `children` |

## 图与交互类

| 组件 | 用途 | 关键 props |
|---|---|---|
| `DiagramSlot` | 图位外框: 标题, 一句怎么看, 说明 | `title?` `hint?` `caption?` `src?` 或 `children` |
| `Stepper` | 逐步看: 可点进度条, 上一步 / 下一步 / 自动播放, ← → 切步 | `steps: {title, body?, code?, src?, unsure?, visual?}[]` `stage?` `repo?` |
| `SeqDiagram` | 时序图, 放进 Stepper 的 `stage`, 当前步高亮 | `lanes` `steps: {items, t?}[]` `timeline?` |
| `ChatTerm` | 群聊 + 终端双栏, 放进 Stepper 的 `stage` | `steps: {status, chat?, term?, presence?, reset?}[]` |
| `BarCompare` | HX-UI 2 的柱状图 (Recharts), 分组 / 堆叠, 可横向. 放进 DiagramSlot 写图题和口径 | `data` `x` `series: {key, label, color?}[]` `horizontal?` `stacked?` `height?` `legend?` `valueLabel?` `iconKey?` `strong?` |
| `Bullet` | HX-UI 2 的子弹图: 实际值对目标, 底色分差 / 中 / 好区间 | `items: {label, sub?, value, target, ranges?, better?, format?}[]` `rangeLabels?` `size?` |
| `CompareMatrix` | 对比矩阵, 首列横滑时钉住, 只有行分隔线; 窄屏变成一行一卡. 格子要带好坏色或图标时用它, 纯文字对比用 Markdown 表格 | `columns` `rows: {label, cells, subject?}[]` `highlightCol?` `caption?` |
| `LayerPicker` | 分层: 点一层看详情 | `layers: {id, name, short?, fields, src?}[]` `initial?` `repo?` |
| `Video` | B 站或 YouTube 视频, 16:9 自适应. 先显示播放按钮, 点了才加载第三方播放器 (YouTube 走 youtube-nocookie) | `bv` 或 `yt` (二选一) `t?` (秒或 "1:23", 起播点) `title` `caption` |
| `HtmlDemo` | 同目录 `./x.html` 的可交互演示, 用站点的 PptHtmlViewer (预览, 弹窗, 全屏, 新标签页), 下面一行说明 | `src` `title` `caption?` |

视频和 HTML 演示也过删除测试, 再多一问: 换成一张图加一句话, 读者少得到什么? 只有看比读快 (动作, 真实界面的反应, 要自己拨参数才有感觉的关系) 才用。视频从讲到那件事的那一秒起播, caption 写为什么要看和出处

`ChartContainer`, `ChartTooltip`, `ChartLegend` 及 Content 是 HX-UI 2 的 Recharts 外壳, 只从 `index.ts` 导出给新图表组件用, 不在笔记里直接写

图表在 `charts/`, 是 HX-UI 2 (`HX-Home/infra/HX-UI`, @hx/ui 2.16.0) 的移植: HX-UI 跑在 Recharts 3 + Tailwind v4 上, 博客是 Recharts 2.15, Tailwind v3 只在 `.tailwind` 里, 所以不能直接 import。API 和画法照抄, Tailwind 类翻成 `charts.css` 里 `.hxc` 下的普通 CSS, 令牌接 `--hxe-*`。改动写在各文件顶部。HX-UI 还有别的图 (`src/data/charts/`: 甘特, 桑基, 瀑布, 漏斗 ...), 要用时照同样方式移植进 `charts/`, 再加进 `explainerComponents`

## 例子

```mdx
<Hook
  scene="我手机里的消息散在五个地方, 各响各的:"
  chips={[<App n="wechat">微信</App>, <App n="mail">邮箱</App>, <App n="github">GitHub 通知</App>]}
  question="半夜服务器挂了, 我是第几个知道的?"
  answer={<>多半是最后一个 ...</>}
  lead="这篇讲的东西就是为这个问题做的:"
/>

<Takeaway label="一句话">它就像一个自建的微信群 + 推送服务</Takeaway>

- 断线重连: 客户端带上最后一条的编号, 服务端从下一条补起
- ...

![架构总览 ##w1100##](./overview.drawio.svg)

## 断线重连: 像书签一样记住读到哪

<Takeaway>客户端带上最后一条的编号, 服务端从下一条补起</Takeaway>

<AnalogyCard part="seq + since" like="书签" same="记住读到哪一页" diff="书签在客户端手里, 重连时带上" />

<Fold title="细节: 编号从哪来" meta="3 条">

- 子内容前后各空一行, 才按 Markdown 解析 <Src s="server/src/store.ts:23" repo="https://github.com/o/r/blob/<sha>/" />

</Fold>

| 系统 | 上下文 | 接入 |
| --- | --- | --- |
| 本文主角 | 整群增量 | 一把 key |
| Slack | 要权限 | 应用审核 |

<Video bv="BV1xxxxxxxxx" t="1:05" title="这段视频回答的问题" caption="为什么看比读快; 出处: 作者, 标题, 发布日期" />

<HtmlDemo src="./threshold.html" title="拖动阈值, 看哪些请求被转到后台" caption="数据来自上文的实测表" />
```

## 观感底线 (避免 "一眼 AI")

- 不堆徽章和 chip, 一行最多一个标签; 不套卡 (卡里再放卡); 不是每块都加灰边框, 一种面一条细线就够; 不用渐变, 不加阴影
- 博客粉只给当前项和主角 (步进的当前步, 主角行列, 选中的层), 不拿来装饰
- 只用四档字号 (13 说明, 15 正文, 17 引语, 20 问题, 见 `tokens.css` 的 `--hxe-fs-*`)

## 约定

- 单元格写 `'—'` 表示没比较, 显示成淡色; 窄屏卡片里会省掉
- 数据多的交互 (时序, 聊天脚本) 直接写在 MDX 的 props 里; 太长就说明这一节该拆, 或者该换成一张 drawio 图
- 每个文件不超过 500 行; 新组件在这里加一行, 并加进 `index.ts` 的 `explainerComponents` 和 `scripts/check-kb-note.mjs` 的桩
- 新加 App 图标: 先在 simple-icons 里找 (CC0), 没有再用 lucide 线条图标表示一类东西, 复制路径进 `icons/index.tsx` 并在 `icons/SOURCE.md` 记一行
