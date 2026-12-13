# Agent Note: 图解笔记用的 Explainer 组件库, 全局注册并由 check-kb-note 认名单

Status: implemented

Decision-ID: explainer-component-kit

## Code

- `src/components/Explainer/Prose.tsx`
- `src/components/Explainer/charts/chart.tsx`
- `src/components/Explainer/icons/index.tsx`
- `src/theme/MDXComponents/index.tsx`
- `scripts/check-kb-note.mjs`

## Problem

KBNote 组件只够写 "核心模型 + 五拍" 的知识页. 2026-12-12 用 HX-AIOA 试了三种图解写法 (博客组件版, 交互版, 对照优先版), 用户定下对照优先: 真实痛点开头, 每节结论 → 类比 → 必要的图 → 折叠细节. 这套写法要的钩子, 类比卡, 折叠, 步进, 对比矩阵, 图表和 App 图标 KBNote 都没有. 原型的组件里还混着只属于 HX-AIOA 的数据和额度估算器, 笔记要 import 才能用, 而 check-kb-note 禁 import, 禁表格, 只认 KBNote 名单, 新写法的笔记过不了门禁

## Decision

- 组件放 `src/components/Explainer/`, props 只收数据. 文字类 (Hook, Takeaway, AnalogyCard, Fold, Recall, Src, Unsure, App), 图与交互类 (DiagramSlot, Stepper, SeqDiagram, ChatTerm, CompareMatrix, LayerPicker), 图表 BarCompare, Bullet 从 HX-UI 2 移植进 `charts/` (Recharts 版本和 Tailwind 版本不同, 不能直接 import). App 图标进 `icons/`, 来源与许可记在 `icons/SOURCE.md`
- 去掉 HX-AIOA 专用的东西: `data/aioa.tsx`, BudgetEstimator 和它的公式, aioa 图标. Src 不再默认链到 HX-AIOA, 给了 repo 才链
- `index.ts` 的 `explainerComponents` 是唯一名单: `src/theme/MDXComponents/index.tsx` 展开它全局注册, 笔记不写 import; `scripts/check-kb-note.mjs` 读同一个对象的键加进白名单, 每个组件一个桩查必填字段
- check-kb-note 放开两条: 开头 `<Lead>` 或 `<Hook>` 二选一, Markdown 表格允许 (对比用). `<Fold>` 和 Evidence 一样要求开闭标签与正文之间空行
- 用 `<Hook>` 开头的笔记 (对照优先写法) 另有两条: 第一个 `##` 前一节一行列结论 (行数不少于正文节数减一, 篇末三节不算), 篇末必须有 `<Recall>`. 用户要求读者一打开就知道全篇讲什么, 要点在 N 个 Takeaway 里散着做不到. 只管 Hook 笔记, 旧的 Lead 笔记照旧
- check-kb-note 还查两个 Spark 省 CI 笔记 (#264, #266) 踩过的坑: 正文 `$` 后跟数字要写 `\$` (remark-math 把成对的 `$` 当公式); `<BarCompare>` `<Bullet>` 不能顶格, 要缩进放进 `<DiagramSlot>` (顶格会让 render_check 的面板数对不上)
- `Video` 和 `HtmlDemo` 在 `Embed.tsx`: Video 收 B 站 BV 号或 YouTube id 加起播点, 先显示播放按钮, 点了才加载第三方播放器 (YouTube 走 youtube-nocookie); HtmlDemo 包站点已有的 PptHtmlViewer, 同目录的 html 由 docusaurus.config.ts 的 ppt-html-assets 拷进构建. check-kb-note 的桩查 BV 号和 id 格式, html 文件存在
- 写法规则, 图的删除测试, drawio 嵌法和观感底线写在 `src/components/Explainer/CATALOG.md`, hx-ai-docs skill 引用它

## Alternatives considered

- **什么都不做, 继续只用 KBNote** — 最强理由: 门禁和范文都现成, 不增加全局组件和 bundle 体积. 否决: 对照优先写法是用户看过三版后定的, KBNote 没有类比卡, 钩子和步进, 硬套就退回 "一节一个组件" 的老样子
- **复用原型, 笔记里 import** — 最强理由: 不动全局组件表, 用到的页才加载. 否决: check-kb-note 用 @mdx-js/mdx 直接执行正文, 解析不了 `@site` 别名, 要么放弃检查, 要么在检查里再造一套打包; 而且全站笔记的约定就是不写 import
- **把新组件并进 KBNote** — 最强理由: 一个目录, 一份 CATALOG. 否决: 两套视觉令牌不同 (KBNote 用 Infima 令牌, Explainer 用 HX-UI 2 的 OKLCH 令牌), 合并要重画其中一套, 已有笔记的观感会变
- **直接依赖 @hx/ui 包** — 最强理由: 图表不用移植, 跟上游同步. 否决: HX-UI 跑在 Recharts 3 + Tailwind v4, 博客是 Recharts 2.15, Tailwind v3 只在 `.tailwind` 里, 装进来会出两份 Recharts 和冲突的全局样式
- **视频直接放 iframe, 不做点击加载** — 最强理由: 少一次点击, 截图里能看到画面. 否决: 每次打开页面都会向 B 站或 YouTube 发请求并带上 cookie, 读者没点也被跟踪; 播放器还拖慢首屏

## Consequences

- 每个文档页的组件表多了 Explainer 和它的 CSS (样式限定在 `.hxe` / `.hxc` 下, 不影响别的页). Recharts 原本就被 KBNote 的 Chart 带进来, 不新增依赖
- 新增组件要同时改 `explainerComponents`, CATALOG 和 check-kb-note 的桩; 名单本身只有一份, 漏加桩时检查会用空桩放过, 只少了必填字段检查
- 表格放开后 check-kb-note 不再区分对比表和别的表, 是否该用表格靠 skill 第 2 步的自查; voice lint 对超过 10 行数据的表报警告
- 视频截图只拍到播放按钮, render_check 看不到视频内容, 第 4 步要人点开确认起播点
