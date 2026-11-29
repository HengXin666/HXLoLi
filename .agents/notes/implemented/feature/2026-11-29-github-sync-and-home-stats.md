# Agent Note: 首页 GitHub 数据改由流水线每天同步, 新增「GitHub 足迹」一节

Status: implemented

Decision-ID: github-sync-and-home-stats

## Code

- `scripts/sync-github-profile.mjs`
- `src/components/home/HomeGithub.tsx`
- `src/components/ProjectCarousel/index.tsx`
- `src/utils/github/types.ts`
- `src/utils/github/cards/theme.ts`

## Problem

首页的仓库数据全部手工维护: `data/projectData.ts` 的星数 / 最近推送 / 列表, `data/profile.ts` 的 "公开仓库 88 / 近一年还在推 69" (统计于 2026-10-31). 一个月后已经对不上 (实际公开非 fork 仓库 68 个, 近一年有推送 52 个, 星数也变了), 新建的仓库 (HX-AIOA, HX-CF-Drive, hxoa ...) 不会出现在首页, 每次都要手动同步. `PROJECT_SINCE` 写死 2025-10-31, "近一年" 会越来越不是近一年.

GitHub 个人主页 (HengXin666/HengXin666) 已经有一套每天更新的可视化 (年度数字瓦片, 近 14 天走势, 语言占比), 博客首页没有.

## Decision

- 新增 `scripts/sync-github-profile.mjs`: REST 取本人公开非 fork 仓库 (描述 / 星 / fork / 主语言 / topics / 最近推送 / 主页); 贡献统计直接读主页仓库 `data/github.json` (那边每天北京时间 00:00 用 GraphQL 算好, 不重复实现). 写 `data/githubProfile.ts` (TS 而非 JSON: tsconfig 是 nodenext, 与其它 data/*.ts 生成文件一致). 任一来源失败保留旧值; 内容 (除 syncedAt) 没变不写文件.
- 新增 `.github/workflows/sync-github-data.yaml`: 每天北京时间 01:30 跑脚本, 有变化提交 `[LoLi-Bot]` 并 `gh workflow run documentation.yaml` 触发部署 (GITHUB_TOKEN 推送不触发 push 事件).
- `data/projectData.ts`: 手写列表改名 `curated`, 只提供封面 / 标签 / 类型 / 中文简介; 导出的 `projects` 由同步数据合成: 星数 / 推送 / 主语言以 GitHub 为准, 简介手写优先、没写用 GitHub 描述; 不在 curated 里、有描述的新仓库自动加入 (标签 openSource, 类型 other); 在同步数据里消失的 curated 仓库不再显示. `PROJECT_SINCE` 改为同步日往前 365 天. `HIDDEN_REPOS` 排除测试 / 杂项仓库. 条带最多 `CAROUSEL_LIMIT` (24) 张.
- `data/profile.ts`: 公开仓库 / 近一年还在推 由同步数据算, "在做的产品线" (手填, 已过时) 换成 "获得 Star".
- 首页新增「GitHub 足迹」一节 (`HomeGithub.tsx`): 六个数字瓦片 (今年贡献 / 提交 / PR / Issue / Star / 连续贡献, 点进对应的 GitHub 搜索), 近一年贡献热力格 (非零天四分位四档, 站点主色; 悬停 / 方向键看当天, 共用一张 useHoverCard), 近 14 天提交 / PR / Issue 堆叠柱, 语言字节占比条, 底栏最近新建的三个仓库与同步日期. 全部是 DOM / CSS, 不引入图表库.

- 第二轮 (用户: UI 没跟 GitHub 主页对齐, 项目没有图标): 「GitHub 足迹」改用主页仓库 scripts/profile/ 的同一套 SVG 卡片 (照搬到 `src/utils/github/cards/`, 只改 import 后缀, 加 `themed()` 按站点明暗改写配色), 以 `<a><img>` 渲染, 卡片里的 `<style>` 不漏到页面; 只额外保留一张可交互的一年贡献格, 用同一套令牌. 同步脚本另拉 aioa.json / aioa-trend.json / history.json, 口径与 render.ts 一致. 封面: 同步脚本读每个仓库 README, 取第一张非徽章、不太小的图缩成 640 宽 webp 存 `static/img/projects/` (这一轮的 "没有图就生成 SVG 封面" 在第三轮被用户否决并删除, 见下).

- 第三轮 (用户: 生成的封面不行, 不活跃的仓库不用配图, 要突出最近疯狂提交的项目如 HX-AIOA): 去掉生成封面. 同步脚本按近 30 天提交数选出活跃项目 (前 10 个且 >= 10 次, 只看 45 天内推送过的), 记 `hot` 排名与每天提交数; 活跃项目的封面用仓库自己的图标 (按路径打分找 App 图标 / favicon-512 / ic_launcher / apple-touch-icon, 其次 README 头图, 都没有用博客头像), 做成与主页头图同款 (渐变虚线光环 + 渐变大字 + 近 30 天提交柱). 其余仓库只用 README 现成的图, 没有就不配. 条带与个人卡「在做」按 hot 排名排最前.

- 第四轮 (用户: 封面要按项目特性画, 不然封面没意义): 按每个活跃项目的 README 与代码写主视觉提示词, 用看板娘 (HX-AIOA 头图) 做参考生成 10 张插画, 裁成 1200x600 webp 手工放进 `static/img/projects/art/<仓库名小写>.webp` (不在流水线里生成). 同步脚本优先用主视觉: 铺满 + 左侧压暗渐变, 上面是渐变大字仓库名 / 简介 / 近 30 天提交柱; 没有主视觉的活跃项目才退回图标版. 以后新项目进前十, 往 art/ 放一张图即可.

## Alternatives considered

- **什么都不做 / 复用现有。** 最强理由是零改动. 但数字一个月就过时, 新仓库要手工加, 用户明确不想每次手动同步. 否决.
- **浏览器里直接请求 GitHub API**: 永远最新. 但匿名每小时 60 次按访客 IP 算, 首页每次打开都打 GitHub, 失败就空白; 构建期 / 定时同步只打一次. 否决.
- **在 documentation.yaml 构建时拉数据, 不提交**: 少一个 workflow. 但数据不进仓库, 本地开发没有数据, 也没法 review 变化, 且每次部署都依赖 GitHub API 可用. 否决.
- **博客自己用 GraphQL 算贡献日历**: 不依赖主页仓库. 但主页仓库已经每天算好 (还能用 PAT 算进私有贡献), 两边各算一份口径可能不一致. 复用.
- **直接引用主页仓库 img/cards/ 里生成好的 SVG**: 最省事. 但那些 SVG 跟系统明暗而不跟站点主题, 且跨仓库热链. 改为照搬画法代码、用本仓库同步的数据在页面里生成, 并按站点主题改写配色.

## Consequences

- 需要在仓库 Settings > Actions 允许 workflow 写内容 (permissions 已在 workflow 里声明 contents: write / actions: write).
- 星数和推送日期每天变时就会产生一次 `[LoLi-Bot]` 提交和一次部署; 没变化不提交.
- `data/githubProfile.ts` 约 45 KB (gzip 约 8 KB), 被首页入口引用 (个人卡数字与项目条带).
- 主页仓库的 `data/github.json` 格式变了要同步改脚本里的 fetchProfile.
- 改动与 `src/components/home` 下其它文件同目录, 红线检查会把 `homepage-profile-and-project-index` 标为待 review: 那篇 note 里 "项目数据手工维护, 没有 schedule/cron" 的描述已被本决策取代.
