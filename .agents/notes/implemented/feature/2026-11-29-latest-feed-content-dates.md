# Agent Note: 最近更新的日期按内容更新算, 并发布分类的 /latest.json

Status: implemented

Decision-ID: latest-feed-content-dates

## Problem

GitHub 主页 README 的"最近更新"和首页的笔记栏都把很旧的笔记排在最前. 原因在 `plugins/docs-rss-plugin.mjs`: docs/ 每篇的日期取 `git log -1` (最后一次提交), 任何提交都会刷新它. 2026-10-08 的提交 5714412401 (标题"[ai-docs] 简单润色部分memo") 顺手把 32 篇 docs/ 笔记里的破折号去掉, 每篇只改 1 到 2 行, 结果 docs-rss.xml 前 20 条全是 2026-10-08, 都是 2024 到 2025 年写的旧笔记. 用 `-w` 忽略空白也拦不住这类改标点的提交.

另外每篇一次 `git log -1`, 九百多篇就是九百多次 git 调用. ai-docs 没写 `created_at` 的文章 (约四分之三) 退回 `lastUpdatedAt`, 同样会被挪目录 / 批量改格式刷新.

主页 README (仓库 HengXin666/HengXin666 的 scripts/updateReadme.ts) 只读 blog/rss.xml 与 docs-rss.xml 两个 RSS, 没有 AI 文章, 也拆不出首页那样的三类.

## Decision

日期改为"最近一次内容更新": 新增 `buildGitDateIndex`, 一次 `git log -M --no-merges -z --numstat -w --ignore-blank-lines` 扫 docs/ 与 ai-docs/ 的全部 md/mdx (本地约 0.2 秒), 从新往旧走, 跟随改名, 给每篇算出 created (首次提交) 和 updated (最近一次内容更新). 一个提交算这篇的内容更新, 要同时满足三条: 忽略空白与空行后新增至少 3 行; 标题不是格式类 (`[style]` `[fmt]` `[format]` `[lint]` `[chore]` `[LoLi-Bot]`, 或含 格式化 / 排版 / 标点 / 错别字 / typo / prettier); 该提交有删除行的 md 不到 15 篇 (批量改动视为格式化, 新建文件没有删除行, 不受影响). 一篇从来没有内容更新时 updated 等于 created.

docs/ 的日期优先取 front matter `last_update.date` / `updated` / `date`, 其次 updated, 拿不到 git 历史 (浅克隆等) 时退回文件修改时间. ai-docs 仍以 `created_at` 为准, 没有时退回 git 首次提交 (跟随改名), 最后才是 `lastUpdatedAt`. 博客日期来自博客插件 (文件名日期 / front matter), 本来就不受影响.

`postBuild` 额外写 `build/latest.json`: `{ version, generatedAt, site, blog, ai, docs }`, 三类各 10 条, 新的在前, 每条 `title` `url` `path` `date` `category` `kind`, docs 另带 `created`. `path` 是站内路径 (不含 baseUrl), 读的一方可以拼自己想要的域名; `url` 是本次构建站点的绝对地址 (Cloudflare 构建为 https://km.woa.qzz.io). 首页 `data/latestDocs.ts` 三栏仍各 6 条, 由同一份列表截出. 只写进构建产物, 不写 static/, 不弄脏工作区.

## Alternatives considered

- 什么都不做 / 复用现有 `git log -1`: 零改动, 日期就是 Docusaurus 页面上显示的"最后更新". 否决是因为一次批量改标点就把三十多篇旧笔记顶到最前, 用户看到的"最近更新"失真, 而且每篇一次 git 调用.
- 复用现有 RSS, 让主页 README 自己分类: 不用改博客. 否决是因为 docs-rss.xml 只有 docs/, 博客 RSS 只有 blog/, AI 文章根本没有 feed; 日期问题也在 RSS 里.
- `git log --follow -w` 逐篇找最近一次非空白改动: 判断最准. 否决是因为要九百多次 git 调用, 而且 5714412401 这种改标点的提交在 `-w` 下仍有改动行.
- 一律用首次提交 (创建) 日期: 最简单, 不会被任何格式化影响. 否决是因为笔记会持续补写 (例如 范围视图 2026-05-11 建, 05-17 补了实现), 只看创建就看不到这些更新.
- 要求每篇写 front matter 日期: 最可控. 否决是因为 docs/ 现在九百多篇没有一篇写了日期, 补写成本高; 保留为最高优先级的覆盖手段.
- JSON 写进 static/ 并入库: 开发时也能访问. 否决是因为每次构建都会改动工作区里的入库文件, 主页只读线上地址.

## Consequences

批量改格式 / 改标点的提交以后不会再刷新"最近更新"; 想让某次小改动也算更新, 在 front matter 写 `last_update.date` 或 `updated`. 阈值 (3 行 / 15 篇) 与格式类标题的正则都在 `plugins/docs-rss-plugin.mjs` 顶部. 日期依赖完整 git 历史, 部署工作流的 checkout 已是 `fetch-depth: 0`. 线上地址是 https://km.woa.qzz.io/latest.json 与 GitHub Pages 的 /HXLoLi/latest.json, 主页 README 改为读它 (那边的改动在 HengXin666/HengXin666 仓库, 读不到时退回原来的两个 RSS). `data/latestDocs.ts` 的 docs 一栏随之按新日期重排.

## Code

- `plugins/docs-rss-plugin.mjs`
