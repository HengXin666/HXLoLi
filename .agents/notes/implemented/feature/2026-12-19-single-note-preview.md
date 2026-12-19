# Agent Note: 单篇笔记预览

Status: implemented

Decision-ID: single-note-preview

## Code

- `scripts/preview/cli.mjs`
- `plugins/note-references-plugin.mjs`

## Problem

全站 docs 约 935 篇, 加上 ai-docs 和博客, `docusaurus start` 要先加载全部内容, 再编译 2600 多个路由, 在 2 核 7 GB 的沙箱里被 OOM 杀过一次. 写一篇笔记时只想看这一篇渲染得对不对, 可仓库红线不许 Agent 自己起博客, hx-ai-docs 第 4 步只能请用户开 `localhost:3000`, 而那个服务跑在主检出上, 看不到 worktree 里的笔记

用户要的是一条命令只编译一篇, 渲染与线上一致 (同一套主题, 全局组件 KBNote / Explainer, MDX 组件, drawio SVG 不内联, CSS, 亮暗), 依赖装好后一分钟内起来

## Decision

`pnpm preview <笔记目录或 md> [-- <命令>]` 起一个只含这一篇的 Docusaurus dev server

- 配置 `scripts/preview/config.ts` 直接 import 全站 `docusaurus.config.ts` 再收窄, 不复制任何主题或 remark 配置: 目标所在内容插件的 include 只留这一篇; 另一个文档插件留它侧边栏的第一篇 (文档插件一篇都没有会报错, 导航栏的 docSidebar 也要它); 博客和 pages 的 include 指向不存在的文件
- 侧边栏由 `scripts/preview/scope.mjs` 从真侧边栏剪出通向这篇的那条路径, 分类名和图标原样保留, 面包屑因此与全站相同. doc id 用 plugin-content-docs 自己的去数字前缀函数算; 还没进侧边栏的新笔记挂在最外层
- 去掉只产全站数据的插件 (docs-links-graph, docs-rss, anime-overlay, kyara-gallery). 引用关系插件把载荷写到预览自己的目录, 别篇的 permalink 从上次全站启动落盘的 `data/noteReferences.json` 借 (本检出没有就找主检出的), 只读. tag-index 照常扫全量, 内容不变时不写文件
- 和全站 dev server 隔离: `DOCUSAURUS_GENERATED_FILES_DIR_NAME=.docusaurus-preview`, webpack 缓存名加 `hx-preview-` 前缀, 端口自选. 全站服务开着时也能跑, 互不覆盖. 所有预览共用一份缓存, 换一篇笔记也是热的
- 文件监听收窄: `scripts/preview/watch.mjs` 在预览进程里替换 @docusaurus/core 所用 chokidar 的 `watch`. 内容区 (ai-docs / docs / blog) 祖先目录上的递归 glob 改成这篇目录下的同名 glob 加各层祖先本层的同名文件, 另一个内容区的递归 glob 丢掉; 全站约 1350 个内容目录降到这篇目录加几层祖先. 用户机器上 inotify 实例接近上限, chokidar 报 EMFILE 时 Docusaurus 没挂 error 监听, dev server 直接退出; 现在 EMFILE / ENOSPC / ENFILE 时这一组路径自动改用 300 ms 轮询并打印一行提示, 不用再手动设 `CHOKIDAR_USEPOLLING=1`. inotify 实例用完时整个进程的 fs.watch 全部 EMFILE, webpack 的 Watchpack 只刷日志不退出, 但笔记改了也不会热更新; 所以 `cli.mjs` 起服务前在短命子进程里试一次 fs.watch, 失败就给服务设 `WATCHPACK_POLLING=1000` 和 `CHOKIDAR_USEPOLLING=1` (webpack 跳过 node_modules, chokidar 已收窄, 轮询开销小), 已手动设过这两个变量则照用户的. `HX_PREVIEW_WATCH_DEBUG=1` 打印收窄前后的路径
- WEBPACK_URL_LOADER_LIMIT=0 照旧由 `scripts/run-docusaurus.mjs` 注入, drawio 分支与全站一致
- 编译完从生成目录里找这篇的 metadata 取 permalink, 打印 `HX_PREVIEW_URL=`. `--` 后有命令时就绪后跑它, 跑完发 SIGTERM, 等 webpack 写完缓存再退, 退出码随命令. hx-ai-docs 第 4 步的三遍 render_check 在一次预览里跑完

## Alternatives considered

- 什么都不做, 继续请用户开全站 dev server: 最强理由是零代码, 渲染就是线上那套. 否决: 起一次全站要加载全部内容再编译全部路由, worktree 里的笔记还看不到, 第 4 步每次都卡在等用户
- 复用现有的全站 `pnpm start`, 只把非目标的 MDX 换成空模块: 最强理由是侧边栏, 上一篇 / 下一篇, 被引用列表都和线上一模一样. 否决: 内容加载照样是全站, 沙箱里光这一段就 60 s 以上, 达不到一分钟内起来
- build 一篇再出自包含 HTML: 最强理由是产物可以离线打开. 否决: 要编 server 和 client 两份再做 SSR, 比 dev server 慢; JS chunk 和图片要内联, 又是一套和线上不同的产物
- 在 docusaurus.config.ts 里按环境变量分支: 最强理由是只有一个配置文件. 否决: 那个文件已经 600 多行, 预览的分支会散在 plugins 和 presets 两处

## Consequences

预览里点到别篇是 404, 文末没有上一篇 / 下一篇, 侧边栏只有一条路径; dev 模式下 lastUpdate 是 Docusaurus 的占位值, 与全站 dev 相同, 与线上不同. 两份载荷都没有时引用方框只剩站外来源. 预览缓存 (沙箱实测约 420 MB) 在 `node_modules/.cache/webpack/hx-preview-*`, 第一次是冷启动
