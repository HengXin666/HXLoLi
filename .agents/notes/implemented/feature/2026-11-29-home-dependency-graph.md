# Agent Note: 首页项目关系图改成一张完整的仓库依赖图

Status: implemented

Decision-ID: home-dependency-graph

## Problem

上一版 (Decision `home-graph-story-lanes`, 那篇 note 已删除) 把首页"更多 · 项目关系图"做成 6 张产品线卡片: 每条线一句 tagline、一个识别色、一条手选的旗舰链路, 其余仓库收进"+N", 悬停时相连仓库描色光圈、箭头流动. 用户否决, 原话: "依赖关系图, 你能不能真真正正地按照依赖关系的整体图来做展示呢? 我不希望你这样子去做, 而且你现在这个风味太 AI 味道了."

- 不是依赖图: 卡片只画旗舰之间的段, 41 条连线里默认只画出 18 条, 其余藏在悬浮卡片和详情卡; 产品线是人为分组, 不是仓库之间的关系.
- 风格: 识别色条、光圈、流动箭头、tagline 和"N 条产品线, 每条从底座长到成品"这类标题, 读起来像营销页.
- 数据不实: 35 条边里有 6 条只凭 README 或用途推断 (HXTest -> HXLibs 派生、HX-DataLock 与 HXLoLi-NaGaMe 相关、vscode-claude-auto -> HX-AI-Cli 派生、小说三段相关), HXLoLi-ANiMe -> HX-CDN-Forge 只有 README 提到; 新仓库 HX-AIOA、HX-CF-Drive、hxoa 没收录, cubic-config、pr-agent-settings、hark-fork-delivery-test 已经 404 还留在数据里.

## Decision

整张图画出全部有依赖关系的仓库和全部连线, 按工程图 (graphviz / dependency-cruiser) 的样子画, 连线只收能指到文件的关系.

- 核对连线 (2026-11-29): 对 HengXin666 名下 2024-10-31 之后有推送的 63 个非 fork 公开仓库, 用 `gh api` 取 git tree, 读 `.gitmodules`、各级 `package.json`、`pyproject.toml`、`requirements*.txt`、`go.mod`、`CMakeLists.txt` 与 `.github/workflows/*`, 找 `HengXin666/<仓库>`、github: / release tgz / git+ 依赖、`uses:`、`actions/checkout` 的 `repository:`、jsDelivr 地址, 以及各仓库发布的包名 (`@hx/ui`、`hx-cdn-forge`、`hx-houtiku`、`hx-git-db`、Go module 路径) 在别处的引用; 再补了代码搜索和本仓库 `src/` 的 grep. 名下 25 个 fork 的上游全是别人的仓库, 所以没有真实的 fork 边.
- 连线种类改成五种: 依赖 (包声明 / Go module / CMake 拷入后 add_subdirectory)、子模块 (`.gitmodules`)、工作流 (`uses:` 可复用工作流, 或 CI 检出 / 安装对方仓库)、数据 (运行时经 jsDelivr / API / 检出读对方的数据或页面)、派生. 每条边的 `evidence` 写 from 仓库里的文件路径和那一行的要点. 现有 41 条: 依赖 12、子模块 10、工作流 12、数据 6、派生 1 (推断). 唯一的推断边是 HXLoLi -> HXLoLiHub: `docs/000-关于/index.md` 写明基于它, 但 GitHub 上不是 fork, 图上画成浅色细虚线.
- 删掉的边: HXLibs -> HXTest、HX-DataLock -> HXLoLi-NaGaMe、HX-AI-Cli -> vscode-claude-auto、HX-SayBook -> HX-NovelSync、HX-NekoMimi -> HX-SayBook (都只是推断), HXLoLi-ANiMe -> HX-CDN-Forge (只有 README), HX-Video-Summary -> HX-Git-DB (工作流里只是注释, 实际经 HX-Workflows 的 bilibili-api 间接用到). 新增的边: HX-AIOA / HX-CF-Drive / BiLiBiLi_DanMu_Crawling -> HX-UI, HX-BCP -> hx-pxy, HXLoLi-Music -> HX-CDN-Forge (工作流), 五个 VS Code 扩展仓库 -> vscode-extension-github-updater (工作流), HXLoLi -> HengXin666 (WakaTime 数据), HengXin666 -> HXLoLi-ANiMe, HXLoLi-ANiMe -> HXLoLi (流水线读博客钉住的 tag). 改了种类: HXLoLi -> HXLoLi-Music / HXLoLi-ANiMe 由依赖改为数据, vscode-plugin-suite -> 四个扩展由子模块改为工作流 (`suite.json` 不是 git submodule), HX-Video-Summary -> HX-Workflows 改为工作流, HXLoLi-NaGaMe -> HXLoLi 由相关改为数据 (`manifest.json` 只匹配博客域名).
- 数据结构: `data/ecosystem.ts` 删掉 `layers`、`lanes`、`productLanes`、`flagshipIds`、`flowLink`、`crossLaneEdges`, 仓库条目删掉 `layer`、`lane`、`graph`、`featured`, `image` 改为可选; 补 HX-AIOA、HX-CF-Drive、hxoa 三个仓库, 删掉三个 404 的仓库, `pushedAt` 按 2026-11-29 的 GitHub 数据刷新. 边的方向不变: from 是使用方, to 是被用到的仓库.
- 布局 (`depLayout.ts` 的 `layoutDag`, 纯函数, 不加依赖): 按 edges 先后逐条加入, 会成环的那条反向 (目前只有 HXLoLi-ANiMe -> HXLoLi 与 HXLoLi -> HXLoLi-ANiMe 这一对); 最长路径分层, 列号 = 最大高度 - 到汇点的最长路径, 所以方向是从左到右, 被依赖的底层库都在最右列; 跨列的边插虚拟点; 每个连通分量单独做重心法排序 (上下来回扫 24 次, 留交叉最少的一次) 和纵坐标松弛, 再自上而下叠放, 大分量在上; 一个仓库的多条线在边框上均匀分开端口; 段间用水平切线的三次贝塞尔. 节点宽度按仓库名字符数估算 (12px 等宽字每字 7.4px), 不量 DOM, 结果只算一次.
- 画法: SVG, 节点是 1px 边框、4px 圆角的矩形, 仓库名用 `--ifm-font-family-monospace`; 连线 1.1px, 依赖实线、子模块虚线、工作流点线、数据点划线、推断浅色细虚线, 小三角箭头指向被用到的仓库. 颜色只用 `--ifm-color-emphasis-*` 和 `--ifm-font-color-base` (Infima 的色阶在暗色下反过来, 所以线、框各用一个按主题取值的变量); 主色只在悬停、聚焦、选中时出现, 亮色下用 `--ifm-color-primary-darkest`, 因为 #ff88ff 在白底上太浅. 没有渐变、光晕、流动动画、tagline 和口号.
- 浮层: 标题"仓库依赖图", 下面一行"63 个仓库, 41 条依赖 · 统计范围"; 图上方是图例 (方向说明 + 五种线型) 和一行固定两行高的状态栏, 悬停时列出该仓库用到谁、被谁用到及种类. 没有任何依赖的 32 个仓库按名字排成图下方的一组小按钮, 不混进图里.
- 交互: 悬停或 Tab 聚焦一个仓库, 它的直接入边和出边变主色并画在最上层, 相邻仓库保持, 其余变淡; 点击或回车 / 空格打开 `ProjectDetail`, 详情卡分"用到"和"被用到"两组, 每条写说法和依据文件路径. Tab 顺序从左到右一列一列、列内从上到下. Esc 先关详情卡再关浮层, 关闭过渡不变. 图比视口大时在图框里滚动, 窄屏横向滚动; `prefers-reduced-motion` 下关掉入场、关闭和变淡的过渡.
- 核对: 沙箱里用 esbuild 把 `EcosystemPanel` 单独打包 (CSS Modules 用 local-css, `@docusaurus/useBaseUrl` 与 `@site/data/ecosystem` 换成本地文件, Infima 变量按亮暗两套写进页面), Chromium 1440x900 亮暗两种和悬停各截一张, 另看了 390 宽和 Tab 顺序. 1440x900 下整张图 1111x656, 浮层内要往下滚一点才看到无依赖仓库列表.

## Alternatives considered

- 什么都不做 / 复用现有的产品线卡片, 只去掉光圈和流动动画: 最强理由是改动最小, 卡片已经能讲清"每条线在做什么", 首屏一眼看完不用滚动. 否决: 用户要的是整体依赖图, 问题不只是样式; 卡片只画手选的旗舰链路, 41 条连线大半看不到, 产品线分组本身也不是依赖关系.
- 上一版的产品线卡片 + 旗舰链路 + tagline (Decision `home-graph-story-lanes`): 好记, 有结论. 否决: 用户明确说"不希望你这样子去做", 并嫌"太 AI 味道"; 识别色、光圈和口号式标题正是那种味道.
- 复用 package.json 里已有的 react-force-graph-2d 画力导向图: 不用写布局, 拖拽缩放现成. 否决: 位置每次不同, 依赖方向看不出层次, 41 条线在力导向下缠成一团; 画在 canvas 上, 节点不能 Tab 聚焦, 文字和明暗主题都要自己处理.
- 回到更早的"产品线 x 层级"网格 + 全量连线: 所有仓库都在, 信息最全. 否决: 层级是手写的 (源头 / 轮子 / 平台...), 不是从依赖算出来的; 连线横穿格子, 正是第一版"一团线"的问题.
- 引入 dagre / elkjs 做分层布局: 布局质量更好, 能做正交连线. 否决: 本轮不加 npm 依赖; 31 个节点、41 条边, 简化的 Sugiyama (分层 + 重心法 + 松弛) 几百行就够, 结果确定.
- 图里也放没有依赖的 32 个仓库 (各占一列或孤点): 一张图看完全部. 否决: 孤点没有任何连线, 混进分层图只会把图撑高一倍; 列成一组按钮仍可点开详情.
- 保留推断边 (派生 / 相关) 作为同等的连线: 关系更多, 图更"满". 否决: 用户要真实依赖, 只凭 README 或用途推出的关系不是依赖; 只留一条有文件依据的推断边, 并画成次要样式.

## Consequences

- 加边只改 `data/ecosystem.ts` 的 `edges`, 要写 from 仓库里的文件路径; 图的位置自动重算. 同一对仓库互相引用时, 写在后面的那条在布局里反向 (从右往左画), 想换就调 `edges` 的先后.
- 节点宽度是按字符数估的, 仓库名出现中文或很宽的字母时框会偏窄, 需要调 `EcosystemGraph.tsx` 的 `CHAR_W` 或改成按字符分类估宽.
- 依赖关系会随各仓库演进而过时: 本次核对基于 2026-11-29 的默认分支, 私有仓库 (例如 HXLoLis 的 HXLoLi-imouto 子模块、HX-Recall 工作流里的 __HX-Data__) 不进数据.
- `graph.module.css`、`home.module.css` 是非 AST 资源, 需人工核对. `static/img/ecosystem/` 下 cubic-config、pr-agent-settings、hark-fork-delivery-test 的封面已不再被引用, 本轮没删.

## Code

- `src/components/home/EcosystemGraph.tsx`
