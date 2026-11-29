# Agent Note: 声优页时间线: 未定档单独成组, 年份分组可折叠, 悬浮图固定比例

Status: implemented

Decision-ID: cv-page-timeline

## Code

- `src/pages/anime/cv.tsx`
- `src/components/common/Tooltip/index.tsx`

## Problem

声优出演页 (`/anime/cv?id=`) 三个问题:

1. 还没播的番 `anime_data.date` 为空, 旧代码用 `"1970-01-01"` 兜底, 页面上出现一个 "1970" 年组, 时间显示为时间戳 0 的日期. 另外 `new Date("YYYY-MM-DD")` 按 UTC 零点解析, 西半球时区会显示成前一天.
2. 按年份的树状展示: 竖线由每个条目各画一段 (首尾项再截半), 条目换行变高时对不齐; 组内顺序跟随记录原始顺序, 不是按日期; 年份多时没有跳转, 也不能收起.
3. 角色悬浮卡里的图片没有固定尺寸 (`height: auto`). 卡片先按没有图片的高度定位, 图片加载后卡片长高, 盖住触发文字; 角色卡是可交互卡 (`selectable`, `pointer-events: auto`), 鼠标于是 "离开" 触发点, 卡片消失, 鼠标又落回触发点, 卡片再出现, 反复闪烁. 鼠标移进可交互卡时也没有取消隐藏计时.

## Decision

- `parseAirDate` 只用正则读年月日, 不经 `new Date()`; 空值, 年份 < 1900, 以及历史兜底值 `1970-01-01` 视为未定档, 显示 `TBD`, 归入 "未定档" 组, 排在最上 (还没播的就是最新的). 只有年月的显示 `MM月`.
- 分组后组内按日期倒序; 组头是按钮, 可折叠, 显示 "N 部 · M 个角色"; 两组以上时顶部有吸顶的年份跳转条与 "全部收起 / 展开". 竖线改为整组 `ol::before` 一条, 节点圆点对准竖线. 角色改为胶囊标签. 入场动效按 DESIGN.md 口径 (每项自己观察视口, 延迟 `(序号 % 8) × 40ms`).
- 悬浮卡图片用 `aspect-ratio` 固定比例占位 (封面 5:7, 角色 3:4, `object-fit: cover` 顶部对齐), 加载前后尺寸不变.
- `common/Tooltip` 的 `FloatingLayer` 加 ResizeObserver, 卡片尺寸变化时重新定位; 可交互卡片接住指针进出 (进卡片清掉隐藏计时, 离开卡片 120ms 后隐藏), 鼠标可以从触发点移进卡片点链接.

## Alternatives considered

- **什么都不做 / 复用现有。** 最强理由是改动面为零. 但 1970 年组与闪烁都是用户可见的错误, 否决.
- **只把 1970 换成空字符串**: 能去掉错误日期, 但未定档的番会散落在一个空年份组里, 也不解决闪烁. 否决.
- **只在 Tooltip 里加 ResizeObserver, 不固定图片尺寸**: 卡片仍会在图片加载瞬间跳一下位置, 且翻到下方时依然可能短暂压住触发点. 两者一起做. 
- **把角色卡改成不可交互**: 能消除闪烁, 但卡片里的 Bangumi 角色链接就点不到了. 否决.
- **改用 HxHero / RevealList 整页重做成番剧 UI 套件风格**: 改动过大, 声优页仍沿用博客暗色归档外壳, 本次只重做时间线.

## Consequences

- `CvPage.module.css` 整体重写 (非 AST 资源, 需人工核对): 去掉 `archiveYear` / `archiveList` / `archiveItem` / `archiveTime` 等类, 新增 `timeline` / `yearNav` / `group*` / `list` / `item` / `time` / `role` / `tip*` 等类, 只有本页引用.
- Tooltip 的改动对所有使用方生效: 尺寸变化会重新定位; 非 selectable 的卡片行为不变 (不接指针事件).
- 改动与 `src/pages/anime` 下其它页面同目录, 红线检查会把同目录决策标为待 review, 那些 note 的事实没有改变.
