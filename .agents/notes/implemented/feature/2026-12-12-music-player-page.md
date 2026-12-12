# Agent Note: 独立播放器页面 /music, 特效与朴素两种歌词

Status: implemented

Decision-ID: music-player-page

## Code

- `src/pages/music/index.tsx`
- `src/components/MusicPage/PlainLyrics.tsx`
- `src/utils/music/plainLyrics.ts`
- `src/components/MusicPlayer/AssLyrics.tsx`

## Problem

issue #244: 博客常驻的播放器只有 Navbar 胶囊, 下拉面板和 ASS 歌词悬浮窗, 没有一个能专心听歌, 看大歌词的页面; 用户要一个完整的播放器页面, 歌词两种显示: 现有的 ASS 特效渲染, 以及普通的多行滚动歌词, 日文仍要有汉字注音

难点: 页面不能另开一个 audio, 否则与 Navbar 播放器, 跨标签页 Leader 打架; 特效渲染器 (SubtitlesOctopus Worker) 很重, 全站只应有一个; 音乐库的 ASS 全是 KFX 逐字预渲染, 每个字是若干条带 `\pos` / `\move` 的事件, 注音是 `RB` / `FURI` / `*-furigana` 样式的独立事件, 没有单独的纯文本歌词或注音数据

## Decision

**页面只是 `useMusicStore` 的又一个视图; 特效歌词借全站唯一的 AssLyrics, 朴素歌词从同一份 ASS 按几何还原**

- `src/pages/music/index.tsx`: 左栏正在播放 (封面, 进度, 控制, 歌词版本) 与曲库, 右栏大歌词面板; 控件复用 `MusicPlayerBar.tsx` 导出的 `Scrubber` / `VolumeControl` / `PlaylistTree`, 命令照旧经 crossTab 发给 Leader; 面板里加「播放页」入口
- 歌词模式是有类型的偏好 `LyricView = 'effect' | 'plain'` (`src/utils/music/lyricView.ts`), 与注音, 翻译开关一起存 localStorage, 不进共享的 MusicState
- 特效模式: 页面经 `src/utils/music/lyricsDock.ts` 登记一个停靠位; `src/components/MusicPlayer/AssLyrics.tsx` 多一个显示面 `dock` (优先级 置顶窗 > 全屏 > 停靠位 > 悬浮窗), 画布 portal 进去, `canvasSizes` 对 `dock` 取停靠元素的尺寸, ResizeObserver 只调 `applyCanvasSize` 改画布尺寸, 不重建渲染器 (换显示面才重建); 停靠位在时视为歌词打开, 离开页面回到用户自己的 `showLyrics`
- 朴素模式: `src/utils/music/plainLyricSource.ts` 用 `loadLyricText` 取同一份 ASS (同一个音乐缓存, 不重复下载), `src/utils/music/plainLyrics.ts` 解析: 文字事件取落定位置, 同字同位置时间相接的合成字实例; 按开始时间扫描, 同样式, 纵坐标相近, 时间重叠且横坐标不与不同字冲突的归为一行; 同时出现且字都能在原位找到的残影行丢弃; 注音挂到正下方那行横坐标最近的汉字; 无假名无注音的汉字行挂为时间重叠最多的日文行的翻译; 跳过 `\p` 绘图, `fx:` 事件和标题卡样式
- `src/components/MusicPage/PlainLyrics.tsx`: 当前句由 rAF 读 `getInterpolatedTime` 二分查找, 句子变了才渲染; 当前句居中跟随, 手动滚动暂停 3 秒; 点一句 `seek` 到句首, 暂停中则同时播放; 注音用 `<ruby>`

## Alternatives considered

- 什么都不做: 最强理由是零风险, Navbar 面板加悬浮窗已经能听能看; 否决, 面板只有 340px, 悬浮窗只能看当前一句, 用户明确要完整页面
- 复用现有: 页面直接打开全屏歌词 (`lyricsFullscreen`); 最强理由是一行代码; 否决, 全屏盖住整个页面, 看不到曲库和控制, 也没有朴素歌词
- 页面里再建一个 SubtitlesOctopus 实例: 不碰 AssLyrics; 否决, 两个 Worker 渲染同一首, 内存与 CPU 翻倍, 字体与贴图加载逻辑要复制一份
- 朴素歌词用 libass 渲染出的画面做 OCR, 或前端用词典 (kuromoji) 自动注音: 不依赖 ASS 结构; 否决, OCR 不可靠, 词典十几 MB, 且注音会与制作者标注的读法不一致
- 让音乐库额外导出纯文本歌词 JSON: 结构最干净; 暂不做, 需要改 HXLoLi-Music 的生成链并给全部旧歌补数据, 先用几何还原, 以后有导出时 `plainLyricSource.ts` 优先读它

## Consequences

- 几何还原是启发式: 全部画成矢量 (`\p`) 的歌只剩中文行或提示切到特效歌词; 字形大幅移动的艺术排版 (如 Bravely You) 句子会拆碎; 抖动残影偶尔让注音多出一个假名
- 解析在主线程, 五六万条事件约 0.3 秒, 每份歌词只解析一次 (按路径缓存)
- AssLyrics 的 `canvasSizes` 多了一个 `dock` 分支, 停靠元素进了 `CanvasLayout`; 以后改尺寸计算时 `dock` 要一起改
- `PlaylistTree` 在页面里放宽高度靠属性选择器 `[class*='listBody']`, 改名时一起改 `src/pages/music/music.module.css`
