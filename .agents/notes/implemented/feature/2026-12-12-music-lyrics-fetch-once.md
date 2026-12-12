# Agent Note: 缩放歌词不重建渲染器, 歌词与字体每首只取一次

Status: implemented

Decision-ID: music-lyrics-fetch-once

## Code

- `src/components/MusicPlayer/AssLyrics.tsx`
- `src/utils/music/resourceMemo.ts`

## Problem

issue #245: 缩放置顶窗, 歌词全屏时的主窗口, 或拖动悬浮窗右下角, 歌词上都会闪一下「歌词下载进度」条

`AssLyrics.tsx` 重建渲染器的 effect 依赖 `rebuildToken` 和悬浮窗尺寸, 而全屏 / 置顶窗的 `resize` 监听和悬浮窗拖完都会 `setRebuildToken`; 每次重建都销毁 SubtitlesOctopus Worker 再新建, 重新 `loadLyricText` (先置 0%, 命中音乐缓存再报 100%, 所以进度条一闪), 重新下载本曲全部字体. headless Chrome 计数: 全屏后视口缩放 3 次, 重建 3 次, 字体与 Worker 字体请求 9 次, 进度条出现 3 次; ASS 本身命中 Cache Storage, 没有联网

## Decision

**缩放只改画布尺寸; 渲染器只在换曲, 换显示面 (画布换了 DOM 位置), 开关裁剪时重建, 且重建不重取**

- 重建 effect 的依赖去掉尺寸; `canvasSizes` 按显示面, 悬浮窗尺寸, 裁剪开关算两块画布的像素尺寸, 初始化和 Worker 就绪时都按此刻的布局取
- 缩放走 `applyCanvasSize`: 同一帧合并, 有渲染器就 `jso.resize` (包装层发 `canvas` 消息, Worker 改尺寸后立即重画), 裁剪模式改显示画布尺寸, 并让循环补画一帧 (改画布尺寸会清空画面, 暂停时时间不动)
- `src/utils/music/resourceMemo.ts` 的 `ResourceMemo`: 按键记住 Promise, 并发合并, 失败即忘, 按条数和字节数淘汰最久未用的; 歌词文本 (`lyricLoader.ts`, 6 条), 本地模式 ASS (6 条), 字体 (按 URL, 24 条且 96MB) 各一个
- `loadLyricText` 只在真的走网络时回调进度, 内存或 Cache Storage 命中不回调; 调用方不再先置 0%, 所以命中时进度条不出现; 并发调用共用一次下载, 进度广播给每个调用方

## Alternatives considered

- 什么都不做: 最强理由是歌词文本本来就命中 Cache Storage, 没有重复下载 ASS; 否决, 每次缩放仍重建 Worker 和 wasm, 重下字体 (NotoSansSC 子集等), 画面闪黑, 进度条闪烁
- 复用现有 Cache Storage (`musicCache.ts`) 存字体, 不加内存记忆: 跨刷新也有效; 否决, 解决不了重建本身, 而且读 Cache Storage 也是异步的, 进度条仍会一闪
- 保留重建, 只对缩放做防抖: 改动最小; 否决, 停下来那一刻仍整套重建
- 把画布留在同一个 DOM 节点里跨显示面搬运, 连换显示面也不重建: 否决, 置顶窗是另一个 document, React portal 换文档必然重挂画布, 本需求不动这部分

## Consequences

- 内存里多留几首歌的歌词文本与字体, 上限见上; 刷新页面即清空
- 以后再给重建 effect 加依赖前要想清楚: 依赖变了就是一次完整重建
