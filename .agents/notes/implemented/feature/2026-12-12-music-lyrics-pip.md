# Agent Note: 歌词悬浮窗置顶到桌面 (Document Picture-in-Picture)

Status: implemented

Decision-ID: music-lyrics-pip

## Code

- `src/components/MusicPlayer/lyricsPip.ts`
- `src/utils/music/musicStore.ts`

## Problem

issue #241: 歌词悬浮窗 (`AssLyrics.tsx`) 只是页面里的 fixed 层, 浏览器最小化或切到别的程序就看不到; Firefox 151+ 与 Chrome/Edge 116+ 桌面版支持 Document Picture-in-Picture, 能开一个系统级置顶小窗

难点有三: 置顶窗只属于打开它的标签页, 主人关闭时浏览器连带关掉它, 而重开必须有用户点击; 全站只能有一个; 主页面隐藏后它的 rAF 停止, 而歌词的时间循环, Leader 的 `currentTime` 更新和 SubtitlesOctopus 包装层的画帧都挂在主窗口 rAF 上

## Decision

**置顶窗是标签页本地资源, 不进共享的 MusicState; AssLyrics 只多一个显示面 `pip`**

- `src/components/MusicPlayer/lyricsPip.ts` 的 `useLyricsPip` 管窗口: 用户点击里调 `documentPictureInPicture.requestWindow`, 尺寸取当前悬浮窗; 复制 `document.styleSheets` (跨域的改用 link) 和 html 上的属性 (`data-theme` 等), CSS Modules 与 `--hx-*` 令牌在窗内照常生效; 窗口 `pagehide` 时回到悬浮窗
- 跨标签页用独立的 BroadcastChannel `hxloli-lyrics-pip`, 消息只有 `PIP_OPENED` 和 `PIP_CLOSED {reason: user | owner-unload}`; 收到别处的 `PIP_OPENED` 就关掉自己的, 所以新开的那个总是唯一的; 主人标签页 `beforeunload` / `pagehide` 时广播 `owner-unload`, 其余标签页在悬浮窗左上角显示「恢复置顶」, 歌词没开就先打开歌词; 不自动重开: 浏览器要求用户点击
- `AssLyrics.tsx` 派生 `LyricsSurface = float | fullscreen | pip` (置顶窗优先), 渲染, 尺寸和重建都按它分支; 置顶窗内容经 `createPortal` 渲染进 PiP 文档, 画布换了文档, 所以渲染器跟全屏切换一样重建 (同一显示面内缩放不重建, 见 `.agents/notes/implemented/feature/2026-12-12-music-lyrics-fetch-once.md`); 控制条 (上一首, 播放暂停, 下一首, 回到悬浮窗) 按 store 的 `prev` / `toggle` / `next`, 即 COMMAND 发给 Leader, 主人不必是 Leader; 控制条用 CSS 悬停显示, 不靠主窗口计时器
- 主页面隐藏时置顶窗仍要走: 歌词循环用 `pipWindow.requestAnimationFrame`, 可见性暂停对 `pip` 不生效; `musicStore.ts` 的 `getInterpolatedTime` 对 Leader 直接读 `audio.currentTime`, 不读靠主窗口 rAF 更新的 store 值; `subtitles-octopus.js` 在画布所在窗口 (`canvas.ownerDocument.defaultView`) 的 rAF 里画帧

## Alternatives considered

- 什么都不做: 最强理由是零风险, 页面内悬浮窗照旧可用; 否决, 浏览器最小化后歌词完全看不到, 这正是 issue 要解决的
- 复用现有 Media Session: 系统媒体控件已经全局可见, 把当前歌词行写进标题就能看到; 否决, 只能显示纯文本, ASS 特效和贴图全丢, 而且本需求明确不做
- 复用 crossTabSync 的频道, 加消息类型: 少开一个频道; 否决, 那个频道处理 Leader 选举和每秒状态同步, 置顶窗归属与播放无关, 分开后两边互不影响
- 把置顶窗状态放进共享 MusicState: 各标签页天然一致; 否决, 窗口对象只在打开它的标签页里有效, 共享状态会出现 "别处显示打开, 本地却没有窗口" 的非法状态
- 不改 subtitles-octopus.js, 只改 AssLyrics 的循环: 改动只在自家代码; 否决, 包装层用主窗口 rAF 画帧, 主页面隐藏后置顶窗画面会停

## Consequences

- `static/music/ass-worker/subtitles-octopus.js` 是从 SubtitlesOctopus 定制版拷来的, 以后整体替换时要保留按画布窗口取 rAF 的两处改动
- 置顶窗打开后主题切换不会同步进去, 重开即可
- 只能真实浏览器验证: Document PiP 需要用户点击, headless 无法覆盖
- 置顶窗不能透明, 也去不掉标题栏: Chrome 的 PiP 是不透明的系统窗口, 为防伪装固定显示来源标题栏 (WICG/document-picture-in-picture#32, 透明与鼠标穿透是未实现的提案 #99); 这里只做到纯黑底 (html 与 body 都设, `color-scheme: dark`, 缩放不闪白), `disallowReturnToOpener` 去掉标题栏的「返回标签页」按钮, 文档标题固定为 `PIP_TITLE` 方便窗口管理器规则匹配
- KDE / GNOME 的 Wayland 会话下置顶由合成器决定: Chrome 140 起默认走原生 Wayland, 而 Wayland 没有应用自己置顶的标准协议 (crbug 40688401, 409717081), 置顶窗会被别的窗口盖住; 替代: KWin 窗口规则强制「保持在上层」, 或以 `--ozone-platform=x11` 启动 Chrome 走 XWayland; 详见 issue #245
