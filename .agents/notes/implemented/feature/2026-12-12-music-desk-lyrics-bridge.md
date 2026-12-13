# Agent Note: 桌面歌词桥 (播放器推送曲目与进度给本机浮层)

Status: implemented

Decision-ID: music-desk-lyrics-bridge

## Code

- `src/utils/music/deskLyricsBridge.ts`
- `src/components/MusicPlayer/DeskLyricsToggle.tsx`

## Problem

issue #250: 歌词要能透明, 置顶, 点击穿透地显示在桌面上, 并且与博客里的歌词一模一样. Document PiP (#243) 在 KDE Wayland 下既不透明也不置顶 (#245), 浏览器做不到; 本机常驻的 `hxloli-studio` (HXLoLi-Studio 仓库, 原名 HXLoLi-DeskLyrics, 原生编译同一份 fork libass 与 renderBlend, 与 Worker 逐字节一致) 能画, 但它不知道博客在放哪首, 用哪份歌词和字体, 放到了哪里

## Decision

**博客只推 "放什么, 放到哪", 不推像素; 浮层自己取文件, 自己按时钟渲染**

- `src/utils/music/deskLyricsBridge.ts` 是单例: 开关 (`localStorage hxloli-desk-lyrics`, 默认关) 打开且本标签页是 Leader 时才连接 `ws://127.0.0.1:47821`; 不用的人不会碰到 Chrome 的本机网络权限
- 消息 (JSON, `proto: 1`): `hello`; `track {trackId, lyricKey, detailId, assPath, cdnTag, cdn{origin,query,jsdelivr}, fonts[], fallbackFontUrl, offsetMs}`, 换曲或换歌词版本时发一次, `fonts` 按 `AssLyrics.tsx` 的规则 (assFontMap 值 + fonts 去重, 缺同名 NotoSansSC 时补完整版) 与写入顺序; `state {playing, positionMs, rate, sentAtEpochMs, offsetMs}`, 播放状态变化时立即发, 播放中每秒一次, 偏移变了也发; 推算位置与实际差 400 ms 以上时发 `seek`; 关开关发 `stop`. 浮层回 `status {state}` 显示在开关的提示里
- 订阅 `useMusicStore` 识别换曲, 播放暂停和拖动进度, 不改 musicStore 与 AssLyrics; 偏移直接读 AssLyrics 存的 `hxloli-lyrics-subtitle-offset`
- 浮层没运行时静默重试, 间隔 1 s 起翻倍到 30 s; `navigator.permissions` 报本机网络权限被拒时停止重试, 开关上提示去网站设置里允许
- `src/components/MusicPlayer/DeskLyricsToggle.tsx`: 面板里的「桌面歌词」按钮 (沿用 `tagBtn` 样式), 以及 `useDeskLyricsBridge`, 挂在常驻的播放器按钮上, 面板关着也保持连接

## Alternatives considered

- 什么都不做: 最强理由是 #243 的置顶窗已经能在别的桌面环境置顶; 否决, KDE Wayland 下不透明不置顶, 正是用户在用的环境
- 复用 Media Session / MPRIS 让浮层自己读播放状态: 不用改博客; 否决, 没有曲目 id 与歌词版本, Position 不推送只能轮询, 精度不够卡拉 OK
- 推渲染好的像素给浮层: 浮层不用管字体与 ASS; 否决, 每秒几十帧大图走 WebSocket 浪费, 而且主页面隐藏后 rAF 停止, 歌词就停了
- 浮层自己按 detail 算字体, 博客只发 id: 消息更小; 否决, 字体是 "与博客一致" 的关键, 由博客按同一规则给出能避免两边规则漂移 (浮层在没收到时才自己算)
- 改 musicStore 在 seek / play 处显式通知: 时机最准; 否决, 与 #246 / #247 改动同一文件, 订阅 store 足够 (拖动后下一个 rAF 就能识别)

## Consequences

- 本地开发连 serve.py 时, 浮层仍按 `cdnTag` 从 CF 取文件, 与本地音乐库未发布的改动可能不同
- 偏移在同一标签页调整后最多 1 s 才传到浮层 (同页不触发 storage 事件, 靠心跳读)
- Chrome 对 WebSocket 连接失败会自带一行控制台错误, 无法在页面里关掉; 退避后最多 30 s 一行
