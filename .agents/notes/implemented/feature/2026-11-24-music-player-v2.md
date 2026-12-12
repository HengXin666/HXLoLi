# Agent Note: 音乐播放器 v2: 大文件切片播放, 多份歌词, 面板重做

Status: implemented

Decision-ID: music-player-v2

## Code

- `src/utils/music/musicStore.ts`
- `src/components/MusicPlayer/MusicPlayerBar.tsx`

## Problem

用户原话: 「加载较慢, 且由于大小限制, 好像只能加载 20MB 以下的歌曲」「希望后续一首歌能支持多个歌词」「根据类似于我主页的风格, 把它适配成更好, 更有交互, 更现代的前端播放器风格」。

`loadTrack` 直接把 jsDelivr 直链赋给 `audio.src`。jsDelivr 对 20MB 以上的文件回 403, 所以 `ろりこんでよかった~.flac` (26.7MB) 和 `adrenaline!!! - TrySail.flac` (56.1MB) 一直放不了。音乐库早就为它们生成了切片 (`static/cdn/all/.../info.yaml`), 但只有歌词和字体走 `reqMusicByCDN`, 音频没用上。

其它问题: 快速连切时上一首的 `canplay` 监听没摘, 会按旧的 seek 和自动播放再执行一次; 播放状态只存曲目索引, 音乐库增删歌后恢复到错的歌; 面板颜色写死白色透明度, 亮色主题下看不清; 进度条拖动时界面不跟手。

## Decision

**音频先直链, 被拒再切片; 歌词变成列表; 面板按首页视觉重写。**

- `loadTrack` 每次带 token, 过期回调全部作废。直链 `error` 时 (非本地服务) 改用 `reqMusicByCDN(audioRelativePath)` 切片下载, 得到 Blob URL 再播, 下载进度写进 `downloadProgress`, 换歌时回收旧 Blob URL。
- 播放列表条目可带 `audioWebUrl` (音乐库以后为大无损文件生成的网页版)。有它时默认播它, 面板上的 "无损" 开关改播原文件 (`reload` 命令保持进度)。
- 切片下载的音频存进 `src/utils/music/musicCache.ts` (Cache Storage, 每个 `MUSIC_CDN_TAG` 一个桶, 只删时间戳比当前 tag 旧的桶; 每桶至多 200 条且 1GiB, 超出按写入先后删最旧的), 切回来直接读; 同一首重新加载 (单曲循环下的上一首/下一首, `reload`) 且 Blob URL 还在时直接复用, 不回收不重下. 直链播放时先查 musicCache (原文件键为 audioRelativePath, 网页版键为其 URL), 命中就播 Blob; 未命中则直链开播后在后台整首 fetch 一次写进缓存 (同时只下一首), 因为音乐源站不支持 Range, 浏览器断开或切走后只能从 0 重下. 开播后断流 (Firefox 先报 error code 2 再提前 ended, currentTime 跳到结尾) 不切下一首: 记录 timeupdate 中正常推进的位置, `ended` 时若 `el.error` 已置或离结尾还差 5 秒以上, 从该位置重新加载同一首, 每首至多 3 次.
- 歌词由 `src/utils/music/lyricLoader.ts` 下载: 读 `static/cdn/gzip/<路径>/info-zip.yaml`, 用 `reqMusicByCDN` 下 `.gz` (音乐库给 .gz 切了 1MB 的片时并行下载, 下完的片留在 HTTP 缓存, 中断后只补缺的), `DecompressionStream` 解压并按 `totalSize` 校验, 文本存进 musicCache; 只有 info-zip.yaml 返回 404 或浏览器不支持解压时才下原 .ass, 其它失败重试 3 次后报错 (大歌词在 CF 上没有原 .ass). 引擎下原 .ass 失败时直接 GET 歌词 URL, 同样报进度并写缓存. 歌词悬浮窗中央显示下载百分比 (`AssLyrics.module.css`, 只用 `--hx-*` / `--ifm-*` 令牌), 只在真的走网络时显示; 最近几首的文本另记在内存, 同一路径并发只下一次 (见 `.agents/notes/implemented/feature/2026-12-12-music-lyrics-fetch-once.md`).
- `\1img` 贴图由 `src/utils/music/assImageLoader.ts` 取: 详细配置里内联的 `assImageData` 直接解码; 音乐库在一首歌的贴图合计超过 2MB 时不内联, 只给 `assImages` 路径 (音乐库 `ass-images-by-url` 记录), 这里按 ASS 所在目录拼成 `/static/...` 用 `fetchMusic` 逐张取 (同时 4 张, 逐张独立, 缺的打一条警告). 每次挑下一张时按离当前播放位置的远近排: 音乐库给出每张图的使用时间段 `assImageUses`, 正在用的最先, 之后要用的按还差几秒, 不再用的最后; 没有这个字段时按 `assImages` 顺序 (ASS 文本顺序, kfx 成品即首次使用顺序). 拖动进度后跟着变. 取到的每攒够 4MB 打成一包存进 musicCache (键为 `<ASS 路径>/<包名>`, 一首歌几条, 不占满 200 条上限), 中途离开也留下已取到的, 下次只补缺的. 拿到详细配置就开始取, 与 ASS 和字体并行; 每到一张交给 `AssLyrics.tsx`, Worker 就绪前先攒着, 就绪后立刻写进虚拟 FS, 不 `setTrack`: 定制 libass (`HengXin666/JavascriptSubtitlesOctopus` 的 `src/SubtitleOctopus.cpp`) 在 `renderBlend` 每次合成时对每个带 `\1img` 的图层调 `vsfmod_image_load`, 缓存只存加载成功的图, 失败只打一行 `[vsfiltermod] Failed to load image` 并返回 NULL, 所以写进去的下一帧就用上, 那行日志也随之停止; 而 `setTrack` 要重新解析整份 ASS (華鳥風月 81MB), 并清空贴图缓存. 例: 華鳥風月的 95 张贴图原始 25.5MB, 内联成 base64 后详细配置有 35.7MB, 超过 CF 静态资源的 25MB 上限, 字体和贴图会一起失效.
- 歌词悬浮窗锁定时整窗点击穿透, 只有右上角的 `FaLock` 角标可点, 点了解锁, 之后可直接拖动; 播放器面板的锁按钮也能锁定和解锁, 两边经 localStorage `hxloli-lyrics-locked` 与同页手动派发的 storage 事件同步
- 多份歌词: `MusicTrack.lyrics: [{ key, label, assUrl, detailId? }]`。旧数据只有 `assUrl` 时派生一份 `default`。选择按歌存 localStorage (`hxloli-music-lyric`), 各 Tab 通过 storage 事件同步。`AssLyrics` 用 `pickLyric` 取当前歌词, 详细配置读 `static/info/<detailId 或歌曲 id>.json`。
- 状态额外存 `trackId`, 恢复时先按 id 找。
- Media Session: 锁屏, 耳机按键和键盘媒体键能播放, 暂停, 切歌和拖进度。
- 面板: 64px 封面, 歌名和 "歌手 · 番剧" 自动滚动, 格式标签 (按扩展名; 音乐库把 VBR MP3 码流直拷进 MP4 的 `.mp3.m4a` 标 MP3, 见 HXLoLi-Music 的 music-vbr-mp3-remux) 和加载状态; 自绘拖动条 (已缓冲段, 悬停时间提示, 拖动时只改本地值松手再跳); 歌词分段选择; 音量; 播放列表加搜索, 正在播放的一行显示跳动小条, 打开时滚到当前歌。全部颜色走 `--ifm-*` 令牌, 亮色下文字用压暗的粉。
- `static/sw.js` 不拦截音乐请求, 只在 activate 时清掉不再使用的 `hx-music-*` 桶: 歌词, 切片音频和贴图由 musicCache 缓存, 字体, 封面和详细配置靠 HTTP 缓存, 直链音频开播后也写进 musicCache (CF 对 `/static/*` 回 7 天 max-age, URL 带 `?v=<tag>`)。

验证: tsc 对改动文件无报错; 面板用 esbuild 单独打包, 在用户机器的 headless chromium 截图看过亮暗两套和分片下载状态。

## Alternatives considered

- 什么都不做: 两首大 FLAC 继续放不了。
- 复用现有方案 (只靠 `reqMusicByCDN` 下载所有音频): 小文件也要整首下完才能播, 首播更慢; 直链对 20MB 以下文件能边下边播。
- 歌词继续让 hx-cdn-forge 的 `enablePreCompression` 处理 .gz: 它对 .gz 只会走 Range 分段, CF 静态资源不认 Range, 而且拿不到切片和进度.
- 缓存放 IndexedDB: 能存 Blob, 但 Cache Storage 按桶整删旧 tag 更简单, 也不用建表.
- 用 MediaSource 流式播放切片: FLAC 原始流在 MSE 里支持不一, 收益要等音乐库出网页版才明显。
- 贴图多的歌什么都不做 (继续内联): 点兔这类小歌一直正常, 但贴图多的 kfx 成品会让整份详细配置超过 CDN 单文件上限.
- 贴图复用切片方案, 在音乐库把详细配置 JSON 切片: 每次播放仍要下 35MB 再解码 base64, 比按需取原图慢.
- 贴图每张一条缓存: 一首歌上百张会挤掉按条数封顶的音乐缓存里的音频和歌词.
- 多份歌词用单独的 playlist 条目: 同一首歌会在列表里出现多次, 播放进度和收藏都要拆开。

## Consequences

- 大 FLAC 第一次要整首下完才开始播 (56MB 要等下载)。之后从 musicCache 读。真正解决要等音乐库生成 `audioWebUrl`。
- 音乐库要支持多歌词, `gen_music_playlist.py` 需要按 `歌名.标签.ass` 产出 `lyrics` 数组; 每份歌词的字体和边界框不同时, 另出 `static/info/<id>.<key>.json` 并在 `detailId` 里写明。
- Follower Tab 看不到加载进度和缓冲段, 只显示 Leader 同步来的时间。

## Revision 2026-11-25

**歌词字体与 ASS 同时下载, 走多 CDN 竞速; 进度条和音量分开。**

- 实测 (オンリー): ASS 9.5s 到, 特效字体到 70s 才齐。原因是字体要等 Worker 就绪才开始下, 绝对 URL 直连 fastly, NotoSansSC (17.8MB) 被 `assFontMap`/`fonts` 和兜底各下一次, 20MB 以上的字体被 403 且没有切片回退, 每到一个字体就 `setTrack` 重解析 3MB 的 ASS。
- 现在拿到详细配置就开始下字体, 绝对 URL 还原成 `/static/...` 走 `reqMusicRace` (自建节点无 20MB 限制), 失败再走 `reqMusicByCDN`。按路径去重, NotoSansSC 等本曲字体结束后再下。热重载合成至多三次: 4s 时先用已到的, 本曲字体全齐, 兜底字体到。
- 根治仍在音乐库: 按曲子集化字体为 woff2。
- 面板: 进度条 24px 命中区, 悬停加粗, 缓冲段, rAF 外推, 键盘 Home/End/PageUp/PageDown, 点时长切剩余时间。音量从独立一行改成控制行右端的图标, 悬停弹出竖向滑条, 点击静音, 滚轮调节。
