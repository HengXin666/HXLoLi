# Agent Note: 音乐播放消耗 CF Workers 请求额度

Status: implemented

Decision-ID: music-cf-worker-quota

## Code

- `src/utils/cdn/cdnNodeStore.ts`

## Problem

音乐播放会持续消耗 Cloudflare Workers 的请求额度, 而它理论上只读静态资源.

Workers 静态资源的计费规则: 请求命中 `[assets]` 里的文件并且**不执行 Worker 脚本**时免费且不限量; 一旦执行脚本就计一次 Workers 请求.

HXLoLi-Music (以及 HXLoLi-ANiMe) 的部署 workflow 用 heredoc 生成的 `wrangler.toml` 写了 `run_worker_first = true`, 脚本只做一件事: 给响应加 `Access-Control-Allow-Origin: *`. 结果**每一个**静态文件请求都先跑脚本, 全部计费. 音乐播放器又是请求大户:

- 音频 / 歌词 `.gz` 走 hx-cdn-forge 的 Range 分段并行 (`turboMode`, 3 个节点), 一首歌几十个分段请求;
- 每个文件先探 `info-zip.yaml` / `info.yaml`, 以及 `static/info/<id>.json`, 不存在时也是一次脚本执行;
- 本仓库的节点测速每个标签页冷加载一次, 之后每 15 分钟一次, CF Worker 节点打的是根路径 `/`, 根路径没有文件, 也必定落到脚本.

## Decision

- 本仓库: 测速对 CF Worker 节点改打真实存在的 `/playlist.json` (HEAD), 不再打 `/` (`probeUrl`).
- 音乐只走 CF 静态资源 (`musicEngine` 的节点表只有 CF 一个): jsDelivr 对整个 HXLoLi-Music 包回 403 "Package size exceeded the configured limit of 50 MB", 每个节点随机拒掉一部分文件 (2026-12-03 实测 cdn.jsdelivr 57 个文件里 15 个), 而 no-cors 测速看不到 403, 会选中 jsDelivr. 面板测速改用单独的 `probeEngine` (节点全集, 只测不下), 选中的节点只同步给 main 和 anime 引擎.
- jsDelivr 只做备用: CF 对某个文件网络出错, 超时或回 5xx 时, 这一个文件整文件从 `cdn.jsdelivr.net/gh/HengXin666/HXLoLi-Music@<tag>` 取一次; 404 等 4xx 不换 (文件本来就没有, 换节点也一样). 只在 `src/utils/cdn/musicCdn.ts` 一处 (经 `linkJsDelivr.ts` 导出): `reqMusicByCDN` / `reqMusicRace` 包一层 `withMusicBackup`, 直接 GET 的调用方 (播放列表, 详细配置, info-zip.yaml, 贴图) 走 `fetchMusic`, CF 10 秒内不回响应头也算超时 (只限响应头, 大文件正文不受限). 直链音频出错本来就转 `reqMusicByCDN`, 不另加. 备用请求同样不带 Range 等头.
- CF 节点 `supportsRange: false`, 不开 turbo 与预压缩: Workers 静态资源忽略 Range 总是 200 整文件, hx-cdn-forge 的 Range 下载遇到 200 会把节点拉黑. 大文件走 `static/cdn/all` 的切片, 每片一次整文件 GET. 请求不带会触发预检的头 (CF 部署后对 OPTIONS 回 405).
- CF 音乐 URL 追加 `?v=<MUSIC_CDN_TAG>`: CF 忽略查询串, 音乐库给 `/static/*` 配了 `Cache-Control: public, max-age=604800`, 换 tag 后 URL 变化, 旧缓存自然失效.
- HXLoLi-Music (HXLoLi-Music PR #4, 已部署): 部署只有静态资源, 没有 Worker 脚本. CORS 头由 `_headers` 提供 (404 也带), `/static/*` 为 `Cache-Control: public, max-age=604800`, `playlist.json` 为 max-age=300. 本仓库的音乐请求都是简单请求 (不带 Range 等会触发预检的头), 不需要脚本兜底 OPTIONS.
- HXLoLi-ANiMe (不在本工作区): 原方案仍适用, 在 `deploy-cf-worker.yaml` 去掉 `run_worker_first = true`, CORS 头改由 `_headers` 提供, 脚本只兜底 OPTIONS 预检和未命中的路径.

## Alternatives considered

- **什么都不做 / 复用现有。** 最强理由是现在功能正常. 但每个音频分段都计一次 Workers 请求, 额度随播放量线性消耗, 否决.
- **从节点表里删掉 CF Worker 节点, 只用 jsDelivr**: 不再消耗额度, 但国内访问失去最快的直连节点. 否决.
- **音乐继续让 jsDelivr 参与, 只在 403 时换 CF**: 最强理由是保留多节点. 但 403 是按文件随机的, 每个文件都要先失败一次, 测速也分辨不出, 否决.
- **CF 失败时用 hx-cdn-forge 引擎自带的多节点 (把 jsDelivr 节点加回 `musicEngine`)**: 最强理由是不用自己写回退. 但引擎对 jsDelivr 节点 (`supportsRange: true`) 的二进制文件走 Range 分段, 且会在 CF 正常时也把请求分给 jsDelivr, 吃到 403, 否决.
- **CF 的 404 也换 jsDelivr**: 最强理由是多一次机会. 但 404 是文件本来不存在 (没有详细配置, 没有 .gz), 调用方靠它走别的分支, 换节点只多一次必然失败的请求, 否决.
- **保留 Worker 脚本只兜底 OPTIONS 和未命中路径 (HXLoLi-Music)**: 最强理由是预检有人处理. 但音乐请求已不带 Range 等头, 都是简单请求, 而脚本让每个 404 (各文件先探的 info.yaml 等) 都计一次额度; HXLoLi-Music 选纯静态资源, ANiMe 仍按保留脚本的方案.

## Consequences

- HXLoLi-Music 的请求 (含 404) 都不执行脚本, 不计额度. ANiMe 改完之后命中文件的请求不计, 只有 404 与 OPTIONS 仍计.
- `_headers` 额外暴露 `Content-Range` / `Accept-Ranges`, 与 jsDelivr 行为一致, hx-cdn-forge 的 Range 探测能读到它们.
- 测速改打 `/playlist.json`, 只是 HEAD, 不下载正文.
- 音乐不再受面板节点选择影响. CF 出错时 jsDelivr 只救得回它托管得了的那部分文件, 其余仍失败; 切片文件的 info.yaml 在 CF 上探测失败时引擎改下原文件, 大文件在两边都没有, 这首歌仍放不了.
- `static/sw.js` 不再缓存音乐; 歌词, 切片音频和贴图由 `src/utils/music/musicCache.ts` 缓存, 其余靠 HTTP 缓存.
