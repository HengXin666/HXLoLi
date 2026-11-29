# Agent Note: 音乐播放消耗 CF Workers 请求额度

Status: implemented

Decision-ID: music-cf-worker-quota

## Code

- `src/utils/cdn/linkJsDelivr.ts`

## Problem

音乐播放会持续消耗 Cloudflare Workers 的请求额度, 而它理论上只读静态资源.

Workers 静态资源的计费规则: 请求命中 `[assets]` 里的文件并且**不执行 Worker 脚本**时免费且不限量; 一旦执行脚本就计一次 Workers 请求.

HXLoLi-Music (以及 HXLoLi-ANiMe) 的部署 workflow 用 heredoc 生成的 `wrangler.toml` 写了 `run_worker_first = true`, 脚本只做一件事: 给响应加 `Access-Control-Allow-Origin: *`. 结果**每一个**静态文件请求都先跑脚本, 全部计费. 音乐播放器又是请求大户:

- 音频 / 歌词 `.gz` 走 hx-cdn-forge 的 Range 分段并行 (`turboMode`, 3 个节点), 一首歌几十个分段请求;
- 每个文件先探 `info-zip.yaml` / `info.yaml`, 以及 `static/info/<id>.json`, 不存在时也是一次脚本执行;
- 本仓库的节点测速每个标签页冷加载一次, 之后每 15 分钟一次, CF Worker 节点打的是根路径 `/`, 根路径没有文件, 也必定落到脚本.

## Decision

- 本仓库: 测速对 CF Worker 节点改打真实存在的 `/playlist.json` (HEAD), 不再打 `/` (`probeUrl`).
- 子仓库 (不在本工作区, 需要在 HXLoLi-Music 与 HXLoLi-ANiMe 的 `deploy-cf-worker.yaml` 里改): 去掉 `run_worker_first = true`, CORS 头改由静态资源的 `_headers` 文件提供 (`/*` 加 `Access-Control-Allow-Origin: *` 与 `Access-Control-Expose-Headers`). 脚本保留, 只兜底 OPTIONS 预检和未命中的路径.

## Alternatives considered

- **什么都不做 / 复用现有。** 最强理由是现在功能正常. 但每个音频分段都计一次 Workers 请求, 额度随播放量线性消耗, 否决.
- **从节点表里删掉 CF Worker 节点, 只用 jsDelivr**: 不再消耗额度, 但国内访问失去最快的直连节点. 否决.
- **删掉 Worker 脚本, 纯静态资源部署**: 匹配的文件同样免费, 但 OPTIONS 预检没有人处理; 目前的请求都是简单请求 (Range 是安全列表头), 风险不大, 但保留脚本兜底更稳.

## Consequences

- 子仓库改完之后, 命中文件的请求 (音频, 歌词, 封面, 番剧图片) 不再执行脚本, 不计额度; 只有 404 与 OPTIONS 仍计.
- `_headers` 额外暴露 `Content-Range` / `Accept-Ranges`, 与 jsDelivr 行为一致, hx-cdn-forge 的 Range 探测能读到它们.
- 测速改打 `/playlist.json`, 只是 HEAD, 不下载正文.
