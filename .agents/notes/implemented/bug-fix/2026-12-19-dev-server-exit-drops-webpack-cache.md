# Agent Note: dev server 退出时丢掉 webpack 持久缓存

Status: implemented

Decision-ID: dev-server-exit-drops-webpack-cache

## Code

- `plugins/persist-webpack-cache-plugin.mjs`
- `docusaurus.config.ts`

## Problem

用户反映博客每次启动都像从头编. Docusaurus 3.7 的 dev 配置本来就开着 webpack filesystem cache, 但 `@docusaurus/core/lib/commands/start/start.js` 收到 SIGINT / SIGTERM 时只调 `devServer.stop()` 不等它, 紧接着 `process.exit()`. webpack 只在空闲时 (首轮编译后 5 s, 之后每次重编后 60 s) 或 `compiler.close()` 时写缓存, 所以这段窗口里 Ctrl-C, 或者正在写几百 MB 到几 GB 的 pack 时 Ctrl-C, 这一轮的编译结果就没落盘

沙箱复现 (单篇预览, 带 HX_WEBPACK_CACHE_DEBUG): 编译完立刻 SIGTERM, 缓存目录的时间戳停在上一次; 下一次启动日志里是上一次的旧 build dependency 哈希, 4816 个模块全部重新 build

## Decision

`plugins/persist-webpack-cache-plugin.mjs` 在 watch 模式第一次编译完成后接管 SIGINT / SIGTERM / SIGHUP: 打印提示, 调 `compiler.close()` 让 webpack 写完缓存再退出. Ctrl-C 会同时发给 `run-docusaurus.mjs` 包装器和子进程, 包装器还会再转发一次, 所以 1 s 内的重复信号忽略, 超过 1 s 的第二次信号放弃缓存直接退出. `HX_WEBPACK_CACHE_DEBUG=1` 时打开 webpack 的缓存日志, 能看到恢复了哪些 pack, 哪个 build dependency 让缓存失效

## Alternatives considered

- 什么都不做: 最强理由是缓存机制本身是好的, 开着服务等满 60 s 再退就能落盘. 否决: 没有任何提示告诉用户要等, 单篇预览 `-- <命令>` 模式跑完就退, 每次都是冷启动
- 升级 Docusaurus 并打开 `future.experimental_faster` 的 rspack 持久缓存: 最强理由是编译本身更快. 否决: 3.7 的 rspack 只有内存缓存, 3.8 以后才有持久缓存; 仓库 swizzle 了 18 个主题组件, 还有 copy-webpack-plugin 等 webpack 插件, 升级要整站 build 和逐页核对, 沙箱做不了, 而这个退出问题升级后照样存在
- 把 webpack 的 idleTimeout 调小: 最强理由是一行配置. 否决: 只缩短丢失窗口, 正在写 pack 时退出仍然丢

## Consequences

Ctrl-C 后要等缓存写完 (沙箱里单篇预览约 1 到 7 s, 全站 pack 更大) 才退出, 期间有提示, 急着走再按一次. 插件删掉了 Docusaurus 和 webpack-dev-server 自己的信号处理, 升级 Docusaurus 时要看 start.js 是否已经改成等待关闭. `package.json` 和配置文件都是缓存的 build dependency, 改了它们下一次启动仍是冷的, 属于预期
