// dev server 退出时先让 webpack 写完持久缓存再退, 下次启动才是热启动

const NAME = 'PersistWebpackCacheOnExit';
const SIGNALS = ['SIGINT', 'SIGTERM', 'SIGHUP'];
// Ctrl-C 会同时打到 run-docusaurus 包装器和本进程, 包装器还会再转发一次; 这个窗口内的重复信号不算第二次
const DUPLICATE_WINDOW_MS = 1000;

/**
 * Docusaurus start 收到 SIGINT / SIGTERM 时直接 process.exit, webpack 来不及写缓存
 * .agents/notes/implemented/bug-fix/2026-12-19-dev-server-exit-drops-webpack-cache.md
 */
export default function persistWebpackCachePlugin() {
  return {
    name: 'persist-webpack-cache',
    configureWebpack() {
      // HX_WEBPACK_CACHE_DEBUG=1 时打印缓存命中和失效原因 (哪个 build dependency 变了)
      const debug = process.env.HX_WEBPACK_CACHE_DEBUG
        ? { infrastructureLogging: { level: 'info', debug: /PackFileCache|webpack\.cache|FileSystemInfo/ } }
        : {};
      return { ...debug, plugins: [{ apply: armOnFirstWatchBuild }] };
    },
  };
}

function armOnFirstWatchBuild(compiler) {
  let armed = false;
  compiler.hooks.done.tap(NAME, () => {
    if (armed || !compiler.watchMode || !compiler.options.cache) return;
    armed = true;
    let firstSignalAt = 0;
    const onSignal = () => {
      const now = Date.now();
      if (firstSignalAt && now - firstSignalAt > DUPLICATE_WINDOW_MS) process.exit(130);
      if (firstSignalAt) return;
      firstSignalAt = now;
      console.log('[cache] 正在写 webpack 持久缓存, 写完自动退出; 再按一次 Ctrl-C 放弃缓存直接退出');
      compiler.close(() => process.exit(0));
    };
    for (const signal of SIGNALS) {
      process.removeAllListeners(signal);
      process.on(signal, onSignal);
    }
  });
}
