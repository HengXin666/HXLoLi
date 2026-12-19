// 单篇预览的文件监听: 把 Docusaurus 各插件的 chokidar 监听收窄到这篇笔记的目录, EMFILE / ENOSPC 时自动改轮询
import { EventEmitter } from 'node:events';
import { createRequire } from 'node:module';
import path from 'node:path';

const CONTENT_DIRS = ['ai-docs', 'docs', 'blog'];
const WATCH_LIMIT_CODES = new Set(['EMFILE', 'ENOSPC', 'ENFILE']);
const POLL_INTERVAL_MS = 300;
const PATCHED = Symbol.for('hx-preview-watch-patched');

const isMagic = (segment) => /(^|[^\\])[*?[{(!]/.test(segment);
const unescape = (segment) => segment.replace(/\\(.)/g, '$1');

// glob 的静态前缀 (目录) 与其后的 glob 部分; 非 glob 路径的 tail 为空
function splitGlob(p) {
  const segments = p.split('/');
  const index = segments.findIndex(isMagic);
  if (index === -1) return { base: unescape(p), tail: '' };
  return { base: segments.slice(0, index).map(unescape).join('/'), tail: segments.slice(index).join('/') };
}

const within = (child, parent) => child === parent || child.startsWith(`${parent}/`);

// 内容区里的监听只留这篇的目录: 祖先目录上的递归 glob 改成这篇目录下的同名 glob, 外加祖先各层本层的同名文件 (_category_ 等)
export function narrowPaths(paths, noteDir) {
  const section = noteDir.split('/')[0];
  const out = new Set();
  for (const p of paths) {
    const { base, tail } = splitGlob(p);
    const contentDir = CONTENT_DIRS.find((dir) => within(base, dir));
    if (!contentDir || within(base, noteDir)) {
      out.add(p);
      continue;
    }
    // 非 glob 的单个文件 (另一个内容插件留的那一篇, 侧边栏文件) 只占一个监听, 原样保留
    if (!tail) {
      out.add(p);
      continue;
    }
    if (contentDir !== section || !within(noteDir, base)) continue;
    // 祖先目录上的浅 glob 只占一个目录, 原样保留
    if (!tail.startsWith('**/')) {
      out.add(p);
      continue;
    }
    const leaf = tail.split('/').filter((s) => s !== '**').join('/');
    out.add(`${noteDir}/**/${leaf}`);
    let dir = base;
    out.add(`${dir}/${leaf}`);
    for (const segment of noteDir.slice(base.length + 1).split('/').slice(0, -1)) {
      dir = `${dir}/${segment}`;
      out.add(`${dir}/${leaf}`);
    }
  }
  return [...out];
}

// Docusaurus 只用返回值的 on('all') 与 close(); 包一层, 底下的监听器可以在 EMFILE 后换成轮询
function resilientWatch(watch, paths, options, label) {
  const facade = new EventEmitter();
  let current;
  let polling = Boolean(options.usePolling);
  const open = () => {
    current = watch(paths, { ...options, ...(polling ? { usePolling: true, interval: options.interval ?? POLL_INTERVAL_MS } : {}) });
    current.on('all', (...args) => facade.emit('all', ...args));
    current.on('error', (error) => {
      if (!polling && WATCH_LIMIT_CODES.has(error?.code)) {
        polling = true;
        console.warn(`[preview] ${label} 的文件监听报 ${error.code} (inotify 用完了), 改用轮询监听这 ${paths.length} 个路径`);
        const failed = current;
        open();
        failed.close().catch(() => {});
        return;
      }
      console.warn(`[preview] ${label} 的文件监听出错, 忽略: ${error?.message ?? error}`);
    });
  };
  open();
  facade.close = () => current.close();
  return facade;
}

/**
 * 只在单篇预览的 Docusaurus 进程里调用一次: 替换 @docusaurus/core 所用 chokidar 的 watch
 * HX_PREVIEW_WATCH_DEBUG=1 时打印收窄前后的路径
 */
export function installPreviewWatch(siteDir, noteFile) {
  const coreRequire = createRequire(createRequire(path.join(siteDir, 'package.json')).resolve('@docusaurus/core/package.json'));
  const chokidar = coreRequire('chokidar');
  if (chokidar[PATCHED]) return;
  const watch = chokidar.watch.bind(chokidar);
  const noteDir = path.posix.dirname(noteFile);
  let count = 0;
  chokidar.watch = (paths, options = {}) => {
    const list = [paths].flat();
    const narrowed = narrowPaths(list, noteDir);
    const label = `监听组 ${++count}`;
    if (process.env.HX_PREVIEW_WATCH_DEBUG) console.log(`[preview] ${label}: ${JSON.stringify(list)} -> ${JSON.stringify(narrowed)}`);
    return resilientWatch(watch, narrowed, options, label);
  };
  chokidar[PATCHED] = true;
}
