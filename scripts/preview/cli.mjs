#!/usr/bin/env node
// 单篇预览: pnpm preview <笔记目录或 md> [--port N] [--host H] [-- <命令>]; 带命令时等页面就绪后跑它, 跑完关服务, 以它的退出码退出
import { spawn, spawnSync } from 'node:child_process';
import fs from 'node:fs';
import net from 'node:net';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import { resolveNoteFile } from './scope.mjs';

/**
 * 单篇笔记预览: 只编译一篇, 主题和组件与全站同源
 * .agents/notes/implemented/feature/2026-12-19-single-note-preview.md
 */
const SITE_DIR = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../..');
const GENERATED = '.docusaurus-preview';
const DONE_RE = /compiled successfully|compiled with \d+ warning/i;
const FAILED_RE = /failed to compile|compiled with \d+ error/i;
const RUNNING_RE = /running at:?\s*(https?:\/\/\S+)/i;

function parseArgs(argv) {
  const dash = argv.indexOf('--');
  const own = dash === -1 ? argv : argv.slice(0, dash);
  const command = dash === -1 ? [] : argv.slice(dash + 1);
  const opts = { note: undefined, port: undefined, host: '127.0.0.1', command };
  for (let i = 0; i < own.length; i++) {
    if (own[i] === '--port') opts.port = Number(own[++i]);
    else if (own[i] === '--host') opts.host = own[++i];
    else if (!opts.note) opts.note = own[i];
    else throw new Error(`多余的参数 ${own[i]}`);
  }
  if (!opts.note) throw new Error('用法: pnpm preview <笔记目录或 md> [--port N] [--host H] [-- <命令>]');
  return opts;
}

function freePort(host) {
  return new Promise((resolve, reject) => {
    const server = net.createServer();
    server.once('error', reject);
    server.listen(0, host, () => {
      const { port } = server.address();
      server.close(() => resolve(port));
    });
  });
}

// 文档和博客插件都把每篇的 metadata 写成 JSON, 里面有 source 和 permalink
function findPermalink(noteFile) {
  const source = `@site/${noteFile}`;
  const stack = [path.join(SITE_DIR, GENERATED)];
  while (stack.length) {
    const dir = stack.pop();
    for (const entry of fs.readdirSync(dir, { withFileTypes: true })) {
      const full = path.join(dir, entry.name);
      if (entry.isDirectory()) stack.push(full);
      else if (entry.name.endsWith('.json')) {
        const text = fs.readFileSync(full, 'utf8');
        if (!text.includes(source)) continue;
        const data = JSON.parse(text);
        const meta = data.source === source ? data : data.metadata?.source === source ? data.metadata : null;
        if (meta?.permalink) return meta.permalink;
      }
    }
  }
  return null;
}

function run(cmd, url) {
  const [exe, ...args] = cmd.map((part) => part.replaceAll('{url}', url));
  return new Promise((resolve) => {
    const child = spawn(exe, args, { stdio: 'inherit', env: { ...process.env, HX_PREVIEW_URL: url } });
    child.on('exit', (code, signal) => resolve(signal ? 1 : (code ?? 1)));
    child.on('error', (e) => {
      console.error(`[preview] 命令起不来: ${e.message}`);
      resolve(1);
    });
  });
}

// inotify 实例被别的程序占满时进程里每个 fs.watch 都 EMFILE; 在短命子进程里试一次, 不占预览自己的那份
function inotifyAvailable() {
  if (process.platform !== 'linux') return true;
  const probe = spawnSync(process.execPath, ['-e', 'require("fs").watch(process.argv[1]).close()', SITE_DIR], { stdio: 'ignore' });
  return probe.status === 0;
}

// 监听不了时 webpack 和 chokidar 都轮询; chokidar 的监听已收窄到这一篇 (watch.mjs), webpack 跳过 node_modules
function watchEnv() {
  if (process.env.WATCHPACK_POLLING || process.env.CHOKIDAR_USEPOLLING || inotifyAvailable()) return {};
  console.error('[preview] 本机 inotify 实例用完了 (fs.watch 报 EMFILE), 改用轮询监听, 改动约 1 s 内生效');
  return { WATCHPACK_POLLING: '1000', CHOKIDAR_USEPOLLING: '1', CHOKIDAR_INTERVAL: '300' };
}

const opts = parseArgs(process.argv.slice(2));
const noteFile = resolveNoteFile(SITE_DIR, opts.note);
const port = opts.port ?? (await freePort(opts.host));
const started = Date.now();
const server = spawn(
  process.execPath,
  [path.join(SITE_DIR, 'scripts/run-docusaurus.mjs'), 'start', '--config', 'scripts/preview/config.ts', '--port', String(port), '--host', opts.host, '--no-open'],
  {
    cwd: SITE_DIR,
    stdio: ['ignore', 'pipe', 'pipe'],
    env: { ...process.env, ...watchEnv(), HX_PREVIEW_NOTE: noteFile, DOCUSAURUS_GENERATED_FILES_DIR_NAME: GENERATED, BROWSER: 'none' },
  },
);

let origin = null;
let settled = false;
const stop = (code) => {
  if (!server.killed) server.kill('SIGTERM');
  process.exitCode = code;
};
for (const signal of ['SIGINT', 'SIGTERM', 'SIGHUP']) process.on(signal, () => stop(130));
server.on('exit', (code) => {
  if (!settled) console.error(`[preview] 服务提前退出 (${code})`);
  process.exit(settled ? (process.exitCode ?? 0) : 1);
});

async function onLine(line) {
  const running = RUNNING_RE.exec(line);
  if (running) origin = new URL(running[1]).origin;
  if (settled) return;
  if (FAILED_RE.test(line)) {
    settled = true;
    console.error('[preview] 编译失败, 看上面的报错');
    if (opts.command.length) stop(1);
    return;
  }
  if (!DONE_RE.test(line) || !origin) return;
  settled = true;
  const permalink = findPermalink(noteFile);
  if (!permalink) {
    console.error(`[preview] 编译完了但找不到 ${noteFile} 的页面, 可能是 draft 或被 include 排除`);
    stop(1);
    return;
  }
  const url = new URL(encodeURI(permalink), origin).href;
  console.log(`[preview] ${((Date.now() - started) / 1000).toFixed(1)}s 就绪: ${decodeURI(url)}`);
  console.log(`HX_PREVIEW_URL=${url}`);
  if (opts.command.length) stop(await run(opts.command, url));
}

for (const stream of [server.stdout, server.stderr]) {
  let buffer = '';
  stream.on('data', (chunk) => {
    process.stderr.write(chunk);
    buffer += chunk;
    const lines = buffer.split('\n');
    buffer = lines.pop();
    for (const line of lines) onLine(line);
  });
}
