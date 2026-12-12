/** 歌词下载: 从音乐 CDN 取预压缩的 .gz, 浏览器里解压, 结果存进音乐缓存 */
import type { DownloadProgress } from 'hx-cdn-forge';
import { fetchMusic, reqMusicByCDN } from '@site/src/utils/cdn/linkJsDelivr';
import { readMusicCache, writeMusicCache } from './musicCache';
import { ResourceMemo } from './resourceMemo';

/** 已传输的比例, 0 到 1 */
export type LyricProgress = (ratio: number) => void;

interface GzipLyric {
  gzPath: string;
  totalSize: number;
}

/** info-zip.yaml 很小, 偶发失败重试几次; 只有 404 才算没有 .gz */
const SIDECAR_ATTEMPTS = 3;
const SIDECAR_RETRY_MS = 800;

async function fetchSidecar(path: string): Promise<string | null> {
  let lastErr: unknown;
  for (let attempt = 0; attempt < SIDECAR_ATTEMPTS; attempt++) {
    if (attempt > 0) await new Promise((r) => setTimeout(r, SIDECAR_RETRY_MS * attempt));
    try {
      const resp = await fetchMusic(path);
      if (resp.status === 404) return null;
      if (resp.ok) return await resp.text();
      lastErr = new Error(`HTTP ${resp.status}`);
    } catch (err) {
      lastErr = err;
    }
  }
  throw new Error(`info-zip.yaml 下载失败: ${path}: ${String(lastErr)}`);
}

/**
 * 音乐库压缩过的 /static/music/a/b.ass, 在 static/cdn/gzip/music/a/b.ass/ 下有 info-zip.yaml 和 .gz.
 * 大歌词在 CF 上没有原 .ass, 所以只有 404 (或浏览器不能解压) 才返回 null 让调用方下原文件, 其它失败一律抛出.
 */
async function findGzip(assPath: string): Promise<GzipLyric | null> {
  if (!assPath.startsWith('/static/') || typeof DecompressionStream === 'undefined') return null;
  const dir = `/static/cdn/gzip/${assPath.slice('/static/'.length)}`;
  const yaml = await fetchSidecar(`${dir}/info-zip.yaml`);
  if (yaml === null) return null;
  const { parseInfoZipYaml } = require('hx-cdn-forge') as typeof import('hx-cdn-forge');
  const info = parseInfoZipYaml(yaml);
  if (info.encoding !== 'gzip' || !info.compressedFile) throw new Error(`info-zip.yaml 无法识别: ${dir}`);
  return { gzPath: `${dir}/${info.compressedFile}`, totalSize: info.totalSize };
}

/** 不经 hx-cdn-forge 直接 GET 一个 URL, 按 Content-Length 报进度 */
async function fetchTextDirect(url: string, onProgress: LyricProgress): Promise<string> {
  const resp = await fetch(url, { mode: 'cors' });
  if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
  const total = Number(resp.headers.get('Content-Length')) || 0;
  if (!resp.body || total <= 0) return resp.text();
  const reader = resp.body.getReader();
  const parts: Uint8Array[] = [];
  let loaded = 0;
  for (;;) {
    const { done, value } = await reader.read();
    if (done) break;
    parts.push(value);
    loaded += value.byteLength;
    onProgress(Math.min(1, loaded / total));
  }
  return new Blob(parts as BlobPart[]).text();
}

/** 最近几首的歌词文本留在内存: 缩放, 切换显示面重建渲染器时直接拿, 不再读缓存也不报进度 */
const lyricMemo = new ResourceMemo<string>(6);
const lyricListeners = new Map<string, Set<LyricProgress>>();

/**
 * 取一份 ASS 的文本, 每个路径只取一次: 并发的调用共用同一次下载, 各自收到进度;
 * 只有真的走网络时才报进度, 内存或音乐缓存命中时不报, 调用方据此不显示进度条
 */
export function loadLyricText(assPath: string, onProgress: LyricProgress, directUrl?: string): Promise<string> {
  const listeners = lyricListeners.get(assPath) ?? new Set<LyricProgress>();
  lyricListeners.set(assPath, listeners);
  listeners.add(onProgress);
  const fanOut: LyricProgress = (r) => lyricListeners.get(assPath)?.forEach((f) => f(r));
  const job = lyricMemo.get(assPath, () => downloadLyricText(assPath, fanOut, directUrl));
  const done = (): void => {
    listeners.delete(onProgress);
    if (listeners.size === 0 && lyricListeners.get(assPath) === listeners) lyricListeners.delete(assPath);
  };
  job.then(done, done);
  return job;
}

/**
 * 下载一份 ASS 的文本. .gz 走 reqMusicByCDN: 音乐库有切片时各切片并行下载,
 * 下完的切片留在 HTTP 缓存里, 中断后重来只补缺的切片. 没有 .gz 时下载原文件,
 * 引擎失败且给了 directUrl 时直接 GET 它. 拿到的文本都存进音乐缓存.
 */
async function downloadLyricText(assPath: string, onProgress: LyricProgress, directUrl?: string): Promise<string> {
  const cached = await readMusicCache('lyric', assPath);
  if (cached) return cached.text();
  const report = (p: DownloadProgress): void => {
    onProgress(p.total > 0 ? Math.min(1, p.loaded / p.total) : p.percentage / 100);
  };
  const gz = await findGzip(assPath);
  let text: string;
  if (gz) {
    const res = await reqMusicByCDN(gz.gzPath, report);
    const { decompressBlob } = require('hx-cdn-forge') as typeof import('hx-cdn-forge');
    text = await (await decompressBlob(res.blob, 'gzip', gz.totalSize || undefined)).text();
  } else {
    try {
      text = await (await reqMusicByCDN(assPath, report)).blob.text();
    } catch (err) {
      if (!directUrl) throw err;
      console.warn('[lyric] reqMusicByCDN 失败, 直接 GET:', directUrl, err);
      text = await fetchTextDirect(directUrl, onProgress);
    }
  }
  void writeMusicCache('lyric', assPath, new Blob([text], { type: 'text/plain;charset=utf-8' }));
  return text;
}
