/** HXLoLi-Music 文件的取回: 只走 CF 静态资源, CF 出错时整文件改走 jsDelivr; 本地开发走 serve.py */
import type { DownloadProgress, DownloadResult } from 'hx-cdn-forge';
import { MUSIC_CDN_TAG } from '@site/data/musicCdnVersion';
import { GITHUB_CONFIG } from '@site/src/config/github';
import { directUrl, MUSIC_CF_ORIGIN, MUSIC_CF_QUERY, musicEngine } from './cdnEngines';
import { ensureInit } from './cdnNodeStore';

export function toMusicCdnUrl(relativePath: string): string {
  if (!relativePath) return '';
  if (musicEngine) return musicEngine.buildUrl(relativePath);
  const p = relativePath.startsWith('/') ? relativePath : `/${relativePath}`;
  return `${MUSIC_CF_ORIGIN}${p}${MUSIC_CF_QUERY}`;
}

/** 音乐的备用节点: jsDelivr 只托管得了音乐库的一部分文件, 其余回 403, 所以只在 CF 出错时用 */
function toMusicBackupUrl(relativePath: string): string {
  return directUrl(GITHUB_CONFIG.USER, 'HXLoLi-Music', MUSIC_CDN_TAG, relativePath);
}

/** CF 迟迟不回响应头时放弃, 改走 jsDelivr; 只限到响应头为止, 不限正文下载 */
const MUSIC_CF_HEADERS_TIMEOUT_MS = 10000;

/** GET 一个音乐库文件. CF 网络出错, 超时或回 5xx 时改从 jsDelivr 取; 404 等其它状态原样交给调用方 */
export async function fetchMusic(relativePath: string): Promise<Response> {
  const ctrl = new AbortController();
  const timer = setTimeout(() => ctrl.abort(), MUSIC_CF_HEADERS_TIMEOUT_MS);
  try {
    const resp = await fetch(toMusicCdnUrl(relativePath), { mode: 'cors', signal: ctrl.signal });
    if (resp.status < 500) return resp;
    console.warn(`[CDN] CF 回 HTTP ${resp.status}, 改走 jsDelivr: ${relativePath}`);
  } catch (err) {
    console.warn(`[CDN] CF 请求失败, 改走 jsDelivr: ${relativePath}`, err);
  } finally {
    clearTimeout(timer);
  }
  return fetch(toMusicBackupUrl(relativePath), { mode: 'cors' });
}

/**
 * 引擎在 CF 上失败时整文件从 jsDelivr 取一次. 引擎对 4xx 抛 "HTTP 4xx", 文件不存在不换节点;
 * 网络错误, 超时, 5xx 和切片失败都换.
 */
async function withMusicBackup(path: string, viaCf: () => Promise<DownloadResult>): Promise<DownloadResult> {
  try {
    return await viaCf();
  } catch (cfErr) {
    if (/^HTTP 4\d\d/.test(String((cfErr as Error)?.message))) throw cfErr;
    console.warn(`[CDN] CF 下载失败, 改走 jsDelivr: ${path}`, cfErr);
    const t0 = performance.now();
    const resp = await fetch(toMusicBackupUrl(path), { mode: 'cors' });
    if (!resp.ok) throw new Error(`CF: ${String(cfErr)}; jsDelivr: HTTP ${resp.status}`);
    const blob = await resp.blob();
    return {
      blob,
      arrayBuffer: () => blob.arrayBuffer(),
      totalSize: blob.size,
      totalTime: performance.now() - t0,
      contentType: resp.headers.get('Content-Type') ?? blob.type,
      usedSplitMode: false,
      usedParallelMode: false,
      nodeContributions: new Map([['jsdelivr', { bytes: blob.size, chunks: 1, avgSpeed: 0 }]]),
    };
  }
}

/**
 * 音乐库文件下载: 有预切片 (info.yaml) 时切片并行, 否则整文件 GET; CF 失败时走 jsDelivr.
 * 适用于歌词 .gz, 音频, 字体等各类文件
 */
export async function reqMusicByCDN(path: string, onProgress?: (p: DownloadProgress) => void) {
  await ensureInit();
  if (!musicEngine) throw new Error('musicEngine not available');
  return withMusicBackup(path, () => musicEngine.reqByCDNAuto(path, onProgress));
}

/**
 * 多 CDN 竞速下载 — 同一文件从所有节点并发请求, 最快的赢; 音乐引擎只有 CF 一个节点, 等于整文件 GET.
 * 适用于字体等较小非切片文件
 */
export async function reqMusicRace(path: string): Promise<DownloadResult> {
  await ensureInit();
  if (!musicEngine) throw new Error('musicEngine not available');
  return withMusicBackup(path, () => musicEngine.reqByCDNRace(path));
}

export const LOCAL_MUSIC_SERVER = 'http://localhost:9527';

export function isLocalDev(): boolean {
  if (typeof window === 'undefined') return false;
  const host = window.location.hostname;
  return host === 'localhost' || host === '127.0.0.1';
}

export function toMusicLocalUrl(relativePath: string): string {
  if (!relativePath) return '';
  const cleanPath = relativePath.startsWith('/') ? relativePath : `/${relativePath}`;
  return `${LOCAL_MUSIC_SERVER}${cleanPath}`;
}
