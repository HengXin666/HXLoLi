/** 歌词下载: 从音乐 CDN 取预压缩的 .gz, 浏览器里解压, 结果存进音乐缓存 */
import type { DownloadProgress } from 'hx-cdn-forge';
import { reqMusicByCDN, toMusicCdnUrl } from '@site/src/utils/cdn/linkJsDelivr';
import { readMusicCache, writeMusicCache } from './musicCache';

/** 已传输的比例, 0 到 1 */
export type LyricProgress = (ratio: number) => void;

interface GzipLyric {
  gzPath: string;
  totalSize: number;
}

/** 音乐库压缩过的 /static/music/a/b.ass, 在 static/cdn/gzip/music/a/b.ass/ 下有 info-zip.yaml 和 .gz */
async function findGzip(assPath: string): Promise<GzipLyric | null> {
  if (!assPath.startsWith('/static/') || typeof DecompressionStream === 'undefined') return null;
  const dir = `/static/cdn/gzip/${assPath.slice('/static/'.length)}`;
  try {
    const resp = await fetch(toMusicCdnUrl(`${dir}/info-zip.yaml`), { mode: 'cors' });
    if (!resp.ok) return null;
    const { parseInfoZipYaml } = require('hx-cdn-forge') as typeof import('hx-cdn-forge');
    const info = parseInfoZipYaml(await resp.text());
    if (info.encoding !== 'gzip' || !info.compressedFile) return null;
    return { gzPath: `${dir}/${info.compressedFile}`, totalSize: info.totalSize };
  } catch {
    return null;
  }
}

/**
 * 取一份 ASS 的文本. .gz 走 reqMusicByCDN: 音乐库有切片时各切片并行下载,
 * 下完的切片留在 HTTP 缓存里, 中断后重来只补缺的切片. 没有 .gz 时下载原文件.
 */
export async function loadLyricText(assPath: string, onProgress: LyricProgress): Promise<string> {
  const cached = await readMusicCache('lyric', assPath);
  if (cached) {
    onProgress(1);
    return cached.text();
  }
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
    const res = await reqMusicByCDN(assPath, report);
    text = await res.blob.text();
  }
  void writeMusicCache('lyric', assPath, new Blob([text], { type: 'text/plain;charset=utf-8' }));
  return text;
}
