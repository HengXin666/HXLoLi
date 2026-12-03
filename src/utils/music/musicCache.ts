/** 音乐的持久缓存 (Cache Storage): 解压后的歌词与切片下载的音频, 每个 MUSIC_CDN_TAG 一个桶 */
import { MUSIC_CDN_TAG } from '@site/data/musicCdnVersion';

/** 歌词存解压后的文本 (.gz 只是传输形态), 音频存下载得到的 Blob */
export type MusicCacheKind = 'lyric' | 'audio';

/** 不能用 hx-music- 前缀: static/sw.js 激活时会删掉这个前缀下不归它管的缓存 */
const CACHE_PREFIX = 'hxloli-music-cache-';
const CACHE_NAME = `${CACHE_PREFIX}${MUSIC_CDN_TAG}`;
/** 键只用来命名条目, 从不请求; Cache Storage 只收 http(s) 的键 */
const KEY_ORIGIN = 'https://music-cache.hxloli.invalid';

let opening: Promise<Cache | null> | null = null;

function openCache(): Promise<Cache | null> {
  opening ??= (async () => {
    if (typeof caches === 'undefined') return null;
    try {
      for (const name of await caches.keys()) {
        if (name.startsWith(CACHE_PREFIX) && name !== CACHE_NAME) await caches.delete(name);
      }
      return await caches.open(CACHE_NAME);
    } catch {
      return null;
    }
  })();
  return opening;
}

function keyOf(kind: MusicCacheKind, path: string): string {
  return `${KEY_ORIGIN}/${kind}/${encodeURIComponent(path)}`;
}

export async function readMusicCache(kind: MusicCacheKind, path: string): Promise<Blob | null> {
  const cache = await openCache();
  if (!cache) return null;
  try {
    const hit = await cache.match(keyOf(kind, path));
    return hit ? await hit.blob() : null;
  } catch {
    return null;
  }
}

/** 尽力而为: 配额满或无痕窗口写不进, 代价只是下次重新下载 */
export async function writeMusicCache(kind: MusicCacheKind, path: string, blob: Blob): Promise<void> {
  const cache = await openCache();
  if (!cache) return;
  try {
    const headers = { 'Content-Type': blob.type || 'application/octet-stream' };
    await cache.put(keyOf(kind, path), new Response(blob, { headers }));
  } catch {
    /* ignore */
  }
}
