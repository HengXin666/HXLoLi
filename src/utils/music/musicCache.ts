/** 音乐的持久缓存 (Cache Storage): 解压后的歌词, 切片下载的音频与 \1img 贴图, 每个 MUSIC_CDN_TAG 一个桶 */
import { MUSIC_CDN_TAG } from '@site/data/musicCdnVersion';

/** 歌词存解压后的文本 (.gz 只是传输形态), 音频存下载得到的 Blob, 贴图存一首歌的贴图分批打成的若干个包 */
export type MusicCacheKind = 'lyric' | 'audio' | 'image';

/** 不能用 hx-music- 前缀: static/sw.js 激活时会删掉这个前缀下不归它管的缓存 */
const CACHE_PREFIX = 'hxloli-music-cache-';
const CACHE_NAME = `${CACHE_PREFIX}${MUSIC_CDN_TAG}`;
/** 键只用来命名条目, 从不请求; Cache Storage 只收 http(s) 的键 */
const KEY_ORIGIN = 'https://music-cache.hxloli.invalid';

/** 每个桶的上限, 超出时按写入先后删最旧的; 一条是一整首音频, 一份歌词或一首歌的一包贴图 */
export const MUSIC_CACHE_MAX_ENTRIES = 200;
export const MUSIC_CACHE_MAX_BYTES = 1024 * 1024 * 1024;
const SIZE_HEADER = 'X-HX-Size';
const STORED_HEADER = 'X-HX-Stored';

/** tag 形如 HX-20261202172246-yBPcEv, 取中间的时间戳比较新旧 */
function tagStamp(tag: string): string | null {
  return /^HX-(\d{14})-/.exec(tag)?.[1] ?? null;
}

/** 只删比当前 tag 旧的桶: 新旧两个版本的标签页同时开着时互不清空 */
async function deleteOlderBuckets(): Promise<void> {
  const current = tagStamp(MUSIC_CDN_TAG);
  if (!current) return;
  for (const name of await caches.keys()) {
    if (!name.startsWith(CACHE_PREFIX) || name === CACHE_NAME) continue;
    const stamp = tagStamp(name.slice(CACHE_PREFIX.length));
    if (stamp && stamp < current) await caches.delete(name);
  }
}

let opening: Promise<Cache | null> | null = null;

function openCache(): Promise<Cache | null> {
  opening ??= (async () => {
    if (typeof caches === 'undefined') return null;
    try {
      await deleteOlderBuckets();
    } catch {
      /* 清理失败不影响使用当前桶 */
    }
    try {
      return await caches.open(CACHE_NAME);
    } catch {
      opening = null;
      return null;
    }
  })();
  return opening;
}

/** part 用于一份资源分几条存: 键是 <资源键>/<part>, 资源键里的 / 已被编码, 不会和别的资源撞前缀 */
function keyOf(kind: MusicCacheKind, path: string, part?: string): string {
  const base = `${KEY_ORIGIN}/${kind}/${encodeURIComponent(path)}`;
  return part === undefined ? base : `${base}/${encodeURIComponent(part)}`;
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

/** 一份资源的全部条目: 不分 part 的那条和各个 part, 顺序不定 */
export async function readMusicCacheParts(kind: MusicCacheKind, path: string): Promise<Blob[]> {
  const cache = await openCache();
  if (!cache) return [];
  const base = keyOf(kind, path);
  const out: Blob[] = [];
  try {
    for (const key of await cache.keys()) {
      if (key.url !== base && !key.url.startsWith(`${base}/`)) continue;
      const hit = await cache.match(key);
      if (hit) out.push(await hit.blob());
    }
  } catch {
    /* 读到多少用多少, 其余重新下载 */
  }
  return out;
}

/** 按写入时间从旧到新删, 直到条数和字节数都不超上限; 最新一条总是保留 */
async function trim(cache: Cache): Promise<void> {
  const entries: { key: Request; size: number; stored: number }[] = [];
  for (const key of await cache.keys()) {
    const resp = await cache.match(key);
    if (!resp) continue;
    const size = Number(resp.headers.get(SIZE_HEADER)) || 0;
    entries.push({ key, size, stored: Number(resp.headers.get(STORED_HEADER)) || 0 });
  }
  entries.sort((a, b) => a.stored - b.stored);
  let bytes = entries.reduce((sum, e) => sum + e.size, 0);
  for (let i = 0; i < entries.length - 1; i++) {
    if (entries.length - i <= MUSIC_CACHE_MAX_ENTRIES && bytes <= MUSIC_CACHE_MAX_BYTES) break;
    await cache.delete(entries[i].key);
    bytes -= entries[i].size;
  }
}

let trimming: Promise<void> = Promise.resolve();
let lastStored = 0;

/** 尽力而为: 配额满或无痕窗口写不进, 代价只是下次重新下载 */
export async function writeMusicCache(kind: MusicCacheKind, path: string, blob: Blob, part?: string): Promise<void> {
  const cache = await openCache();
  if (!cache) return;
  try {
    lastStored = Math.max(Date.now(), lastStored + 1);
    const headers = {
      'Content-Type': blob.type || 'application/octet-stream',
      [SIZE_HEADER]: String(blob.size),
      [STORED_HEADER]: String(lastStored),
    };
    await cache.put(keyOf(kind, path, part), new Response(blob, { headers }));
  } catch {
    return;
  }
  trimming = trimming.then(() => trim(cache)).catch(() => undefined);
  await trimming;
}
