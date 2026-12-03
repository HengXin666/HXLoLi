/**
 * ASS \1img 贴图的取回: 小歌在 static/info/<id>.json 里内联成 data URI, 直接解码;
 * 贴图太大的歌只给 assImages 路径, 这里按 ASS 所在目录从音乐 CDN 逐张取, 先取离播放位置最近要用的.
 * 每到一张就交给 onImage, 由调用方写进 SubtitlesOctopus Worker 的虚拟 FS; 已取到的分批存进音乐缓存.
 */
import type { MusicTrackDetail } from '@site/src/config/musicData';
import { fetchMusic, toMusicLocalUrl } from '@site/src/utils/cdn/linkJsDelivr';
import { readMusicCacheParts, writeMusicCache } from './musicCache';

export interface AssImageFile {
  /** Worker FS 里的路径, 与 ASS 里 \1img(...) 写的相对路径相同 */
  path: string;
  data: Uint8Array;
}

export interface AssImageOptions {
  /** 每取到一张调一次, 内联, 缓存和下载的都走这里 */
  onImage: (file: AssImageFile) => void;
  /** 当前播放位置 (秒), 每次挑下一张时读 */
  now: () => number;
  /** 为真时不再发起新的下载 */
  isCancelled: () => boolean;
}

export interface AssImageResult {
  /** 交给 onImage 的张数 */
  delivered: number;
  /** 取不到的路径和原因 */
  missing: string[];
}

/** 同时下载的张数: 音乐 CDN 走 HTTP/2, 并发多少总带宽不变, 少几路能让最急的那张先到 */
const CONCURRENCY = 4;
/** 已下载的贴图攒到这么多字节就存一条缓存: 中途离开不丢, 一首歌也只占几条 (缓存按条数封顶) */
const CACHE_PART_BYTES = 4 * 1024 * 1024;

function decodeDataUri(uri: string): Uint8Array {
  const binary = atob(uri.slice(uri.indexOf(',') + 1));
  const out = new Uint8Array(binary.length);
  for (let i = 0; i < binary.length; i++) out[i] = binary.charCodeAt(i);
  return out;
}

/** 把相对 ASS 目录的贴图路径拼成仓库内的 /static/... 路径, 处理 ./ 和 ../ */
export function resolveAssImagePath(assRelativePath: string, rel: string): string {
  const parts = assRelativePath.split('/').slice(0, -1);
  for (const seg of rel.replace(/\\/g, '/').split('/')) {
    if (!seg || seg === '.') continue;
    if (seg === '..') parts.pop();
    else parts.push(seg);
  }
  const joined = parts.join('/');
  return joined.startsWith('/') ? joined : `/${joined}`;
}

/** 一包贴图: 4 字节索引长度, 索引 JSON [[path, size], ...], 各张数据依次排列 */
function packImages(files: AssImageFile[]): Blob {
  const index = new TextEncoder().encode(JSON.stringify(files.map((f) => [f.path, f.data.byteLength])));
  const head = new Uint8Array(4);
  new DataView(head.buffer).setUint32(0, index.byteLength);
  return new Blob([head, index, ...files.map((f) => f.data)] as BlobPart[]);
}

/** 每张 slice 出独立的 buffer: Worker 的 writeFile 发的是 data.buffer 整个, 共用一个 buffer 会写进整个包 */
async function unpackImages(blob: Blob): Promise<AssImageFile[]> {
  const buf = new Uint8Array(await blob.arrayBuffer());
  const len = new DataView(buf.buffer).getUint32(0);
  const index = JSON.parse(new TextDecoder().decode(buf.subarray(4, 4 + len))) as [string, number][];
  let offset = 4 + len;
  return index.map(([path, size]) => {
    const data = buf.slice(offset, offset + size);
    offset += size;
    return { path, data };
  });
}

/**
 * 离下一次用到还有多少秒: 正在用为 0, 之后不再用的排在所有还要用的后面 (按首次使用);
 * 没有 assImageUses 的旧数据按 assImages 的顺序 (音乐库按 ASS 文本顺序给出, kfx 成品即首次使用顺序).
 */
function urgency(spans: [number, number][] | undefined, order: number, now: number): number {
  if (!spans?.length) return 1e9 + order;
  for (const [start, end] of spans) {
    if (end >= now) return Math.max(0, start - now);
  }
  return 1e6 + spans[0][0];
}

async function fetchImage(repoPath: string, useLocal: boolean): Promise<Uint8Array> {
  const resp = useLocal ? await fetch(encodeURI(toMusicLocalUrl(repoPath))) : await fetchMusic(repoPath);
  if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
  return new Uint8Array(await resp.arrayBuffer());
}

/**
 * 取本曲全部贴图, 每到一张交给 onImage: assImageData 里有的直接解码, 其余先查音乐缓存, 没有的再按 ASS 目录取.
 * 逐张独立, 坏一张不影响其余; 下载按离播放位置的远近挑下一张, 拖动进度后跟着变.
 */
export async function loadAssImages(
  detail: MusicTrackDetail | null,
  assRelativePath: string | undefined,
  useLocal: boolean,
  { onImage, now, isCancelled }: AssImageOptions,
): Promise<AssImageResult> {
  let delivered = 0;
  const missing: string[] = [];
  const inline = detail?.assImageData ?? {};
  for (const [path, uri] of Object.entries(inline)) {
    try {
      onImage({ path, data: decodeDataUri(uri) });
      delivered++;
    } catch (err) {
      missing.push(`${path} (${String((err as Error)?.message ?? err)})`);
    }
  }

  const pending = new Set((detail?.assImages ?? []).filter((p) => !(p in inline)));
  if (!pending.size) return { delivered, missing };
  if (!assRelativePath || /^https?:\/\//.test(assRelativePath)) {
    missing.push(...[...pending].map((p) => `${p} (缺少 ASS 相对路径)`));
    return { delivered, missing };
  }

  if (!useLocal) {
    for (const part of await readMusicCacheParts('image', assRelativePath)) {
      try {
        for (const f of await unpackImages(part)) {
          if (!pending.delete(f.path)) continue;
          onImage(f);
          delivered++;
        }
      } catch (err) {
        console.warn('[JSO] 贴图缓存损坏, 这一包重新下载', err);
      }
    }
  }

  const order = new Map((detail?.assImages ?? []).map((p, i) => [p, i]));
  const uses = detail?.assImageUses ?? {};
  const pickNext = (): string | undefined => {
    const t = now();
    let best: string | undefined;
    let bestScore = Infinity;
    for (const p of pending) {
      const score = urgency(uses[p], order.get(p) ?? 0, t);
      if (score < bestScore) [best, bestScore] = [p, score];
    }
    if (best !== undefined) pending.delete(best);
    return best;
  };

  let batch: AssImageFile[] = [];
  let batchBytes = 0;
  const flush = (): void => {
    if (useLocal || !batch.length) return;
    const part = `${Date.now().toString(36)}-${Math.random().toString(36).slice(2, 8)}`;
    void writeMusicCache('image', assRelativePath, packImages(batch), part);
    batch = [];
    batchBytes = 0;
  };

  const worker = async (): Promise<void> => {
    for (let rel = pickNext(); rel !== undefined && !isCancelled(); rel = pickNext()) {
      try {
        const file = { path: rel, data: await fetchImage(resolveAssImagePath(assRelativePath, rel), useLocal) };
        batch.push(file);
        batchBytes += file.data.byteLength;
        if (batchBytes >= CACHE_PART_BYTES) flush();
        if (isCancelled()) return;
        onImage(file);
        delivered++;
      } catch (err) {
        missing.push(`${rel} (${String((err as Error)?.message ?? err)})`);
      }
    }
  };
  await Promise.all(Array.from({ length: Math.min(CONCURRENCY, pending.size) }, worker));
  flush();
  return { delivered, missing };
}
