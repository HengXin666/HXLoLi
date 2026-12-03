/**
 * ASS \1img 贴图的取回: 小歌在 static/info/<id>.json 里内联成 data URI, 直接解码;
 * 贴图太大的歌 (音乐库 ASS_IMAGE_INLINE_MAX) 只给 assImages 路径, 这里按 ASS 所在目录从音乐 CDN 取, 结果存进音乐缓存.
 * 结果由调用方写进 SubtitlesOctopus Worker 的虚拟 FS, 再 setTrack 重载.
 */
import type { MusicTrackDetail } from '@site/src/config/musicData';
import { fetchMusic, toMusicLocalUrl } from '@site/src/utils/cdn/linkJsDelivr';
import { readMusicCache, writeMusicCache } from './musicCache';

export interface AssImageFile {
  /** Worker FS 里的路径, 与 ASS 里 \1img(...) 写的相对路径相同 */
  path: string;
  data: Uint8Array;
}

export interface AssImageResult {
  files: AssImageFile[];
  /** 取不到的路径和原因 */
  missing: string[];
}

/** 同时下载的张数: 贴图多的歌有上百张, 全部并发会和 ASS / 字体抢带宽 */
const CONCURRENCY = 6;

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

/** 一首歌的贴图打成一条缓存, 不占满按条数封顶的音乐缓存: 4 字节索引长度, 索引 JSON [[path, size], ...], 各张数据依次排列 */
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

async function fetchImage(repoPath: string, useLocal: boolean): Promise<Uint8Array> {
  const resp = useLocal ? await fetch(encodeURI(toMusicLocalUrl(repoPath))) : await fetchMusic(repoPath);
  if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
  return new Uint8Array(await resp.arrayBuffer());
}

/**
 * 收集本曲全部贴图: assImageData 里有的直接解码, 其余 assImages 路径先查音乐缓存, 没有再按 ASS 目录取.
 * 逐张独立, 坏一张不影响其余, 全部取到才写缓存; isCancelled 为真时不再发起新的下载.
 */
export async function loadAssImages(
  detail: MusicTrackDetail | null,
  assRelativePath: string | undefined,
  useLocal: boolean,
  isCancelled: () => boolean = () => false,
): Promise<AssImageResult> {
  const files: AssImageFile[] = [];
  const missing: string[] = [];
  const inline = detail?.assImageData ?? {};
  for (const [path, uri] of Object.entries(inline)) {
    try {
      files.push({ path, data: decodeDataUri(uri) });
    } catch (err) {
      missing.push(`${path} (${String((err as Error)?.message ?? err)})`);
    }
  }

  const pending = (detail?.assImages ?? []).filter((p) => !(p in inline));
  if (!pending.length) return { files, missing };
  if (!assRelativePath || /^https?:\/\//.test(assRelativePath)) {
    missing.push(...pending.map((p) => `${p} (缺少 ASS 相对路径)`));
    return { files, missing };
  }

  const cached = useLocal ? null : await readMusicCache('image', assRelativePath);
  if (cached) {
    try {
      return { files: [...files, ...(await unpackImages(cached))], missing };
    } catch (err) {
      console.warn('[JSO] 贴图缓存损坏, 重新下载', err);
    }
  }

  const fetched: AssImageFile[] = [];
  let next = 0;
  const worker = async (): Promise<void> => {
    while (next < pending.length && !isCancelled()) {
      const rel = pending[next++];
      try {
        fetched.push({
          path: rel,
          data: await fetchImage(resolveAssImagePath(assRelativePath, rel), useLocal),
        });
      } catch (err) {
        missing.push(`${rel} (${String((err as Error)?.message ?? err)})`);
      }
    }
  };
  await Promise.all(Array.from({ length: Math.min(CONCURRENCY, pending.length) }, worker));
  if (!useLocal && fetched.length === pending.length) {
    void writeMusicCache('image', assRelativePath, packImages(fetched));
  }
  return { files: [...files, ...fetched], missing };
}
