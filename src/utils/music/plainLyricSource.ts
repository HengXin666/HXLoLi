/**
 * 朴素歌词的数据源: 取与特效歌词同一份 ASS 文本 (loadLyricText 走同一个音乐缓存, 不重复下载), 解析结果按歌词路径缓存.
 * 加载状态是一个有类型的状态机, 组件按 kind 分支渲染.
 */
import type { MusicLyric } from '@site/src/config/musicData';
import { useEffect, useState } from 'react';
import { loadLyricText } from './lyricLoader';
import { shouldUseLocal } from './musicDataLoader';
import { parsePlainLyrics, type PlainLyrics } from './plainLyrics';

export type PlainLyricState =
    | { kind: 'none' }
    | { kind: 'loading'; key: string; progress: number }
    | { kind: 'ready'; key: string; data: PlainLyrics }
    | { kind: 'error'; key: string; message: string };

const parsed = new Map<string, PlainLyrics>();

function safeUrl(url: string): string {
    return /%[0-9A-Fa-f]{2}/.test(url) ? url : encodeURI(url);
}

async function fetchAss(lyric: MusicLyric, onProgress: (r: number) => void): Promise<string> {
    if (await shouldUseLocal()) {
        const resp = await fetch(safeUrl(lyric.assUrl));
        if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
        return resp.text();
    }
    return loadLyricText(lyric.assRelativePath ?? lyric.assUrl, onProgress, safeUrl(lyric.assUrl));
}

/** 让出一帧再解析, 进度条先画出来; 大歌词 (五六万条事件) 解析约 0.3 秒 */
function nextFrame(): Promise<void> {
    return new Promise((r) => setTimeout(r, 16));
}

export function usePlainLyrics(lyric: MusicLyric | null): PlainLyricState {
    const key = lyric ? (lyric.assRelativePath ?? lyric.assUrl) : '';
    const [state, setState] = useState<PlainLyricState>(() => {
        const hit = key ? parsed.get(key) : undefined;
        return hit ? { kind: 'ready', key, data: hit } : key ? { kind: 'loading', key, progress: 0 } : { kind: 'none' };
    });

    useEffect(() => {
        if (!lyric || !key) { setState({ kind: 'none' }); return; }
        const hit = parsed.get(key);
        if (hit) { setState({ kind: 'ready', key, data: hit }); return; }
        let cancelled = false;
        setState({ kind: 'loading', key, progress: 0 });
        (async () => {
            try {
                const text = await fetchAss(lyric, (r) => { if (!cancelled) setState({ kind: 'loading', key, progress: r }); });
                if (cancelled) return;
                await nextFrame();
                if (cancelled) return;
                const data = parsePlainLyrics(text.replace(/^\uFEFF/, ''));
                parsed.set(key, data);
                setState({ kind: 'ready', key, data });
            } catch (err) {
                if (!cancelled) setState({ kind: 'error', key, message: String(err) });
            }
        })();
        return () => { cancelled = true; };
        // eslint-disable-next-line react-hooks/exhaustive-deps
    }, [key]);

    // 换歌后第一帧 state 还是上一首的, 按 key 过滤掉
    if (state.kind !== 'none' && state.key !== key) return key ? { kind: 'loading', key, progress: 0 } : { kind: 'none' };
    return state;
}
