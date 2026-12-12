/**
 * 特效歌词的停靠位: 播放器页面登记一个元素, 全站唯一的 AssLyrics 把画布 portal 进去.
 * 停靠位是标签页本地的 DOM 引用, 不进共享的 MusicState; 页面卸载时登记 null, AssLyrics 回到原来的显示面.
 */
import { useSyncExternalStore } from 'react';

let dockEl: HTMLElement | null = null;
const listeners = new Set<() => void>();

function subscribe(fn: () => void): () => void {
    listeners.add(fn);
    return () => { listeners.delete(fn); };
}

/** 登记 / 撤销停靠位; 同一时刻只有一个 */
export function setLyricsDock(el: HTMLElement | null): void {
    if (dockEl === el) return;
    dockEl = el;
    listeners.forEach((fn) => fn());
}

/** 当前停靠位; 服务端渲染时恒为 null */
export function useLyricsDock(): HTMLElement | null {
    return useSyncExternalStore(subscribe, () => dockEl, () => null);
}
