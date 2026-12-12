/**
 * 音乐播放器全局状态管理 (基于 Zustand)
 *
 * 负责:
 * 1. 管理 HTMLAudioElement 播放
 * 2. 跨 Tab 同步 (Leader/Follower 模式)
 *    - 音频播放固定在 Leader Tab（仅 Leader 关闭时轮换）
 *    - Follower 通过时间插值实现流畅的 ASS 歌词渲染
 * 3. 状态持久化 (sessionStorage 恢复播放)
 */
import type { MusicTrack } from '@site/src/config/musicData';
import { create } from 'zustand';
import { CrossTabMusicSync, type MusicCommand, type MusicState } from './crossTabSync';
import { reqMusicByCDN } from '@site/src/utils/cdn/linkJsDelivr';
import { readMusicCache, writeMusicCache } from './musicCache';
import { loadPlaylist } from './musicDataLoader';

/** 音频加载阶段: loading = 直链缓冲中; downloading = 直链被拒 (超过 20MB), 正在切片下载 */
export type AudioStatus = 'idle' | 'loading' | 'downloading' | 'ready' | 'error';

/** 播放模式 */
export type PlayMode = 'list-loop' | 'single-loop' | 'shuffle';

/** 播放器 UI 状态 */
interface MusicPlayerState {
    /** 播放列表 */
    playlist: MusicTrack[];
    /** 当前曲目索引 */
    trackIndex: number;
    /** 当前播放时间 */
    currentTime: number;
    /** 歌曲总时长 */
    duration: number;
    /** 是否正在播放 */
    isPlaying: boolean;
    /** 音量 0-1 */
    volume: number;
    /** 播放模式 */
    playMode: PlayMode;
    /** 当前 Tab 是否为 Leader (负责实际音频播放) */
    isLeader: boolean;
    /** 播放器是否已初始化 */
    initialized: boolean;
    /** 歌词悬浮窗是否显示 */
    showLyrics: boolean;
    /** 歌词是否全屏 */
    lyricsFullscreen: boolean;
    /** 播放器面板是否展开 */
    panelExpanded: boolean;
    /**
     * 最近一次状态同步的时间戳 (ms)
     * Follower 用它来插值计算当前真实播放位置，避免 ASS 歌词一卡一卡
     */
    lastSyncTimestamp: number;
    /** 音频加载阶段 (仅 Leader 准确) */
    audioStatus: AudioStatus;
    /** 切片下载进度 0-1 */
    downloadProgress: number;
    /** 当前位置所在的已缓冲区间终点 (秒, 仅 Leader) */
    bufferedEnd: number;
    /** 偏好无损: 有网页版音频时也播原始文件 */
    lossless: boolean;
    /** 每首歌选中的歌词 key (trackId -> key) */
    lyricChoice: Record<string, string>;
}

interface MusicPlayerActions {
    /** 初始化播放器 */
    init: () => void;
    /** 播放 */
    play: () => void;
    /** 暂停 */
    pause: () => void;
    /** 播放/暂停切换 */
    toggle: () => void;
    /** 下一曲 */
    next: () => void;
    /** 上一曲 */
    prev: () => void;
    /** 跳转到指定时间 */
    seek: (time: number) => void;
    /** 设置曲目 */
    setTrack: (index: number) => void;
    /** 设置音量 */
    setVolume: (vol: number) => void;
    /** 切换歌词显示 */
    toggleLyrics: () => void;
    /** 切换歌词全屏 */
    toggleLyricsFullscreen: () => void;
    /** 切换播放模式 */
    cyclePlayMode: () => void;
    /** 切换播放器面板 */
    togglePanel: () => void;
    /** 关闭面板 */
    closePanel: () => void;
    /** 选择某首歌的歌词 */
    setLyric: (trackId: string, key: string) => void;
    /** 切换无损偏好 (当前曲目有网页版时按新偏好重载, 保持进度) */
    toggleLossless: () => void;
    /** 销毁播放器 */
    dispose: () => void;
    /**
     * 获取插值后的当前播放时间 (秒)
     * - Leader: 直接返回 audio.currentTime (精确)
     * - Follower: 基于上次同步时间 + 本地流逝时间推算 (流畅)
     */
    getInterpolatedTime: () => number;
}

type MusicStore = MusicPlayerState & MusicPlayerActions;

// ---- 单例: 音频元素 & 跨 Tab 同步 ----
let audio: HTMLAudioElement | null = null;
let crossTab: CrossTabMusicSync | null = null;
let rafId: number | null = null;
let broadcastWorker: Worker | null = null;
/** 每次 loadTrack 自增; 异步回调里比对, 过期的加载 (快速连切) 直接丢弃 */
let loadToken = 0;
/** 切片下载得到的 Blob URL, 换歌时回收 */
let objectUrl: string | null = null;
/** objectUrl 对应的缓存键; 同一首重新加载 (单曲循环切歌, reload) 时直接复用 */
let objectUrlPath: string | null = null;
/** 正在进行的后台整首下载 */
let filling: Promise<void> | null = null;
/** 最近一次正常推进的播放位置; 断流时从这里续播 */
let lastGoodTime = 0;
/** 断流续播的曲目和已续播次数, 每首至多 MAX_RESUMES 次, 防止死循环 */
let resumeIndex = -1;
let resumeCount = 0;
const MAX_RESUMES = 3;
/** timeupdate 间隔远小于这个值, 超过视为跳变而不是正常推进 */
const MAX_PROGRESS_STEP = 5;

const LYRIC_KEY = 'hxloli-music-lyric';
const LOSSLESS_KEY = 'hxloli-music-lossless';

function loadLyricChoice(): Record<string, string> {
    try {
        const raw = localStorage.getItem(LYRIC_KEY);
        const v = raw ? JSON.parse(raw) : null;
        return v && typeof v === 'object' ? v as Record<string, string> : {};
    } catch { return {}; }
}

function loadLossless(): boolean {
    try { return localStorage.getItem(LOSSLESS_KEY) === 'true'; } catch { return false; }
}

/** 按 id 找回曲目索引; 找不到 (旧状态没存 id, 或那首歌被删了) 再用索引 */
function resolveIndex(list: readonly MusicTrack[], trackId: string | undefined, trackIndex: number): number {
    if (trackId) {
        const i = list.findIndex((t) => t.id === trackId);
        if (i >= 0) return i;
    }
    return trackIndex;
}

function mimeOf(path: string): string {
    const ext = path.split('.').pop()?.toLowerCase() ?? '';
    return ({ flac: 'audio/flac', mp3: 'audio/mpeg', m4a: 'audio/mp4', aac: 'audio/aac', ogg: 'audio/ogg', opus: 'audio/ogg', wav: 'audio/wav', webm: 'audio/webm' } as Record<string, string>)[ext] ?? 'application/octet-stream';
}

/**
 * Follower 端播放状态（用于 Follower RAF 循环判断）
 */
let followerIsPlaying = false;

const STORAGE_KEY = 'hxloli-music-state';
// 跨 Tab 共享的播放状态 key（存储在 localStorage 中，所有 Tab 可见）
const SHARED_STATE_KEY = 'hxloli-music-shared-state';

// Leader 状态广播间隔 (ms)，越小 Follower 插值越准，但增加 IPC 开销
const STATE_BROADCAST_INTERVAL = 200;

/** 保存状态到 sessionStorage 
 * .agents/notes/implemented/process/2026-10-08-repository-agent-notes-v2-adoption.md
 */
function saveState(state: MusicPlayerState): void {
    try {
        const data: MusicState = {
            trackIndex: state.trackIndex,
            trackId: state.playlist?.[state.trackIndex]?.id,
            currentTime: state.currentTime,
            duration: state.duration,
            isPlaying: state.isPlaying,
            volume: state.volume,
            showLyrics: state.showLyrics,
            timestamp: Date.now(),
        };
        sessionStorage.setItem(STORAGE_KEY, JSON.stringify(data));
    } catch {
        // sessionStorage 可能不可用
    }
}

/** 从 sessionStorage 恢复状态 */
function loadState(): MusicState | null {
    try {
        const raw = sessionStorage.getItem(STORAGE_KEY);
        if (!raw) return null;
        return JSON.parse(raw) as MusicState;
    } catch {
        return null;
    }
}

/** 保存共享播放状态到 localStorage（所有 Tab 可见） */
function saveSharedState(state: MusicPlayerState): void {
    try {
        const data: MusicState = {
            trackIndex: state.trackIndex,
            trackId: state.playlist?.[state.trackIndex]?.id,
            currentTime: state.currentTime,
            duration: state.duration,
            isPlaying: state.isPlaying,
            volume: state.volume,
            showLyrics: state.showLyrics,
            timestamp: Date.now(),
        };
        localStorage.setItem(SHARED_STATE_KEY, JSON.stringify(data));
    } catch { /* ignore */ }
}

/** 从 localStorage 读取共享播放状态 */
function loadSharedState(): MusicState | null {
    try {
        const raw = localStorage.getItem(SHARED_STATE_KEY);
        if (!raw) return null;
        return JSON.parse(raw) as MusicState;
    } catch {
        return null;
    }
}

/** 从 localStorage 读取持久化的音量 */
function loadVolume(): number {
    try {
        const v = localStorage.getItem('hxloli-music-volume');
        if (v !== null) return parseFloat(v);
    } catch { /* ignore */ }
    return 0.7;
}

/** 持久化音量到 localStorage */
function saveVolume(vol: number): void {
    try {
        localStorage.setItem('hxloli-music-volume', String(vol));
    } catch { /* ignore */ }
}

/** 从 localStorage 读取播放模式 */
function loadPlayMode(): PlayMode {
    try {
        const m = localStorage.getItem('hxloli-music-playmode');
        if (m === 'list-loop' || m === 'single-loop' || m === 'shuffle') return m;
    } catch { /* ignore */ }
    return 'list-loop';
}

/** 持久化播放模式到 localStorage */
function savePlayMode(mode: PlayMode): void {
    try {
        localStorage.setItem('hxloli-music-playmode', mode);
    } catch { /* ignore */ }
}

/** 获取下一曲索引 (根据播放模式) */
function getNextIndex(current: number, total: number, mode: PlayMode): number {
    if (total === 0) return 0;
    switch (mode) {
        case 'single-loop':
            return current;
        case 'shuffle': {
            if (total <= 1) return 0;
            let next = current;
            while (next === current) {
                next = Math.floor(Math.random() * total);
            }
            return next;
        }
        case 'list-loop':
        default:
            return (current + 1) % total;
    }
}

/** 获取上一曲索引 (根据播放模式) */
function getPrevIndex(current: number, total: number, mode: PlayMode): number {
    if (total === 0) return 0;
    switch (mode) {
        case 'single-loop':
            return current;
        case 'shuffle': {
            if (total <= 1) return 0;
            let prev = current;
            while (prev === current) {
                prev = Math.floor(Math.random() * total);
            }
            return prev;
        }
        case 'list-loop':
        default:
            return (current - 1 + total) % total;
    }
}

export const useMusicStore = create<MusicStore>((set, get) => {
    /**
     * 更新时间 RAF 循环 (仅 Leader); 标签页隐藏时会停, 所以 getInterpolatedTime 对 Leader 直接读 audio
     * .agents/notes/implemented/feature/2026-12-12-music-lyrics-pip.md
     */
    function startTimeUpdate(): void {
        stopTimeUpdate();
        const tick = () => {
            if (audio && !audio.paused) {
                const currentTime = audio.currentTime;
                const duration = audio.duration || 0;
                set({ currentTime, duration });
            }
            if (audio) {
                // 已缓冲到哪: 取包含当前位置的那段; 变化超过 0.5 秒才写, 避免每帧触发渲染
                const b = audio.buffered;
                let end = 0;
                for (let i = 0; i < b.length; i++) {
                    if (b.start(i) <= audio.currentTime + 0.5 && b.end(i) >= audio.currentTime) { end = b.end(i); break; }
                }
                if (Math.abs(end - get().bufferedEnd) > 0.5) set({ bufferedEnd: end });
            }
            rafId = requestAnimationFrame(tick);
        };
        rafId = requestAnimationFrame(tick);
    }

    function stopTimeUpdate(): void {
        if (rafId !== null) {
            cancelAnimationFrame(rafId);
            rafId = null;
        }
    }

    // Follower 不需要 RAF 循环写 currentTime
    // currentTime 由 onStateUpdate 直接从 Leader 广播写入
    // ASS 歌词渲染通过 getInterpolatedTime() 在读取时做帧级插值

    /**
     * Leader 定期广播状态给 Follower
     *
     * 关键: 使用内联 Web Worker 做定时器，因为:
     * - setInterval 在后台 Tab 会被浏览器节流到 >=1000ms
     * - requestAnimationFrame 在后台 Tab 直接暂停
     * - Web Worker 的 setInterval 不受 Tab 可见性影响
     */
    function startStateBroadcast(): void {
        stopStateBroadcast();
        // 用于记录上次保存的状态，避免无变化时重复写入 storage
        let lastSavedTime = -1;
        let lastSavedTrack = -1;
        let lastSavedPlaying = false;

        const broadcastTick = () => {
            const s = get();
            if (crossTab?.isLeader) {
                // 直接从 audio 元素读取 currentTime，而不是依赖 RAF 更新的 store 值
                // 因为 RAF 在后台 Tab 也会暂停，store.currentTime 可能是过时的
                const realTime = audio ? audio.currentTime : s.currentTime;
                const realDuration = audio ? (audio.duration || 0) : s.duration;
                // 同时更新 store（补偿 RAF 暂停导致的 store 滞后）
                if (audio && Math.abs(realTime - s.currentTime) > 0.05) {
                    set({ currentTime: realTime, duration: realDuration });
                }
                crossTab.broadcastState({
                    trackIndex: s.trackIndex,
                    currentTime: realTime,
                    duration: realDuration,
                    isPlaying: s.isPlaying,
                    volume: s.volume,
                    showLyrics: s.showLyrics,
                    timestamp: Date.now(),
                });
            }
            // 只在播放状态变化或时间有明显变化时才保存到 storage
            const timeChanged = Math.abs(s.currentTime - lastSavedTime) > 1;
            const trackChanged = s.trackIndex !== lastSavedTrack;
            const playingChanged = s.isPlaying !== lastSavedPlaying;
            if (timeChanged || trackChanged || playingChanged) {
                saveState(s);
                saveSharedState(s);
                lastSavedTime = s.currentTime;
                lastSavedTrack = s.trackIndex;
                lastSavedPlaying = s.isPlaying;
            }
        };

        // 创建内联 Worker: 仅负责定时发 tick 消息
        try {
            const workerCode = `setInterval(()=>postMessage('tick'),${STATE_BROADCAST_INTERVAL})`;
            const blob = new Blob([workerCode], { type: 'application/javascript' });
            const url = URL.createObjectURL(blob);
            broadcastWorker = new Worker(url);
            URL.revokeObjectURL(url);
            broadcastWorker.onmessage = () => broadcastTick();
        } catch {
            // Worker 创建失败（极罕见），降级回 setInterval
            console.warn('[MusicPlayer] Worker 创建失败，降级使用 setInterval');
            const fallbackId = setInterval(broadcastTick, STATE_BROADCAST_INTERVAL);
            // 用一个假 Worker 对象方便 stopStateBroadcast 清理
            broadcastWorker = { terminate: () => clearInterval(fallbackId) } as any;
        }
    }

    function stopStateBroadcast(): void {
        if (broadcastWorker) {
            broadcastWorker.terminate();
            broadcastWorker = null;
        }
    }

    /**
     * 加载并播放指定曲目 (仅 Leader 调用).
     * 先播直链 (有网页版且没开无损时播网页版); 直链失败 (CF 上没有 25MB 以上的原文件, 或 CF 出错) 时
     * 走 reqMusicByCDN 切片下载 (CF 出错时它整文件改走 jsDelivr), 得到 Blob 再播, Blob 存进音乐缓存; 同一首的 Blob URL 还在时直接复用.
     * 每次调用带 token, 连切时旧的回调全部作废.
     * .agents/notes/implemented/feature/2026-11-24-music-player-v2.md
     */
    function loadTrack(index: number, autoPlay: boolean = false, seekTo?: number): void {
        if (!audio) return;
        const list = get().playlist;
        if (index < 0 || index >= list.length) return;
        const track = list[index];
        const el = audio;
        const token = ++loadToken;
        const stale = (): boolean => token !== loadToken || audio !== el;
        if (index !== resumeIndex) { resumeIndex = index; resumeCount = 0; }
        lastGoodTime = seekTo ?? 0;

        el.pause();
        set({
            trackIndex: index, currentTime: seekTo ?? 0, duration: 0, isPlaying: autoPlay,
            audioStatus: 'loading', downloadProgress: 0, bufferedEnd: 0,
        });
        updateMediaSession(track);

        const start = (src: string, viaSplit: boolean): void => {
            if (stale()) return;
            const onCanPlay = (): void => {
                el.removeEventListener('canplay', onCanPlay);
                el.removeEventListener('error', onError);
                if (stale()) return;
                el.addEventListener('error', onDrop);
                if (!viaSplit) fillCache(src);
                set({ duration: el.duration || 0, audioStatus: 'ready' });
                if (seekTo !== undefined && seekTo > 0) el.currentTime = seekTo;
                if (autoPlay) {
                    el.volume = get().volume;
                    el.play().then(() => { if (!stale()) { set({ isPlaying: true }); flushSharedState(); } })
                        .catch(() => { if (!stale()) { set({ isPlaying: false }); flushSharedState(); } });
                }
            };
            const onError = (): void => {
                el.removeEventListener('canplay', onCanPlay);
                el.removeEventListener('error', onError);
                if (stale()) return;
                if (!viaSplit && track.audioRelativePath && /^https?:\/\//.test(src) && !/^https?:\/\/(localhost|127\.0\.0\.1)/.test(src)) {
                    void downloadSplit();
                    return;
                }
                console.error('[MusicPlayer] 加载音频失败:', src);
                set({ isPlaying: false, audioStatus: 'error' });
            };
            /** 开播后连接断开: Firefox 先报 error 再提前触发 ended, 两者都由 resumeAfterDrop 处理 */
            const onDrop = (): void => {
                el.removeEventListener('error', onDrop);
                if (!stale()) resumeAfterDrop(el);
            };
            el.addEventListener('canplay', onCanPlay);
            el.addEventListener('error', onError);
            const prevObject = objectUrl;
            el.src = src;
            if (prevObject && prevObject !== src) {
                URL.revokeObjectURL(prevObject);
                if (objectUrl === prevObject) { objectUrl = null; objectUrlPath = null; }
            }
        };

        const downloadAudio = async (path: string): Promise<Blob> => {
            set({ audioStatus: 'downloading', downloadProgress: 0 });
            const res = await reqMusicByCDN(path, (p) => {
                if (stale()) return;
                const pct = p.total > 0 ? p.loaded / p.total : p.percentage / 100;
                set({ downloadProgress: Math.max(0, Math.min(1, pct)) });
            });
            const blob = res.blob.type.startsWith('audio/') ? res.blob : new Blob([res.blob], { type: mimeOf(path) });
            void writeMusicCache('audio', path, blob);
            return blob;
        };

        const downloadSplit = async (): Promise<void> => {
            try {
                const path = track.audioRelativePath!;
                const cached = await readMusicCache('audio', path);
                if (stale()) return;
                const blob = cached ?? (await downloadAudio(path));
                if (stale()) return;
                const url = URL.createObjectURL(blob);
                objectUrl = url;
                objectUrlPath = path;
                set({ downloadProgress: 1 });
                start(url, true);
            } catch (err) {
                if (stale()) return;
                console.error('[MusicPlayer] 切片下载音频失败:', track.audioRelativePath, err);
                set({ isPlaying: false, audioStatus: 'error' });
            }
        };

        const preferWeb = !!track.audioWebUrl && !loadLossless();
        const directUrl = preferWeb ? track.audioWebUrl! : track.audioUrl;
        /** 原文件与切片下载共用 audioRelativePath 作键, 网页版用它的 URL */
        const cacheKey = preferWeb ? directUrl : (track.audioRelativePath ?? directUrl);

        /** 直链开播后在后台整首下载一次写进缓存, 切回来时从缓存播; 同时只下一首 */
        const fillCache = (src: string): void => {
            if (filling || !/^https?:\/\//.test(src)) return;
            filling = (async () => {
                try {
                    if (await readMusicCache('audio', cacheKey)) return;
                    const resp = await fetch(src);
                    if (!resp.ok) return;
                    const raw = await resp.blob();
                    const blob = raw.type.startsWith('audio/') ? raw : new Blob([raw], { type: mimeOf(cacheKey) });
                    await writeMusicCache('audio', cacheKey, blob);
                } catch {
                    /* 尽力而为, 下次再试 */
                } finally {
                    filling = null;
                }
            })();
        };

        if (objectUrl && objectUrlPath === cacheKey) {
            start(objectUrl, true);
            return;
        }
        void (async () => {
            const cached = await readMusicCache('audio', cacheKey);
            if (stale()) return;
            if (!cached) {
                start(directUrl, false);
                return;
            }
            const url = URL.createObjectURL(cached);
            objectUrl = url;
            objectUrlPath = cacheKey;
            start(url, true);
        })();
    }

    /** 断流导致的 error 或提前 ended: 从最近的正常位置重新加载同一首, 每首至多 MAX_RESUMES 次 */
    function resumeAfterDrop(el: HTMLAudioElement): boolean {
        if (audio !== el || resumeCount >= MAX_RESUMES) return false;
        const index = get().trackIndex;
        resumeIndex = index;
        resumeCount++;
        console.warn('[MusicPlayer] 播放中断, 从', lastGoodTime, '秒续播');
        loadTrack(index, true, lastGoodTime);
        return true;
    }

    /** 系统媒体控件 (锁屏 / 耳机按键 / 键盘媒体键) 显示的曲目信息 */
    function updateMediaSession(track: MusicTrack): void {
        if (typeof navigator === 'undefined' || !('mediaSession' in navigator) || typeof MediaMetadata === 'undefined') return;
        try {
            navigator.mediaSession.metadata = new MediaMetadata({
                title: track.title,
                artist: track.artist && track.artist !== 'Unknown' ? track.artist : '',
                album: track.anime?.title ?? '',
                artwork: track.coverUrl ? [{ src: track.coverUrl }] : [],
            });
        } catch { /* ignore */ }
    }

    function bindMediaSession(): void {
        if (typeof navigator === 'undefined' || !('mediaSession' in navigator)) return;
        const ms = navigator.mediaSession;
        const on = (action: MediaSessionAction, fn: MediaSessionActionHandler): void => {
            try { ms.setActionHandler(action, fn); } catch { /* 不支持的 action */ }
        };
        on('play', () => executeCommand({ action: 'play' }));
        on('pause', () => executeCommand({ action: 'pause' }));
        on('previoustrack', () => executeCommand({ action: 'prev' }));
        on('nexttrack', () => executeCommand({ action: 'next' }));
        on('seekto', (d) => { if (typeof d.seekTime === 'number') executeCommand({ action: 'seek', time: d.seekTime }); });
    }

    /** 关键操作后立即同步共享状态（不等 interval） */
    function flushSharedState(): void {
        saveSharedState(get());
    }

    /** 执行命令 (Leader 收到命令后执行) */
    function executeCommand(cmd: MusicCommand): void {
        if (!audio) return;
        const s = get();

        switch (cmd.action) {
            case 'play':
                if (s.playlist.length === 0) return;
                {
                    const p = audio.play();
                    if (p) {
                        p.then(() => { set({ isPlaying: true }); flushSharedState(); })
                         .catch(() => { set({ isPlaying: false }); flushSharedState(); });
                    }
                }
                break;
            case 'pause':
                audio.pause();
                set({ isPlaying: false });
                flushSharedState();
                break;
            case 'toggle':
                if (s.playlist.length === 0) return;
                if (audio.paused) {
                    const p = audio.play();
                    if (p) {
                        p.then(() => { set({ isPlaying: true }); flushSharedState(); })
                         .catch(() => { set({ isPlaying: false }); flushSharedState(); });
                    }
                } else {
                    audio.pause();
                    set({ isPlaying: false });
                    flushSharedState();
                }
                break;
            case 'next': {
                if (s.playlist.length === 0) return;
                const next = getNextIndex(s.trackIndex, s.playlist.length, s.playMode);
                loadTrack(next, true);
                break;
            }
            case 'prev': {
                if (s.playlist.length === 0) return;
                const prev = getPrevIndex(s.trackIndex, s.playlist.length, s.playMode);
                loadTrack(prev, true);
                break;
            }
            case 'seek':
                {
                    const el = audio;
                    // Firefox clamps a seek past the buffered range, so the requested time is only provisional
                    el.addEventListener('seeked', () => {
                        if (audio !== el) return;
                        set({ currentTime: el.currentTime });
                        flushSharedState();
                    }, { once: true });
                    el.currentTime = cmd.time;
                    set({ currentTime: cmd.time });
                    flushSharedState();
                }
                break;
            case 'setTrack':
                loadTrack(cmd.trackIndex, true);
                break;
            case 'reload':
                loadTrack(s.trackIndex, !audio.paused, audio.currentTime);
                break;
            case 'setVolume':
                audio.volume = cmd.volume;
                set({ volume: cmd.volume });
                saveVolume(cmd.volume);
                break;
        }
    }

    return {
        // ---- 状态 ----
        playlist: [],
        trackIndex: 0,
        currentTime: 0,
        duration: 0,
        isPlaying: false,
        volume: loadVolume(),
        playMode: loadPlayMode(),
        isLeader: false,
        initialized: false,
        showLyrics: false,
        lyricsFullscreen: false,
        panelExpanded: false,
        lastSyncTimestamp: 0,
        audioStatus: 'idle',
        downloadProgress: 0,
        bufferedEnd: 0,
        lossless: false,
        lyricChoice: {},

        // ---- 动作 ----
        init: () => {
            if (get().initialized) return;
            set({ initialized: true });

            // 仅在浏览器环境中运行
            if (typeof window === 'undefined') return;

            set({ lossless: loadLossless(), lyricChoice: loadLyricChoice() });
            // 其它 Tab 改了歌词选择 / 无损偏好时同步过来 (歌词每个 Tab 各自渲染)
            window.addEventListener('storage', (e) => {
                if (e.key === LYRIC_KEY) set({ lyricChoice: loadLyricChoice() });
                if (e.key === LOSSLESS_KEY) set({ lossless: loadLossless() });
            });

            // 异步加载播放列表 (从 HXLoLi-Music 仓库 CDN)
            loadPlaylist().then(playlistData => {
                set({ playlist: playlistData });
                // 如果已经有 Leader 且 playlist 之前为空, 触发恢复
                const s = get();
                if (s.isLeader && playlistData.length > 0 && audio && !audio.src) {
                    const shared = loadSharedState();
                    const saved = loadState();
                    const restoreTrack = resolveIndex(playlistData, shared?.trackId ?? saved?.trackId, shared?.trackIndex ?? saved?.trackIndex ?? 0);
                    const restoreTime = shared?.currentTime ?? saved?.currentTime ?? 0;
                    const restorePlaying = shared?.isPlaying ?? saved?.isPlaying ?? false;
                    if (restoreTrack < playlistData.length) {
                        loadTrack(restoreTrack, restorePlaying, restoreTime);
                    } else {
                        loadTrack(0, false);
                    }
                    // CDN 慢时 onBecomeLeader 中 list.length===0 会跳过 showLyrics 恢复
                    // 在这里补充恢复, 确保 showLyrics 状态不丢失
                    const lyricsState = shared?.showLyrics ?? saved?.showLyrics;
                    if (lyricsState !== undefined) {
                        set({ showLyrics: lyricsState });
                    }
                }
            }).catch(err => {
                console.error('[MusicPlayer] 加载播放列表失败:', err);
            });

            // 尝试恢复 showLyrics 状态 (无论 Leader/Follower 都需要)
            const savedInit = loadState();
            if (savedInit?.showLyrics !== undefined) {
                set({ showLyrics: savedInit.showLyrics });
            }

            // 从 localStorage 共享状态预初始化 (所有 Tab 可见)
            // 这样在第一次 STATE_SYNC 到达之前，UI 就能显示合理的状态
            const preShared = loadSharedState();
            if (preShared) {
                let preTime = preShared.currentTime;
                // 如果之前在播放，补偿时间差
                if (preShared.isPlaying && preShared.timestamp) {
                    const elapsed = (Date.now() - preShared.timestamp) / 1000;
                    preTime += Math.max(0, elapsed);
                    if (preShared.duration > 0) preTime = Math.min(preTime, preShared.duration);
                }
                followerIsPlaying = preShared.isPlaying;
                // 同步 UI 状态
                set({
                    trackIndex: preShared.trackIndex,
                    currentTime: preTime,
                    duration: preShared.duration,
                    isPlaying: preShared.isPlaying,
                    volume: preShared.volume,
                    lastSyncTimestamp: performance.now(),
                });
            }

            // 初始化跨 Tab 同步

            crossTab = new CrossTabMusicSync();
            crossTab.init({
                onBecomeLeader: () => {
                    // 成为 Leader: 创建 audio 元素并恢复状态
                    set({ isLeader: true });
                    if (!audio) {
                        audio = new Audio();
                        audio.volume = get().volume;
                        bindMediaSession();

                        // 监听播放结束 -> 根据播放模式决定下一曲
                        audio.addEventListener('ended', (e) => {
                            const el = e.target as HTMLAudioElement;
                            if (!el || audio !== el) return;
                            const s = get();
                            if (s.audioStatus === 'loading') return;
                            const dropped = !!el.error || (Number.isFinite(el.duration) && el.duration - lastGoodTime > MAX_PROGRESS_STEP);
                            if (dropped && resumeAfterDrop(el)) return;
                            if (s.playlist.length > 0) {
                                if (s.playMode === 'single-loop') {
                                    el.currentTime = 0;
                                    const p = el.play();
                                    if (p) {
                                        p.then(() => set({ isPlaying: true }))
                                         .catch(() => set({ isPlaying: false }));
                                    }
                                } else {
                                    const next = getNextIndex(s.trackIndex, s.playlist.length, s.playMode);
                                    loadTrack(next, true);
                                }
                            }
                        });

                        // 记录正常推进的位置; 拖动后以新位置为准
                        audio.addEventListener('timeupdate', (e) => {
                            const el = e.target as HTMLAudioElement;
                            if (audio !== el || el.error || el.seeking) return;
                            if (Math.abs(el.currentTime - lastGoodTime) <= MAX_PROGRESS_STEP) lastGoodTime = el.currentTime;
                        });
                        audio.addEventListener('seeked', (e) => {
                            const el = e.target as HTMLAudioElement;
                            if (audio === el && !el.error) lastGoodTime = el.currentTime;
                        });

                        // 监听 duration 变化
                        audio.addEventListener('loadedmetadata', (e) => {
                            const el = e.target as HTMLAudioElement;
                            if (!el || audio !== el) return;
                            set({ duration: el.duration || 0 });
                        });
                    }

                    // 恢复播放状态
                    // 优先级: localStorage 共享状态 > sessionStorage 本地状态
                    const shared = loadSharedState();
                    const saved = loadState();
                    const list = get().playlist;

                    const hasSharedState = shared !== null && (shared.currentTime > 0 || shared.trackIndex > 0);

                    let restoreTrack: number;
                    let restoreTime: number;
                    let restorePlaying: boolean;
                    let restoreVolume: number;

                    if (hasSharedState) {
                        restoreTrack = resolveIndex(list, shared!.trackId, shared!.trackIndex);
                        restoreTime = shared!.currentTime;
                        restorePlaying = shared!.isPlaying;
                        restoreVolume = shared!.volume;
                        // 补偿时间差：如果之前在播放，根据时间戳推算当前位置
                        if (restorePlaying && shared!.timestamp) {
                            const elapsed = (Date.now() - shared!.timestamp) / 1000;
                            restoreTime = Math.min(restoreTime + elapsed, shared!.duration || Infinity);
                        }
                    } else if (saved) {
                        restoreTrack = resolveIndex(list, saved.trackId, saved.trackIndex);
                        restoreTime = saved.currentTime;
                        restorePlaying = saved.isPlaying;
                        restoreVolume = saved.volume;
                    } else {
                        restoreTrack = 0;
                        restoreTime = 0;
                        restorePlaying = false;
                        restoreVolume = get().volume;
                    }

                    if (list.length > 0 && restoreTrack < list.length) {
                        loadTrack(restoreTrack, restorePlaying, restoreTime);
                        set({ volume: restoreVolume });
                        if (audio) audio.volume = restoreVolume;
                        // 恢复歌词悬浮窗状态
                        const lyricsState = shared?.showLyrics ?? saved?.showLyrics;
                        if (lyricsState !== undefined) {
                            set({ showLyrics: lyricsState });
                        }
                    } else if (list.length > 0) {
                        loadTrack(0, false);
                    }

                    startTimeUpdate();
                    startStateBroadcast();
                },
                onLoseLeadership: () => {
                    // 失去 Leader（仅在 Leader 选举冲突时发生，正常情况下不会触发）
                    // 写入当前真实状态供新 Leader 读取
                    const currentState = get();
                    const realPlaying = audio ? !audio.paused : currentState.isPlaying;
                    const realTime = audio ? audio.currentTime : currentState.currentTime;
                    saveSharedState({
                        ...currentState,
                        isPlaying: realPlaying,
                        currentTime: realTime,
                    } as MusicPlayerState);
                    set({ isLeader: false });
                    stopTimeUpdate();
                    stopStateBroadcast();

                    // 直接销毁 audio
                    if (audio) {
                        try {
                            audio.pause();
                            audio.src = '';
                        } catch { /* ignore */ }
                        audio = null;
                    }

                    // 降级为 Follower
                    followerIsPlaying = realPlaying;
                    set({ lastSyncTimestamp: performance.now() });
                },
                onStateUpdate: (state: MusicState) => {
                    // Follower 收到 Leader 的状态同步
                    // 核心原则: 直接使用 Leader 广播的 currentTime 作为真值
                    // ASS 歌词渲染通过 getInterpolatedTime() 在两次同步间做线性插值
                    followerIsPlaying = state.isPlaying;

                    const update: Partial<MusicPlayerState> = {
                        trackIndex: state.trackIndex,
                        currentTime: state.currentTime,
                        duration: state.duration,
                        isPlaying: state.isPlaying,
                        volume: state.volume,
                        lastSyncTimestamp: performance.now(),
                    };
                    if (state.showLyrics !== undefined) {
                        update.showLyrics = state.showLyrics;
                    }
                    set(update);
                    // 也保存到 sessionStorage, 以便这个 Tab 变成 Leader 时恢复
                    saveState(get());
                },
                onCommand: (cmd: MusicCommand) => {
                    executeCommand(cmd);
                },
            });
        },

        /**
         * 获取插值后的当前播放时间 (秒)
         * - Leader: 直接读 audio.currentTime; store 的 currentTime 靠主窗口 rAF 更新, 标签页隐藏时停, 歌词置顶窗仍要走
         * - Follower: 基于上次同步的 currentTime + (now - lastSyncTimestamp) 推算
         *   这样 ASS 歌词渲染在 Follower 上也是流畅的，不受 BroadcastChannel 同步间隔限制
         */
        getInterpolatedTime: () => {
            const s = get();
            if (s.isLeader) return audio ? audio.currentTime : s.currentTime;
            // Follower: 在两次 STATE_SYNC 之间做线性插值
            // currentTime 是上次收到的 Leader 真值
            // lastSyncTimestamp 是收到时的 performance.now()
            // 如果正在播放，推算 = currentTime + (now - lastSyncTimestamp) / 1000
            if (followerIsPlaying && s.lastSyncTimestamp > 0) {
                const elapsed = (performance.now() - s.lastSyncTimestamp) / 1000;
                const interpolated = s.currentTime + elapsed;
                return s.duration > 0 ? Math.min(interpolated, s.duration) : interpolated;
            }
            return s.currentTime;
        },

        play: () => crossTab?.sendCommand({ action: 'play' }),
        pause: () => crossTab?.sendCommand({ action: 'pause' }),
        toggle: () => crossTab?.sendCommand({ action: 'toggle' }),
        next: () => crossTab?.sendCommand({ action: 'next' }),
        prev: () => crossTab?.sendCommand({ action: 'prev' }),
        seek: (time: number) => crossTab?.sendCommand({ action: 'seek', time }),
        setTrack: (index: number) => crossTab?.sendCommand({ action: 'setTrack', trackIndex: index }),
        setVolume: (vol: number) => crossTab?.sendCommand({ action: 'setVolume', volume: vol }),

        cyclePlayMode: () => {
            const modes: PlayMode[] = ['list-loop', 'single-loop', 'shuffle'];
            const current = get().playMode;
            const idx = modes.indexOf(current);
            const next = modes[(idx + 1) % modes.length];
            set({ playMode: next });
            savePlayMode(next);
        },
        toggleLyrics: () => {
            set((s) => ({ showLyrics: !s.showLyrics }));
            saveState(get());
            // 同步到 localStorage, 让 Leader 广播时也使用新状态
            saveSharedState(get());
        },
        setLyric: (trackId: string, key: string) => {
            const next = { ...get().lyricChoice, [trackId]: key };
            set({ lyricChoice: next });
            try { localStorage.setItem(LYRIC_KEY, JSON.stringify(next)); } catch { /* ignore */ }
        },
        toggleLossless: () => {
            const next = !get().lossless;
            set({ lossless: next });
            try { localStorage.setItem(LOSSLESS_KEY, String(next)); } catch { /* ignore */ }
            const s = get();
            if (s.playlist[s.trackIndex]?.audioWebUrl) crossTab?.sendCommand({ action: 'reload' });
        },
        toggleLyricsFullscreen: () => {
            set((s) => ({ lyricsFullscreen: !s.lyricsFullscreen }));
        },
        togglePanel: () => set((s) => ({ panelExpanded: !s.panelExpanded })),
        closePanel: () => set({ panelExpanded: false }),

        dispose: () => {
            stopTimeUpdate();
            stopStateBroadcast();
            crossTab?.dispose();
            crossTab = null;
            if (audio) {
                audio.pause();
                audio.src = '';
                audio = null;
            }
            if (objectUrl) { URL.revokeObjectURL(objectUrl); objectUrl = null; objectUrlPath = null; }
        },
    };
});
