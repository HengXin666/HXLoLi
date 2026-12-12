/**
 * ASS 歌词渲染悬浮窗组件 — SubtitlesOctopus Worker 模式
 *
 * 使用 HXLoLi 定制版 libass-wasm (SubtitlesOctopus) 渲染 ASS 歌词,
 * 原生支持 VSFilterMod 扩展 (\1img, \2img, \3img, \4img, \fsc, \fsvp),
 * 不再需要手动叠加图片。
 *
 * 保留:
 * - 悬浮窗拖拽移动、缩放、位置记忆
 * - ASS 预处理裁剪逻辑 (bounds timeline)
 * - 全屏模式
 * - 锁定(全透明)
 * - 字幕时间偏移
 *
 * 注意: SubtitlesOctopus 通过 <script> 标签加载到全局变量，
 * 不使用 require/import，因为 webpack 的 CJS/ESM interop 会破坏构造函数。
 *
 * \1img 贴图每到一张就 writeFile 写进 Worker FS, 不重载 track: 定制 libass 每次合成都按路径重新找图, 写进去的下一帧就用上。
 */
import useDocusaurusContext from '@docusaurus/useDocusaurusContext';
import type { MusicTrackDetail } from '@site/src/config/musicData';
import { toMusicLocalUrl, reqMusicByCDN, reqMusicRace } from '@site/src/utils/cdn/linkJsDelivr';
import { type AssImageFile, loadAssImages } from '@site/src/utils/music/assImageLoader';
import { loadLyricText } from '@site/src/utils/music/lyricLoader';
import { loadTrackDetail, pickLyric, shouldUseLocal } from '@site/src/utils/music/musicDataLoader';
import { useMusicStore } from '@site/src/utils/music/musicStore';
import React, { useCallback, useEffect, useRef, useState } from 'react';
import { createPortal } from 'react-dom';
import {
  FaAlignCenter,
  FaBackward,
  FaCrop,
  FaExpand,
  FaFastBackward,
  FaForward,
  FaLock,
  FaLockOpen,
  FaPause,
  FaPlay,
  FaStepBackward,
  FaStepForward,
  FaTimes,
  FaUndo,
  FaWindowRestore,
} from 'react-icons/fa';
import styles from './AssLyrics.module.css';
import { useLyricsDock } from '@site/src/utils/music/lyricsDock';
import { useLyricsPip } from './lyricsPip';
import { ResourceMemo } from '@site/src/utils/music/resourceMemo';

// ========== SubtitlesOctopus 类型声明 (Worker 模式) ==========
interface SubtitlesOctopusInstance {
  canvas: HTMLCanvasElement;
  setCurrentTime(time: number): void;
  setTrack(content: string): void;
  setTrackByUrl(url: string): void;
  freeTrack(): void;
  resize(width?: number, height?: number): void;
  setChannelImage(channel: number, imageData: Uint8Array | null): void;
  writeFile(path: string, data: Uint8Array): void;
  dispose(): void;
  setIsPaused(isPaused: boolean, currentTime: number): void;
  worker: Worker;
}

// ========== 常量 & 工具 ==========

/** 全局重置位置的事件名 */
const RESET_POSITION_EVENT = 'hxloli-lyrics-reset-position';

const POSITION_KEY = 'hxloli-lyrics-position';
const SIZE_KEY = 'hxloli-lyrics-size';
const LOCK_KEY = 'hxloli-lyrics-locked';
const SUBTITLE_OFFSET_KEY = 'hxloli-lyrics-subtitle-offset';
const PREPROCESS_ASS_KEY = 'hxloli-lyrics-preprocess-ass';

const DEFAULT_SIZE = { w: 500, h: 350 };

function defaultPosition(): { x: number; y: number } {
  if (typeof window === 'undefined') return { x: 100, y: 100 };
  const x = Math.max(0, Math.round((window.innerWidth - DEFAULT_SIZE.w) / 2));
  const y = Math.max(0, Math.round((window.innerHeight - DEFAULT_SIZE.h) / 2));
  return { x, y };
}

function loadPosition(): { x: number; y: number } {
  try { const raw = localStorage.getItem(POSITION_KEY); if (raw) return JSON.parse(raw); } catch {}
  return defaultPosition();
}
function savePosition(pos: { x: number; y: number }) {
  try { localStorage.setItem(POSITION_KEY, JSON.stringify(pos)); } catch {}
}
function loadSize(): { w: number; h: number } {
  try { const raw = localStorage.getItem(SIZE_KEY); if (raw) return JSON.parse(raw); } catch {}
  return { ...DEFAULT_SIZE };
}
function saveSize(size: { w: number; h: number }) {
  try { localStorage.setItem(SIZE_KEY, JSON.stringify(size)); } catch {}
}
function loadLocked(): boolean {
  try { return localStorage.getItem(LOCK_KEY) === 'true'; } catch { return false; }
}
function saveLocked(locked: boolean) {
  try { localStorage.setItem(LOCK_KEY, JSON.stringify(locked)); } catch {}
  // Same-tab listeners (the top bar lock button) never get a native storage event
  window.dispatchEvent(new StorageEvent('storage', { key: LOCK_KEY, newValue: JSON.stringify(locked) }));
}
function loadSubtitleOffset(): number {
  try { const raw = localStorage.getItem(SUBTITLE_OFFSET_KEY); if (raw) return parseFloat(raw) || 0; } catch {}
  return 0;
}
function saveSubtitleOffset(offset: number) {
  try { localStorage.setItem(SUBTITLE_OFFSET_KEY, JSON.stringify(offset)); } catch {}
}
function loadPreprocessAss(): boolean {
  try { const raw = localStorage.getItem(PREPROCESS_ASS_KEY); if (raw !== null) return raw === 'true'; } catch {}
  return true;
}
function savePreprocessAss(enabled: boolean) {
  try { localStorage.setItem(PREPROCESS_ASS_KEY, JSON.stringify(enabled)); } catch {}
}

// ========== ASS 预处理裁剪逻辑 ==========
interface TwoBlockBounds {
  topYMin: number; topYMax: number;
  btmYMin: number; btmYMax: number;
  left: number; right: number;
  leftT?: number; rightT?: number;
  leftB?: number; rightB?: number;
}

interface BoundsTimelinePoint extends TwoBlockBounds {
  t: number;
}

function boundsHasTop(b: TwoBlockBounds): boolean { return b.topYMax > 0; }
function boundsHasBtm(b: TwoBlockBounds): boolean { return b.btmYMax > 0; }
function boundsHasContent(b: TwoBlockBounds): boolean { return boundsHasTop(b) || boundsHasBtm(b) || b.right > 0; }

function interpolateBoundsAtTime(timeline: BoundsTimelinePoint[], time: number): TwoBlockBounds | null {
  const n = timeline.length;
  if (n === 0) return null;
  if (n === 1 || time <= timeline[0].t) {
    const p = timeline[0];
    return (p.topYMax > 0 || p.btmYMax > 0 || p.right > 0) ? p : null;
  }
  if (time >= timeline[n - 1].t) {
    const p = timeline[n - 1];
    return (p.topYMax > 0 || p.btmYMax > 0 || p.right > 0) ? p : null;
  }

  let lo = 0, hi = n - 1;
  while (lo < hi - 1) {
    const mid = (lo + hi) >> 1;
    if (timeline[mid].t <= time) lo = mid;
    else hi = mid;
  }

  const a = timeline[lo];
  const b = timeline[hi];
  const aHas = a.topYMax > 0 || a.btmYMax > 0 || a.right > 0;
  const bHas = b.topYMax > 0 || b.btmYMax > 0 || b.right > 0;

  if (!aHas && !bHas) return null;
  if (!aHas) return b;
  if (!bHas) return a;

  const dt = b.t - a.t;
  if (dt <= 0) return a;
  const ratio = (time - a.t) / dt;
  const lerp = (v1: number, v2: number) => Math.round(v1 + (v2 - v1) * ratio);
  const lerpOpt = (v1: number | undefined, v2: number | undefined) => {
    if (v1 == null || v2 == null) return undefined;
    return Math.round(v1 + (v2 - v1) * ratio);
  };
  return {
    topYMin: lerp(a.topYMin, b.topYMin),
    topYMax: lerp(a.topYMax, b.topYMax),
    btmYMin: lerp(a.btmYMin, b.btmYMin),
    btmYMax: lerp(a.btmYMax, b.btmYMax),
    left: lerp(a.left, b.left),
    right: lerp(a.right, b.right),
    leftT: lerpOpt((a as any).leftT, (b as any).leftT),
    rightT: lerpOpt((a as any).rightT, (b as any).rightT),
    leftB: lerpOpt((a as any).leftB, (b as any).leftB),
    rightB: lerpOpt((a as any).rightB, (b as any).rightB),
  };
}

const BOUNDS_PADDING_X = 30;
const BOUNDS_PADDING_Y = 10;

/**
 * HXLoLi 接入 Agent Notes v2
 * .agents/notes/implemented/process/2026-10-08-repository-agent-notes-v2-adoption.md
 */
function cropAndDraw(srcCanvas: HTMLCanvasElement, dstCanvas: HTMLCanvasElement, bounds: TwoBlockBounds) {
  const hasTop = boundsHasTop(bounds);
  const hasBtm = boundsHasBtm(bounds);
  if (!hasTop && !hasBtm) return;

  const canvasW = srcCanvas.width;
  const canvasH = srcCanvas.height;

  const pad = (val: number, delta: number, min: number, max: number) =>
    Math.max(min, Math.min(max, val + delta));

  let topLeftX = (bounds.leftT != null && bounds.rightT != null && bounds.rightT > 0) ? bounds.leftT : bounds.left;
  let topRightX = (bounds.leftT != null && bounds.rightT != null && bounds.rightT > 0) ? bounds.rightT : bounds.right;
  let btmLeftX = (bounds.leftB != null && bounds.rightB != null && bounds.rightB > 0) ? bounds.leftB : bounds.left;
  let btmRightX = (bounds.leftB != null && bounds.rightB != null && bounds.rightB > 0) ? bounds.rightB : bounds.right;

  topLeftX = pad(topLeftX, -BOUNDS_PADDING_X, 0, canvasW);
  topRightX = pad(topRightX, BOUNDS_PADDING_X, 0, canvasW);
  btmLeftX = pad(btmLeftX, -BOUNDS_PADDING_X, 0, canvasW);
  btmRightX = pad(btmRightX, BOUNDS_PADDING_X, 0, canvasW);
  const topYMin = hasTop ? pad(bounds.topYMin, -BOUNDS_PADDING_Y, 0, canvasH) : 0;
  const topYMax = hasTop ? pad(bounds.topYMax, BOUNDS_PADDING_Y, 0, canvasH) : 0;
  const btmYMin = hasBtm ? pad(bounds.btmYMin, -BOUNDS_PADDING_Y, 0, canvasH) : 0;
  const btmYMax = hasBtm ? pad(bounds.btmYMax, BOUNDS_PADDING_Y, 0, canvasH) : 0;

  const topW = topRightX - topLeftX;
  const btmW = btmRightX - btmLeftX;
  const topH = hasTop ? (topYMax - topYMin) : 0;
  const btmH = hasBtm ? (btmYMax - btmYMin) : 0;
  const totalH = topH + btmH;
  if (totalH <= 0) return;

  const dstCtx = dstCanvas.getContext('2d');
  if (!dstCtx) return;
  dstCtx.clearRect(0, 0, dstCanvas.width, dstCanvas.height);

  const maxContentW = Math.max(topW, btmW, 1);
  const scaleX = dstCanvas.width / maxContentW;
  const scaleY = dstCanvas.height / totalH;
  const scale = Math.min(scaleX, scaleY, 1);

  const drawTotalH = totalH * scale;
  const offsetY = (dstCanvas.height - drawTotalH) / 2;

  if (hasTop && topH > 0 && topW > 0) {
    const drawTopW = topW * scale;
    const topOffsetX = (dstCanvas.width - drawTopW) / 2;
    dstCtx.drawImage(srcCanvas, topLeftX, topYMin, topW, topH, topOffsetX, offsetY, drawTopW, topH * scale);
  }

  if (hasBtm && btmH > 0 && btmW > 0) {
    const drawBtmW = btmW * scale;
    const btmOffsetX = (dstCanvas.width - drawBtmW) / 2;
    dstCtx.drawImage(srcCanvas, btmLeftX, btmYMin, btmW, btmH, btmOffsetX, offsetY + topH * scale, drawBtmW, btmH * scale);
  }
}

// ========== SubtitlesOctopus 模块加载 ==========

let jsoScriptLoaded = false;
let jsoScriptLoading = false;
let jsoScriptCallbacks: Array<() => void> = [];

function loadJSOScript(baseUrl: string, onReady: () => void) {
  if ((window as any).SubtitlesOctopus) {
    console.log('[JSO] SubtitlesOctopus 已存在于 window');
    jsoScriptLoaded = true;
    onReady();
    return;
  }
  if (jsoScriptLoaded) {
    console.log('[JSO] 脚本已加载但 window.SubtitlesOctopus 不存在!');
    onReady();
    return;
  }
  jsoScriptCallbacks.push(onReady);
  if (jsoScriptLoading) return;
  jsoScriptLoading = true;

  const scriptUrl = `${baseUrl}music/ass-worker/subtitles-octopus.js`;
  console.log('[JSO] 开始加载脚本:', scriptUrl);

  const script = document.createElement('script');
  script.src = scriptUrl;
  script.async = true;
  script.onload = () => {
    console.log('[JSO] subtitles-octopus.js 加载完成, window.SubtitlesOctopus:', typeof (window as any).SubtitlesOctopus);

    if (typeof (window as any).SubtitlesOctopus !== 'function') {
      console.error('[JSO] 脚本加载后 window.SubtitlesOctopus 不是函数! 尝试 fetch+eval 方式...');
      fetch(scriptUrl)
        .then(r => r.text())
        .then(code => {
          const fakeModule: any = { exports: {} };
          const wrapper = new Function('module', 'exports', code);
          wrapper(fakeModule, fakeModule.exports);
          if (typeof fakeModule.exports === 'function') {
            (window as any).SubtitlesOctopus = fakeModule.exports;
            console.log('[JSO] fetch+eval 方式成功!');
          } else {
            console.error('[JSO] fetch+eval 也失败了:', typeof fakeModule.exports);
          }
          finishLoading();
        })
        .catch(err => {
          console.error('[JSO] fetch+eval 失败:', err);
          finishLoading();
        });
    } else {
      finishLoading();
    }
  };
  script.onerror = () => {
    console.error('[JSO] subtitles-octopus.js 加载失败');
    jsoScriptLoading = false;
  };

  function finishLoading() {
    jsoScriptLoaded = true;
    jsoScriptLoading = false;
    const cbs = jsoScriptCallbacks.slice();
    jsoScriptCallbacks = [];
    cbs.forEach(cb => cb());
  }

  document.head.appendChild(script);
}

/**
 * 创建 SubtitlesOctopus 实例 (Worker 模式)
 */
function createJSOInstance(options: {
  canvas: HTMLCanvasElement;
  workerUrl: string;
  legacyWorkerUrl?: string;
  subContent?: string;
  subUrl?: string;
  fonts?: string[];
  fallbackFont?: string;
  availableFonts?: Record<string, string>;
  onReady?: () => void;
  onError?: (error: any) => void;
  debug?: boolean;
}): SubtitlesOctopusInstance {
  const SubOctopusCtor = (window as any).SubtitlesOctopus;
  if (!SubOctopusCtor) {
    throw new Error('SubtitlesOctopus 全局变量未找到, subtitles-octopus.js 可能未加载成功');
  }

  const instance = new SubOctopusCtor({
    canvas: options.canvas,
    workerUrl: options.workerUrl,
    legacyWorkerUrl: options.legacyWorkerUrl,
    subContent: options.subContent || undefined,
    subUrl: options.subUrl || undefined,
    fonts: options.fonts || [],
    fallbackFont: options.fallbackFont || 'default.woff2',
    availableFonts: options.availableFonts || {},
    onReady: options.onReady,
    onError: options.onError,
    debug: options.debug ?? true,
    renderMode: 'wasm-blend',
    targetFps: 24,
    prescaleFactor: 0.8,
    prescaleHeightLimit: 1080,
    maxRenderHeight: 720,
  }) as SubtitlesOctopusInstance;

  return instance;
}

/** 歌词画在哪: 页面悬浮窗, 页面全屏, 桌面置顶窗; 置顶窗优先于全屏 */
/**
 * 显示面; dock = 播放器页面的停靠位 (src/utils/music/lyricsDock.ts), 在页面上时优先于悬浮窗
 * .agents/notes/implemented/feature/2026-12-12-music-player-page.md
 */
type LyricsSurface = 'float' | 'fullscreen' | 'pip' | 'dock';

interface CanvasLayout {
  surface: LyricsSurface;
  size: { w: number; h: number };
  preprocessAss: boolean;
  pipWindow: Window | null;
  dock: HTMLElement | null;
}

/**
 * 两块画布该有的像素尺寸: 全屏和置顶窗铺满所在窗口, 停靠位跟随停靠元素, 悬浮窗跟随自身大小; 裁剪模式渲染固定 1080p, 再裁到显示画布
 * .agents/notes/implemented/feature/2026-12-12-music-lyrics-fetch-once.md
 */
function canvasSizes(l: CanvasLayout): { render: { w: number; h: number }; display: { w: number; h: number } | null } {
  const win = l.pipWindow ?? window;
  const view = l.surface === 'dock' && l.dock
    ? { w: l.dock.clientWidth, h: l.dock.clientHeight }
    : l.surface !== 'float'
      ? { w: win.innerWidth, h: win.innerHeight }
      : { w: Math.round(l.size.w), h: Math.round(l.size.h) };
  return l.preprocessAss ? { render: { w: 1920, h: 1080 }, display: view } : { render: view, display: null };
}

/** 字体按 URL 记在内存: 换显示面, 开关裁剪重建渲染器时不再下载; 上限 96MB, 够放下 17MB 的 CJK 兜底和几首歌的专用字体 */
const fontMemo = new ResourceMemo<ArrayBuffer>(24, 96 * 1024 * 1024, (b) => b.byteLength);
/** 本地音乐服务器模式下的 ASS 文本, 与 loadLyricText 的内存记忆同理 */
const localAssMemo = new ResourceMemo<string>(6);

// ========== 全局偏移 ==========
let globalSubtitleOffset = loadSubtitleOffset();

// ========== 组件 ==========
export default function AssLyrics(): React.ReactElement | null {
  const dock = useLyricsDock();
  // 停靠位在时总是显示; 离开播放器页面后回到用户自己的开关
  const showLyrics = useMusicStore((s) => s.showLyrics) || dock !== null;
  const lyricsFullscreen = useMusicStore((s) => s.lyricsFullscreen);
  const trackIndex = useMusicStore((s) => s.trackIndex);
  const pl = useMusicStore((s) => s.playlist);
  const isPlaying = useMusicStore((s) => s.isPlaying);
  const toggleLyrics = useMusicStore((s) => s.toggleLyrics);
  const toggleLyricsFullscreen = useMusicStore((s) => s.toggleLyricsFullscreen);
  const toggle = useMusicStore((s) => s.toggle);
  const next = useMusicStore((s) => s.next);
  const prev = useMusicStore((s) => s.prev);
  const seek = useMusicStore((s) => s.seek);
  const { siteConfig } = useDocusaurusContext();
  const baseUrl = siteConfig.baseUrl;

  const currentTrack = pl[trackIndex] ?? null;
  const lyricChoice = useMusicStore((s) => s.lyricChoice);
  // 当前歌词: 一首歌可有多份 (MusicTrack.lyrics), 按用户选择取, 默认第一份
  const lyric = pickLyric(currentTrack, lyricChoice);
  const pip = useLyricsPip();
  const pipWindow = pip.pipWindow;
  const surface: LyricsSurface = pipWindow ? 'pip' : lyricsFullscreen ? 'fullscreen' : dock ? 'dock' : 'float';

  const containerRef = useRef<HTMLDivElement>(null);
  // 主渲染 canvas (SubtitlesOctopus Worker 渲染到此)
  const renderCanvasRef = useRef<HTMLCanvasElement>(null);
  // 显示用的 canvas (裁剪后绘制到此, 预处理模式下使用)
  const displayCanvasRef = useRef<HTMLCanvasElement>(null);

  const rendererRef = useRef<SubtitlesOctopusInstance | null>(null);
  const [position, setPosition] = useState(loadPosition);
  const [size, setSize] = useState(loadSize);
  const [locked, setLocked] = useState(loadLocked);
  const [subtitleOffset, setSubtitleOffset] = useState(loadSubtitleOffset);
  const [toolbarVisible, setToolbarVisible] = useState(false);
  const [, forceUpdate] = useState(0);
  const [rebuildToken, setRebuildToken] = useState(0);
  const [preprocessAss, setPreprocessAss] = useState(loadPreprocessAss);
  const [initError, setInitError] = useState<string | null>(null);
  /** 歌词下载进度 0-100, null 表示没在下载 */
  const [lyricPercent, setLyricPercent] = useState<number | null>(null);
  const cachedBoundsRef = useRef<TwoBlockBounds | null>(null);
  const timelineRef = useRef<BoundsTimelinePoint[] | null>(null);
  const isDragging = useRef(false);
  const isResizing = useRef(false);
  const dragOffset = useRef({ x: 0, y: 0 });
  const rafIdRef = useRef<number | null>(null);
  /** 缩放后要求循环补画一帧: 改画布尺寸会清空画面, 暂停时时间不动, 循环不会自己重画 */
  const forceDrawRef = useRef(false);
  const layoutRef = useRef<CanvasLayout>({ surface, size, preprocessAss, pipWindow, dock });
  layoutRef.current = { surface, size, preprocessAss, pipWindow, dock };
  const toolbarTimerRef = useRef<ReturnType<typeof setTimeout> | null>(null);

  const resetPosition = useCallback(() => {
    const pos = defaultPosition();
    const sz = { ...DEFAULT_SIZE };
    setPosition(pos); setSize(sz);
    savePosition(pos); saveSize(sz);
  }, []);

  const toggleLock = useCallback(() => {
    // saveLocked notifies other components, so it must run outside the state updater
    const next = !locked;
    setLocked(next); saveLocked(next);
  }, [locked]);

  const subtitleSlower = useCallback(() => {
    setSubtitleOffset((prev) => { const next = +(prev - 0.5).toFixed(1); globalSubtitleOffset = next; saveSubtitleOffset(next); return next; });
  }, []);

  const subtitleFaster = useCallback(() => {
    setSubtitleOffset((prev) => { const next = +(prev + 0.5).toFixed(1); globalSubtitleOffset = next; saveSubtitleOffset(next); return next; });
  }, []);

  const resetSubtitleOffset = useCallback(() => {
    setSubtitleOffset(0); globalSubtitleOffset = 0; saveSubtitleOffset(0);
  }, []);

  const seekToStart = useCallback(() => { seek(0); }, [seek]);

  const togglePreprocessAss = useCallback(() => {
    setPreprocessAss((prev) => { const next = !prev; savePreprocessAss(next); setRebuildToken((n) => n + 1); return next; });
  }, []);

  const centerHorizontally = useCallback(() => {
    if (typeof window === 'undefined') return;
    const x = Math.max(0, Math.round((window.innerWidth - size.w) / 2));
    const newPos = { x, y: position.y };
    setPosition(newPos); savePosition(newPos);
  }, [size.w, position.y]);

  const showToolbar = useCallback(() => {
    setToolbarVisible(true);
    if (toolbarTimerRef.current) clearTimeout(toolbarTimerRef.current);
    toolbarTimerRef.current = setTimeout(() => { if (!isDragging.current) setToolbarVisible(false); }, 3000);
  }, []);

  const hideToolbar = useCallback(() => {
    if (toolbarTimerRef.current) clearTimeout(toolbarTimerRef.current);
    toolbarTimerRef.current = setTimeout(() => { if (!isDragging.current) setToolbarVisible(false); }, 500);
  }, []);

  // 监听外部触发的重置位置事件
  useEffect(() => {
    const handler = () => {
      const pos = defaultPosition();
      const sz = { ...DEFAULT_SIZE };
      setPosition(pos); setSize(sz);
      savePosition(pos); saveSize(sz);
      forceUpdate((n) => n + 1);
    };
    window.addEventListener(RESET_POSITION_EVENT, handler);
    return () => window.removeEventListener(RESET_POSITION_EVENT, handler);
  }, []);

  // 跨标签页同步
  useEffect(() => {
    const handleStorage = (e: StorageEvent) => {
      if (!e.key || !e.newValue) return;
      try {
        switch (e.key) {
          case POSITION_KEY: setPosition(JSON.parse(e.newValue)); break;
          case SIZE_KEY: setSize(JSON.parse(e.newValue)); break;
          case LOCK_KEY: setLocked(e.newValue === 'true'); break;
          case SUBTITLE_OFFSET_KEY: {
            const val = parseFloat(e.newValue) || 0;
            setSubtitleOffset(val); globalSubtitleOffset = val; break;
          }
          case PREPROCESS_ASS_KEY:
            setPreprocessAss(e.newValue === 'true');
            setRebuildToken((n) => n + 1); break;
        }
      } catch {}
    };
    window.addEventListener('storage', handleStorage);
    return () => window.removeEventListener('storage', handleStorage);
  }, []);

  // 页面可见性
  const [pageVisible, setPageVisible] = useState(() => typeof document !== 'undefined' ? !document.hidden : true);
  useEffect(() => {
    const handler = () => setPageVisible(!document.hidden);
    document.addEventListener('visibilitychange', handler);
    return () => document.removeEventListener('visibilitychange', handler);
  }, []);

  // ========== RAF 渲染循环: 驱动 SubtitlesOctopus 的 setCurrentTime 并处理裁剪 ==========
  // 置顶窗在主页面隐藏时仍可见, 循环跟着画布所在窗口的 rAF 走
  const shouldRender = showLyrics && (pageVisible || surface === 'pip');

  useEffect(() => {
    if (!shouldRender) return;
    const win = pipWindow ?? window;

    let lastTime = -1;
    let debugCounter = 0;

    const tick = () => {
      const jso = rendererRef.current;
      if (!jso) {
        if (debugCounter % 300 === 0) {
          console.log('[JSO] RAF: 实例为 null, 等待初始化...');
        }
        debugCounter++;
        rafIdRef.current = win.requestAnimationFrame(tick);
        return;
      }
      const ct = useMusicStore.getState().getInterpolatedTime() + globalSubtitleOffset;
      const adjustedCt = Math.max(0, ct);

      const delta = adjustedCt - lastTime;
      if (delta > 0.016 || delta < -0.5 || lastTime < 0 || forceDrawRef.current) {
          forceDrawRef.current = false;
          // SubtitlesOctopus Worker 自动渲染到 canvas，只需更新时间
          jso.setCurrentTime(adjustedCt);

          // 预处理模式: 从 renderCanvas 裁剪到 displayCanvas
          if (preprocessAss && renderCanvasRef.current && displayCanvasRef.current) {
            const renderCanvas = renderCanvasRef.current;
            const tl = timelineRef.current;
            const currentBounds = tl
              ? interpolateBoundsAtTime(tl, adjustedCt)
              : cachedBoundsRef.current;

            if (currentBounds && boundsHasContent(currentBounds)) {
              cropAndDraw(renderCanvas, displayCanvasRef.current, currentBounds);
            } else if (tl) {
              // 空区间: 缩放复制
              const dCtx = displayCanvasRef.current.getContext('2d');
              if (dCtx) {
                dCtx.clearRect(0, 0, displayCanvasRef.current.width, displayCanvasRef.current.height);
                const scale = Math.min(
                  displayCanvasRef.current.width / renderCanvas.width,
                  displayCanvasRef.current.height / renderCanvas.height,
                  1
                );
                const dw = renderCanvas.width * scale;
                const dh = renderCanvas.height * scale;
                const dx = (displayCanvasRef.current.width - dw) / 2;
                const dy = (displayCanvasRef.current.height - dh) / 2;
                dCtx.drawImage(renderCanvas, 0, 0, renderCanvas.width, renderCanvas.height, dx, dy, dw, dh);
              }
            }
          }

          lastTime = adjustedCt;
        }
      debugCounter++;
      rafIdRef.current = win.requestAnimationFrame(tick);
    };

    rafIdRef.current = win.requestAnimationFrame(tick);
    return () => {
      if (rafIdRef.current !== null) {
        win.cancelAnimationFrame(rafIdRef.current);
        rafIdRef.current = null;
      }
    };
  }, [shouldRender, preprocessAss, pipWindow]);

  // ========== 初始化 / 切换曲目时重建 SubtitlesOctopus 实例 ==========
  useEffect(() => {
    if (!showLyrics || !currentTrack || !lyric) {
      if (rendererRef.current) {
        try { rendererRef.current.dispose(); } catch {}
        rendererRef.current = null;
      }
      return;
    }

    let disposed = false;
    setInitError(null);

    const initRenderer = async () => {
      try {
        // 销毁旧实例
        if (rendererRef.current) {
          try { rendererRef.current.dispose(); } catch {}
          rendererRef.current = null;
        }

        // 计算渲染尺寸; 之后的缩放只改画布尺寸, 不重建 (见下方 applyCanvasSize)
        const sizes = canvasSizes(layoutRef.current);
        const pixelW = sizes.render.w;
        const pixelH = sizes.render.h;

        if (pixelW <= 0 || pixelH <= 0) {
          if (!disposed) setTimeout(initRenderer, 200);
          return;
        }

        console.log(`[JSO] 初始化 SubtitlesOctopus: ${pixelW}x${pixelH}, 预处理: ${preprocessAss}, 悬浮窗 size: ${layoutRef.current.size.w}x${layoutRef.current.size.h}`);

        // 设置 render canvas 尺寸
        const renderCanvas = renderCanvasRef.current;
        if (renderCanvas) {
          renderCanvas.width = pixelW;
          renderCanvas.height = pixelH;
        }

        // 设置 display canvas 尺寸 (预处理模式)
        if (sizes.display && displayCanvasRef.current) {
          displayCanvasRef.current.width = sizes.display.w;
          displayCanvasRef.current.height = sizes.display.h;
        }

        // 按需加载歌曲详细配置
        const detailId = lyric.detailId ?? currentTrack.id;
        console.log(`[JSO] 加载歌曲详细配置: ${detailId}`);
        let trackDetail: MusicTrackDetail | null = null;
        try {
          trackDetail = await loadTrackDetail(detailId);
        } catch (detailErr) {
          console.warn('[JSO] 加载详细配置失败, 继续使用基础模式:', detailErr);
        }
        if (disposed) return;

        // 使用 shouldUseLocal() 正确检测本地服务器是否可用，
        // 而非仅凭 isLocalDev() 判断（serve.py 未运行时需 fallback 到 CDN，
        // 否则 Worker 加载字体 URL 失败会导致整个渲染引擎卡死）
        const useLocal = await shouldUseLocal();

        const safeUrl = (url: string): string => {
          if (/%[0-9A-Fa-f]{2}/.test(url)) return url;
          return encodeURI(url);
        };

        // ── 字体: 拿到 detail 就立刻开始下载, 和 ASS 下载并行, Worker 就绪后再写入 ──
        // 1. 绝对 CDN URL 还原成 /static/... 相对路径, 走多 CDN 竞速 (自建节点无 20MB 限制),
        //    比直连 fastly 快一个量级; 竞速失败再走切片下载.
        // 2. 按相对路径去重 (detail.fonts 里常常已经带了 NotoSansSC, 以前会再下一遍).
        // 3. NotoSansSC (17MB 的通用 CJK 兜底) 等本曲专用字体全部结束后再下, 不抢带宽.
        const toRel = (url: string): string => {
          const i = url.indexOf('/static/');
          if (i < 0 || !/^https?:\/\//.test(url)) return url;
          const rel = url.slice(i).split('?')[0];
          try { return decodeURI(rel); } catch { return rel; }
        };
        const CJK_FALLBACK = '/static/music/fonts/NotoSansSC-Regular.ttf';
        const fontSeen = new Set<string>();
        const fontItems: Array<{ url: string; rel: string; fallback: boolean }> = [];
        const addFont = (url: string): void => {
          const rel = useLocal ? url : toRel(url);
          const key = toRel(url);
          if (fontSeen.has(key)) return;
          fontSeen.add(key);
          fontItems.push({ url, rel, fallback: key === CJK_FALLBACK });
        };
        for (const u of Object.values(trackDetail?.assFontMap ?? {})) addFont(u);
        for (const u of trackDetail?.fonts ?? []) addFont(u);
        // 播放列表已带本曲的 NotoSansSC 子集 (static/cdn/subset/, 几百 KB) 时, 不再下 17MB 的完整版
        const CJK_FALLBACK_NAME = CJK_FALLBACK.split('/').pop() as string;
        const hasCjkSubset = fontItems.some((f) => f.rel.split('/').pop() === CJK_FALLBACK_NAME);
        if (!hasCjkSubset) addFont(useLocal ? toMusicLocalUrl(CJK_FALLBACK) : CJK_FALLBACK);

        const fetchFont = async (item: { url: string; rel: string }): Promise<ArrayBuffer> => {
          if (useLocal || !item.rel.startsWith('/')) {
            const resp = await fetch(safeUrl(item.url), { mode: 'cors' });
            if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
            return resp.arrayBuffer();
          }
          const t0 = performance.now();
          try {
            const r = await reqMusicRace(item.rel);
            const buf = await r.arrayBuffer();
            console.log(`[JSO] 字体下载完成: ${item.rel} (${(buf.byteLength / 1024).toFixed(0)}KB, ${(performance.now() - t0).toFixed(0)}ms)`);
            return buf;
          } catch (raceErr) {
            console.warn(`[JSO] 字体竞速失败, 改走切片下载: ${item.rel}`, raceErr);
            const r = await reqMusicByCDN(item.rel);
            const buf = await r.blob.arrayBuffer();
            console.log(`[JSO] 字体切片下载完成: ${item.rel} (${(buf.byteLength / 1024).toFixed(0)}KB, ${(performance.now() - t0).toFixed(0)}ms)`);
            return buf;
          }
        };
        const fetchFontRetry = async (item: { url: string; rel: string }): Promise<ArrayBuffer | null> => {
          for (let attempt = 0; attempt < 2; attempt++) {
            if (disposed) return null;
            try { return await fontMemo.get(item.url, () => fetchFont(item)); } catch (err) {
              console.warn(`[JSO] 字体加载失败 (第${attempt + 1}次): ${item.rel}`, err);
              await new Promise((r) => setTimeout(r, 1500));
            }
          }
          return null;
        };
        const primaryFonts = fontItems.filter((f) => !f.fallback);
        const fallbackFonts = fontItems.filter((f) => f.fallback);
        const primaryJobs = primaryFonts.map((f) => fetchFontRetry(f).then((buf) => ({ f, buf })));
        const primaryDone = Promise.all(primaryJobs);
        const fallbackJobs = fallbackFonts.map((f) => primaryDone.then(() => fetchFontRetry(f)).then((buf) => ({ f, buf })));
        if (fontItems.length) console.log(`[JSO] 开始后台加载 ${fontItems.length} 个字体 (专用 ${primaryFonts.length}, 兜底 ${fallbackFonts.length})`);

        // ── \1img 贴图: 与字体同时开始取, 先取离播放位置最近要用的; Worker 就绪前到的先攒着 ──
        const earlyImages: AssImageFile[] = [];
        let writeImage = (f: AssImageFile): void => { earlyImages.push(f); };
        const imageJob = loadAssImages(trackDetail, lyric.assRelativePath, useLocal, {
          onImage: (f) => writeImage(f),
          now: () => useMusicStore.getState().getInterpolatedTime() + globalSubtitleOffset,
          isCancelled: () => disposed,
        }).catch((err) => { console.error('[JSO] 贴图加载失败', err); return { delivered: 0, missing: [] }; });

        // 加载 ASS 字幕内容 — 通过 ForgeEngine 切片并行下载 (最高优先级)
        console.log('[JSO] 正在加载 ASS 文件...');
        let subContent: string;
        try {
          if (useLocal) {
            const assUrlRaw = lyric.assUrl;
            const origin = typeof window !== 'undefined' ? window.location.origin : '';
            const subFullUrl = safeUrl(
              assUrlRaw.startsWith('http') ? assUrlRaw : `${origin}${assUrlRaw}`
            );
            subContent = await localAssMemo.get(subFullUrl, async () => {
              console.log('[JSO] 本地 fetch ASS:', subFullUrl);
              const resp = await fetch(subFullUrl);
              if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
              return resp.text();
            });
          } else {
            const relativePath = lyric.assRelativePath ?? lyric.assUrl;
            console.log('[JSO] loadLyricText ASS:', relativePath);
            const t0 = performance.now();
            // 只有真的走网络时才回调进度, 内存或缓存命中时进度条不出现
            subContent = await loadLyricText(
              relativePath,
              (r) => {
                if (!disposed) setLyricPercent(Math.round(r * 100));
              },
              safeUrl(lyric.assUrl),
            );
            console.log(`[JSO] ASS 加载完成: ${subContent.length} 字符, 耗时: ${(performance.now() - t0).toFixed(0)}ms`);
          }
        } catch (fetchErr) {
          console.error('[JSO] ASS 文件加载失败:', fetchErr);
          setInitError(`加载 ASS 文件失败: ${fetchErr}`);
          return;
        } finally {
          if (!disposed) setLyricPercent(null);
        }
        if (disposed) return;

        // 创建 SubtitlesOctopus 实例 — 不传字体, 使用内置 default.woff2 立即渲染
        if (!renderCanvas) {
          console.error('[JSO] renderCanvas 未就绪');
          return;
        }

        const workerUrl = safeUrl(`${origin}${baseUrl}music/ass-worker/subtitles-octopus-worker.js`);
        const legacyWorkerUrl = safeUrl(`${origin}${baseUrl}music/ass-worker/subtitles-octopus-worker-legacy.js`);

        const jso = createJSOInstance({
          canvas: renderCanvas,
          workerUrl: workerUrl,
          legacyWorkerUrl: legacyWorkerUrl,
          subContent: subContent,
          fonts: [],             // 不传字体 — 后台渐进式加载
          fallbackFont: 'default.woff2',  // 用内置字体立即渲染
          availableFonts: {},    // 空映射 — 字体下载完后 writeFile + setTrack 热重载
          debug: false,
          onReady: () => {
            console.log('[JSO] Worker 就绪 ✅ (使用内置字体, 字体后台加载中...)');

            // 贴图直接写进 Worker 虚拟 FS, 不 setTrack: 合成时按路径找图, 没找到不记, 写进去下一帧就生效
            writeImage = (f) => { if (!disposed) jso.writeFile(f.path, f.data); };
            earlyImages.splice(0).forEach(writeImage);
            void imageJob.then(({ delivered, missing }) => {
              if (disposed) return;
              console.log(`[JSO] 贴图写入 ${delivered} 张`);
              if (missing.length) console.warn(`[JSO] 贴图缺 ${missing.length} 张:`, missing);
            });

            // 加载期间可能已经缩放过, 按此刻的布局定尺寸
            const ready = canvasSizes(layoutRef.current).render;
            jso.resize(ready.w, ready.h);

            // 设置预处理 bounds
            if (preprocessAss) {
              if (trackDetail?.assBoundsTimeline && trackDetail.assBoundsTimeline.length > 0) {
                timelineRef.current = trackDetail.assBoundsTimeline as BoundsTimelinePoint[];
                cachedBoundsRef.current = null;
                console.log(`[JSO] 使用时间轴 bounds: ${trackDetail.assBoundsTimeline.length} 个关键点`);
              } else if (trackDetail?.assBounds) {
                const b = trackDetail.assBounds;
                const bounds: TwoBlockBounds = {
                  topYMin: b.topYMin, topYMax: b.topYMax,
                  btmYMin: b.btmYMin, btmYMax: b.btmYMax,
                  left: b.left, right: b.right,
                };
                if (boundsHasContent(bounds)) {
                  cachedBoundsRef.current = bounds;
                  console.log('[JSO] 使用全局 assBounds:', bounds);
                } else {
                  cachedBoundsRef.current = null;
                }
                timelineRef.current = null;
              }
            }

            const ct = useMusicStore.getState().getInterpolatedTime() + globalSubtitleOffset;
            const currentTime = Math.max(0, ct);
            jso.setCurrentTime(currentTime);
            console.log(`[JSO] 开始渲染: time=${currentTime.toFixed(3)}, size=${ready.w}x${ready.h}`);

            // ── 字体写入 + 热重载 ──
            // 每次 setTrack 都要重新解析整份 ASS (特效歌词常有几 MB), 所以不每到一个字体就重载:
            // 本曲专用字体全部到齐后重载一次, 兜底字体到了再重载一次.
            if (fontItems.length > 0 && !disposed) {
              const write = (f: { rel: string }, buf: ArrayBuffer | null): boolean => {
                if (!buf || disposed || !rendererRef.current) return false;
                const fileName = f.rel.split('/').pop() || 'font.ttf';
                rendererRef.current.writeFile(`/fonts/${fileName}`, new Uint8Array(buf));
                return true;
              };
              const reload = (why: string): void => {
                if (disposed || !rendererRef.current) return;
                console.log(`[JSO] 字体热重载 (${why})`);
                rendererRef.current.setTrack(subContent);
              };
              // 每个到了就先写进 Worker FS (不重载); 全部到齐重载一次.
              // 若 4s 后还有大字体没到, 先用已到的重载一次, 别让整首歌都在用内置字体.
              let written = 0;
              let reloadedEarly = false;
              const early = setTimeout(() => {
                if (written > 0 && written < primaryJobs.length) { reloadedEarly = true; reload(`先到的 ${written}/${primaryJobs.length}`); }
              }, 4000);
              primaryJobs.forEach((job) => { void job.then(({ f, buf }) => { if (write(f, buf)) written++; }); });
              void Promise.all(primaryJobs).then(() => {
                clearTimeout(early);
                if (written > 0) reload(`专用字体 ${written}/${primaryJobs.length}${reloadedEarly ? ', 补齐' : ''}`);
              });
              void Promise.all(fallbackJobs).then((rs) => {
                const n = rs.filter(({ f, buf }) => write(f, buf)).length;
                if (n > 0) reload('兜底字体');
              });
            }
          },
          onError: (error: any) => {
            console.error('[JSO] Worker 错误:', error);
            setInitError(`SubtitlesOctopus Worker 错误: ${error}`);
          },
        });

        if (disposed) {
          try { jso.dispose(); } catch {}
          return;
        }

        rendererRef.current = jso;
        console.log('[JSO] SubtitlesOctopus 实例创建完成 ✅ (字体后台加载中)');

      } catch (err) {
        console.error('[JSO] 初始化失败:', err);
        setInitError(`SubtitlesOctopus 初始化失败: ${err}`);
      }
    };

    loadJSOScript(baseUrl, () => {
      if (!disposed) initRenderer();
    });

    return () => {
      disposed = true;
      setLyricPercent(null);
      cachedBoundsRef.current = null;
      timelineRef.current = null;
      if (rendererRef.current) {
        try { rendererRef.current.dispose(); } catch {}
        rendererRef.current = null;
      }
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
    // 尺寸不在依赖里: 缩放只改画布尺寸, 重建会销毁 Worker, 重取歌词和字体, 闪进度条
    }, [showLyrics, lyric?.assUrl, lyric?.detailId, baseUrl, surface, pipWindow, dock, rebuildToken, preprocessAss]);

  // ========== 缩放: 只改画布尺寸, 同一帧内多次缩放合并成一次 ==========
  const resizeFrameRef = useRef<{ win: Window; id: number } | null>(null);
  const applyCanvasSize = useCallback(() => {
    const win = layoutRef.current.pipWindow ?? window;
    if (resizeFrameRef.current) return;
    const id = win.requestAnimationFrame(() => {
      resizeFrameRef.current = null;
      const { render, display } = canvasSizes(layoutRef.current);
      if (render.w <= 0 || render.h <= 0) return;
      const dc = displayCanvasRef.current;
      if (display && dc && (dc.width !== display.w || dc.height !== display.h)) {
        dc.width = display.w;
        dc.height = display.h;
      }
      const jso = rendererRef.current;
      if (jso) jso.resize(render.w, render.h);
      else if (renderCanvasRef.current) {
        renderCanvasRef.current.width = render.w;
        renderCanvasRef.current.height = render.h;
      }
      forceDrawRef.current = true;
    });
    resizeFrameRef.current = { win, id };
  }, []);

  useEffect(() => () => {
    const f = resizeFrameRef.current;
    if (f) f.win.cancelAnimationFrame(f.id);
    resizeFrameRef.current = null;
  }, []);

  // 悬浮窗拖动缩放
  useEffect(() => {
    if (showLyrics && surface === 'float') applyCanvasSize();
  }, [showLyrics, surface, size.w, size.h, applyCanvasSize]);

  // 停靠位跟着元素尺寸 (页面布局变化不一定伴随窗口 resize)
  useEffect(() => {
    if (!showLyrics || surface !== 'dock' || !dock) return;
    const ro = new ResizeObserver(applyCanvasSize);
    ro.observe(dock);
    return () => ro.disconnect();
  }, [showLyrics, surface, dock, applyCanvasSize]);

  // 全屏和置顶窗跟着所在窗口的尺寸
  useEffect(() => {
    if (!showLyrics || surface === 'float' || surface === 'dock') return;
    const win = pipWindow ?? window;
    win.addEventListener('resize', applyCanvasSize);
    return () => win.removeEventListener('resize', applyCanvasSize);
  }, [showLyrics, surface, pipWindow, applyCanvasSize]);

  // 隐藏歌词时一并关掉置顶窗
  const closePip = pip.close;
  useEffect(() => { if (!showLyrics) closePip(); }, [showLyrics, closePip]);

  // 别的标签页的置顶窗随其关闭: 歌词没开就打开, 让「恢复置顶」看得见
  useEffect(() => {
    if (pip.restorable && !useMusicStore.getState().showLyrics) toggleLyrics();
  }, [pip.restorable, toggleLyrics]);

  const openPip = useCallback(() => {
    if (lyricsFullscreen) toggleLyricsFullscreen();
    pip.open(size).catch((err) => console.error('[PiP] 打开置顶窗失败:', err));
  }, [lyricsFullscreen, toggleLyricsFullscreen, pip.open, size]);

  // 拖拽逻辑
  const handlePointerDown = useCallback((e: React.PointerEvent) => {
    if (locked) return;
    if ((e.target as HTMLElement).dataset.dragHandle !== 'true') return;
    isDragging.current = true;
    dragOffset.current = { x: e.clientX - position.x, y: e.clientY - position.y };
    (e.target as HTMLElement).setPointerCapture(e.pointerId);
  }, [position, locked]);

  const handlePointerMove = useCallback((e: React.PointerEvent) => {
    if (isDragging.current) setPosition({ x: e.clientX - dragOffset.current.x, y: e.clientY - dragOffset.current.y });
  }, []);

  const handlePointerUp = useCallback(() => {
    if (isDragging.current) { isDragging.current = false; savePosition(position); }
  }, [position]);

  // 缩放逻辑
  const handleResizePointerDown = useCallback((e: React.PointerEvent) => {
    if (locked) return;
    e.stopPropagation(); e.preventDefault();
    isResizing.current = true;
    (e.target as HTMLElement).setPointerCapture(e.pointerId);
  }, [locked]);

  const handleResizePointerMove = useCallback((e: React.PointerEvent) => {
    if (isResizing.current && containerRef.current) {
      const rect = containerRef.current.getBoundingClientRect();
      setSize({ w: Math.max(300, e.clientX - rect.left), h: Math.max(200, e.clientY - rect.top) });
    }
  }, []);

  const handleResizePointerUp = useCallback(() => {
    if (isResizing.current) { isResizing.current = false; saveSize(size); }
  }, [size]);

  useEffect(() => {
    return () => { if (toolbarTimerRef.current) clearTimeout(toolbarTimerRef.current); };
  }, []);

  if (!showLyrics || !currentTrack || (!lyric && surface !== 'pip')) return null;

  // 工具栏
  const toolbarContent = (
    <div style={{ display: 'flex', alignItems: 'center', gap: 2, flexWrap: 'wrap', justifyContent: 'center' }}>
      {/* JSO-WASM 标识 */}
      <span style={{ fontSize: 9, color: '#00ff88', marginRight: 4, fontWeight: 700, letterSpacing: 0.5 }}>
        JSO-WASM
      </span>
      <button onClick={prev} style={toolbarBtnStyle} title="上一首"><FaStepBackward size={11} /></button>
      <button onClick={toggle} style={toolbarBtnStyle} title={isPlaying ? '暂停' : '播放'}>
        {isPlaying ? <FaPause size={11} /> : <FaPlay size={11} />}
      </button>
      <button onClick={next} style={toolbarBtnStyle} title="下一首"><FaStepForward size={11} /></button>
      <button onClick={seekToStart} style={toolbarBtnStyle} title="回到开头"><FaFastBackward size={11} /></button>
      <span style={separatorStyle}>│</span>
      <button onClick={subtitleSlower} style={toolbarBtnStyle} title="字幕慢 0.5s"><FaBackward size={10} /></button>
      <button onClick={subtitleFaster} style={toolbarBtnStyle} title="字幕快 0.5s"><FaForward size={10} /></button>
      {subtitleOffset !== 0 && (
        <span style={{ color: 'rgba(255,255,255,0.6)', fontSize: 10, margin: '0 2px', whiteSpace: 'nowrap' }}>
          {subtitleOffset > 0 ? '+' : ''}{subtitleOffset.toFixed(1)}s
        </span>
      )}
      <button onClick={resetSubtitleOffset} style={toolbarBtnStyle} title="重置时间偏移"><FaUndo size={10} /></button>
      <button onClick={toggleLock} style={{ ...toolbarBtnStyle, background: locked ? 'rgba(255, 180, 0, 0.4)' : toolbarBtnStyle.background }} title={locked ? '解锁' : '锁定'}>
        {locked ? <FaLock size={11} /> : <FaLockOpen size={11} />}
      </button>
      <span style={separatorStyle}>│</span>
      <button onClick={centerHorizontally} style={toolbarBtnStyle} title="水平居中"><FaAlignCenter size={11} /></button>
      <button onClick={togglePreprocessAss} style={{ ...toolbarBtnStyle, background: preprocessAss ? 'rgba(0, 200, 100, 0.4)' : toolbarBtnStyle.background }} title={preprocessAss ? '关闭裁剪' : '开启裁剪'}>
        <FaCrop size={11} />
      </button>
      {pip.supported && <button onClick={openPip} style={toolbarBtnStyle} title="置顶到桌面"><FaWindowRestore size={11} /></button>}
      <button onClick={() => toggleLyricsFullscreen()} style={toolbarBtnStyle} title="全屏"><FaExpand size={11} /></button>
      <button onClick={toggleLyrics} style={toolbarBtnStyle} title="关闭"><FaTimes size={11} /></button>
    </div>
  );

  // 错误提示
  const errorOverlay = initError ? (
    <div style={{
      position: 'absolute', inset: 0, display: 'flex', alignItems: 'center', justifyContent: 'center',
      background: 'rgba(0,0,0,0.8)', color: '#ff6b6b', fontSize: 12, padding: 16, textAlign: 'center',
      zIndex: 5,
    }}>
      {initError}
    </div>
  ) : null;

  const progressBadge = lyricPercent !== null && !initError ? (
    <div className={`${styles.badge} ${styles.progress}`} role="progressbar" aria-label="歌词下载进度" aria-valuenow={lyricPercent}>
      <span>歌词 {lyricPercent}%</span>
      <span className={styles.track}>
        <span className={styles.fill} style={{ transform: `scaleX(${lyricPercent / 100})` }} />
      </span>
    </div>
  ) : null;

  const canvasLayer = (
    <div style={{ width: '100%', height: '100%', position: 'relative' }}>
      <canvas ref={preprocessAss ? displayCanvasRef : renderCanvasRef} style={{ width: '100%', height: '100%', display: 'block' }} />
      {preprocessAss && <canvas ref={renderCanvasRef} style={{ display: 'none' }} />}
      {errorOverlay}
      {progressBadge}
      {!lyric && <div className={`${styles.badge} ${styles.progress}`}>这首歌没有歌词</div>}
      {pip.supported && pip.restorable && (
        <button type="button" onClick={openPip} className={`${styles.badge} ${styles.restore}`} title="恢复置顶到桌面">
          <FaWindowRestore size={10} /> 恢复置顶
        </button>
      )}
    </div>
  );

  // 置顶窗: 画布渲染进 PiP 文档, 悬停显示控制条; 按钮走与工具栏相同的 store 命令
  if (surface === 'pip' && pipWindow) {
    return createPortal(
      <div className={styles.pipRoot}>
        {canvasLayer}
        <div className={styles.pipControls}>
          <button onClick={prev} style={toolbarBtnStyle} title="上一首"><FaStepBackward size={11} /></button>
          <button onClick={toggle} style={toolbarBtnStyle} title={isPlaying ? '暂停' : '播放'}>
            {isPlaying ? <FaPause size={11} /> : <FaPlay size={11} />}
          </button>
          <button onClick={next} style={toolbarBtnStyle} title="下一首"><FaStepForward size={11} /></button>
          <button onClick={closePip} style={toolbarBtnStyle} title="回到页面悬浮窗"><FaTimes size={11} /></button>
        </div>
      </div>,
      pipWindow.document.body,
    );
  }

  // 停靠位: 画布 portal 进播放器页面的歌词面板, 工具栏由页面提供
  if (surface === 'dock' && dock) {
    return createPortal(<div style={{ position: 'absolute', inset: 0 }}>{canvasLayer}</div>, dock);
  }

  // 全屏模式
  if (surface === 'fullscreen') {
    return (
      <div ref={containerRef} style={{ position: 'fixed', inset: 0, zIndex: 10000, background: '#000', display: 'flex', alignItems: 'center', justifyContent: 'center' }}
        onMouseEnter={showToolbar} onMouseMove={showToolbar} onMouseLeave={hideToolbar}>
        <div style={{ position: 'absolute', top: 0, left: 0, right: 0, zIndex: 10001, display: 'flex', justifyContent: 'center', padding: '8px 12px', background: 'linear-gradient(to bottom, rgba(0,0,0,0.7) 0%, transparent 100%)', opacity: toolbarVisible ? 1 : 0, transition: 'opacity 0.3s', pointerEvents: toolbarVisible ? 'auto' : 'none' }}>
          {toolbarContent}
        </div>
        {canvasLayer}
      </div>
    );
  }

  // 悬浮窗模式
  return (
    <div ref={containerRef}
      onPointerMove={(e) => { handlePointerMove(e); handleResizePointerMove(e); }}
      onPointerUp={() => { handlePointerUp(); handleResizePointerUp(); }}
      onMouseEnter={showToolbar} onMouseMove={showToolbar} onMouseLeave={hideToolbar}
      style={{
        position: 'fixed', left: position.x, top: position.y, width: size.w, height: size.h,
        zIndex: 9999, background: locked ? 'transparent' : 'rgba(0, 0, 0, 0.85)',
        borderRadius: locked ? 0 : 8, boxShadow: locked ? 'none' : '0 4px 24px rgba(0,0,0,0.5)',
        overflow: 'hidden', border: locked ? 'none' : '1px solid rgba(255,255,255,0.1)',
        userSelect: 'none', pointerEvents: locked ? 'none' : 'auto',
        transition: 'background 0.2s, box-shadow 0.2s, border 0.2s',
      }}>
      {canvasLayer}
      {!locked && (
        <div data-drag-handle="true" onPointerDown={handlePointerDown}
          style={{
            position: 'absolute', top: 0, left: 0, right: 0, zIndex: 10,
            display: 'flex', alignItems: 'center', justifyContent: 'center', padding: '4px 8px',
            background: 'linear-gradient(to bottom, rgba(0,0,0,0.8) 0%, rgba(0,0,0,0.4) 70%, transparent 100%)',
            cursor: 'grab', opacity: toolbarVisible ? 1 : 0, transition: 'opacity 0.3s',
            pointerEvents: toolbarVisible ? 'auto' : 'none',
          }}>
          {toolbarContent}
        </div>
      )}
      {locked && (
        <button type="button" onClick={toggleLock} className={`${styles.badge} ${styles.lock}`}
          title="解锁歌词悬浮窗" aria-label="解锁歌词悬浮窗">
          <FaLock size={10} />
        </button>
      )}
      {!locked && (
        <div onPointerDown={handleResizePointerDown}
          style={{ position: 'absolute', right: 0, bottom: 0, width: 16, height: 16, cursor: 'nwse-resize', background: 'linear-gradient(135deg, transparent 50%, rgba(255,255,255,0.3) 50%)', zIndex: 11 }} />
      )}
    </div>
  );
}

const toolbarBtnStyle: React.CSSProperties = {
  background: 'rgba(255,255,255,0.15)', border: 'none', color: '#fff',
  width: 26, height: 26, borderRadius: 4, cursor: 'pointer',
  display: 'flex', alignItems: 'center', justifyContent: 'center',
  fontSize: 13, padding: 0, lineHeight: 1, transition: 'background 0.15s', flexShrink: 0,
};

const separatorStyle: React.CSSProperties = {
  color: 'rgba(255,255,255,0.25)', fontSize: 14, margin: '0 2px', userSelect: 'none', lineHeight: 1,
};
