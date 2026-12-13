/** 桌面歌词桥: 把当前曲目与播放进度推给本机 HXLoLi Studio (hxloli-studio) 的浮层 (ws://127.0.0.1:47821), 只由 Leader 标签页发送 */
import { MUSIC_CDN_TAG } from '@site/data/musicCdnVersion';
import type { MusicTrackDetail } from '@site/src/config/musicData';
import { MUSIC_CF_ORIGIN, MUSIC_CF_QUERY } from '@site/src/utils/cdn/cdnEngines';
import { GITHUB_CONFIG } from '@site/src/config/github';
import { loadTrackDetail, pickLyric } from './musicDataLoader';
import { useMusicStore } from './musicStore';

const PROTO = 1;
const PORT = 47821;
const ENABLE_KEY = 'hxloli-desk-lyrics';
/** 与 AssLyrics.tsx 共用的歌词偏移 (秒) */
const OFFSET_KEY = 'hxloli-lyrics-subtitle-offset';
const CJK_FALLBACK = '/static/music/fonts/NotoSansSC-Regular.ttf';
const HEARTBEAT_MS = 1000;
/** 推算位置与实际相差超过这么多就当作拖动进度, 立即发 seek */
const SEEK_THRESHOLD_MS = 400;
const RETRY_MIN_MS = 1000;
const RETRY_MAX_MS = 30000;

/** off: 开关关着; waiting: 不是 Leader 标签页; connecting / connected; offline: 浮层没运行, 后台重试; denied: 浏览器拒绝了本机网络权限 */
export type DeskLyricsLink = 'off' | 'waiting' | 'connecting' | 'connected' | 'offline' | 'denied';

export interface DeskLyricsSnapshot {
  enabled: boolean;
  link: DeskLyricsLink;
  /** 浮层报告的状态: idle / loading / playing / paused / hidden / error */
  overlay: string;
}

interface TrackMsg {
  type: 'track';
  trackId: string;
  lyricKey: string;
  detailId: string;
  title: string;
  artist: string;
  assPath: string;
  cdnTag: string;
  cdn: { origin: string; query: string; jsdelivr: string };
  fonts: string[];
  fallbackFontUrl: string;
  offsetMs: number;
}

function readEnabled(): boolean {
  try { return localStorage.getItem(ENABLE_KEY) === 'true'; } catch { return false; }
}

function readOffsetMs(): number {
  try { return (parseFloat(localStorage.getItem(OFFSET_KEY) ?? '0') || 0) * 1000; } catch { return 0; }
}

/** 绝对 CDN 地址还原成 /static/... (同 AssLyrics.tsx 的 toRel) */
function toRel(url: string): string {
  const i = url.indexOf('/static/');
  if (i < 0 || !/^https?:\/\//.test(url)) return url;
  const rel = url.slice(i).split('?')[0];
  try { return decodeURI(rel); } catch { return rel; }
}

/**
 * 与 AssLyrics.tsx 写进 Worker 的字体同一组, 同一顺序; 浮层按它建字体目录
 * .agents/notes/implemented/feature/2026-12-12-music-desk-lyrics-bridge.md
 */
function blogFonts(detail: MusicTrackDetail | null): string[] {
  const out: string[] = [];
  const add = (u: string): void => {
    const rel = toRel(u);
    if (!out.includes(rel)) out.push(rel);
  };
  Object.values(detail?.assFontMap ?? {}).forEach(add);
  (detail?.fonts ?? []).forEach(add);
  const name = CJK_FALLBACK.split('/').pop();
  if (!out.some((r) => r.split('/').pop() === name)) add(CJK_FALLBACK);
  return out;
}

/** Chrome 147+ 对公网页面连回环地址要权限; 不认识这个权限名的浏览器返回 null */
async function loopbackPermission(): Promise<PermissionState | null> {
  for (const name of ['loopback-network', 'local-network-access']) {
    try {
      return (await navigator.permissions.query({ name } as unknown as PermissionDescriptor)).state;
    } catch { /* 下一个名字 */ }
  }
  return null;
}

class DeskLyricsBridge {
  private snapshot: DeskLyricsSnapshot = { enabled: false, link: 'off', overlay: '' };
  private listeners = new Set<() => void>();
  private mounts = 0;
  private fallbackFontUrl = '';
  private ws: WebSocket | null = null;
  private retryTimer: ReturnType<typeof setTimeout> | null = null;
  private retryMs = RETRY_MIN_MS;
  private heartbeat: ReturnType<typeof setInterval> | null = null;
  private unsubStore: (() => void) | null = null;
  /** 已发出的曲目 (trackId + 歌词 key), 变了才重发 */
  private sentTrack = '';
  private trackSeq = 0;
  private lastPlaying: boolean | null = null;
  private lastOffsetMs = 0;
  /** 上次发出的位置样本, 用来识别拖动进度 */
  private anchor: { posMs: number; at: number; playing: boolean } | null = null;

  getSnapshot = (): DeskLyricsSnapshot => this.snapshot;

  subscribe = (fn: () => void): (() => void) => {
    this.listeners.add(fn);
    return () => this.listeners.delete(fn);
  };

  private set(patch: Partial<DeskLyricsSnapshot>): void {
    this.snapshot = { ...this.snapshot, ...patch };
    this.listeners.forEach((fn) => fn());
  }

  /** 播放器按钮挂载时调用, 返回卸载函数 */
  mount(fallbackFontUrl: string): () => void {
    this.fallbackFontUrl = fallbackFontUrl;
    if (this.mounts++ === 0) {
      window.addEventListener('storage', this.onStorage);
      this.unsubStore = useMusicStore.subscribe(() => this.onStore());
      this.set({ enabled: readEnabled() });
      this.reconcile();
    }
    return () => {
      if (--this.mounts > 0) return;
      window.removeEventListener('storage', this.onStorage);
      this.unsubStore?.();
      this.unsubStore = null;
      this.disconnect('off');
    };
  }

  setEnabled(on: boolean): void {
    try { localStorage.setItem(ENABLE_KEY, String(on)); } catch { /* 隐私模式 */ }
    if (!on) this.send({ type: 'stop', reason: 'user' });
    this.set({ enabled: on });
    this.retryMs = RETRY_MIN_MS;
    this.reconcile();
  }

  private onStorage = (e: StorageEvent): void => {
    if (e.key !== ENABLE_KEY) return;
    this.set({ enabled: readEnabled() });
    this.reconcile();
  };

  /** 开关与 Leader 身份决定连不连 */
  private reconcile(): void {
    const { enabled } = this.snapshot;
    if (!enabled) { this.disconnect('off'); return; }
    if (!useMusicStore.getState().isLeader) { this.disconnect('waiting'); return; }
    if (!this.ws && !this.retryTimer && this.snapshot.link !== 'denied') void this.connect();
  }

  private disconnect(link: DeskLyricsLink): void {
    if (this.retryTimer) clearTimeout(this.retryTimer);
    this.retryTimer = null;
    this.stopHeartbeat();
    const ws = this.ws;
    this.ws = null;
    if (ws) { ws.onclose = null; ws.close(); }
    this.sentTrack = '';
    this.set({ link, overlay: '' });
  }

  private async connect(): Promise<void> {
    const perm = await loopbackPermission();
    if (perm === 'denied') { this.set({ link: 'denied' }); return; }
    if (!this.snapshot.enabled || this.ws) return;
    this.set({ link: 'connecting' });
    let ws: WebSocket;
    try { ws = new WebSocket(`ws://127.0.0.1:${PORT}`); } catch { this.scheduleRetry(); return; }
    this.ws = ws;
    ws.onopen = () => {
      this.retryMs = RETRY_MIN_MS;
      this.set({ link: 'connected' });
      this.send({ type: 'hello', proto: PROTO, client: 'hxloli-web', tabId: Math.random().toString(36).slice(2, 10) });
      this.sentTrack = '';
      this.lastPlaying = null;
      void this.pushTrack();
      this.pushState(false);
      this.startHeartbeat();
    };
    ws.onmessage = (e) => {
      try {
        const msg = JSON.parse(String(e.data)) as { type?: string; state?: string };
        if (msg.type === 'status' && msg.state) this.set({ overlay: msg.state });
      } catch { /* 忽略坏消息 */ }
    };
    // 浮层没运行时 onerror + onclose 都会来, 只在 onclose 里排重试
    ws.onerror = () => {};
    ws.onclose = () => {
      if (this.ws !== ws) return;
      this.ws = null;
      this.stopHeartbeat();
      this.set({ overlay: '' });
      this.scheduleRetry();
    };
  }

  private scheduleRetry(): void {
    this.ws = null;
    if (!this.snapshot.enabled) return;
    void loopbackPermission().then((perm) => {
      if (perm === 'denied') { this.set({ link: 'denied' }); return; }
      this.set({ link: 'offline' });
      this.retryTimer = setTimeout(() => {
        this.retryTimer = null;
        this.reconcile();
      }, this.retryMs);
      this.retryMs = Math.min(RETRY_MAX_MS, this.retryMs * 2);
    });
  }

  private send(msg: object): void {
    if (this.ws?.readyState === WebSocket.OPEN) this.ws.send(JSON.stringify(msg));
  }

  private startHeartbeat(): void {
    this.stopHeartbeat();
    this.heartbeat = setInterval(() => {
      const s = useMusicStore.getState();
      if (s.isPlaying || readOffsetMs() !== this.lastOffsetMs) this.pushState(false);
    }, HEARTBEAT_MS);
  }

  private stopHeartbeat(): void {
    if (this.heartbeat) clearInterval(this.heartbeat);
    this.heartbeat = null;
  }

  private onStore(): void {
    const s = useMusicStore.getState();
    if (!this.snapshot.enabled) return;
    if (!s.isLeader || !this.ws) { this.reconcile(); return; }
    if (this.ws.readyState !== WebSocket.OPEN) return;
    void this.pushTrack();
    if (s.isPlaying !== this.lastPlaying) { this.pushState(false); return; }
    const a = this.anchor;
    if (!a) return;
    const expected = a.posMs + (a.playing ? Date.now() - a.at : 0);
    if (Math.abs(s.getInterpolatedTime() * 1000 - expected) > SEEK_THRESHOLD_MS) this.pushState(true);
  }

  private pushState(seek: boolean): void {
    const s = useMusicStore.getState();
    const posMs = s.getInterpolatedTime() * 1000;
    const at = Date.now();
    this.lastPlaying = s.isPlaying;
    this.lastOffsetMs = readOffsetMs();
    this.anchor = { posMs, at, playing: s.isPlaying };
    const audio = typeof document !== 'undefined' ? document.querySelector('audio') : null;
    this.send({
      type: seek ? 'seek' : 'state',
      playing: s.isPlaying,
      positionMs: posMs,
      rate: audio?.playbackRate || 1,
      sentAtEpochMs: at,
      offsetMs: this.lastOffsetMs,
    });
  }

  private async pushTrack(): Promise<void> {
    const s = useMusicStore.getState();
    const track = s.playlist[s.trackIndex];
    const lyric = pickLyric(track, s.lyricChoice);
    const key = track && lyric ? `${track.id}|${lyric.key}` : '';
    if (key === this.sentTrack) return;
    this.sentTrack = key;
    if (!track || !lyric) { this.send({ type: 'stop', reason: 'no-lyric' }); return; }
    const seq = ++this.trackSeq;
    const detailId = lyric.detailId ?? track.id;
    let detail: MusicTrackDetail | null = null;
    try { detail = await loadTrackDetail(detailId); } catch { /* 浮层自己再取 detail, 按同样规则算字体 */ }
    if (seq !== this.trackSeq) return;
    const msg: TrackMsg = {
      type: 'track',
      trackId: track.id,
      lyricKey: lyric.key,
      detailId,
      title: track.title,
      artist: track.artist,
      assPath: lyric.assRelativePath ?? toRel(lyric.assUrl),
      cdnTag: MUSIC_CDN_TAG,
      cdn: {
        origin: MUSIC_CF_ORIGIN,
        query: MUSIC_CF_QUERY,
        jsdelivr: `https://cdn.jsdelivr.net/gh/${GITHUB_CONFIG.USER}/HXLoLi-Music@${MUSIC_CDN_TAG}`,
      },
      fonts: detail ? blogFonts(detail) : [],
      fallbackFontUrl: this.fallbackFontUrl,
      offsetMs: readOffsetMs(),
    };
    this.send(msg);
  }
}

export const deskLyricsBridge = new DeskLyricsBridge();
