/** 播放器面板里的「桌面歌词」开关, 以及让桥随播放器按钮常驻的 hook */
import useBaseUrl from '@docusaurus/useBaseUrl';
import { deskLyricsBridge, type DeskLyricsSnapshot } from '@site/src/utils/music/deskLyricsBridge';
import React, { useEffect, useSyncExternalStore } from 'react';
import styles from './MusicPlayerBar.module.css';

const SERVER_SNAPSHOT: DeskLyricsSnapshot = { enabled: false, link: 'off', overlay: '' };

const OVERLAY_TEXT: Record<string, string> = {
  idle: '空闲',
  loading: '正在加载歌词',
  playing: '播放中',
  paused: '已暂停',
  hidden: '固定的显示器不在, 已隐藏',
  error: '加载失败',
};

/** 在常驻的播放器按钮里调用: 开关打开时连接本机浮层 */
export function useDeskLyricsBridge(): void {
  const fallbackFontUrl = useBaseUrl('/music/ass-worker/default.woff2', { absolute: true });
  useEffect(() => {
    // useBaseUrl 的 absolute 用站点配置的 url; 本地开发时换成当前 origin
    const url = new URL(new URL(fallbackFontUrl).pathname, window.location.origin).href;
    return deskLyricsBridge.mount(url);
  }, [fallbackFontUrl]);
}

/**
 * 开关与连接状态; 浮层没运行时只提示, 不报错
 * .agents/notes/implemented/feature/2026-12-12-music-desk-lyrics-bridge.md
 */
export function DeskLyricsToggle(): React.ReactElement {
  const snap = useSyncExternalStore(deskLyricsBridge.subscribe, deskLyricsBridge.getSnapshot, () => SERVER_SNAPSHOT);
  let title: string;
  let suffix = '';
  switch (snap.link) {
    case 'off':
      title = '在桌面上显示歌词 (需要本机运行 hx-desk-lyrics)';
      break;
    case 'waiting':
      title = '桌面歌词: 由正在放音乐的标签页连接';
      break;
    case 'connecting':
      title = '桌面歌词: 正在连接';
      break;
    case 'connected':
      title = `桌面歌词: 已连接${snap.overlay ? `, ${OVERLAY_TEXT[snap.overlay] ?? snap.overlay}` : ''}; 点击关闭`;
      break;
    case 'offline':
      title = '桌面歌词: 本机没有运行 hx-desk-lyrics, 启动后自动连上; 点击关闭';
      suffix = ' ·未连接';
      break;
    case 'denied':
      title = '桌面歌词: 浏览器拒绝了访问本机网络, 请在地址栏左侧的网站设置里允许后刷新';
      suffix = ' ·无权限';
      break;
  }
  return (
    <button
      type="button"
      className={styles.tagBtn}
      data-on={snap.enabled || undefined}
      onClick={() => deskLyricsBridge.setEnabled(!snap.enabled)}
      title={title}
      aria-pressed={snap.enabled}
    >
      桌面歌词{snap.enabled ? suffix : ''}
    </button>
  );
}
