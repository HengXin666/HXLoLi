// 歌词置顶窗: Document Picture-in-Picture 窗口的开关, 样式复制, 跨标签页只留一个
import { useCallback, useEffect, useRef, useState } from 'react';

interface DocumentPictureInPicture {
  requestWindow(options?: { width?: number; height?: number; disallowReturnToOpener?: boolean }): Promise<Window>;
}

type PipCloseReason = 'user' | 'owner-unload';

type PipMessage =
  | { type: 'PIP_OPENED'; tabId: string }
  | { type: 'PIP_CLOSED'; tabId: string; reason: PipCloseReason };

const CHANNEL_NAME = 'hxloli-lyrics-pip';
/** 置顶窗文档标题 */
export const PIP_TITLE = 'HXLoLi 歌词置顶';

function pipApi(): DocumentPictureInPicture | null {
  if (typeof window === 'undefined') return null;
  return (window as unknown as { documentPictureInPicture?: DocumentPictureInPicture }).documentPictureInPicture ?? null;
}

/** 把主页面的样式表和 html 上的主题属性搬进置顶窗, CSS Modules 和 --hx-* 令牌才能生效 */
function copyStyles(target: Window): void {
  const doc = target.document;
  for (const sheet of Array.from(document.styleSheets)) {
    try {
      const style = doc.createElement('style');
      style.textContent = Array.from(sheet.cssRules).map((r) => r.cssText).join('\n');
      doc.head.appendChild(style);
    } catch {
      // 跨域样式表读不到 cssRules, 改用 link 引用
      if (!sheet.href) continue;
      const link = doc.createElement('link');
      link.rel = 'stylesheet';
      link.href = sheet.href;
      doc.head.appendChild(link);
    }
  }
  for (const attr of Array.from(document.documentElement.attributes)) {
    doc.documentElement.setAttribute(attr.name, attr.value);
  }
  // 置顶窗是不透明的系统窗口, 网页无法让它透明; 只能做到与歌词同色的纯黑, 缩放时也不闪白底
  doc.documentElement.style.background = '#000';
  doc.documentElement.style.colorScheme = 'dark';
  doc.body.style.margin = '0';
  doc.body.style.background = '#000';
  doc.body.style.overflow = 'hidden';
  // 固定标题: 窗口管理器规则 (如 KWin 保持在上层) 可以按它匹配
  doc.title = PIP_TITLE;
}

export interface LyricsPip {
  /** 浏览器支持 Document PiP; 挂载后才判断, 避免水合不一致 */
  supported: boolean;
  /** 本标签页打开的置顶窗 */
  pipWindow: Window | null;
  /** 别的标签页的置顶窗随其关闭而关闭, 可一键在这里重开 */
  restorable: boolean;
  /** 只能在用户点击里调用 */
  open: (size: { w: number; h: number }) => Promise<void>;
  close: () => void;
}

/**
 * 本标签页的歌词置顶窗; 经 BroadcastChannel 保证全站只有一个
 * .agents/notes/implemented/feature/2026-12-12-music-lyrics-pip.md
 */
export function useLyricsPip(): LyricsPip {
  const [supported, setSupported] = useState(false);
  const [pipWindow, setPipWindow] = useState<Window | null>(null);
  const [restorable, setRestorable] = useState(false);
  const channelRef = useRef<BroadcastChannel | null>(null);
  const tabIdRef = useRef('');
  const pipRef = useRef<Window | null>(null);
  const ownerUnloadingRef = useRef(false);

  const post = useCallback((msg: PipMessage) => {
    try { channelRef.current?.postMessage(msg); } catch {}
  }, []);

  useEffect(() => {
    setSupported(pipApi() !== null);
    tabIdRef.current = `pip_${Date.now()}_${Math.random().toString(36).slice(2, 8)}`;
    if (typeof BroadcastChannel === 'undefined') return;
    const channel = new BroadcastChannel(CHANNEL_NAME);
    channelRef.current = channel;
    channel.onmessage = (e: MessageEvent<PipMessage>) => {
      const msg = e.data;
      if (!msg || msg.tabId === tabIdRef.current) return;
      if (msg.type === 'PIP_OPENED') {
        setRestorable(false);
        // 全站只留一个: 别处开了新的, 关掉自己的
        pipRef.current?.close();
      } else {
        setRestorable(msg.reason === 'owner-unload');
      }
    };
    // 主人标签页关闭时置顶窗也会被浏览器关掉, 先告诉其余标签页
    const onUnload = () => {
      if (!pipRef.current || ownerUnloadingRef.current) return;
      ownerUnloadingRef.current = true;
      post({ type: 'PIP_CLOSED', tabId: tabIdRef.current, reason: 'owner-unload' });
    };
    window.addEventListener('beforeunload', onUnload);
    window.addEventListener('pagehide', onUnload);
    return () => {
      window.removeEventListener('beforeunload', onUnload);
      window.removeEventListener('pagehide', onUnload);
      pipRef.current?.close();
      channel.close();
      channelRef.current = null;
    };
  }, [post]);

  const open = useCallback(async (size: { w: number; h: number }) => {
    const api = pipApi();
    if (!api || pipRef.current) return;
    // 不要标题栏上的「返回标签页」按钮: 控制条里已有回到悬浮窗
    const win = await api.requestWindow({ width: Math.round(size.w), height: Math.round(size.h), disallowReturnToOpener: true });
    copyStyles(win);
    win.addEventListener('pagehide', () => {
      if (pipRef.current !== win) return;
      pipRef.current = null;
      setPipWindow(null);
      if (!ownerUnloadingRef.current) post({ type: 'PIP_CLOSED', tabId: tabIdRef.current, reason: 'user' });
    });
    pipRef.current = win;
    setPipWindow(win);
    setRestorable(false);
    post({ type: 'PIP_OPENED', tabId: tabIdRef.current });
  }, [post]);

  const close = useCallback(() => { pipRef.current?.close(); }, []);

  return { supported, pipWindow, restorable, open, close };
}
