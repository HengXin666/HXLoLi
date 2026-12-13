import React, { useState, type ReactNode } from 'react';
import PptHtmlViewer from '@site/src/components/PptHtmlViewer';
import './tokens.css';
import './widgets.css';

/** 起播时间: 秒数, 或 "m:ss" / "h:mm:ss" */
function toSeconds(t?: number | string): number {
    if (typeof t === 'number') return Math.max(0, Math.floor(t));
    if (!t) return 0;
    return t.split(':').reduce((acc, part) => acc * 60 + (Number(part) || 0), 0);
}

function clock(sec: number): string {
    const pad = (n: number) => String(n).padStart(2, '0');
    const h = Math.floor(sec / 3600);
    const m = Math.floor((sec % 3600) / 60);
    return h ? `${h}:${pad(m)}:${pad(sec % 60)}` : `${m}:${pad(sec % 60)}`;
}

export interface VideoProps {
    /** B 站 BV 号, 和 yt 二选一 */
    bv?: string;
    /** YouTube 视频 id, 和 bv 二选一 */
    yt?: string;
    /** 从第几秒播, 也可写 "1:23" */
    t?: number | string;
    /** 图题: 这段视频回答什么问题 */
    title: ReactNode;
    /** 为什么看比读好, 以及出处 */
    caption: ReactNode;
}

/** 视频: 先显示播放按钮, 点了才加载 B 站 / YouTube 的播放器, 不点不向第三方发请求 */
export function Video({ bv, yt, t, title, caption }: VideoProps): ReactNode {
    const [on, setOn] = useState(false);
    const sec = toSeconds(t);
    const site = bv ? 'B 站' : 'YouTube';
    const embed = bv
        ? `https://player.bilibili.com/player.html?bvid=${bv}&page=1&autoplay=1&danmaku=0&high_quality=1${sec ? `&t=${sec}` : ''}`
        : `https://www.youtube-nocookie.com/embed/${yt}?autoplay=1&rel=0${sec ? `&start=${sec}` : ''}`;
    const page = bv
        ? `https://www.bilibili.com/video/${bv}/${sec ? `?t=${sec}` : ''}`
        : `https://www.youtube.com/watch?v=${yt}${sec ? `&t=${sec}s` : ''}`;
    return (
        <figure className="hxe hxe-card hxe-diagram hxe-video">
            <div className="dhead">
                <span className="dtitle">{title}</span>
                <a className="dsub" href={page} target="_blank" rel="noreferrer">在{site}打开</a>
            </div>
            <div className="frame">
                {on ? (
                    <iframe
                        src={embed}
                        title={typeof title === 'string' ? title : `${site}视频`}
                        loading="lazy"
                        allow="autoplay; encrypted-media; fullscreen; picture-in-picture"
                        allowFullScreen
                        referrerPolicy="strict-origin-when-cross-origin"
                    />
                ) : (
                    <button type="button" className="poster" onClick={() => setOn(true)}>
                        <span className="play" aria-hidden>▶</span>
                        <span>{sec ? `从 ${clock(sec)} 播放` : '播放'}</span>
                        <span className="note">点了才加载{site}的播放器</span>
                    </button>
                )}
            </div>
            <figcaption className="dcap">{caption}</figcaption>
        </figure>
    );
}

export interface HtmlDemoProps {
    /** 同目录的 ./名字.html */
    src: string;
    /** 这个演示让读者摸到什么 */
    title: string;
    /** 怎么玩, 以及数据出处 */
    caption?: ReactNode;
}

/** 可交互的 HTML 演示: 用站点的 PptHtmlViewer (预览, 弹窗, 全屏, 新标签页打开), 下面一行说明. 它自带边框, 外面不再套卡 */
export function HtmlDemo({ src, title, caption }: HtmlDemoProps): ReactNode {
    return (
        <figure className="hxe hxe-diagram hxe-htmldemo">
            <PptHtmlViewer src={src} title={title} width="100%" />
            {caption ? <figcaption className="dcap">{caption}</figcaption> : null}
        </figure>
    );
}
