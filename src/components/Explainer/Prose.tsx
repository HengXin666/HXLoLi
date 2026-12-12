import React, { type ReactNode } from 'react';
import './tokens.css';

/**
 * 文字类小件: 出处, 不确定标记, 节首结论, 节末折叠细节, 图位.
 * 样式与令牌在 tokens.css (令牌取自 HX-UI 2, 强调色用博客粉). 详见 CATALOG.md
 */

export interface SrcProps {
    /** "path:line" 或 "path" */
    s: string;
    /** 固定提交的 blob 根 URL, 以 / 结尾, 如 https://github.com/o/r/blob/<sha>/. 不给就只显示文字, 不链 */
    repo?: string;
}

/**
 * 出处小标签, 显示文件名:行号, 给了 repo 才链到固定提交.
 * .agents/notes/implemented/feature/2026-12-12-explainer-component-kit.md
 */
export function Src({ s, repo }: SrcProps): ReactNode {
    const [p, l] = s.split(':');
    const text = `${p.split('/').pop()}${l ? `:${l}` : ''}`;
    if (!repo) return <span className="hxe-src" title={s}>{text}</span>;
    return (
        <a className="hxe-src" href={repo + p + (l ? `#L${l}` : '')} title={s} target="_blank" rel="noreferrer">
            {text}
        </a>
    );
}

/** 一组出处 */
export function Srcs({ list, repo }: { list?: string[]; repo?: string }): ReactNode {
    if (!list || list.length === 0) return null;
    return <>{list.map((s) => <Src key={s} s={s} repo={repo} />)}</>;
}

/** [不确定] 标记, 可改文字 */
export function Unsure({ children = '不确定' }: { children?: ReactNode }): ReactNode {
    return <span className="hxe-unsure">{children}</span>;
}

export interface TakeawayProps {
    children: ReactNode;
    /** 左侧小标签, 默认 "结论" */
    label?: ReactNode;
}

/** 节首一句结论: 只看这一句也能往下翻 */
export function Takeaway({ children, label = '结论' }: TakeawayProps): ReactNode {
    return (
        <div className="hxe hxe-takeaway">
            <span className="tag">{label}</span>
            <div className="txt">{children}</div>
        </div>
    );
}

export interface FoldProps {
    /** 折叠条上的标题 */
    title: ReactNode;
    /** 标题右侧的灰字, 比如 "4 条" */
    meta?: ReactNode;
    /** 默认展开 */
    open?: boolean;
    children: ReactNode;
}

/** 节末的细节折叠. MDX 里子内容前后空一行, 才会按 Markdown 解析 */
export function Fold({ title, meta, open, children }: FoldProps): ReactNode {
    return (
        <details className="hxe hxe-fold" open={open}>
            <summary>{title}{meta ? <span className="meta">{meta}</span> : null}</summary>
            <div className="fold-body">{children}</div>
        </details>
    );
}

export interface DiagramSlotProps {
    /** 图上方的标题 */
    title?: ReactNode;
    /** 标题右侧一句怎么看 */
    hint?: ReactNode;
    /** 图下方的说明与出处 */
    caption?: ReactNode;
    /** 直接给一张图片 (require('./x.svg').default 等) 时用 */
    src?: string;
    alt?: string;
    /** 或者放任意组件 (交互图, drawio 嵌入) */
    children?: ReactNode;
}

/** 图位: 统一的外框, 标题和说明. 里面放图片或任何图组件 */
export function DiagramSlot({ title, hint, caption, src, alt, children }: DiagramSlotProps): ReactNode {
    return (
        <figure className="hxe hxe-card hxe-diagram">
            {title || hint ? (
                <div className="dhead">
                    {title ? <span className="dtitle">{title}</span> : null}
                    {hint ? <span className="dsub">{hint}</span> : null}
                </div>
            ) : null}
            {src ? <img className="dimg" src={src} alt={alt ?? ''} loading="lazy" /> : null}
            {children}
            {caption ? <figcaption className="dcap">{caption}</figcaption> : null}
        </figure>
    );
}
