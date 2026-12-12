import React, { cloneElement, isValidElement, useCallback, useEffect, useState, type KeyboardEvent, type ReactElement, type ReactNode } from 'react';
import './tokens.css';
import './widgets.css';
import { Srcs, Unsure } from './Prose';

export interface Step {
    /** 这一步的标题 */
    title: ReactNode;
    /** 讲解, 一两句 */
    body?: ReactNode;
    /** 这一步自己的图 (没有 stage 时用) */
    visual?: ReactNode;
    /** 等宽代码框, 放帧或命令 */
    code?: string;
    /** 出处 "path:line" */
    src?: string[];
    /** 这一步有拿不准的地方, 标题后加 [不确定] */
    unsure?: boolean;
}

export interface StepperProps {
    /** 卡片标题 */
    title?: ReactNode;
    steps: Step[];
    /**
     * 所有步共用的一张图. 会被注入 step={当前下标}, 比如 stage={<SeqDiagram ... />}.
     * 不给就用每步的 visual
     */
    stage?: ReactElement<{ step?: number }>;
    /** 自动播放每步停留毫秒 */
    interval?: number;
    /** 起始步 */
    start?: number;
    /** 每步 src 的仓库根, 见 Src */
    repo?: string;
}

function Icon({ d }: { d: string }): ReactNode {
    return (
        <svg viewBox="0 0 16 16" fill="none" stroke="currentColor" strokeWidth="1.7" strokeLinecap="round" strokeLinejoin="round" aria-hidden>
            <path d={d} />
        </svg>
    );
}
const PREV = 'M10 3.5L5.5 8l4.5 4.5';
const NEXT = 'M6 3.5L10.5 8 6 12.5';
const PLAY = 'M5 3.5v9l7-4.5z';
const PAUSE = 'M5.5 3.5v9M10.5 3.5v9';

/**
 * 逐步看: 进度条 (可点), 图位, 讲解, 上一步 / 播放 / 下一步.
 * 键盘: 卡片获得焦点后 ← → 切步, 空格 播放或暂停
 */
export function Stepper({ title, steps, stage, interval = 2800, start = 0, repo }: StepperProps): ReactNode {
    const n = steps.length;
    const [i, setI] = useState(Math.min(Math.max(0, start), n - 1));
    const [playing, setPlaying] = useState(false);
    const go = useCallback((k: number) => setI(Math.max(0, Math.min(n - 1, k))), [n]);

    useEffect(() => {
        if (!playing) return undefined;
        if (i >= n - 1) {
            setPlaying(false);
            return undefined;
        }
        const t = setTimeout(() => setI((x) => Math.min(n - 1, x + 1)), interval);
        return () => clearTimeout(t);
    }, [playing, i, n, interval]);

    const togglePlay = (): void => {
        if (playing) {
            setPlaying(false);
            return;
        }
        if (i >= n - 1) setI(0);
        setPlaying(true);
    };
    const onKey = (e: KeyboardEvent<HTMLDivElement>): void => {
        if (e.key === 'ArrowRight') { e.preventDefault(); setPlaying(false); go(i + 1); }
        else if (e.key === 'ArrowLeft') { e.preventDefault(); setPlaying(false); go(i - 1); }
        else if (e.key === ' ' && e.target === e.currentTarget) { e.preventDefault(); togglePlay(); }
    };

    const s = steps[i];
    const visual = stage && isValidElement(stage) ? cloneElement(stage, { step: i }) : s.visual;

    return (
        <div className="hxe hxe-card hxe-stepper" tabIndex={0} onKeyDown={onKey} role="group" aria-roledescription="逐步演示" aria-label={typeof title === 'string' ? title : '逐步演示'}>
            <div className="shead">
                {title ? <span className="stitle">{title}</span> : <span className="stitle" />}
                <span className="count">{i + 1} / {n}</span>
            </div>
            <div className="sprog">
                {steps.map((_, k) => (
                    <button
                        key={k}
                        type="button"
                        className={k === i ? 'on' : k < i ? 'done' : ''}
                        aria-label={`第 ${k + 1} 步`}
                        aria-current={k === i ? 'step' : undefined}
                        onClick={() => { setPlaying(false); go(k); }}
                    />
                ))}
            </div>
            {visual ? <div className="stage">{visual}</div> : null}
            <div className="narr" aria-live="polite">
                <div className="narr-in" key={i}>
                    <div className="ntitle">
                        <span className="no">{i + 1}</span>
                        <span>{s.title}</span>
                        {s.unsure ? <Unsure /> : null}
                    </div>
                    {s.body ? <div className="nbody">{s.body}</div> : null}
                    {s.code ? <pre className="frame">{s.code}</pre> : null}
                    {s.src && s.src.length ? <div className="srcs"><Srcs list={s.src} repo={repo} /></div> : null}
                </div>
            </div>
            <div className="ctl">
                <button type="button" className="hxe-btn icon" onClick={() => { setPlaying(false); go(i - 1); }} disabled={i === 0} aria-label="上一步">
                    <Icon d={PREV} />
                </button>
                <button type="button" className="hxe-btn primary" onClick={() => { setPlaying(false); go(i + 1); }} disabled={i === n - 1}>
                    下一步 <Icon d={NEXT} />
                </button>
                <button type="button" className="hxe-btn ghost" onClick={togglePlay} aria-pressed={playing}>
                    <Icon d={playing ? PAUSE : PLAY} />{playing ? '暂停' : '自动播放'}
                </button>
                <span className="kbd"><kbd>←</kbd> <kbd>→</kbd> 切步</span>
            </div>
        </div>
    );
}
