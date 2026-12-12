import React, { useState, type ReactNode } from 'react';
import './tokens.css';

export interface RecallItem {
    /** 问题 */
    q: ReactNode;
    /** 答案, 可带 <Src /> */
    a: ReactNode;
}

export interface RecallProps {
    items: RecallItem[];
    /** 未展开时右侧的提示 */
    hint?: string;
}

function Chevron(): ReactNode {
    return (
        <svg className="chev" viewBox="0 0 16 16" fill="none" stroke="currentColor" strokeWidth="1.6" aria-hidden>
            <path d="M4 6l4 4 4-4" strokeLinecap="round" strokeLinejoin="round" />
        </svg>
    );
}

/** 自测题: 每题一张卡, 先想再点开. 展开用 grid-rows 过渡, 不抖 */
export function Recall({ items, hint = '先想, 再点开' }: RecallProps): ReactNode {
    const [open, setOpen] = useState<Record<number, boolean>>({});
    return (
        <div className="hxe hxe-recall">
            {items.map((it, i) => {
                const on = !!open[i];
                const id = `hxe-recall-${i}`;
                return (
                    <div key={i} className={`item${on ? ' open' : ''}`}>
                        <button
                            type="button"
                            className="qrow"
                            aria-expanded={on}
                            aria-controls={id}
                            onClick={() => setOpen((o) => ({ ...o, [i]: !o[i] }))}
                        >
                            <span className="num">{i + 1}</span>
                            <span className="qt">{it.q}</span>
                            {on ? null : <span className="hint">{hint}</span>}
                            <Chevron />
                        </button>
                        <div className="ans" id={id} role="region" aria-hidden={!on}>
                            <div><div className="ans-in">{it.a}</div></div>
                        </div>
                    </div>
                );
            })}
        </div>
    );
}
