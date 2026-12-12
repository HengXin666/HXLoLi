import React, { useState, type ReactNode } from 'react';
import './tokens.css';

export interface HookProps {
    /** 可选小标签 (灰色小字), 默认不显示 */
    eyebrow?: ReactNode;
    /** 场景: 读者熟悉的需要或痛点, 一两句. 不要和 chips 重复列同一串东西 */
    scene: ReactNode;
    /** 场景里散落的几样东西, 排成一行. 可以是字, 也可以是 <App n="wechat">微信</App> 带图标 */
    chips?: ReactNode[];
    /** 留给读者想的问题 */
    question: ReactNode;
    /** 可选: 点开才看的答案 */
    answer?: ReactNode;
    /** 揭晓按钮的文字 */
    revealLabel?: string;
    /** 引出定位的一句, 放在卡底 */
    lead?: ReactNode;
}

/**
 * 开头的思考环节: 熟悉的场景 → 一个问题 (可揭晓答案) → 引出定位的一句.
 * 没有头图位: 配图不回答任何问题, 删掉不丢信息 (见 CATALOG.md 的 "图的删除测试")
 */
export function Hook({
    eyebrow, scene, chips, question, answer, revealLabel = '想好了, 看看答案', lead,
}: HookProps): ReactNode {
    const [shown, setShown] = useState(false);
    return (
        <section className="hxe hxe-card hxe-hook">
            <div className="body">
                {eyebrow ? <div className="hxe-eyebrow">{eyebrow}</div> : null}
                <div className="scene">{scene}</div>
                {chips && chips.length ? (
                    <div className="chips">{chips.map((c, i) => <span key={i}>{c}</span>)}</div>
                ) : null}
                <div className="q">{question}</div>
                {answer ? (
                    shown ? (
                        <div className="answer" aria-live="polite">{answer}</div>
                    ) : (
                        <div className="reveal">
                            <button type="button" className="hxe-btn" onClick={() => setShown(true)}>{revealLabel}</button>
                        </div>
                    )
                ) : null}
                {lead ? <div className="lead">{lead}</div> : null}
            </div>
        </section>
    );
}
