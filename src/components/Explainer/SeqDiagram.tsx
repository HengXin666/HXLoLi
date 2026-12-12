import React, { useEffect, useRef, type ReactNode } from 'react';
import './tokens.css';
import './widgets.css';

/** 一根箭头: 从第 from 条泳道到第 to 条 */
export interface SeqArrow {
    from: number;
    to: number;
    label: string;
    /** 虚线: 只在例外时才走的路 */
    dash?: boolean;
}

/** 泳道上的一个小注记框 */
export interface SeqNote {
    lane: number;
    text: string;
}

/** 一步画出的东西, 按顺序排成行 */
export interface SeqStep {
    items: (({ kind: 'arrow' } & SeqArrow) | ({ kind: 'note' } & SeqNote))[];
    /** 这一步在时间轴上的位置 (秒) */
    t?: number;
}

export interface SeqTimeline {
    /** 轴的最大值 (秒) */
    max: number;
    marks: { t: number; label: string; limit?: boolean }[];
    /** 轴右下角的灰字, 比如 "位置示意, 非实测" */
    note?: string;
}

export interface SeqDiagramProps {
    lanes: string[];
    steps: SeqStep[];
    /** 当前步, 由 Stepper 注入; 不给就全部画出 */
    step?: number;
    timeline?: SeqTimeline;
}

const W = 900;
const ROW = 40;
const TOP = 74;

/**
 * 时序图: 泳道 + 每步的箭头与注记. 已走过的步是灰的, 当前步是强调色, 没走到的淡到几乎看不见, 所以切步时版面不跳
 */
export function SeqDiagram({ lanes, steps, step, timeline }: SeqDiagramProps): ReactNode {
    const cur = step ?? steps.length - 1;
    const L = lanes.length;
    const lx = (k: number): number => 110 + (k * (W - 220)) / Math.max(1, L - 1);
    let y = TOP;
    const rows = steps.map((s, si) => {
        const first = y;
        const ys = s.items.map(() => { const v = y; y += ROW; return v; });
        y += 6;
        return { s, si, first, ys };
    });
    const H = y + 6;
    const box = useRef<HTMLDivElement>(null);
    const cs = steps[cur];
    const xs = (cs?.items ?? []).flatMap((it) => (it.kind === 'note' ? [lx(it.lane)] : [lx(it.from), lx(it.to)]));
    const center = xs.length ? (Math.min(...xs) + Math.max(...xs)) / 2 : W / 2;
    // 窄屏时图比容器宽, 切步后把当前步滚到中间
    useEffect(() => {
        const el = box.current;
        if (!el || el.scrollWidth <= el.clientWidth + 2) return;
        const k = el.scrollWidth / W;
        el.scrollTo({ left: Math.max(0, center * k - el.clientWidth / 2), behavior: 'smooth' });
    }, [cur, center]);
    const mk = (hot: boolean): string => `url(#hxe-seq-${hot ? 'hot' : 'arr'})`;

    return (
        <div className="hxe-seq">
            <div className="scroll" ref={box}>
                {timeline ? <Timeline tl={timeline} t={steps[cur]?.t ?? 0} /> : null}
                <svg viewBox={`0 0 ${W} ${H}`} role="img" aria-label="时序图">
                    <defs>
                        {['arr', 'hot'].map((id) => (
                            <marker key={id} id={`hxe-seq-${id}`} viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">
                                <path className={`marker${id === 'hot' ? ' hot' : ''}`} d="M0,1 L10,5 L0,9 z" />
                            </marker>
                        ))}
                    </defs>
                    {lanes.map((name, k) => (
                        <g key={name} className="lane">
                            <line x1={lx(k)} y1={46} x2={lx(k)} y2={H - 4} />
                            <rect x={lx(k) - 78} y={8} width={156} height={32} rx={10} />
                            <text x={lx(k)} y={29} textAnchor="middle">{name}</text>
                        </g>
                    ))}
                    {rows.map(({ s, si, first, ys }) => {
                        const state = si === cur ? 'cur' : si < cur ? 'past' : 'future';
                        const dashed = s.items.some((it) => it.kind === 'arrow' && it.dash);
                        return (
                            <g key={si} className={`it ${state}${dashed ? ' dash' : ''}`}>
                                <g className="sbadge">
                                    <circle cx={22} cy={first} r={10} />
                                    <text x={22} y={first + 4} textAnchor="middle">{si + 1}</text>
                                </g>
                                {s.items.map((it, k) => {
                                    const yy = ys[k];
                                    if (it.kind === 'note') {
                                        const x = lx(it.lane);
                                        const w = it.text.length * 7 + 22;
                                        return (
                                            <g key={k} className="note">
                                                <rect x={x - w / 2} y={yy - 12} width={w} height={24} rx={7} />
                                                <text x={x} y={yy + 4} textAnchor="middle">{it.text}</text>
                                            </g>
                                        );
                                    }
                                    const x1 = lx(it.from);
                                    const x2 = lx(it.to);
                                    const dir = x2 > x1 ? 1 : -1;
                                    return (
                                        <g key={k}>
                                            <path d={`M${x1 + dir * 4},${yy + 6} H${x2 - dir * 6}`} markerEnd={mk(state === 'cur')} style={it.dash ? { strokeDasharray: '6 5' } : undefined} />
                                            <text className="lab" x={(x1 + x2) / 2} y={yy - 2} textAnchor="middle">{it.label}</text>
                                        </g>
                                    );
                                })}
                            </g>
                        );
                    })}
                </svg>
            </div>
            <div className="swipe">← 图可左右滑动, 切步时自动跟随 →</div>
        </div>
    );
}

function Timeline({ tl, t }: { tl: SeqTimeline; t: number }): ReactNode {
    const X = (v: number): number => 30 + (v / tl.max) * 840;
    return (
        <div className="tl">
            <svg viewBox="0 0 900 58" aria-label="时间轴">
                <line className="axis" x1={30} y1={32} x2={870} y2={32} />
                {tl.marks.map((m) => (
                    <g key={m.label}>
                        <line className={m.limit ? 'limit' : 'mark'} x1={X(m.t)} y1={24} x2={X(m.t)} y2={40} />
                        <text className={m.limit ? 'lim' : ''} x={X(m.t)} y={16} textAnchor={m.t === 0 ? 'start' : 'middle'}>{m.label}</text>
                    </g>
                ))}
                {tl.note ? <text x={870} y={55} textAnchor="end">{tl.note}</text> : null}
                <circle className="now" cx={0} cy={32} r={7} style={{ transform: `translateX(${X(t)}px)` }} />
            </svg>
        </div>
    );
}
