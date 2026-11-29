import React, { useCallback, useMemo, useState } from 'react';

import {
    type EcosystemEdge,
    type EdgeKind,
    edgeKinds,
    edges,
    projectById,
    projects,
} from '@site/data/ecosystem';

import { type Layout, layoutDag } from './depLayout';
import styles from './graph.module.css';

type Props = {
    selectedId: string | null;
    onSelect: (id: string) => void;
};

/** 节点里的仓库名用 12px 等宽字; 按字符数估宽度, 布局不用量 DOM, 服务端和浏览器算出同样的位置. */
const CHAR_W = 7.4;
const NODE_PAD_X = 10;
const NODE_H = 24;

const edgeKey = (e: EcosystemEdge) => `${e.from}>${e.to}>${e.kind}`;

const KIND_ORDER = Object.keys(edgeKinds) as EdgeKind[];

/** 与 out 方向搭配的动词: "HXLoLi 依赖 HX-CDN-Forge" */
const OUT_VERB: Record<EdgeKind, string> = {
    depends: '依赖',
    submodule: '子模块',
    workflow: '工作流',
    data: '数据',
    fork: '派生',
};

const connectedIds = new Set(edges.flatMap((e) => [e.from, e.to]));
const graphNodes = projects.filter((p) => connectedIds.has(p.id));
const isolated = projects
    .filter((p) => !connectedIds.has(p.id))
    .sort((a, b) => a.name.localeCompare(b.name, 'en'));

let cached: Layout | null = null;
function getLayout (): Layout {
    if (!cached) {
        cached = layoutDag(
            {
                nodes: graphNodes.map((p) => ({ id: p.id, width: Math.ceil(p.name.length * CHAR_W + NODE_PAD_X * 2) })),
                edges: edges.map((e) => ({ id: edgeKey(e), from: e.from, to: e.to })),
            },
            { nodeHeight: NODE_H, columnGap: 76, rowGap: 10, dummyGap: 8, padding: 8, componentGap: 28 },
        );
    }
    return cached;
}

/** 图例里的一小段线, 与图上同一套 data-kind 样式 */
function LegendLine ({ kind, inferred }: { kind: EdgeKind; inferred?: boolean }): React.ReactElement {
    return (
        <svg width="28" height="8" viewBox="0 0 28 8" aria-hidden="true" className={styles.legendSwatch}>
            <line x1="1" y1="4" x2="27" y2="4" className={styles.edge} data-kind={kind} data-inferred={inferred || undefined} />
        </svg>
    );
}

/**
 * 仓库依赖图: 全部有依赖关系的仓库画成一张分层有向图, 没有依赖的仓库列在图下.
 * 方向从左到右, 箭头从使用方指向被用到的仓库, 被依赖的底层库在最右列; 位置由 depLayout.ts 的 layoutDag 确定性算出, 只算一次.
 * 线型区分连线种类 (依赖 / 子模块 / 工作流 / 数据 / 推断), 颜色只用站点中性色, 主色只在悬停与选中时出现.
 * 悬停或 Tab 聚焦一个仓库, 它的直接入边、出边和相邻仓库保持, 其余变淡; 点击或回车打开 ProjectDetail.
 * 决策记录: .agents/notes/implemented/feature/2026-11-29-home-dependency-graph.md
 */
export default function EcosystemGraph ({ selectedId, onSelect }: Props): React.ReactElement {
    const layout = useMemo(getLayout, []);
    const [hoverId, setHoverId] = useState<string | null>(null);
    const activeId = hoverId ?? selectedId;

    const near = useMemo(() => {
        if (!activeId) return null;
        const ids = new Set<string>([activeId]);
        const keys = new Set<string>();
        for (const e of edges) {
            if (e.from === activeId || e.to === activeId) {
                ids.add(e.from);
                ids.add(e.to);
                keys.add(edgeKey(e));
            }
        }
        return { ids, keys };
    }, [activeId]);

    // Tab 顺序跟着画面走: 从左到右一列一列, 列内从上到下
    const tabNodes = useMemo(() => [...layout.nodes].sort((a, b) => (a.layer - b.layer) || (a.y - b.y)), [layout]);
    const edgeByKey = useMemo(() => new Map(edges.map((e) => [edgeKey(e), e])), []);
    // 点亮的边最后画, 压在其它线上面
    const orderedEdges = useMemo(() => {
        if (!near) return layout.edges;
        return [...layout.edges].sort((a, b) => Number(near.keys.has(a.id)) - Number(near.keys.has(b.id)));
    }, [layout, near]);

    const leave = useCallback((id: string) => setHoverId((cur) => (cur === id ? null : cur)), []);

    const active = activeId ? projectById[activeId] : undefined;
    const activeOut = activeId ? edges.filter((e) => e.from === activeId) : [];
    const activeIn = activeId ? edges.filter((e) => e.to === activeId) : [];

    const nodeState = (id: string): 'on' | 'near' | 'dim' | undefined => {
        if (!near) return undefined;
        if (id === activeId) return 'on';
        return near.ids.has(id) ? 'near' : 'dim';
    };

    return (
        <div className={styles.graph}>
            <div className={styles.legend}>
                <span>箭头从使用方指向被用到的仓库, 被依赖的放在右边</span>
                <ul>
                    {KIND_ORDER.filter((k) => k !== 'fork').map((k) => (
                        <li key={k}>
                            <LegendLine kind={k} />
                            {edgeKinds[k].label}
                        </li>
                    ))}
                    <li>
                        <LegendLine kind="fork" inferred />
                        推断
                    </li>
                </ul>
            </div>

            <p className={styles.status} aria-live="polite">
                {active ? (
                    <>
                        <strong>{active.name}</strong>
                        {activeOut.length > 0 && (
                            <span>用到: {activeOut.map((e) => `${projectById[e.to]?.name} (${OUT_VERB[e.kind]}${e.inferred ? ', 推断' : ''})`).join(', ')}</span>
                        )}
                        {activeIn.length > 0 && (
                            <span>被用到: {activeIn.map((e) => `${projectById[e.from]?.name} (${OUT_VERB[e.kind]}${e.inferred ? ', 推断' : ''})`).join(', ')}</span>
                        )}
                        {activeOut.length + activeIn.length === 0 && <span>没有发现与其它仓库的依赖</span>}
                    </>
                ) : (
                    <span>悬停或 Tab 聚焦一个仓库只看它的直接连线; 点击看每条连线的依据文件.</span>
                )}
            </p>

            <div className={styles.canvas}>
                <svg
                    className={styles.svg}
                    width={layout.width}
                    height={layout.height}
                    viewBox={`0 0 ${layout.width} ${layout.height}`}
                    role="group"
                    aria-label={`仓库依赖图, ${graphNodes.length} 个仓库, ${edges.length} 条连线`}
                    data-active={activeId ? 'true' : undefined}
                >
                    <defs>
                        <marker id="hxdep-arrow" viewBox="0 0 8 8" refX="7.5" refY="4" markerWidth="7" markerHeight="7" orient="auto-start-reverse" markerUnits="userSpaceOnUse">
                            <path d="M0,0.8 L7.5,4 L0,7.2 z" className={styles.arrowHead} />
                        </marker>
                        <marker id="hxdep-arrow-hot" viewBox="0 0 8 8" refX="7.5" refY="4" markerWidth="8" markerHeight="8" orient="auto-start-reverse" markerUnits="userSpaceOnUse">
                            <path d="M0,0.8 L7.5,4 L0,7.2 z" className={styles.arrowHeadHot} />
                        </marker>
                    </defs>
                    <g>
                        {orderedEdges.map((le) => {
                            const e = edgeByKey.get(le.id)!;
                            const hot = near?.keys.has(le.id);
                            return (
                                <path
                                    key={le.id}
                                    d={le.d}
                                    className={styles.edge}
                                    data-kind={e.kind}
                                    data-inferred={e.inferred || undefined}
                                    data-state={near ? (hot ? 'hot' : 'dim') : undefined}
                                    markerEnd={hot ? 'url(#hxdep-arrow-hot)' : 'url(#hxdep-arrow)'}
                                />
                            );
                        })}
                    </g>
                    <g>
                        {tabNodes.map((n) => {
                            const p = projectById[n.id];
                            const outs = edges.filter((e) => e.from === n.id).length;
                            const ins = edges.filter((e) => e.to === n.id).length;
                            return (
                                <g
                                    key={n.id}
                                    className={styles.node}
                                    transform={`translate(${n.x},${n.y})`}
                                    tabIndex={0}
                                    role="button"
                                    aria-label={`${p.name}: 用到 ${outs} 个仓库, 被 ${ins} 个仓库用到`}
                                    aria-pressed={selectedId === n.id}
                                    data-state={nodeState(n.id)}
                                    onMouseEnter={() => setHoverId(n.id)}
                                    onMouseLeave={() => leave(n.id)}
                                    onFocus={() => setHoverId(n.id)}
                                    onBlur={() => leave(n.id)}
                                    onClick={() => onSelect(n.id)}
                                    onKeyDown={(ev) => {
                                        if (ev.key === 'Enter' || ev.key === ' ') {
                                            ev.preventDefault();
                                            onSelect(n.id);
                                        }
                                    }}
                                >
                                    <rect width={n.width} height={n.height} rx="4" />
                                    <text x={NODE_PAD_X} y={n.height / 2} dominantBaseline="central">{p.name}</text>
                                </g>
                            );
                        })}
                    </g>
                </svg>
            </div>

            {isolated.length > 0 && (
                <section className={styles.isolated} aria-labelledby="hxdep-isolated">
                    <h3 id="hxdep-isolated">没有发现依赖关系的仓库 ({isolated.length})</h3>
                    <ul>
                        {isolated.map((p) => (
                            <li key={p.id}>
                                <button
                                    type="button"
                                    className={styles.chip}
                                    aria-pressed={selectedId === p.id}
                                    onClick={() => onSelect(p.id)}
                                >
                                    {p.name}
                                </button>
                            </li>
                        ))}
                    </ul>
                </section>
            )}
        </div>
    );
}
