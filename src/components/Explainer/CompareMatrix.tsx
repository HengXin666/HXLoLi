import React, { type ReactNode } from 'react';
import './tokens.css';
import './widgets.css';

/** 单元格: 直接给内容, 或带语气 { v, tone } */
export type Cell = ReactNode | { v: ReactNode; tone?: 'good' | 'bad' | 'none' };

export interface MatrixRow {
    /** 行名: 熟悉的东西, 或要干的事 */
    label: ReactNode;
    cells: Cell[];
    /** 本文主角这一行, 整行高亮 */
    subject?: boolean;
}

export interface CompareMatrixProps {
    /** 列名 (设计轴), 不含行名那一列 */
    columns: ReactNode[];
    rows: MatrixRow[];
    /** 左上角那格 */
    corner?: ReactNode;
    /** 高亮某一列 (下标从 0 起, 不含行名列), 主角在列上时用 */
    highlightCol?: number;
    /** 表下一行说明与出处 */
    caption?: ReactNode;
}

function isToned(c: Cell): c is { v: ReactNode; tone?: 'good' | 'bad' | 'none' } {
    return typeof c === 'object' && c !== null && !React.isValidElement(c) && 'v' in (c as object);
}
function cellOf(c: Cell): { v: ReactNode; cls: string } {
    if (isToned(c)) return { v: c.v, cls: c.tone ?? '' };
    if (c === '—' || c === '-' || c == null) return { v: '—', cls: 'none' };
    return { v: c, cls: '' };
}

/**
 * 对比矩阵. 宽屏是表: 首列 (行名, 可带 <App> 图标) 横滑时钉住, 行间只有细分隔线, 不加斑马纹;
 * 窄屏 (≤720px) 换成一行一张卡, 列名变成卡里的小标签, 不用左右滑.
 * 单元格写 "—" 表示没比较, 显示成淡色
 */
export function CompareMatrix({ columns, rows, corner = '', highlightCol, caption }: CompareMatrixProps): ReactNode {
    const hl = (k: number): string => (k === highlightCol ? ' hl' : '');
    return (
        <div className="hxe hxe-card hxe-matrix">
            <div className="twrap">
                <table>
                    <thead>
                        <tr>
                            <th>{corner}</th>
                            {columns.map((c, k) => <th key={k} className={hl(k).trim()}>{c}</th>)}
                        </tr>
                    </thead>
                    <tbody>
                        {rows.map((r, i) => (
                            <tr key={i} className={r.subject ? 'subject' : undefined}>
                                <th scope="row">{r.label}</th>
                                {r.cells.map((c, k) => {
                                    const { v, cls } = cellOf(c);
                                    return <td key={k} className={(cls + hl(k)).trim() || undefined}>{v}</td>;
                                })}
                            </tr>
                        ))}
                    </tbody>
                </table>
            </div>
            <div className="cards">
                {rows.map((r, i) => (
                    <div key={i} className={`mc${r.subject ? ' subject' : ''}`}>
                        <h5>{r.label}</h5>
                        <dl>
                            {r.cells.map((c, k) => {
                                const { v, cls } = cellOf(c);
                                if (cls === 'none') return null;
                                return (
                                    <React.Fragment key={k}>
                                        <dt>{columns[k]}</dt>
                                        <dd className={(cls + hl(k)).trim() || undefined}>{v}</dd>
                                    </React.Fragment>
                                );
                            })}
                        </dl>
                    </div>
                ))}
            </div>
            {caption ? <div className="mcap">{caption}</div> : null}
        </div>
    );
}
