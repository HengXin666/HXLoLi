/**
 * 移植自 HX-UI 2 (HX-Home/infra/HX-UI/src/data/charts/bullet.tsx, @hx/ui 2.16.0, 提交 e35ce8e).
 * API (BulletItem / BulletProps) 与算法 (区间, 上限, 达标, 达成率, 悬停展开区间说明) 一字不差.
 * 改动:
 * - 动画: 原版用 motion/react 的 m.div 只动 transform; 博客没有 motion 包, 换成 CSS transition 动同样的 transform (0.42s ease-out).
 *   指标增删时整行展开 / 收起的 AnimatePresence 去掉了 (本文的行不增删)
 * - Tailwind 类换成 charts.css 里 .hxc-bullet 下的类, 令牌接到 --hxe-*
 */
import * as React from 'react';
import { useMemo, useState } from 'react';
import { cn } from './chart';
import './charts.css';

export interface BulletItem {
    label: string;
    /** 副标题, 如单位或口径 */
    sub?: string;
    value: number;
    target: number;
    /** 去年同期等对比值, 画成细线 */
    prior?: number;
    /** 区间分界 (由差到好), 如 [60, 80] 把刻度分成 差 / 中 / 好 三段; 不给按目标的 60% / 90% */
    ranges?: number[];
    /** 刻度上限; 不给取 max(value, target, ranges) 的 1.15 倍 */
    max?: number;
    /** lower: 越低越好 (退款率, 耗时) */
    better?: 'higher' | 'lower';
    format?: (v: number) => string;
}

export interface BulletProps {
    items: BulletItem[];
    /** 区间名, 由差到好 */
    rangeLabels?: string[];
    /** 达标的柱子变绿 */
    statusColor?: boolean;
    size?: 'sm' | 'md';
    className?: string;
}

const pct = (v: number, max: number) => Math.max(0, Math.min(1, v / max));

/**
 * 子弹图: KPI 对目标. 一行一个指标: 底色是差 / 中 / 好区间, 粗条是实际值, 竖线是目标, 细线是去年同期.
 * 数值变化时条和目标线平滑移动 (只动 transform).
 */
export function Bullet({ items, rangeLabels = ['差', '中', '好'], statusColor = true, size = 'md', className }: BulletProps) {
    const [hover, setHover] = useState<string | null>(null);
    const rows = useMemo(() => items.map((it) => {
        const lower = it.better === 'lower';
        const ranges = it.ranges ?? (lower ? [it.target * 1.4, it.target * 1.1] : [it.target * 0.6, it.target * 0.9]);
        const max = it.max ?? Math.max(it.value, it.target, it.prior ?? 0, ...ranges) * 1.15;
        const met = lower ? it.value <= it.target : it.value >= it.target;
        // 区间由差到好; 越低越好时差在右边
        const edges = [0, ...[...ranges].sort((a, b) => a - b), max];
        const bands = edges.slice(0, -1).map((a, i) => ({ a, b: edges[i + 1], level: lower ? edges.length - 2 - i : i }));
        const fmt = it.format ?? ((v: number) => v.toLocaleString('zh-CN', { maximumFractionDigits: 1 }));
        const rate = lower ? it.target / Math.max(1e-9, it.value) : it.value / Math.max(1e-9, it.target);
        const level = bands.find((b) => it.value >= b.a && it.value <= b.b)?.level ?? 0;
        return { ...it, lower, max, met, bands, fmt, rate, level };
    }), [items]);
    const nLevels = Math.max(...rows.map((r) => r.bands.length), 1);
    const shade = (lv: number) => `color-mix(in oklch, var(--muted-foreground) ${10 + (lv / Math.max(1, nLevels - 1)) * 26}%, transparent)`;

    return (
        <div className={cn('hxc hxc-bullet', size, className)}>
            <ul className="rows">
                {rows.map((r) => (
                    <li
                        key={r.label}
                        onPointerEnter={() => setHover(r.label)}
                        onPointerLeave={() => setHover((h) => (h === r.label ? null : h))}
                    >
                        <div className="brow">
                            <div className="name">
                                <p className="lb">{r.label}</p>
                                {r.sub && <p className="sub">{r.sub}</p>}
                            </div>
                            {/* 刻度条 */}
                            <div
                                role="meter"
                                aria-label={r.label}
                                aria-valuemin={0}
                                aria-valuemax={Math.round(r.max)}
                                aria-valuenow={r.value}
                                aria-valuetext={`${r.fmt(r.value)}，目标 ${r.fmt(r.target)}，${r.met ? '已达标' : '未达标'}，处于「${rangeLabels[r.level] ?? ''}」区间${r.prior != null ? `，去年同期 ${r.fmt(r.prior)}` : ''}`}
                                className="track"
                            >
                                {r.bands.map((b, i) => (
                                    <div key={i} aria-hidden className="band"
                                        style={{ background: shade(b.level), transform: `translateX(${pct(b.a, r.max) * 100}%) scaleX(${pct(b.b - b.a, r.max)})` }} />
                                ))}
                                {/* 实际值 */}
                                <div aria-hidden className="val"
                                    style={{ background: statusColor && r.met ? 'var(--success)' : 'color-mix(in oklch, var(--foreground) 88%, transparent)', transform: `translateY(-50%) scaleX(${pct(r.value, r.max)})` }} />
                                {/* 去年同期 / 目标: 整宽的层按百分比平移, 里面一根细线 (只动 transform) */}
                                {r.prior != null && (
                                    <div aria-hidden className="mark prior" style={{ transform: `translateX(${pct(r.prior, r.max) * 100}%)` }}><span /></div>
                                )}
                                <div aria-hidden className="mark target" style={{ transform: `translateX(${pct(r.target, r.max) * 100}%)` }}><span /></div>
                            </div>
                            <div className="num">
                                <p className="v">{r.fmt(r.value)}</p>
                                <p className={cn('st', r.met && 'met')}>
                                    {r.met ? '达标' : `${(r.rate * 100).toFixed(0)}%`}<span className="muted"> / {r.fmt(r.target)}</span>
                                </p>
                            </div>
                        </div>
                        {/* 悬停时展开区间说明 */}
                        <div className={cn('more', hover === r.label && 'open')} aria-hidden>
                            <div>
                                <p>
                                    {[...r.bands].sort((a, b) => a.level - b.level).map((b) => (
                                        <span key={b.level}><i className="sw" style={{ background: shade(b.level) }} />{rangeLabels[b.level]} {r.fmt(b.a)}–{r.fmt(b.b)}</span>
                                    ))}
                                    <span><i className="tl" />目标 {r.fmt(r.target)}</span>
                                    {r.prior != null && <span><i className="pl" />去年同期 {r.fmt(r.prior)}</span>}
                                    {r.lower && <span>越低越好</span>}
                                </p>
                            </div>
                        </div>
                    </li>
                ))}
            </ul>
        </div>
    );
}
