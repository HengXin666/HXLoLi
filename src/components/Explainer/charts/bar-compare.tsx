/**
 * 移植自 HX-UI 2 (HX-Home/infra/HX-UI/src/data/charts/bar-compare.tsx + helpers.ts 的 formatCompact / toConfig,
 * @hx/ui 2.16.0, 提交 e35ce8e). API 与画法照抄: data / x / series / stacked / horizontal / height / legend.
 * 改动:
 * - 动画: HX-UI 的 useChartAnimation 靠 Recharts 3 的 animationMatchBy, 2.15 没有. 本文数据不变, 只保留首绘动画 (900ms ease-out)
 * - 坐标轴不包 Fragment: Recharts 2 找不到 Fragment 里的轴
 * - 加了一个可选 valueLabel: 在柱尾写数值. 横向图的数轴是隐藏的, 手机上又没有悬停, 不写数就只剩长短
 * - 横向图的类目轴用自己的刻度 (CatTick): 名字左对齐, 可带 App 图标 (iconKey 指数据里存图标名的字段);
 *   interval={0} 让 Recharts 不按估算的字宽丢刻度. 类目轴宽度按最长名字算, 不写死
 */
import * as React from 'react';
import { Bar, BarChart, CartesianGrid, LabelList, XAxis, YAxis } from 'recharts';
import { IconGlyph, type IconName } from '../icons';
import { ChartContainer, ChartLegend, ChartLegendContent, ChartTooltip, ChartTooltipContent, cn, type ChartConfig } from './chart';

const compact = new Intl.NumberFormat('zh-CN', { notation: 'compact', maximumFractionDigits: 1 });
/** 紧凑数字: 12345 -> "1.2万" */
export const formatCompact = (v: number): string => compact.format(v);

export interface SeriesSpec {
    key: string;
    label: string;
    color?: string;
}

/** 系列 -> ChartContainer 的 config, 没给颜色的按 --chart-1..5 轮换 */
export function toConfig(series: SeriesSpec[]): ChartConfig {
    return Object.fromEntries(series.map((s, i) => [s.key, { label: s.label, color: s.color ?? `var(--chart-${(i % 5) + 1})` }]));
}

export interface BarCompareProps {
    /** 行数据, 每行一个 x 值 + 各系列数值 */
    data: object[];
    /** x 轴字段名 */
    x: string;
    series: SeriesSpec[];
    stacked?: boolean;
    horizontal?: boolean;
    height?: number;
    className?: string;
    legend?: boolean;
    /** 本地扩展: 柱尾写数值, 传格式函数 */
    valueLabel?: (v: number) => string;
    /** 本地扩展: 横向图里, 行数据中存图标名的字段 (见 ../icons) */
    iconKey?: string;
    /** 本地扩展: 横向图里要加粗的类目 (本文主角) */
    strong?: string;
}

/* eslint-disable @typescript-eslint/no-explicit-any */
/** 横向图的类目刻度: [图标] 名字, 从轴的左缘起排, 名字左对齐 */
function CatTick({ y, payload, rows, xKey, iconKey, strong }: any) {
    const row = rows.find((r: any) => r[xKey] === payload?.value);
    const ic: IconName | undefined = iconKey ? row?.[iconKey] : undefined;
    return (
        <g transform={`translate(4,${y})`} className="hxc-cat">
            {ic ? <g transform="translate(0,-9) scale(0.75)"><IconGlyph n={ic} /></g> : null}
            <text x={ic ? 26 : 0} y={0} dy="0.35em" className={payload?.value === strong ? 'strong' : undefined}>
                {payload?.value}
            </text>
        </g>
    );
}

/** 柱尾数值. 不用 LabelList 自带的 Text: 它按柱宽折行, 短柱上 "约 13%" 会断成两行 */
function ValueLabel({ x, y, width, height, value, horizontal, fmt }: any) {
    if (typeof value !== 'number' || value === 0) return null;
    const tx = horizontal ? Number(x) + Number(width) + 8 : Number(x) + Number(width) / 2;
    const ty = horizontal ? Number(y) + Number(height) / 2 : Number(y) - 6;
    return (
        <text x={tx} y={ty} dy={horizontal ? '0.35em' : 0} textAnchor={horizontal ? 'start' : 'middle'} className="hxc-vlabel">
            {fmt(value)}
        </text>
    );
}
/* eslint-enable @typescript-eslint/no-explicit-any */

/** 估一个类目名的像素宽: 13px 字号下中日韩字约 13px, 其它约 7.6px */
const textW = (t: string): number => [...t].reduce((n, c) => n + (/[\u2e80-\uffff]/.test(c) ? 13 : 7.6), 0);

const reducedMotion = () => typeof window !== 'undefined' && window.matchMedia('(prefers-reduced-motion: reduce)').matches;

/** 分组 / 堆叠柱状图, 可横向. */
export function BarCompare({ data, x, series, stacked, horizontal, height = 260, className, legend = series.length > 1, valueLabel, iconKey, strong }: BarCompareProps) {
    const anim = reducedMotion()
        ? { isAnimationActive: false }
        : { isAnimationActive: true, animationDuration: 900, animationEasing: 'ease-out' as const };
    const axisW = horizontal
        ? Math.ceil(Math.max(...data.map((r) => textW(String((r as Record<string, unknown>)[x] ?? ''))))) + (iconKey ? 26 : 0) + 24
        : 48;
    return (
        <ChartContainer config={toConfig(series)} className={cn('hxc-w-full', className)} style={{ height }}>
            <BarChart data={data} layout={horizontal ? 'vertical' : 'horizontal'} margin={{ left: 0, right: valueLabel ? 56 : 8, top: 4, bottom: 4 }}>
                {horizontal ? null : <CartesianGrid vertical={false} strokeDasharray="3 3" />}
                {/* Recharts 2 按子元素类型找坐标轴, 不认 Fragment (Recharts 3 认), 所以两根轴分开写, 不包 <></> */}
                {horizontal
                    ? <XAxis type="number" hide />
                    : <XAxis dataKey={x} tickLine={false} axisLine={false} tickMargin={8} />}
                {horizontal
                    ? (
                        <YAxis
                            type="category"
                            dataKey={x}
                            tickLine={false}
                            axisLine={false}
                            width={axisW}
                            interval={0}
                            tick={<CatTick rows={data} xKey={x} iconKey={iconKey} strong={strong} />}
                        />
                    )
                    : <YAxis tickLine={false} axisLine={false} width={48} tickFormatter={formatCompact} />}
                <ChartTooltip cursor={{ fill: 'var(--muted)', opacity: 0.6 }} content={<ChartTooltipContent />} />
                {legend && <ChartLegend content={<ChartLegendContent />} />}
                {series.map((s, i) => (
                    <Bar
                        key={s.key}
                        dataKey={s.key}
                        name={s.key}
                        stackId={stacked ? 'a' : undefined}
                        fill={`var(--color-${s.key})`}
                        radius={stacked && i < series.length - 1 && !horizontal ? 0 : horizontal ? [0, 4, 4, 0] : [4, 4, 0, 0]}
                        maxBarSize={horizontal ? 20 : 40}
                        {...anim}
                    >
                        {valueLabel ? (
                            <LabelList
                                dataKey={s.key}
                                content={(p: object) => <ValueLabel {...p} horizontal={horizontal} fmt={valueLabel} />}
                            />
                        ) : null}
                    </Bar>
                ))}
            </BarChart>
        </ChartContainer>
    );
}
