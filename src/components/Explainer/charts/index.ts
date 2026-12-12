// HX-UI 2 图表的移植版 (原件在 HX-Home/infra/HX-UI, @hx/ui 2.16.0 提交 e35ce8e). 为什么移植而不是 import 见 chart.tsx 顶部
export { ChartContainer, ChartTooltip, ChartTooltipContent, ChartLegend, ChartLegendContent, ChartStyle } from './chart';
export type { ChartConfig } from './chart';
export { BarCompare, formatCompact, toConfig } from './bar-compare';
export type { BarCompareProps, SeriesSpec } from './bar-compare';
export { Bullet } from './bullet';
export type { BulletItem, BulletProps } from './bullet';
