// Explainer 组件包: 给 "对照优先" 写法的笔记用. 用法见同目录 CATALOG.md
// 笔记里不写 import: explainerComponents 在 src/theme/MDXComponents 全局注册, scripts/check-kb-note.mjs 认同一份名单
export { Src, Srcs, Unsure, Takeaway, Fold, DiagramSlot } from './Prose';
export { Hook } from './Hook';
export { AnalogyCard } from './AnalogyCard';
export { Recall } from './Recall';
export { Stepper } from './Stepper';
export { SeqDiagram } from './SeqDiagram';
export { ChatTerm } from './ChatTerm';
export { BarCompare, Bullet, ChartContainer, ChartTooltip, ChartTooltipContent, ChartLegend, ChartLegendContent } from './charts';
export { CompareMatrix } from './CompareMatrix';
export { App, AppIcon, ICONS } from './icons';
export { LayerPicker } from './LayerPicker';
export { Video, HtmlDemo } from './Embed';
export type { HookProps } from './Hook';
export type { AnalogyCardProps } from './AnalogyCard';
export type { RecallItem, RecallProps } from './Recall';
export type { Step, StepperProps } from './Stepper';
export type { SeqStep, SeqArrow, SeqNote, SeqTimeline, SeqDiagramProps } from './SeqDiagram';
export type { ChatItem, TermLine, ChatTermStep, ChatTermProps } from './ChatTerm';
export type { BarCompareProps, SeriesSpec, BulletItem, BulletProps, ChartConfig } from './charts';
export type { Cell, MatrixRow, CompareMatrixProps } from './CompareMatrix';
export type { Layer, LayerPickerProps } from './LayerPicker';
export type { VideoProps, HtmlDemoProps } from './Embed';
export type { IconName } from './icons';

import { Src, Unsure, Takeaway, Fold, DiagramSlot } from './Prose';
import { Hook } from './Hook';
import { AnalogyCard } from './AnalogyCard';
import { Recall } from './Recall';
import { Stepper } from './Stepper';
import { SeqDiagram } from './SeqDiagram';
import { ChatTerm } from './ChatTerm';
import { BarCompare, Bullet } from './charts';
import { CompareMatrix } from './CompareMatrix';
import { App } from './icons';
import { LayerPicker } from './LayerPicker';
import { Video, HtmlDemo } from './Embed';

/** 笔记里能直接写的组件. 加一个就同时进 CATALOG.md 和 check-kb-note 的 EXPLAINER 名单 */
export const explainerComponents = {
    Hook, Takeaway, AnalogyCard, Fold, Recall, Src, Unsure, App,
    DiagramSlot, Stepper, SeqDiagram, ChatTerm, CompareMatrix, LayerPicker, BarCompare, Bullet, Video, HtmlDemo,
};
