/**
 * 移植自 HX-UI 2 (HX-Home/infra/HX-UI/src/components/ui/chart.tsx, @hx/ui 2.16.0, 提交 e35ce8e).
 * 为什么不直接 import: HX-UI 跑在 Recharts 3 + Tailwind v4 上, 博客是 Recharts 2.15 + 只在 .tailwind 里开的 Tailwind v3,
 * 包也没装进博客. 所以照抄结构与 API (ChartContainer / ChartTooltip / ChartLegend 及其 Content, ChartConfig),
 * 只做三处改动:
 * 1. Tailwind 类换成 charts.css 里限定在 .hxc 下的同名意图的类, 颜色令牌接到 Explainer 的 --hxe-*
 * 2. 暗色选择器 ".dark" 换成博客的 [data-theme='dark']
 * 3. Recharts 3 才有的 initialDimension / TooltipValueType 去掉, 类型放宽到 Recharts 2 能接的样子
 */
import * as React from 'react';
import * as RechartsPrimitive from 'recharts';
import './charts.css';

const cn = (...xs: (string | false | null | undefined)[]): string => xs.filter(Boolean).join(' ');

// Format: { THEME_NAME: CSS_SELECTOR }
const THEMES = { light: '', dark: "[data-theme='dark']" } as const;

export type ChartConfig = Record<
    string,
    {
        label?: React.ReactNode;
        icon?: React.ComponentType;
    } & (
        | { color?: string; theme?: never }
        | { color?: never; theme: Record<keyof typeof THEMES, string> }
    )
>;

type ChartContextProps = { config: ChartConfig };

const ChartContext = React.createContext<ChartContextProps | null>(null);

function useChart() {
    const context = React.useContext(ChartContext);
    if (!context) {
        throw new Error('useChart must be used within a <ChartContainer />');
    }
    return context;
}

/**
 * HX-UI 2 的 Recharts 外壳, Tailwind 类换成 charts.css 的 .hxc 普通 CSS.
 * .agents/notes/implemented/feature/2026-12-12-explainer-component-kit.md
 */
function ChartContainer({
    id,
    className,
    children,
    config,
    ...props
}: React.ComponentProps<'div'> & {
    config: ChartConfig;
    children: React.ComponentProps<typeof RechartsPrimitive.ResponsiveContainer>['children'];
}) {
    const uniqueId = React.useId();
    const chartId = `chart-${id ?? uniqueId.replace(/:/g, '')}`;
    return (
        <ChartContext.Provider value={{ config }}>
            <div data-slot="chart" data-chart={chartId} className={cn('hxc hxc-container', className)} {...props}>
                <ChartStyle id={chartId} config={config} />
                <RechartsPrimitive.ResponsiveContainer>{children}</RechartsPrimitive.ResponsiveContainer>
            </div>
        </ChartContext.Provider>
    );
}

const ChartStyle = ({ id, config }: { id: string; config: ChartConfig }) => {
    const colorConfig = Object.entries(config).filter(([, c]) => c.theme ?? c.color);
    if (!colorConfig.length) return null;
    return (
        <style
            dangerouslySetInnerHTML={{
                __html: Object.entries(THEMES)
                    .map(([theme, prefix]) => `
${prefix} [data-chart=${id}] {
${colorConfig
        .map(([key, itemConfig]) => {
            const color = itemConfig.theme?.[theme as keyof typeof itemConfig.theme] ?? itemConfig.color;
            return color ? `  --color-${key}: ${color};` : null;
        })
        .join('\n')}
}
`)
                    .join('\n'),
            }}
        />
    );
};

const ChartTooltip = RechartsPrimitive.Tooltip;

/* eslint-disable @typescript-eslint/no-explicit-any */
type TooltipItem = {
    type?: string;
    name?: string | number;
    dataKey?: string | number | ((o: any) => any);
    value?: unknown;
    color?: string;
    payload?: any;
};

function ChartTooltipContent({
    active,
    payload,
    className,
    indicator = 'dot',
    hideLabel = false,
    hideIndicator = false,
    label,
    labelFormatter,
    labelClassName,
    formatter,
    color,
    nameKey,
    labelKey,
}: {
    active?: boolean;
    payload?: TooltipItem[];
    className?: string;
    indicator?: 'line' | 'dot' | 'dashed';
    hideLabel?: boolean;
    hideIndicator?: boolean;
    label?: any;
    labelFormatter?: (label: any, payload: TooltipItem[]) => React.ReactNode;
    labelClassName?: string;
    formatter?: (value: any, name: any, item: TooltipItem, index: number, payload: any) => React.ReactNode;
    color?: string;
    nameKey?: string;
    labelKey?: string;
}) {
    const { config } = useChart();

    const tooltipLabel = React.useMemo(() => {
        if (hideLabel || !payload?.length) return null;
        const [item] = payload;
        const key = `${labelKey ?? item?.dataKey ?? item?.name ?? 'value'}`;
        const itemConfig = getPayloadConfigFromPayload(config, item, key);
        const value = !labelKey && typeof label === 'string' ? (config[label]?.label ?? label) : itemConfig?.label;
        if (labelFormatter) {
            return <div className={cn('hxc-tt-label', labelClassName)}>{labelFormatter(value, payload)}</div>;
        }
        if (!value) return null;
        return <div className={cn('hxc-tt-label', labelClassName)}>{value}</div>;
    }, [label, labelFormatter, payload, hideLabel, labelClassName, config, labelKey]);

    if (!active || !payload?.length) return null;

    const nestLabel = payload.length === 1 && indicator !== 'dot';

    return (
        <div className={cn('hxc hxc-tooltip', className)}>
            {!nestLabel ? tooltipLabel : null}
            <div className="hxc-tt-items">
                {payload
                    .filter((item) => item.type !== 'none')
                    .map((item, index) => {
                        const key = `${nameKey ?? item.name ?? item.dataKey ?? 'value'}`;
                        const itemConfig = getPayloadConfigFromPayload(config, item, key);
                        const indicatorColor = color ?? item.payload?.fill ?? item.color;
                        return (
                            <div key={index} className={cn('hxc-tt-row', indicator === 'dot' && 'dot')}>
                                {formatter && item?.value !== undefined && item.name ? (
                                    formatter(item.value, item.name, item, index, item.payload)
                                ) : (
                                    <>
                                        {itemConfig?.icon ? (
                                            <itemConfig.icon />
                                        ) : (
                                            !hideIndicator && (
                                                <div
                                                    className={cn('hxc-ind', indicator, nestLabel && indicator === 'dashed' && 'nest')}
                                                    style={{ '--color-bg': indicatorColor, '--color-border': indicatorColor } as React.CSSProperties}
                                                />
                                            )
                                        )}
                                        <div className={cn('hxc-tt-main', nestLabel ? 'end' : 'center')}>
                                            <div className="hxc-tt-items">
                                                {nestLabel ? tooltipLabel : null}
                                                <span className="hxc-muted">{itemConfig?.label ?? item.name}</span>
                                            </div>
                                            {item.value != null && (
                                                <span className="hxc-tt-val">
                                                    {typeof item.value === 'number' ? item.value.toLocaleString() : String(item.value)}
                                                </span>
                                            )}
                                        </div>
                                    </>
                                )}
                            </div>
                        );
                    })}
            </div>
        </div>
    );
}

const ChartLegend = RechartsPrimitive.Legend;

function ChartLegendContent({
    className,
    hideIcon = false,
    payload,
    verticalAlign = 'bottom',
    nameKey,
}: {
    className?: string;
    hideIcon?: boolean;
    nameKey?: string;
    payload?: TooltipItem[];
    verticalAlign?: 'top' | 'middle' | 'bottom';
}) {
    const { config } = useChart();
    if (!payload?.length) return null;
    return (
        <div className={cn('hxc-legend', verticalAlign === 'top' ? 'top' : 'bottom', className)}>
            {payload
                .filter((item) => item.type !== 'none')
                .map((item, index) => {
                    const key = `${nameKey ?? item.dataKey ?? 'value'}`;
                    const itemConfig = getPayloadConfigFromPayload(config, item, key);
                    return (
                        <div key={index} className="hxc-legend-item">
                            {itemConfig?.icon && !hideIcon ? (
                                <itemConfig.icon />
                            ) : (
                                <div className="hxc-legend-sw" style={{ backgroundColor: item.color }} />
                            )}
                            {itemConfig?.label}
                        </div>
                    );
                })}
        </div>
    );
}

// Helper to extract item config from a payload.
function getPayloadConfigFromPayload(config: ChartConfig, payload: unknown, key: string) {
    if (typeof payload !== 'object' || payload === null) return undefined;
    const payloadPayload = 'payload' in payload && typeof (payload as any).payload === 'object' && (payload as any).payload !== null
        ? (payload as any).payload
        : undefined;
    let configLabelKey: string = key;
    if (key in payload && typeof (payload as any)[key] === 'string') {
        configLabelKey = (payload as any)[key] as string;
    } else if (payloadPayload && key in payloadPayload && typeof payloadPayload[key] === 'string') {
        configLabelKey = payloadPayload[key] as string;
    }
    return configLabelKey in config ? config[configLabelKey] : config[key];
}
/* eslint-enable @typescript-eslint/no-explicit-any */

export { ChartContainer, ChartTooltip, ChartTooltipContent, ChartLegend, ChartLegendContent, ChartStyle, cn };
