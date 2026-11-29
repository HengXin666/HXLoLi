import React, { useCallback, useMemo, useRef, useState } from 'react';
import { useColorMode } from '@docusaurus/theme-common';
import { githubProfile } from '@site/data/githubProfile';
import { buildCards, LINKS, type Card } from '@site/src/utils/github/cards/profileCards';
import { svgUrl, themed } from '@site/src/utils/github/cards/theme';

import { useHoverCard } from '../common/Tooltip';
import styles from './github.module.css';

/** 一张卡片: 和主页 README 一样是 <a><img></a>, 卡片里的 <style> 关在 <img> 里, 不影响页面 */
function CardImg ({ card, mode, className }: { card: Card; mode: 'light' | 'dark'; className?: string }) {
    const src = useMemo(() => svgUrl(themed(card.svg, mode)), [card.svg, mode]);
    return (
        <a className={className} href={card.href} target="_blank" rel="noopener noreferrer" style={{ flexBasis: `${(card.width / 792) * 100}%` }}>
            <img src={src} alt={card.alt} title={card.alt} width={card.width} decoding="async" />
        </a>
    );
}

type Cell = { date: string; count: number; level: number; pad?: boolean };

/** 一年贡献格: 按非零天四分位分 4 档, 周日在最上, 前面补空格对齐星期 */
function buildYear (calendar: [string, number][]) {
    const nz = calendar.map(([, c]) => c).filter((c) => c > 0).sort((a, b) => a - b);
    const q = (p: number) => nz[Math.min(nz.length - 1, Math.floor(p * nz.length))] ?? 0;
    const [q1, q2, q3] = [q(0.25), q(0.5), q(0.75)];
    const lv = (n: number) => (n <= 0 ? 0 : n <= q1 ? 1 : n <= q2 ? 2 : n <= q3 ? 3 : 4);
    const cells: Cell[] = calendar.map(([date, count]) => ({ date, count, level: lv(count) }));
    const first = cells[0] ? new Date(`${cells[0].date}T00:00:00Z`).getUTCDay() : 0;
    const padded: Cell[] = [...Array.from({ length: first }, (_, i) => ({ date: `pad-${i}`, count: 0, level: 0, pad: true })), ...cells];
    const weeks = Math.ceil(padded.length / 7);
    const months: { col: number; label: string }[] = [];
    let last = '';
    for (let col = 0; col < weeks; col++) {
        const c = padded.slice(col * 7, col * 7 + 7).find((x) => !x.pad);
        if (!c) continue;
        const m = c.date.slice(5, 7);
        if (m === last) continue;
        last = m;
        if (months.length === 1 && col - months[0]!.col < 3) months.shift();
        months.push({ col, label: `${Number(m)}月` });
    }
    const total = cells.reduce((s, c) => s + c.count, 0);
    const active = cells.filter((c) => c.count > 0).length;
    const best = cells.reduce<Cell | null>((b, c) => (!b || c.count > b.count ? c : b), null);
    return { cells: padded, months, weeks, total, active, best };
}

/**
 * 近一年贡献热力格: README 里没有这张 (<img> 不能悬停), 首页多给一张可交互的, 画法与卡片同一套令牌
 * (卡片底 / 描边 / 圆角 14 / 标题行图标 + 小字说明, 格子是 --pk 四档透明度, 空格是 --line).
 */
function YearHeat ({ calendar }: { calendar: [string, number][] }) {
    const grid = useMemo(() => buildYear(calendar), [calendar]);
    const card = useHoverCard({ width: 'auto' });
    const refs = useRef<(HTMLElement | null)[]>([]);
    const [cursor, setCursor] = useState(-1);

    const show = useCallback((i: number) => {
        const c = grid.cells[i];
        const el = refs.current[i];
        if (!c || c.pad || !el) return;
        setCursor(i);
        card.open(el, <span className={styles.tip}><b>{c.date}</b> · {c.count > 0 ? `${c.count} 次贡献` : '没有贡献'}</span>);
    }, [grid, card]);

    const onKey = (e: React.KeyboardEvent<HTMLDivElement>) => {
        if (e.key === 'Escape') { card.close(); return; }
        const step = ({ ArrowUp: -1, ArrowDown: 1, ArrowLeft: -7, ArrowRight: 7 } as Record<string, number>)[e.key];
        if (step === undefined) return;
        e.preventDefault();
        const lastIdx = grid.cells.length - 1;
        let next = Math.min(lastIdx, Math.max(0, (cursor < 0 ? lastIdx : cursor) + step));
        while (grid.cells[next]?.pad && next < lastIdx) next++;
        show(next);
    };

    return (
        <section className={styles.card} aria-label="近一年贡献">
            <header className={styles.cardHead}>
                <svg className={styles.icon} viewBox="0 0 24 24" aria-hidden="true">
                    <rect x="3" y="4" width="18" height="18" rx="2" /><path d="M16 2v4M8 2v4M3 10h18" />
                </svg>
                <b>近一年贡献</b>
                <span className={styles.faint}>悬停或方向键看每天</span>
                <span className={styles.headRight}>
                    <b className={styles.mono}>{grid.total.toLocaleString('en-US')}</b> 次 · <b className={styles.mono}>{grid.active}</b> 天有动静
                    {grid.best && grid.best.count > 0 && <span className={styles.faint}> · 最多 {grid.best.count} 次</span>}
                </span>
            </header>
            <div className={styles.heatScroll}>
                <div className={styles.heatBody} style={{ ['--weeks' as string]: grid.weeks }}>
                    <div className={styles.months} aria-hidden="true">
                        {grid.months.map((m) => <span key={`${m.col}`} style={{ gridColumnStart: m.col + 1 }}>{m.label}</span>)}
                    </div>
                    <div className={styles.weekdays} aria-hidden="true">
                        {['', '一', '', '三', '', '五', ''].map((d, i) => <span key={i}>{d}</span>)}
                    </div>
                    <div
                        className={styles.heat}
                        role="grid"
                        aria-label="近一年每天的 GitHub 贡献数, 方向键逐天查看"
                        aria-describedby={card.isOpen ? card.id : undefined}
                        tabIndex={0}
                        onKeyDown={onKey}
                        onBlur={() => card.close()}
                        onPointerLeave={() => card.close()}
                    >
                        {grid.cells.map((c, i) => (
                            <i
                                key={c.date}
                                ref={(el) => { refs.current[i] = el; }}
                                className={styles.cell}
                                data-lv={c.level}
                                data-pad={c.pad || undefined}
                                data-on={cursor === i && card.isOpen ? 'true' : undefined}
                                onPointerEnter={() => show(i)}
                            />
                        ))}
                    </div>
                </div>
            </div>
            <div className={styles.scale} aria-hidden="true">
                少 <i data-lv="0" /><i data-lv="1" /><i data-lv="2" /><i data-lv="3" /><i data-lv="4" /> 多
            </div>
            {card.element}
        </section>
    );
}

/**
 * 首页「GitHub」一节: 与 GitHub 个人主页 (HengXin666/HengXin666 的 README) 同一套卡片 (src/utils/github/cards/ 照搬那边的画法),
 * 磁贴 / 走势合一图 / 语言占比 / 语言格, 再加一张可交互的一年贡献格. 数据来自 data/githubProfile.ts, 每天由流水线同步.
 * 卡片按站点明暗主题改写配色 (themed), 不跟系统.
 * .agents/notes/implemented/feature/2026-11-29-github-sync-and-home-stats.md
 */
export default function HomeGithub (): React.ReactElement {
    const { colorMode } = useColorMode();
    const mode = colorMode === 'light' ? 'light' : 'dark';
    const cards = useMemo(() => buildCards(githubProfile), []);
    const p = githubProfile.profile;
    if (!p || cards.tiles.length === 0) {
        return <p className={styles.faint}>GitHub 数据还没同步过, 跑一次 sync-github-data 流水线就有了.</p>;
    }
    const newest = [...githubProfile.repos].sort((a, b) => b.createdAt.localeCompare(a.createdAt)).slice(0, 3);

    return (
        <div className={styles.wrap} data-mode={mode}>
            <div className={styles.row}>{cards.tiles.map((c) => <CardImg key={c.key} card={c} mode={mode} className={styles.cell6} />)}</div>
            {cards.chart && <div className={styles.row}><CardImg card={cards.chart} mode={mode} className={styles.full} /></div>}
            {p.calendar.length > 0 && <YearHeat calendar={p.calendar} />}
            {cards.langs && <div className={styles.row}><CardImg card={cards.langs} mode={mode} className={styles.full} /></div>}
            {cards.langCells.length > 0 && (
                <div className={styles.row}>{cards.langCells.map((c) => <CardImg key={c.key} card={c} mode={mode} className={styles.cell6} />)}</div>
            )}
            <p className={styles.foot}>
                <span>
                    最近新建 {newest.map((r, i) => (
                        <React.Fragment key={r.name}>{i > 0 && ' · '}<a href={r.url} target="_blank" rel="noopener noreferrer">{r.name}</a></React.Fragment>
                    ))}
                </span>
                <span className={styles.faint}>
                    与 <a href={LINKS.profile} target="_blank" rel="noopener noreferrer">GitHub 主页</a> 同源, 每天同步 · 最近一次 {githubProfile.syncedAt.slice(0, 10)}
                </span>
            </p>
        </div>
    );
}
