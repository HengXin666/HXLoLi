import Link from '@docusaurus/Link';
import useDocusaurusContext from '@docusaurus/useDocusaurusContext';
import { useAnimeRecords } from '@site/src/utils/anime/animeStore';
import { ANIME_TAG_QUERY, countTags } from '@site/src/utils/anime/tags';
import { agoText, pickRecent, PHASE_LABEL, RecentItem } from '@site/src/utils/anime/recent';
import { WatchStatus } from '@site/src/utils/anime/types';
import { toAnimeCdnUrl } from '@site/src/utils/cdn/linkJsDelivr';
import React from 'react';

import styles from './page.module.css';

const STATUS_ORDER: { status: WatchStatus; label: string }[] = [
    { status: WatchStatus.WATCHED, label: '看过' },
    { status: WatchStatus.WATCHING, label: '在看' },
    { status: WatchStatus.ON_HOLD, label: '搁置' },
    { status: WatchStatus.WANT_TO_WATCH, label: '想看' },
    { status: WatchStatus.DROPPED, label: '抛弃' },
];

/** 首页只放最近有进度变化的几部, 一行放得下 */
const COVER_COUNT = 6;

function progress (it: RecentItem): string {
    const watched = it.record.user_status.watched_eps;
    return it.total ? `${watched} / ${it.total} 话` : `看到第 ${watched} 话`;
}

/** 进度条比例: 看完记满, 其余按已看 / 总集数 (总集数未知时按已放送) */
function ratio (it: RecentItem): number {
    if (it.phase === 'finished') return 1;
    const base = it.total || it.aired;
    return base ? Math.min(1, it.record.user_status.watched_eps / base) : 0;
}

/**
 * 首页"最近在看": 一行状态计数 + 最近有进度变化的封面 (在看 / 看完 / 搁置, 规则见 utils/anime/recent.ts) + 标签入口. 数据与番剧页同源 (useAnimeRecords,
 * 经 CDN 拉 HXLoLi-ANiMe 的 ANiMeRecord.json, 约 12 MB / gzip 约 2.4 MB), 由 LazyMount 滚到附近才挂载, 首屏不下载.
 * 标签计数走 countTags (本站标签表 + user_status.tags), 点标签进 /anime?tag=..., 萝莉排第一并高亮.
 * 不画分布图: 160 部里看过占 134, 状态分布画出来就是一根长条, 一行数字说得更清楚, 也不用再拉一份 recharts.
 * .agents/notes/implemented/feature/2026-11-01-anime-tags-and-home-anime.md
 * .agents/notes/implemented/feature/2026-11-06-home-plain-profile-and-anime.md
 * .agents/notes/implemented/feature/2026-11-29-anime-recent-activity.md
 */
export default function HomeAnime (): React.ReactElement {
    const { siteConfig } = useDocusaurusContext();
    const records = useAnimeRecords(siteConfig.baseUrl, "lite");

    if (records.length === 0) {
        return <div className={styles.animeSkeleton} aria-busy="true" aria-label="追番记录加载中" />;
    }

    const byStatus = new Map<WatchStatus, number>();
    for (const r of records) byStatus.set(r.user_status.watch_status, (byStatus.get(r.user_status.watch_status) ?? 0) + 1);

    const recent = pickRecent(records, COVER_COUNT);

    const tags = countTags(records).filter((t) => t.count > 0).slice(0, 10);

    return (
        <div className={styles.anime}>
            <dl className={styles.animeStats}>
                <div className={styles.animeStat}>
                    <dd>{records.length}</dd>
                    <dt>记录</dt>
                </div>
                {STATUS_ORDER.map(({ status, label }) => (
                    <div key={status} className={styles.animeStat}>
                        <dd>{byStatus.get(status) ?? 0}</dd>
                        <dt>{label}</dt>
                    </div>
                ))}
            </dl>

            {recent.length > 0 && (
                <ul className={styles.animeCovers} aria-label="最近在看">
                    {recent.map((it, i) => {
                        const a = it.record.anime_data;
                        const name = a.name_cn || a.name;
                        return (
                            <li key={a.id} style={{ '--i': i } as React.CSSProperties}>
                                <Link to={`/anime/details?id=${a.id}`} className={styles.animeCover} data-phase={it.phase}>
                                    <span className={styles.animePoster}>
                                        <img
                                            src={toAnimeCdnUrl(`/data/anime/${a.id}.jpg`)}
                                            alt={name}
                                            loading="lazy"
                                            decoding="async"
                                            width={120}
                                            height={170}
                                        />
                                        <span className={styles.animePhase}>
                                            <svg viewBox="0 0 8 8" width="8" height="8" aria-hidden="true"><circle cx="4" cy="4" r="3" /></svg>
                                            {PHASE_LABEL[it.phase]}
                                        </span>
                                        <span className={styles.animeBar} aria-hidden="true">
                                            <span style={{ '--p': ratio(it) } as React.CSSProperties} />
                                        </span>
                                    </span>
                                    <span className={styles.animeName}>{name}</span>
                                    <span className={styles.animeMeta}>
                                        {progress(it)}
                                        {it.at ? ` · ${agoText(it.at)}` : ''}
                                    </span>
                                    {it.behind > 0 && (
                                        <span className={styles.animeBehind}>更新到第 {it.aired} 话</span>
                                    )}
                                </Link>
                            </li>
                        );
                    })}
                </ul>
            )}

            <div className={styles.animeTags}>
                <span className={styles.label}>标签</span>
                {tags.map((t, i) => (
                    <Link
                        key={t.tag}
                        to={`/anime?${ANIME_TAG_QUERY}=${encodeURIComponent(t.tag)}`}
                        className={i === 0 && t.tag === '萝莉' ? styles.animeTagHot : styles.chip}
                    >
                        {t.tag}
                        <span className={styles.animeTagCount}>{t.count}</span>
                    </Link>
                ))}
                <Link className={styles.animeAll} to="/anime">
                    全部追番
                    <svg viewBox="0 0 24 24" width="14" height="14" aria-hidden="true" fill="none" stroke="currentColor" strokeWidth="2" strokeLinecap="round" strokeLinejoin="round"><path d="m9 18 6-6-6-6" /></svg>
                </Link>
            </div>
        </div>
    );
}

