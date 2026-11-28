import { ANiMeRecord, EpisodeType, WatchStatus } from './types';

/**
 * 「最近在看」的选取规则, 博客首页 HomeAnime 与 GitHub 主页卡片 (HengXin666/py/anime_card.py) 同一套:
 *
 * 1. 活动时间 = user_status.last_update. 爬虫只在观看状态或已看集数变化时推进它 (改标签 / 评论不算),
 *    所以它就是"最近一次真的看了 / 改了进度"的时间. 2026-11-06 被标注同步冲掉的值已用 git 快照修回.
 * 2. 候选 = 在看 / 看过 / 搁置. 看完的老番 (看过) 和补完的旧番同样算最近在看; 想看没有进度, 抛弃不展示.
 * 3. 按活动时间倒序取前 N. 标了在看但很久没动的番自然沉下去, 不会因为状态是"在看"就一直占位.
 * 4. 每部给出阶段 (在看 / 看完 / 搁置) 和已放送集数, 在看且放送领先于进度时标出"更新到第几话".
 */

export type RecentPhase = 'watching' | 'finished' | 'paused';

export interface RecentItem {
    record: ANiMeRecord;
    phase: RecentPhase;
    /** 正片总集数, 未知为 0 */
    total: number;
    /** 截至今天已放送的正片集数, 没有剧集数据时为 0 */
    aired: number;
    /** 在看且已放送多于已看: 落后的集数, 否则 0 */
    behind: number;
    /** 活动时间 (毫秒), 解析失败为 0 */
    at: number;
}

const PHASE: Partial<Record<WatchStatus, RecentPhase>> = {
    [WatchStatus.WATCHING]: 'watching',
    [WatchStatus.WATCHED]: 'finished',
    [WatchStatus.ON_HOLD]: 'paused',
};

export const PHASE_LABEL: Record<RecentPhase, string> = {
    watching: '在看',
    finished: '看完',
    paused: '搁置',
};

function today (now: Date): string {
    const y = now.getFullYear();
    const m = String(now.getMonth() + 1).padStart(2, '0');
    const d = String(now.getDate()).padStart(2, '0');
    return `${y}-${m}-${d}`;
}

/** 已放送的正片集数: 正片里 air_date 不晚于今天的条数 */
export function airedEpisodes (r: ANiMeRecord, now: Date = new Date()): number {
    const day = today(now);
    let n = 0;
    for (const ep of r.anime_data.episodes ?? []) {
        if (ep.type === EpisodeType.NORMAL && ep.air_date && ep.air_date <= day) n++;
    }
    return n;
}

/**
 * 最近在看: 在看 / 看过 / 搁置按 last_update 倒序取前 limit 部
 * .agents/notes/implemented/feature/2026-11-29-anime-recent-activity.md
 */
export function pickRecent (records: readonly ANiMeRecord[], limit: number, now: Date = new Date()): RecentItem[] {
    const out: RecentItem[] = [];
    for (const record of records) {
        const u = record.user_status;
        const phase = PHASE[u.watch_status];
        if (!phase || !u.last_update) continue;
        const total = record.anime_data.eps || record.anime_data.total_episodes || 0;
        const aired = airedEpisodes(record, now);
        const behind = phase === 'watching' ? Math.max(0, aired - u.watched_eps) : 0;
        const at = Date.parse(u.last_update);
        out.push({ record, phase, total, aired, behind, at: Number.isNaN(at) ? 0 : at });
    }
    out.sort((a, b) => b.at - a.at || b.record.anime_data.id - a.record.anime_data.id);
    return out.slice(0, limit);
}

/** "3 天前" 这类相对时间, 超过一年给年月 */
export function agoText (at: number, now: number = Date.now()): string {
    if (!at) return '';
    const day = Math.floor((now - at) / 86_400_000);
    if (day <= 0) return '今天';
    if (day === 1) return '昨天';
    if (day < 30) return `${day} 天前`;
    if (day < 365) return `${Math.floor(day / 30)} 个月前`;
    const d = new Date(at);
    return `${d.getFullYear()}.${d.getMonth() + 1}`;
}
