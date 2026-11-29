/**
 * data/githubProfile.ts 的类型. 数据由 scripts/sync-github-profile.mjs 每天从 GitHub 同步,
 * 字段口径见那个脚本的文件头.
 */

export type GithubRepo = {
    name: string;
    /** GitHub 上的仓库描述, 原样 */
    description: string;
    url: string;
    homepage: string;
    stars: number;
    forks: number;
    /** GitHub 判定的主语言, 可能为空 */
    language: string;
    topics: string[];
    archived: boolean;
    /** YYYY-MM-DD */
    createdAt: string;
    /** YYYY-MM-DD, 最近一次推送 */
    pushedAt: string;
    /** 默认分支 */
    branch: string;
    /**
     * 封面 (相对 static/ 的路径): from = art 是按项目特性画的主视觉 (static/img/projects/art/) 做的封面; activity 是活跃项目的封面 (项目图标 + 近 30 天提交柱, src 为图标原图地址),
     * readme 是从仓库 README 取的第一张非徽章图 (src 为原图地址). 其余仓库没有封面.
     */
    cover?: { from: 'art' | 'activity' | 'readme'; file: string; src?: string };
    /** 活跃项目的排名 (1 = 近 30 天提交最多); 不是活跃项目没有这个字段 */
    hot?: number;
    /** 活跃项目近 30 天的提交: 总数与每天的数 (最后一个是今天) */
    activity?: { commits30: number; daily: number[] };
};

export type GithubYear = {
    total: number;
    commits: number;
    prs: number;
    issues: number;
    reviews: number;
    /** 私有贡献部分 (主页仓库配了 PAT 时才有) */
    private?: number;
};

/** 近 N 天按天 (与主页 README 卡片同口径: 有 HX-AIOA 数据时用它的, 编码时长取 WakaTime) */
export type GithubDay = { date: string; commits: number; prs: number; issues: number; reviews: number; hours: number };

/** HX-AIOA 的 14 天走势点, 字段同主页仓库 scripts/profile/trendChart.ts 的 TrendPoint */
export type GithubTrendPoint = {
    label: string;
    commits: number;
    prOpened: number;
    prMerged: number;
    prClosed: number;
    issueOpened: number;
    issueClosed: number;
    issueDropped?: number;
    prComments: number;
    issueComments: number;
    reviews: number;
};

export type GithubProfileStats = {
    name: string;
    scope: string;
    /** 主页仓库那边统计的时间 (原样字符串) */
    statsAt: string;
    followers: number;
    /** 主页仓库统计的星数与自有仓库数 (README 磁贴同一个数) */
    stars: number;
    repos: number;
    year: GithubYear | null;
    streak: { current: number; longest: number } | null;
    /** 近一年贡献日历: [YYYY-MM-DD, 当天贡献数] */
    calendar: [string, number][];
    recent: GithubDay[];
    trend: { points: GithubTrendPoint[]; hours: number[]; backfillDone: boolean } | null;
    /** 代码字节数, 按大小降序 */
    languages: { name: string; color: string; size: number }[];
};

/**
 * data/githubProfile.ts 的整体形状: 仓库列表 + 主页仓库算好的贡献统计.
 * .agents/notes/implemented/feature/2026-11-29-github-sync-and-home-stats.md
 */
export type GithubProfileData = {
    login: string;
    /** 同步时间 ISO 8601 */
    syncedAt: string;
    repos: GithubRepo[];
    profile: GithubProfileStats | null;
};
