// 首页「GitHub」一节要画的卡片: 与 HengXin666/HengXin666 的 scripts/profile/render.ts 同一套组合与口径
// (6 张数据磁贴, 走势合一图 / 30 天折线, 语言占比条, 前 6 种语言格), 数据来自 data/githubProfile.ts.

import type { GithubProfileData } from "../types";
import { activityChart, langBar, langCell, tile } from "./cards";
import { fmt, W } from "./theme";
import { trendChart } from "./trendChart";

const LOGIN = "HengXin666";
const q = (s: string) => encodeURIComponent(s);
const search = (query: string, type: string) => `https://github.com/search?q=${q(query)}&type=${type}&s=created&o=desc`;
export const LINKS = {
  profile: `https://github.com/${LOGIN}`,
  commits: `https://github.com/search?q=${q(`author:${LOGIN}`)}&type=commits&s=author-date&o=desc`,
  prs: search(`author:${LOGIN} is:pr`, "pullrequests"),
  issues: search(`author:${LOGIN} is:issue`, "issues"),
  stars: `https://github.com/${LOGIN}?tab=repositories&sort=stargazers`,
  repos: `https://github.com/${LOGIN}?tab=repositories`,
  wakatime: `https://github.com/${LOGIN}/${LOGIN}/blob/main/data/history.json`,
  language: (name: string) => `https://github.com/${LOGIN}?tab=repositories&language=${q(name.toLowerCase())}`,
};

export type Card = { key: string; href: string; alt: string; svg: string; width: number };

export function buildCards(data: GithubProfileData): { tiles: Card[]; chart: Card | null; langs: Card | null; langCells: Card[] } {
  const p = data.profile;
  if (!p || !p.year) return { tiles: [], chart: null, langs: null, langCells: [] };
  const recent = p.recent;
  const n = Math.max(1, recent.length);
  const col = (k: "commits" | "prs" | "issues" | "hours") => recent.map((d) => d[k]);
  const sum = (k: "commits" | "prs" | "issues" | "hours") => col(k).reduce((a, b) => a + b, 0);
  const defs = [
    { href: LINKS.profile, icon: "activity", color: "var(--pk)", value: fmt(p.year.total), label: "贡献", spark: p.calendar.slice(-n).map(([, c]) => c), sub: p.scope === "all" ? `近一年 · 含私有 ${fmt(p.year.private ?? 0)}` : "近一年 · 仅公开" },
    { href: LINKS.commits, icon: "commit", color: "var(--pk)", value: fmt(p.year.commits), label: "提交", spark: col("commits"), sub: `近 ${n} 天 ${fmt(sum("commits"))}` },
    { href: LINKS.prs, icon: "pr", color: "var(--pu)", value: fmt(p.year.prs), label: "PR", spark: col("prs"), sub: `近 ${n} 天 ${fmt(sum("prs"))}` },
    { href: LINKS.issues, icon: "issue", color: "var(--or)", value: fmt(p.year.issues), label: "Issue", spark: col("issues"), sub: `近 ${n} 天 ${fmt(sum("issues"))}` },
    { href: LINKS.stars, icon: "star", color: "#e3b341", value: fmt(p.stars), label: "Star", spark: [] as number[], sub: `${p.repos} 个仓库` },
    { href: LINKS.wakatime, icon: "clock", color: "var(--cy)", value: `${sum("hours").toFixed(0)}h`, label: "编码", spark: col("hours"), sub: `近 ${n} 天 · 日均 ${(sum("hours") / n).toFixed(1)}h` },
  ];
  const tiles = defs.map((t, i) => ({
    key: `tile-${i}`,
    href: t.href,
    alt: `${t.label} ${t.value}`,
    width: W / 6,
    svg: tile({ ...t, spark: t.spark.length ? t.spark : Array(n).fill(0), i }),
  }));

  const streak = p.streak ?? { current: 0, longest: 0 };
  const chart: Card | null = p.trend
    ? { key: "trend", href: LINKS.profile, alt: `近 ${p.trend.points.length} 天 GitHub 走势`, width: W, svg: trendChart(p.trend.points, p.trend.hours, streak, p.trend.backfillDone) }
    : recent.length
      ? { key: "activity", href: LINKS.profile, alt: `近 ${n} 天 GitHub 动态`, width: W, svg: activityChart(recent, streak, p.scope) }
      : null;

  const total = p.languages.reduce((s, l) => s + l.size, 0) || 1;
  const langs: Card | null = p.languages.length
    ? { key: "langs", href: LINKS.repos, alt: "语言占比", width: W, svg: langBar(p.languages, p.repos) }
    : null;
  const top = p.languages[0] ? (p.languages[0].size / total) * 100 : 1;
  const langCells = p.languages.slice(0, 6).map((l, i) => {
    const pct = (l.size / total) * 100;
    return { key: `lang-${i}`, href: LINKS.language(l.name), alt: `${l.name} ${pct.toFixed(1)}%`, width: W / 6, svg: langCell({ name: l.name, color: l.color, pct, max: top, i }) };
  });
  return { tiles, chart, langs, langCells };
}
