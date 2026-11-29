import React, { type ReactNode, useMemo, useState } from "react";
import Link from "@docusaurus/Link";
import { translate } from "@docusaurus/Translate";
import { PageMetadata } from "@docusaurus/theme-common";
import Layout from "@theme/Layout";
import BlogWithCats from "@site/src/components/BlogWithCats";
import { type Variants, motion } from "framer-motion";
import useDocusaurusContext from "@docusaurus/useDocusaurusContext";
import { useActorMap, useAnimeRecordMap, useAnimeRecords } from "@site/src/utils/anime/animeStore";
import useQuery from "@site/src/utils/url/useQuery";
import { toAnimeCdnUrl } from "@site/src/utils/cdn/linkJsDelivr";
import styles from "./CvPage.module.css";
import Tooltip from "@site/src/components/common/Tooltip";
import MDXA from "@site/src/theme/MDXComponents/A";
import HXGiscus from "@site/src/components/Giscus";
import ZoomImage from "@site/src/components/common/ZoomImage";

// ================= 类型 =================

/** 声优在一部番里的出演: 一部番一条, 同番多个角色合并 */
type Role = {
    animeId: number;
    kyaraIds: number[];
    /** 解析后的放送日期; null = 未定档 (番剧还没播, 数据里没有日期) */
    date: ParsedDate | null;
};

type ParsedDate = { year: string; month: string | null; day: string | null; sortKey: string };

/** 按年份分的一组; 未定档单独成组, key 为 TBD_KEY */
type RoleGroup = {
    key: string;
    label: string;
    roles: Role[];
    kyaraCount: number;
};

const TBD_KEY = "tbd";

// ================= 动画 (与番剧 UI 套件同口径: 0.55s, 每项按序号 % 8 × 40ms 错开) =================

const hxEase = [0.22, 1, 0.36, 1] as const;

const itemVariants: Variants = {
    from: { opacity: 0, y: 12 },
    to: (i: number) => ({
        opacity: 1,
        y: 0,
        transition: { duration: 0.45, ease: hxEase, delay: (i % 8) * 0.04 },
    }),
};

// ================= 辅助函数 =================

/**
 * 只认字符串里的年月日, 不走 new Date(): "2024-01-01" 会被当成 UTC 零点, 在西半球时区显示成前一天.
 * 没有日期 / 年份不合理 (缺省值 1970, 0000 之类) 一律视为未定档, 不再显示成时间戳 0.
 * .agents/notes/implemented/feature/2026-11-29-cv-page-timeline.md
 */
function parseAirDate (raw: unknown): ParsedDate | null {
    if (typeof raw !== "string") return null;
    const m = /^(\d{4})(?:-(\d{1,2}))?(?:-(\d{1,2}))?/.exec(raw.trim());
    if (!m) return null;
    const yearNum = Number(m[1]);
    if (yearNum < 1900 || (yearNum === 1970 && m[2] === "01" && m[3] === "01")) return null;
    const month = m[2] ? m[2].padStart(2, "0") : null;
    const day = m[3] ? m[3].padStart(2, "0") : null;
    return { year: m[1]!, month, day, sortKey: `${m[1]}-${month ?? "00"}-${day ?? "00"}` };
}

function dateText (d: ParsedDate | null): string {
    if (!d) return "TBD";
    if (!d.month) return "--";
    return d.day ? `${d.month}-${d.day}` : `${d.month}月`;
}

/** 分组: 未定档在最上 (还没播的就是最新的), 其余年份倒序; 组内按日期倒序 */
function groupRoles (roles: Role[]): RoleGroup[] {
    const byKey = new Map<string, Role[]>();
    for (const r of roles) {
        const key = r.date ? r.date.year : TBD_KEY;
        const list = byKey.get(key) ?? [];
        list.push(r);
        byKey.set(key, list);
    }
    const groups = Array.from(byKey, ([key, list]) => ({
        key,
        label: key === TBD_KEY ? "未定档" : key,
        roles: list.sort((a, b) => (b.date?.sortKey ?? "").localeCompare(a.date?.sortKey ?? "") || b.animeId - a.animeId),
        kyaraCount: list.reduce((acc, r) => acc + r.kyaraIds.length, 0),
    }));
    return groups.sort((a, b) => {
        if (a.key === TBD_KEY) return -1;
        if (b.key === TBD_KEY) return 1;
        return b.key.localeCompare(a.key);
    });
}

const groupAnchor = (key: string) => `cv-year-${key}`;

// ================= 悬浮卡 =================

/**
 * 悬浮卡里的图片先占好固定比例的位置 (aspect-ratio), 图片加载前后卡片尺寸不变,
 * 卡片就不会长高盖住触发的文字 → 不会 "移出触发点 → 卡片消失 → 又移回来" 反复闪.
 * 点图看大图仍走 ZoomImage, 图片查看器自己管缩放与平移, 不复用幻灯架构图那套
 * .agents/notes/implemented/feature/2026-09-27-image-viewer-zoom-and-pan.md
 */
function TipCard ({ src, kind, children }: { src: string; kind: "cover" | "kyara"; children: ReactNode }) {
    return (
        <>
            <ZoomImage
                src={src}
                loading="lazy"
                decoding="async"
                className={`${styles.tipImg} ${kind === "cover" ? styles.tipCover : styles.tipKyara}`}
            />
            <p className={styles.tipName}>{children}</p>
        </>
    );
}

// ================= 组件 =================

function RoleItem ({ role, index }: { role: Role; index: number }) {
    const { siteConfig } = useDocusaurusContext();
    const animeRecordMap = useAnimeRecordMap(siteConfig.baseUrl);
    const animeRecord = animeRecordMap.get(role.animeId);
    const anime = animeRecord?.anime_data;

    return (
        <motion.li
            className={styles.item}
            custom={index}
            initial="from"
            whileInView="to"
            viewport={{ once: true, amount: 0.2 }}
            variants={itemVariants}
        >
            <time className={`${styles.time} ${role.date ? "" : styles.timeTbd}`.trim()}>
                {dateText(role.date)}
            </time>
            <div className={styles.body}>
                {anime ? (
                    <Link className={styles.anime} to={`${siteConfig.baseUrl}anime/details?id=${role.animeId}`}>
                        <Tooltip
                            width={220}
                            content={
                                <TipCard src={toAnimeCdnUrl(`/data/anime/${role.animeId}.jpg`)} kind="cover">
                                    「{anime.name}」
                                </TipCard>
                            }
                        >
                            <span>{anime.name_cn || anime.name}</span>
                        </Tooltip>
                    </Link>
                ) : (
                    <span className={styles.anime}>未知动画</span>
                )}
                {role.kyaraIds.length > 0 && (
                    <span className={styles.roles}>
                        {role.kyaraIds.map((kyaraId) => {
                            const character = anime?.characters.find((c) => c.id === kyaraId);
                            return (
                                <Tooltip
                                    key={kyaraId}
                                    width={200}
                                    selectable
                                    content={
                                        <TipCard src={toAnimeCdnUrl(`/data/kyara/${kyaraId}.jpg`)} kind="kyara">
                                            <MDXA href={`https://bgm.tv/character/${kyaraId}`}>{`「${character?.name || "とあるキャラ"}」`}</MDXA>
                                        </TipCard>
                                    }
                                >
                                    <span className={styles.role} tabIndex={0}>
                                        {character?.name_cn || character?.name || "未知角色"}
                                    </span>
                                </Tooltip>
                            );
                        })}
                    </span>
                )}
            </div>
        </motion.li>
    );
}

function GroupSection ({ group, collapsed, onToggle }: { group: RoleGroup; collapsed: boolean; onToggle: () => void }) {
    return (
        <section className={styles.group} id={groupAnchor(group.key)}>
            <button
                type="button"
                className={`${styles.groupHead} ${collapsed ? styles.collapsed : ""}`.trim()}
                aria-expanded={!collapsed}
                onClick={onToggle}
            >
                <span className={styles.chevron} aria-hidden="true">▾</span>
                <h3 className={`${styles.groupTitle} ${group.key === TBD_KEY ? styles.groupTitleTbd : ""}`.trim()}>{group.label}</h3>
                <span className={styles.groupMeta}>
                    {group.roles.length} 部 · {group.kyaraCount} 个角色
                </span>
                <span className={styles.groupLine} aria-hidden="true" />
            </button>
            {!collapsed && (
                <ol className={styles.list}>
                    {group.roles.map((role, i) => (
                        <RoleItem key={role.animeId} role={role} index={i} />
                    ))}
                </ol>
            )}
        </section>
    );
}

function GroupsTimeline ({ groups }: { groups: RoleGroup[] }) {
    const [collapsed, setCollapsed] = useState<ReadonlySet<string>>(() => new Set());
    const toggle = (key: string) => setCollapsed((prev) => {
        const next = new Set(prev);
        if (next.has(key)) next.delete(key);
        else next.add(key);
        return next;
    });
    const allCollapsed = collapsed.size === groups.length;

    return (
        <div className={styles.timeline}>
            {groups.length > 1 && (
                <nav className={styles.yearNav} aria-label="按年份跳转">
                    {groups.map((g) => (
                        <a
                            key={g.key}
                            className={styles.yearChip}
                            href={`#${groupAnchor(g.key)}`}
                            onClick={() => collapsed.has(g.key) && toggle(g.key)}
                        >
                            {g.label}<sup>{g.roles.length}</sup>
                        </a>
                    ))}
                    <button
                        type="button"
                        className={styles.yearChipGhost}
                        onClick={() => setCollapsed(allCollapsed ? new Set() : new Set(groups.map((g) => g.key)))}
                    >
                        {allCollapsed ? "全部展开" : "全部收起"}
                    </button>
                </nav>
            )}
            {groups.map((g) => (
                <GroupSection key={g.key} group={g} collapsed={collapsed.has(g.key)} onToggle={() => toggle(g.key)} />
            ))}
        </div>
    );
}

// ================= 主页面组件 =================

export default function CvPage (): ReactNode {
    const query = useQuery();
    const idParam = query.get("id");
    const actorId = idParam ? parseInt(idParam, 10) : null;

    const { siteConfig } = useDocusaurusContext();
    const records = useAnimeRecords(siteConfig.baseUrl);
    const actorMap = useActorMap(siteConfig.baseUrl);

    const currentActor = actorId ? actorMap.get(actorId) : null;

    const groups = useMemo(() => {
        if (!actorId || !records) return [];
        const byAnime = new Map<number, Role>();
        records.forEach((record) => {
            const anime = record.anime_data;
            anime.characters
                .filter((char) => char.actor_ids.includes(actorId))
                .forEach((char) => {
                    const role = byAnime.get(anime.id) ?? { animeId: anime.id, kyaraIds: [], date: parseAirDate(anime.date) };
                    if (char.id && !role.kyaraIds.includes(char.id)) role.kyaraIds.push(char.id);
                    byAnime.set(anime.id, role);
                });
        });
        return groupRoles(Array.from(byAnime.values()));
    }, [actorId, records]);

    const totalKyara = groups.reduce((acc, g) => acc + g.kyaraCount, 0);
    const totalAnime = groups.reduce((acc, g) => acc + g.roles.length, 0);
    const years = groups.filter((g) => g.key !== TBD_KEY).map((g) => g.key);
    const span = years.length > 0 ? (years.length > 1 ? `${years[years.length - 1]} – ${years[0]}` : years[0]) : null;

    const title = currentActor
        ? `「${currentActor.name}」の出演記録`
        : translate({ message: "声优档案" });

    const description = currentActor
        ? `查看声优 ${currentActor.name} 的所有出演番剧与角色列表`
        : "声优出演记录归档";

    return (
        <>
            <PageMetadata title={title} description={description} />
            <Layout>
                <header className="hero hero--primary">
                    <div className="container">
                        <h2 className={styles.archiveTitle}>{title}</h2>
                        <p>
                            {currentActor
                                ? `共出演 ${totalAnime} 部作品, ${totalKyara} 个角色${span ? ` · ${span}` : ""}`
                                : "请在 URL 中指定 ?id=xxx 以查看声优信息"}
                        </p>
                    </div>
                </header>

                <BlogWithCats style={{
                    backgroundColor: "#2b2b2b",
                    padding: "20px",
                    display: "flex",
                    flexDirection: "column",
                    marginTop: "2rem",
                    marginBottom: "2rem",
                }}>
                    <div className="container" style={{ width: "95%" }}>
                        {currentActor &&
                            <>
                                <ZoomImage
                                    src={toAnimeCdnUrl(`/data/cv/${currentActor.id}.jpg`)}
                                    alt={currentActor.name}
                                    loading="lazy"
                                    decoding="async"
                                    className={styles.avatar}
                                />
                                <h3 style={{ textAlign: "center", marginBottom: "1rem" }}>
                                    <MDXA href={`https://bgm.tv/person/${currentActor.id}`}>{`「${currentActor.name}」`}</MDXA>
                                </h3>
                            </>}
                        {groups.length > 0 ? (
                            <GroupsTimeline groups={groups} />
                        ) : (
                            <div className="text--center margin-top--lg">
                                {actorId
                                    ? "暂无该声优的出演记录"
                                    : "无效的声优 ID 或未指定 ID"}
                            </div>
                        )}

                        {currentActor && <HXGiscus term={`anime/cv?id=${currentActor.id} ${title}`} />}
                    </div>
                </BlogWithCats>
            </Layout>
        </>
    );
}
