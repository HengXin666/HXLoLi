import React, { useMemo, useState } from 'react';
import Link from '@docusaurus/Link';
import useBaseUrl from '@docusaurus/useBaseUrl';
import Layout from '@theme/Layout';
import BlogWithCats from '@site/src/components/BlogWithCats';
import { githubProfile } from '@site/data/githubProfile';
import { PROJECT_SINCE, projects, Tags, type Project } from '@site/data/projectData';

import styles from './projects.module.css';

type Row = Project & { language: string; commits30: number };
type SortKey = 'hot' | 'pushed' | 'stars';
type Scope = 'hot' | 'year' | 'all';

const SORTS: { key: SortKey; label: string }[] = [
    { key: 'hot', label: '活跃' },
    { key: 'pushed', label: '推送' },
    { key: 'stars', label: 'Star' },
];

function Card ({ p }: { p: Row }) {
    const src = useBaseUrl(p.preview ? `/${p.preview.replace(/^\//, '')}` : '/');
    return (
        <li className={styles.card}>
            <a className={styles.coverLink} href={p.url} target="_blank" rel="noopener noreferrer" tabIndex={-1} aria-hidden="true">
                {p.preview ? (
                    <img className={styles.cover} src={src} alt="" loading="lazy" decoding="async" width={600} height={300}
                        style={p.coverPosition ? { objectPosition: p.coverPosition } : undefined} />
                ) : (
                    <span className={styles.blank}>{p.title.slice(0, 1)}</span>
                )}
            </a>
            <div className={styles.body}>
                <a className={styles.title} href={p.url} target="_blank" rel="noopener noreferrer">{p.title}</a>
                <p className={styles.desc}>{p.description}</p>
                {p.hot && <p className={styles.activity}>近 30 天 {p.commits30} 次提交</p>}
            </div>
            <div className={styles.foot}>
                <span className={styles.tags}>
                    {p.tags.slice(0, 2).map((t) => (
                        <span key={t} className={styles.tag}><i style={{ background: Tags[t].color }} />{Tags[t].label}</span>
                    ))}
                </span>
                <span className={styles.meta}>
                    {p.language && <span>{p.language}</span>}
                    <span className={styles.stars}>★ {p.stars}</span>
                    <time>{p.pushedAt}</time>
                    {p.website && <a href={p.website} target="_blank" rel="noopener noreferrer">演示</a>}
                </span>
            </div>
        </li>
    );
}

/**
 * /projects: 全部公开项目一次铺开 (首页条带只转近一年的前 24 个, 要等它转).
 * 外壳与首页一样套 BlogWithCats (两侧猫娘与正文底), 卡片沿用首页项目卡的写法; 数据与首页同源 (data/projectData.ts 合并 data/githubProfile.ts),
 * 在做的 (近 30 天提交最多) 排最前, 可按范围 / 语言筛选, 按活跃 / 推送 / Star 排序.
 * .agents/notes/implemented/feature/2026-11-29-projects-overview-page.md
 */
export default function ProjectsPage (): React.ReactElement {
    const rows = useMemo<Row[]>(() => {
        const byUrl = new Map(githubProfile.repos.map((r) => [r.url.toLowerCase(), r]));
        return projects.map((p) => {
            const r = byUrl.get(p.url.toLowerCase());
            return { ...p, language: r?.language ?? '', commits30: r?.activity?.commits30 ?? 0 };
        });
    }, []);
    const [scope, setScope] = useState<Scope>('year');
    const [lang, setLang] = useState('');
    const [sort, setSort] = useState<SortKey>('hot');

    const counts = {
        hot: rows.filter((p) => p.hot).length,
        year: rows.filter((p) => p.pushedAt >= PROJECT_SINCE).length,
        all: rows.length,
    };
    const scopes: { key: Scope; label: string; n: number }[] = [
        { key: 'hot', label: '在做', n: counts.hot },
        { key: 'year', label: '近一年', n: counts.year },
        { key: 'all', label: '全部', n: counts.all },
    ];
    const inScope = rows.filter((p) => (scope === 'hot' ? !!p.hot : scope === 'year' ? p.pushedAt >= PROJECT_SINCE : true));
    const langs = [...inScope.reduce((m, p) => (p.language ? m.set(p.language, (m.get(p.language) ?? 0) + 1) : m), new Map<string, number>())]
        .sort((a, b) => b[1] - a[1]);
    const shown = inScope
        .filter((p) => !lang || p.language === lang)
        .sort((a, b) => {
            if (sort === 'stars') return b.stars - a.stars || b.pushedAt.localeCompare(a.pushedAt);
            if (sort === 'pushed') return b.pushedAt.localeCompare(a.pushedAt);
            return (a.hot ?? 99) - (b.hot ?? 99) || b.pushedAt.localeCompare(a.pushedAt);
        });

    return (
        <Layout title="项目" description="Heng_Xin 的公开项目, 每天从 GitHub 同步">
            <BlogWithCats contentWidth={1180}>
                <div className={styles.page}>
                    <header className={styles.head}>
                        <h1>项目</h1>
                        <p>{counts.all} 个公开项目, 同步于 {githubProfile.syncedAt.slice(0, 10)} · <Link to="/#projects">回首页</Link></p>
                    </header>

                    <div className={styles.bar}>
                        <div className={styles.tabs} role="tablist" aria-label="范围">
                            {scopes.map((s) => (
                                <button key={s.key} type="button" role="tab" aria-selected={scope === s.key}
                                    className={scope === s.key ? styles.tabOn : styles.tab}
                                    onClick={() => { setScope(s.key); setLang(''); }}>
                                    {s.label}<span className={styles.count}>{s.n}</span>
                                </button>
                            ))}
                        </div>
                        <div className={styles.sort} role="radiogroup" aria-label="排序">
                            <span>排序</span>
                            {SORTS.map((s) => (
                                <button key={s.key} type="button" role="radio" aria-checked={sort === s.key}
                                    className={sort === s.key ? styles.linkOn : styles.link} onClick={() => setSort(s.key)}>
                                    {s.label}
                                </button>
                            ))}
                        </div>
                    </div>

                    {langs.length > 1 && (
                        <div className={styles.langs} role="radiogroup" aria-label="语言">
                            <span>语言</span>
                            <button type="button" role="radio" aria-checked={!lang} className={!lang ? styles.linkOn : styles.link} onClick={() => setLang('')}>全部</button>
                            {langs.map(([l, n]) => (
                                <button key={l} type="button" role="radio" aria-checked={lang === l}
                                    className={lang === l ? styles.linkOn : styles.link} onClick={() => setLang(lang === l ? '' : l)}>
                                    {l} <span className={styles.count}>{n}</span>
                                </button>
                            ))}
                        </div>
                    )}

                    {shown.length > 0 ? (
                        <ul className={styles.grid}>{shown.map((p) => <Card key={p.url} p={p} />)}</ul>
                    ) : (
                        <p className={styles.empty}>这个条件下没有项目.</p>
                    )}
                </div>
            </BlogWithCats>
        </Layout>
    );
}
