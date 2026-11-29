import useBaseUrl from '@docusaurus/useBaseUrl';
import React, { useEffect, useRef } from 'react';

import {
    type EdgeKind,
    type ProjectRelation,
    projectById,
    relationsOf,
} from '@site/data/ecosystem';

import styles from './home.module.css';

type Props = {
    projectId: string | null;
    onSelect: (id: string) => void;
    onClose: () => void;
};

/** 详情卡里一条关系的说法. out: 本仓库用到对方; in: 对方用到本仓库. */
function relationLabel(direction: 'out' | 'in', kind: EdgeKind, otherName: string): string {
    if (direction === 'out') {
        if (kind === 'depends') return `依赖 ${otherName}`;
        if (kind === 'submodule') return `把 ${otherName} 收为子模块`;
        if (kind === 'workflow') return `工作流用到 ${otherName}`;
        if (kind === 'data') return `读取 ${otherName} 的数据`;
        return `派生自 ${otherName}`;
    }
    if (kind === 'depends') return `被 ${otherName} 依赖`;
    if (kind === 'submodule') return `是 ${otherName} 的子模块`;
    if (kind === 'workflow') return `被 ${otherName} 的工作流用到`;
    if (kind === 'data') return `数据被 ${otherName} 读取`;
    return `派生出 ${otherName}`;
}

function RelationList({ title, items, onSelect }: { title: string; items: ProjectRelation[]; onSelect: (id: string) => void }): React.ReactElement | null {
    if (items.length === 0) return null;
    return (
        <>
            <h3 className={styles.relationsHead}>{title} ({items.length})</h3>
            <ul className={styles.relations}>
                {items.map((relation) => {
                    const other = projectById[relation.otherId];
                    if (!other) return null;
                    return (
                        <li key={`${relation.direction}-${relation.kind}-${relation.otherId}`}>
                            <button type="button" onClick={() => onSelect(other.id)}>
                                <strong>
                                    {relationLabel(relation.direction, relation.kind, other.name)}
                                    {relation.inferred ? ' · 推断' : ''}
                                </strong>
                                <small>{relation.evidence}</small>
                            </button>
                        </li>
                    );
                })}
            </ul>
        </>
    );
}

export default function ProjectDetail({ projectId, onSelect, onClose }: Props): React.ReactElement | null {
    const closeRef = useRef<HTMLButtonElement>(null);
    const project = projectId ? projectById[projectId] : undefined;
    const image = useBaseUrl(project?.image ?? '/');

    useEffect(() => {
        if (!project) return undefined;
        const previous = document.body.style.overflow;
        document.body.style.overflow = 'hidden';
        closeRef.current?.focus();
        const onKey = (event: KeyboardEvent) => {
            if (event.key === 'Escape') onClose();
        };
        window.addEventListener('keydown', onKey);
        return () => {
            document.body.style.overflow = previous;
            window.removeEventListener('keydown', onKey);
        };
    }, [project, onClose]);

    if (!project) return null;

    const relations = relationsOf(project.id);
    const uses = relations.filter((r) => r.direction === 'out');
    const usedBy = relations.filter((r) => r.direction === 'in');
    const placeholder = project.image?.endsWith('.svg') ?? false;

    return (
        <>
            <button type="button" className={styles.backdrop} aria-label="关闭项目详情" onClick={onClose} />
            <aside className={styles.panel} role="dialog" aria-modal="true" aria-labelledby="project-detail-title">
                <div className={styles.panelBar}>
                    <span>用到 {uses.length} · 被用到 {usedBy.length}</span>
                    <button ref={closeRef} type="button" className={styles.close} onClick={onClose} aria-label="关闭">
                        ×
                    </button>
                </div>
                {project.image && (
                    <img
                        src={image}
                        alt={project.name}
                        className={placeholder ? styles.contain : undefined}
                    />
                )}
                <div className={styles.panelBody}>
                    <h2 id="project-detail-title">{project.name}</h2>
                    <p>{project.summary}</p>
                    {project.stack.length > 0 && (
                        <ul className={styles.chips}>
                            {project.stack.map((item) => (
                                <li key={item}>{item}</li>
                            ))}
                        </ul>
                    )}
                    <div className={styles.panelLinks}>
                        <a href={project.repo} target="_blank" rel="noopener noreferrer">GitHub</a>
                        {project.demo && (
                            <a href={project.demo} target="_blank" rel="noopener noreferrer">演示</a>
                        )}
                        {project.docs && (
                            <a href={project.docs} target="_blank" rel="noopener noreferrer">文档</a>
                        )}
                    </div>
                    <p className={styles.caption}>最近推送 {project.pushedAt}</p>
                    <RelationList title="用到" items={uses} onSelect={onSelect} />
                    <RelationList title="被用到" items={usedBy} onSelect={onSelect} />
                    {relations.length === 0 && <p className={styles.caption}>没有发现与其它仓库的依赖.</p>}
                </div>
            </aside>
        </>
    );
}
