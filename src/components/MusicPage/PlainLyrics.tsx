/**
 * 朴素歌词: 多行滚动列表, 当前句高亮并跟随; 日文汉字用 <ruby> 显示注音, 翻译另起一行; 点任意一句跳到那里.
 * 手动滚动后暂停跟随, 3 秒后或点「回到当前」恢复.
 */
import { pickLyric } from '@site/src/utils/music/musicDataLoader';
import { useMusicStore } from '@site/src/utils/music/musicStore';
import { usePlainLyrics } from '@site/src/utils/music/plainLyricSource';
import { currentLineIndex, type PlainLine } from '@site/src/utils/music/plainLyrics';
import { useLyricView } from '@site/src/utils/music/lyricView';
import React, { useCallback, useEffect, useRef, useState } from 'react';
import styles from './PlainLyrics.module.css';

/** 手动滚动后多久恢复自动跟随 (ms) */
const FOLLOW_RESUME_MS = 3000;

function Line({ line, state, showRuby, showTranslation, onSeek }: {
    line: PlainLine;
    state: 'past' | 'current' | 'future';
    showRuby: boolean;
    showTranslation: boolean;
    onSeek: (t: number) => void;
}): React.ReactElement {
    return (
        <li className={styles.line} data-state={state}>
            <button type="button" className={styles.lineBtn} onClick={() => onSeek(line.start)} title="从这一句开始播放">
                <span className={styles.main} lang="ja">
                    {line.segs.map((s, i) => (s.ruby && showRuby
                        ? <ruby key={i}>{s.text}<rp>(</rp><rt>{s.ruby}</rt><rp>)</rp></ruby>
                        : <React.Fragment key={i}>{s.text}</React.Fragment>))}
                </span>
                {showTranslation && line.translation && <span className={styles.tr} lang="zh">{line.translation}</span>}
            </button>
        </li>
    );
}

/**
 * 朴素歌词面板: 当前句跟随, 点句跳转
 * .agents/notes/implemented/feature/2026-12-12-music-player-page.md
 */
export default function PlainLyrics(): React.ReactElement {
    const pl = useMusicStore((s) => s.playlist);
    const trackIndex = useMusicStore((s) => s.trackIndex);
    const lyricChoice = useMusicStore((s) => s.lyricChoice);
    const seek = useMusicStore((s) => s.seek);
    const play = useMusicStore((s) => s.play);
    const isPlaying = useMusicStore((s) => s.isPlaying);
    const showRuby = useLyricView((s) => s.showRuby);
    const showTranslation = useLyricView((s) => s.showTranslation);

    const track = pl[trackIndex] ?? null;
    const lyric = pickLyric(track, lyricChoice);
    const state = usePlainLyrics(lyric);
    const lines = state.kind === 'ready' ? state.data.lines : null;

    const [cur, setCur] = useState(-1);
    const [following, setFollowing] = useState(true);
    const listRef = useRef<HTMLOListElement>(null);
    const resumeTimer = useRef<number | undefined>(undefined);
    /** 程序滚动期间的 scroll 事件不算手动 */
    const autoScrolling = useRef(false);

    // 当前句: rAF 里读插值时间, 只有句子变了才触发渲染
    useEffect(() => {
        if (!lines) { setCur(-1); return; }
        let raf = 0;
        let last = -2;
        const tick = (): void => {
            const i = currentLineIndex(lines, useMusicStore.getState().getInterpolatedTime());
            if (i !== last) { last = i; setCur(i); }
            raf = requestAnimationFrame(tick);
        };
        raf = requestAnimationFrame(tick);
        return () => cancelAnimationFrame(raf);
    }, [lines]);

    const scrollToCurrent = useCallback((smooth: boolean) => {
        const list = listRef.current;
        const el = list?.querySelector<HTMLElement>('[data-state="current"]');
        if (!list || !el) return;
        autoScrolling.current = true;
        list.scrollTo({ top: el.offsetTop - list.clientHeight / 2 + el.clientHeight / 2, behavior: smooth ? 'smooth' : 'auto' });
        window.setTimeout(() => { autoScrolling.current = false; }, smooth ? 600 : 50);
    }, []);

    useEffect(() => { if (following) scrollToCurrent(true); }, [cur, following, scrollToCurrent]);
    // 换歌 / 切换注音翻译后行高变了, 立刻对齐
    useEffect(() => { scrollToCurrent(false); }, [lines, showRuby, showTranslation, scrollToCurrent]);
    useEffect(() => () => window.clearTimeout(resumeTimer.current), []);

    const onUserScroll = (): void => {
        if (autoScrolling.current) return;
        setFollowing(false);
        window.clearTimeout(resumeTimer.current);
        resumeTimer.current = window.setTimeout(() => setFollowing(true), FOLLOW_RESUME_MS);
    };

    const onSeek = useCallback((t: number) => {
        seek(t);
        if (!isPlaying) play();
        setFollowing(true);
    }, [seek, play, isPlaying]);

    if (!track) return <div className={styles.empty}>播放列表加载中…</div>;
    if (state.kind === 'none') return <div className={styles.empty}>这首歌没有歌词</div>;
    if (state.kind === 'loading') {
        return (
            <div className={styles.empty} role="progressbar" aria-valuenow={Math.round(state.progress * 100)} aria-label="歌词下载进度">
                <span>歌词加载中 {Math.round(state.progress * 100)}%</span>
                <span className={styles.bar}><span style={{ transform: `scaleX(${state.progress})` }} /></span>
            </div>
        );
    }
    if (state.kind === 'error') return <div className={styles.empty}>歌词加载失败: {state.message}</div>;
    if (state.data.lines.length === 0) {
        return <div className={styles.empty}>这份歌词全部画成了图形, 没有可提取的文字, 请切到特效歌词</div>;
    }

    return (
        <div className={styles.wrap}>
            <ol ref={listRef} className={styles.list} onWheel={onUserScroll} onTouchMove={onUserScroll} aria-label="歌词">
                {state.data.lines.map((line, i) => (
                    <Line
                        key={`${line.start}-${i}`}
                        line={line}
                        state={i === cur ? 'current' : i < cur ? 'past' : 'future'}
                        showRuby={showRuby}
                        showTranslation={showTranslation}
                        onSeek={onSeek}
                    />
                ))}
            </ol>
            {!following && (
                <button type="button" className={styles.resume} onClick={() => { setFollowing(true); scrollToCurrent(true); }}>
                    回到当前
                </button>
            )}
        </div>
    );
}
