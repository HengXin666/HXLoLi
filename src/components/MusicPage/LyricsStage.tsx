/**
 * 播放器页面的大歌词面板: 顶部切换 特效歌词 / 朴素歌词.
 * 特效模式不新建渲染器: 登记一个停靠位, 全站唯一的 AssLyrics 把画布 portal 进来; 离开页面或切到朴素模式即撤销.
 */
import { LYRIC_VIEWS, useLyricView, type LyricView } from '@site/src/utils/music/lyricView';
import { setLyricsDock } from '@site/src/utils/music/lyricsDock';
import { pickLyric } from '@site/src/utils/music/musicDataLoader';
import { useMusicStore } from '@site/src/utils/music/musicStore';
import React, { useCallback, useEffect } from 'react';
import { FaExpand } from 'react-icons/fa';
import PlainLyrics from './PlainLyrics';
import styles from './LyricsStage.module.css';

function EffectDock(): React.ReactElement {
    const pl = useMusicStore((s) => s.playlist);
    const trackIndex = useMusicStore((s) => s.trackIndex);
    const lyricChoice = useMusicStore((s) => s.lyricChoice);
    const lyric = pickLyric(pl[trackIndex], lyricChoice);
    const dockRef = useCallback((el: HTMLDivElement | null) => setLyricsDock(el), []);
    useEffect(() => () => setLyricsDock(null), []);
    return (
        <div className={styles.dockBox}>
            <div ref={dockRef} className={styles.dock} data-empty={!lyric || undefined}>
                {!lyric && <span className={styles.dockHint}>{pl.length ? '这首歌没有歌词' : '播放列表加载中…'}</span>}
            </div>
        </div>
    );
}

export default function LyricsStage(): React.ReactElement {
    const view = useLyricView((s) => s.view);
    const setView = useLyricView((s) => s.setView);
    const showRuby = useLyricView((s) => s.showRuby);
    const showTranslation = useLyricView((s) => s.showTranslation);
    const toggleRuby = useLyricView((s) => s.toggleRuby);
    const toggleTranslation = useLyricView((s) => s.toggleTranslation);
    const toggleLyricsFullscreen = useMusicStore((s) => s.toggleLyricsFullscreen);

    return (
        <section className={styles.stage} aria-label="歌词">
            <header className={styles.head}>
                <div className={styles.seg} role="radiogroup" aria-label="歌词显示方式">
                    {(Object.keys(LYRIC_VIEWS) as LyricView[]).map((v) => (
                        <button key={v} type="button" role="radio" aria-checked={view === v} data-on={view === v || undefined}
                            className={styles.segItem} title={LYRIC_VIEWS[v].hint} onClick={() => setView(v)}>
                            {LYRIC_VIEWS[v].label}
                        </button>
                    ))}
                </div>
                <div className={styles.tools}>
                    {view === 'plain' ? (
                        <>
                            <button type="button" className={styles.tool} data-on={showRuby || undefined} aria-pressed={showRuby} onClick={toggleRuby} title="日文汉字注音">注音</button>
                            <button type="button" className={styles.tool} data-on={showTranslation || undefined} aria-pressed={showTranslation} onClick={toggleTranslation} title="中文翻译">翻译</button>
                        </>
                    ) : (
                        <button type="button" className={styles.tool} onClick={toggleLyricsFullscreen} title="全屏特效歌词 (悬停顶部有工具栏, 可退出)" aria-label="全屏">
                            <FaExpand size={11} />
                        </button>
                    )}
                </div>
            </header>
            <div className={styles.body} data-view={view}>
                {view === 'effect' ? <EffectDock /> : <PlainLyrics />}
            </div>
        </section>
    );
}
