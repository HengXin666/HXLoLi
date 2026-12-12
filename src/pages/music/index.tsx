/**
 * 独立播放器页面 /music: 左栏正在播放 + 曲库, 右栏大歌词面板 (特效 / 朴素).
 * 页面只读写全局 useMusicStore, 与 Navbar 播放器, 跨标签页 Leader/Follower 是同一份播放状态, 不另开 audio.
 */
import LyricsStage from '@site/src/components/MusicPage/LyricsStage';
import NowPlaying from '@site/src/components/MusicPage/NowPlaying';
import { PlaylistTree } from '@site/src/components/MusicPlayer/MusicPlayerBar';
import { useLyricView } from '@site/src/utils/music/lyricView';
import { useMusicStore } from '@site/src/utils/music/musicStore';
import Layout from '@theme/Layout';
import React, { useEffect } from 'react';
import styles from './music.module.css';

function Library(): React.ReactElement | null {
    const pl = useMusicStore((s) => s.playlist);
    const trackIndex = useMusicStore((s) => s.trackIndex);
    const isPlaying = useMusicStore((s) => s.isPlaying);
    const setTrack = useMusicStore((s) => s.setTrack);
    if (pl.length === 0) return null;
    return (
        <section className={styles.library} aria-label="曲库">
            <PlaylistTree playlist={pl} trackIndex={trackIndex} isPlaying={isPlaying} onPick={setTrack} />
        </section>
    );
}

/** 页面背景: 当前封面的大面积模糊, 叠在 --hx-mesh 上 */
function Backdrop(): React.ReactElement {
    const cover = useMusicStore((s) => s.playlist[s.trackIndex]?.coverUrl);
    return (
        <div className={styles.backdrop} aria-hidden="true">
            {cover && <img key={cover} src={cover} alt="" className={styles.backdropImg} />}
        </div>
    );
}

/**
 * 播放器页面; 进入时收起 Navbar 下拉面板
 * .agents/notes/implemented/feature/2026-12-12-music-player-page.md
 */
export default function MusicPage(): React.ReactElement {
    const hydrate = useLyricView((s) => s.hydrate);
    const panelExpanded = useMusicStore((s) => s.panelExpanded);
    const closePanel = useMusicStore((s) => s.closePanel);
    useEffect(() => { hydrate(); }, [hydrate]);
    // 本页已经是完整播放器, 进来时收起 Navbar 的下拉面板
    useEffect(() => { if (panelExpanded) closePanel(); }, []); // eslint-disable-line react-hooks/exhaustive-deps

    return (
        <Layout title="音乐" description="HXLoLi 的番剧歌曲播放器: 特效歌词与带注音的朴素歌词">
            <main className={styles.page}>
                <Backdrop />
                <div className={styles.grid}>
                    <aside className={styles.side}>
                        <NowPlaying />
                        <Library />
                    </aside>
                    <div className={styles.lyrics}>
                        <LyricsStage />
                    </div>
                </div>
            </main>
        </Layout>
    );
}
