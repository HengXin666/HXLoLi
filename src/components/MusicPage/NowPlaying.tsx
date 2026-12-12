/**
 * 播放器页面左栏: 封面, 曲目信息, 进度, 播放控制, 歌词版本.
 * 控件 (Scrubber / VolumeControl / 播放模式) 直接复用 Navbar 面板的那几个, 读写同一个 useMusicStore, 不另开 audio.
 */
import { formatOf, formatTime, PLAY_MODE_INFO, Scrubber, VolumeControl } from '@site/src/components/MusicPlayer/MusicPlayerBar';
import { pickLyric } from '@site/src/utils/music/musicDataLoader';
import { useMusicStore } from '@site/src/utils/music/musicStore';
import React, { useCallback, useRef, useState } from 'react';
import { FaMusic, FaPause, FaPlay, FaStepBackward, FaStepForward } from 'react-icons/fa';
import styles from './NowPlaying.module.css';

export default function NowPlaying(): React.ReactElement {
    const pl = useMusicStore((s) => s.playlist);
    const trackIndex = useMusicStore((s) => s.trackIndex);
    const currentTime = useMusicStore((s) => s.currentTime);
    const duration = useMusicStore((s) => s.duration);
    const bufferedEnd = useMusicStore((s) => s.bufferedEnd);
    const isPlaying = useMusicStore((s) => s.isPlaying);
    const volume = useMusicStore((s) => s.volume);
    const playMode = useMusicStore((s) => s.playMode);
    const audioStatus = useMusicStore((s) => s.audioStatus);
    const downloadProgress = useMusicStore((s) => s.downloadProgress);
    const isLeader = useMusicStore((s) => s.isLeader);
    const lossless = useMusicStore((s) => s.lossless);
    const lyricChoice = useMusicStore((s) => s.lyricChoice);
    const toggle = useMusicStore((s) => s.toggle);
    const next = useMusicStore((s) => s.next);
    const prev = useMusicStore((s) => s.prev);
    const seek = useMusicStore((s) => s.seek);
    const setVolume = useMusicStore((s) => s.setVolume);
    const cyclePlayMode = useMusicStore((s) => s.cyclePlayMode);
    const setLyric = useMusicStore((s) => s.setLyric);
    const toggleLossless = useMusicStore((s) => s.toggleLossless);

    const track = pl[trackIndex] ?? null;
    const lyrics = track?.lyrics ?? [];
    const lyric = pickLyric(track, lyricChoice);
    const prevVolume = useRef(volume > 0 ? volume : 0.7);
    const [showRemain, setShowRemain] = useState(false);

    const commitVolume = useCallback((v: number) => {
        const r = Math.round(v * 100) / 100;
        setVolume(r);
        if (r > 0) prevVolume.current = r;
    }, [setVolume]);
    const toggleMute = useCallback(() => {
        if (volume === 0) setVolume(prevVolume.current > 0 ? prevVolume.current : 0.7);
        else { prevVolume.current = volume; setVolume(0); }
    }, [volume, setVolume]);

    const playingUrl = track?.audioWebUrl && !lossless ? track.audioWebUrl : track?.audioUrl;
    const fmt = formatOf(playingUrl);
    const artist = track?.artist && track.artist !== 'Unknown' ? track.artist : '';
    const downloading = isLeader && audioStatus === 'downloading';
    let status: React.ReactNode = null;
    if (downloading) status = <span className={styles.busy}>大文件分片下载 {Math.round(downloadProgress * 100)}%</span>;
    else if (isLeader && audioStatus === 'loading' && isPlaying) status = <span className={styles.busy}>缓冲中</span>;
    else if (isLeader && audioStatus === 'error') status = <span className={styles.err}>加载失败, 点下一首或重试</span>;

    return (
        <section className={styles.now} aria-label="正在播放">
            <div className={styles.coverBox} data-playing={isPlaying || undefined}>
                {track?.coverUrl
                    ? <img src={track.coverUrl} alt="" className={styles.cover} />
                    : <span className={styles.coverEmpty}><FaMusic size={40} /></span>}
            </div>

            <div className={styles.meta}>
                <h1 className={styles.title}>{track?.title ?? '播放列表加载中…'}</h1>
                {artist && <p className={styles.artist}>{artist}</p>}
                {track?.anime?.title && <p className={styles.anime}>{track.anime.title}</p>}
                <div className={styles.tags}>
                    {fmt && <span className={styles.tag}>{fmt}</span>}
                    {track?.audioWebUrl && (
                        <button type="button" className={styles.tagBtn} data-on={lossless || undefined} onClick={toggleLossless}
                            title={lossless ? '正在播原始无损文件, 点击改播网页版' : '正在播网页版, 点击改播原始无损文件'}>
                            无损
                        </button>
                    )}
                    {status}
                </div>
            </div>

            <div className={styles.progress}>
                <Scrubber
                    value={downloading ? 0 : currentTime}
                    max={downloading ? 1 : duration}
                    buffered={downloading ? downloadProgress : bufferedEnd}
                    onCommit={seek}
                    format={formatTime}
                    label="播放进度"
                    playing={isPlaying && !downloading && audioStatus !== 'loading'}
                    loading={downloading || (isLeader && audioStatus === 'loading' && isPlaying)}
                />
                <div className={styles.times}>
                    <span>{formatTime(currentTime)}</span>
                    <button type="button" onClick={() => setShowRemain((v) => !v)} title={showRemain ? '显示总时长' : '显示剩余时间'}>
                        {showRemain && duration > 0 ? `-${formatTime(Math.max(0, duration - currentTime))}` : formatTime(duration)}
                    </button>
                </div>
            </div>

            <div className={styles.controls}>
                <button type="button" onClick={cyclePlayMode} className={styles.ctl} data-on={playMode !== 'list-loop' || undefined}
                    title={PLAY_MODE_INFO[playMode].title} aria-label={PLAY_MODE_INFO[playMode].title}>
                    {PLAY_MODE_INFO[playMode].icon}
                </button>
                <button type="button" onClick={prev} className={styles.ctl} title="上一曲" aria-label="上一曲"><FaStepBackward size={16} /></button>
                <button type="button" onClick={toggle} className={styles.ctlMain} title={isPlaying ? '暂停' : '播放'} aria-label={isPlaying ? '暂停' : '播放'}>
                    {isPlaying ? <FaPause size={20} /> : <FaPlay size={20} style={{ marginLeft: 4 }} />}
                </button>
                <button type="button" onClick={next} className={styles.ctl} title="下一曲" aria-label="下一曲"><FaStepForward size={16} /></button>
                <VolumeControl volume={volume} onChange={commitVolume} onToggleMute={toggleMute} />
            </div>

            {lyric && lyrics.length > 1 && (
                <div className={styles.versions} role="radiogroup" aria-label="选择歌词">
                    <span className={styles.label}>歌词版本</span>
                    {lyrics.map((l) => (
                        <button key={l.key} type="button" role="radio" aria-checked={l.key === lyric.key}
                            className={styles.chip} data-on={l.key === lyric.key || undefined}
                            title={l.desc ? `${l.label}: ${l.desc}` : l.label}
                            onClick={() => track && setLyric(track.id, l.key)}>
                            {l.label}
                        </button>
                    ))}
                </div>
            )}
        </section>
    );
}
