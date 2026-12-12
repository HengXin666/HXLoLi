/**
 * 播放器页面的歌词显示偏好: 特效 / 朴素两种模式, 以及朴素模式下注音和翻译的开关.
 * 只影响本页显示, 不进跨标签页同步的 MusicState; 存 localStorage, 其它标签页改了经 storage 事件跟上.
 */
import { create } from 'zustand';

/** 歌词显示模式: effect = ASS 特效渲染 (SubtitlesOctopus); plain = 多行滚动的纯文本 */
export type LyricView = 'effect' | 'plain';

export const LYRIC_VIEWS: Record<LyricView, { label: string; hint: string }> = {
    effect: { label: '特效歌词', hint: 'ASS 特效渲染, 与歌词悬浮窗同一套' },
    plain: { label: '朴素歌词', hint: '多行滚动, 带注音和翻译, 点一句跳到那里' },
};

interface LyricViewPrefs {
    view: LyricView;
    showRuby: boolean;
    showTranslation: boolean;
}

interface LyricViewStore extends LyricViewPrefs {
    /** 读取 localStorage; 只在浏览器里调用 */
    hydrate: () => void;
    setView: (view: LyricView) => void;
    toggleRuby: () => void;
    toggleTranslation: () => void;
}

const KEY = 'hxloli-music-lyric-view';
const DEFAULTS: LyricViewPrefs = { view: 'effect', showRuby: true, showTranslation: true };

function load(): LyricViewPrefs {
    try {
        const v = JSON.parse(localStorage.getItem(KEY) ?? 'null') as Partial<LyricViewPrefs> | null;
        if (!v || typeof v !== 'object') return DEFAULTS;
        return {
            view: v.view === 'plain' || v.view === 'effect' ? v.view : DEFAULTS.view,
            showRuby: typeof v.showRuby === 'boolean' ? v.showRuby : DEFAULTS.showRuby,
            showTranslation: typeof v.showTranslation === 'boolean' ? v.showTranslation : DEFAULTS.showTranslation,
        };
    } catch {
        return DEFAULTS;
    }
}

function save(p: LyricViewPrefs): void {
    try { localStorage.setItem(KEY, JSON.stringify(p)); } catch { /* ignore */ }
}

let hydrated = false;

export const useLyricView = create<LyricViewStore>((set, get) => {
    const update = (patch: Partial<LyricViewPrefs>): void => {
        set(patch);
        const { view, showRuby, showTranslation } = get();
        save({ view, showRuby, showTranslation });
    };
    return {
        ...DEFAULTS,
        hydrate: () => {
            if (hydrated || typeof window === 'undefined') return;
            hydrated = true;
            set(load());
            window.addEventListener('storage', (e) => { if (e.key === KEY) set(load()); });
        },
        setView: (view) => update({ view }),
        toggleRuby: () => update({ showRuby: !get().showRuby }),
        toggleTranslation: () => update({ showTranslation: !get().showTranslation }),
    };
});
