/**
 * 音乐播放列表类型定义
 *
 * ⚠️ playlist 数据已迁移到 HXLoLi-Music 仓库, 运行时通过 CDN 加载
 * 类型定义仍保留在此文件中供项目使用
 */

/**
 * 单首歌曲的信息. anime 字段由 HXLoLi-Music 的 audioUrl 目录名解析而来, 播放器按它分组.
 * .agents/notes/implemented/feature/2026-11-02-music-anime-tree.md
 */
export interface MusicTrack {
    /** 歌曲唯一ID */
    id: string;
    /** 歌曲标题 */
    title: string;
    /** 歌手/艺术家 */
    artist: string;
    /** 音频文件URL */
    audioUrl: string;
    /** ASS 歌词文件URL (可选) */
    assUrl?: string;
    /** ASS 歌词文件的原始相对路径 (供 reqMusicByCDN 切片加载使用) */
    assRelativePath?: string;
    /** 封面图片 URL (可选) */
    coverUrl?: string;
    /** ASS 歌词中使用的字体名列表 (用于 fallback 映射, 可选) */
    assFonts?: string[];
    /** 音频文件的原始相对路径 (直链 403 时走切片下载用) */
    audioRelativePath?: string;
    /**
     * 网页版音频 (可选, 音乐库为大于 20MB 的无损文件生成的 Opus / AAC 副本, 直链能流式播放).
     * 有它时默认播它, 用户打开"无损"才播 audioUrl.
     */
    audioWebUrl?: string;
    /**
     * 多份歌词 (可选). 音乐库按 "歌名.标签.ass" 命名生成; 没有该字段时由 assUrl 派生出一份默认歌词.
     */
    lyrics?: MusicLyric[];
    /** 番剧归属: HXLoLi-Music 的 static/music/<番剧名>/ 目录名, 原样; null = 不属于番剧 (播放器归到"其它"); 旧数据没有该字段 */
    anime?: { title: string } | null;
    /**
     * 目录封面 (可选, 音乐库以后导出): key = 相对 static/music/ 的目录路径 (如 "番剧A" 或 "番剧A/OST"),
     * value = 图片地址 (加载后已转为绝对地址). 没有时播放列表用目录内前 4 首的封面拼图.
     */
    dirCovers?: Record<string, string>;
}

/** 一份歌词 */
export interface MusicLyric {
    /** 歌词标识, 同一首歌内唯一 (默认歌词为 "default") */
    key: string;
    /** 展示名, 如 "中日双语" / "罗马音" */
    label: string;
    /** 这份歌词的风格说明 (ASS 里 "; lyric-desc:"), 悬停歌词按钮时显示 */
    desc?: string;
    /** ASS 歌词 URL (已转为绝对地址) */
    assUrl: string;
    /** ASS 原始相对路径 (供 reqMusicByCDN 切片加载使用) */
    assRelativePath?: string;
    /** 详细配置 static/info/<detailId>.json 的 id; 缺省时用歌曲 id */
    detailId?: string;
}

/** 歌曲详细配置 (按需加载, 从 static/info/{id}.json 获取) */
export interface MusicTrackDetail {
    /** 歌词所需的字体文件 URL 列表 (可选) */
    fonts?: string[];
    /** ASS 字体名到字体文件 URL 的映射 (可选, 供 SubtitlesOctopus availableFonts 使用) */
    assFontMap?: Record<string, string>;
    /** ASS \\1img 引用的图片路径列表 (可选) */
    assImages?: string[];
    /** ASS \\1img 图片的 base64 数据, key=相对路径, value=data URI (可选, 供 SubtitlesOctopus 虚拟 FS 使用) */
    assImageData?: Record<string, string>;
    /** 没内联的贴图在 ASS 里被用到的时间段 [开始秒, 结束秒], 按开始排序; 播放器按离播放位置的远近决定下载顺序 (可选) */
    assImageUses?: Record<string, [number, number][]>;
    /** ASS \\1img 图片事件列表 (libass 不支持 \\1img, 需要前端自行叠加渲染) */
    assImageEvents?: Array<{
        /** 事件开始时间 (秒) */
        start: number;
        /** 事件结束时间 (秒) */
        end: number;
        /** 图片相对路径 (对应 assImageData 的 key) */
        img: string;
        /** 静态位置 [x, y] (基于 1920x1080 画布) */
        pos?: [number, number];
        /** 移动动画 [x1, y1, x2, y2] */
        move?: [number, number, number, number];
        /** 移动动画时间范围 [t1, t2] (ms, 可选) */
        moveT?: [number, number];
        /** 淡入时间 (ms) */
        fadIn?: number;
        /** 淡出时间 (ms) */
        fadOut?: number;
        /** 锚点 (1-9, 默认 5=居中) */
        an?: number;
        /** 绘图区域宽 (像素, 基于 ASS 脚本分辨率) */
        drawW?: number;
        /** 绘图区域高 (像素, 基于 ASS 脚本分辨率) */
        drawH?: number;
    }>;
    /** ASS 预扫描边界框 (由 Python 脚本预计算, 固定 1920x1080 画布) */
    assBounds?: {
        topYMin: number;
        topYMax: number;
        btmYMin: number;
        btmYMax: number;
        left: number;
        right: number;
        /** top 区域独立左边界 (可选, 用于精确裁剪) */
        leftT?: number;
        /** top 区域独立右边界 */
        rightT?: number;
        /** btm 区域独立左边界 */
        leftB?: number;
        /** btm 区域独立右边界 */
        rightB?: number;
    };
    /** ASS 预扫描边界框时间轴 (滑动窗口 + EMA 平滑, 每个关键点含时间戳) */
    assBoundsTimeline?: Array<{
        t: number;
        topYMin: number;
        topYMax: number;
        btmYMin: number;
        btmYMax: number;
        left: number;
        right: number;
        /** top/btm 独立左右 (用于分区域居中裁剪) */
        leftT?: number;
        rightT?: number;
        leftB?: number;
        rightB?: number;
    }>;
}
