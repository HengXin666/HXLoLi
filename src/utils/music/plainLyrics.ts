/**
 * 朴素歌词: 从逐字预渲染的 ASS 里还原出 "一行一句 + 注音 + 翻译" 的纯文本歌词.
 *
 * 音乐库的 ASS 是 KFX 生成的: 每个字是若干条带 \pos / \move 的事件 (多层描边, 入场, 卡拉OK 高亮),
 * 注音是 RB / FURI / *-furigana 样式的独立事件, 中文翻译是另一种样式的事件. 这里不依赖任何生成器约定的 Name,
 * 只按几何还原:
 * 1. 每条文字事件取落定位置 (\move 取终点), 同字同位置且时间相接的事件合成一个 "字实例"
 * 2. 字实例按开始时间扫描, 纵坐标相近, 时间重叠, 横坐标不与已有的不同字冲突的归为一行
 * 3. 注音实例挂到时间重叠且就在其下方的行里横坐标最近的汉字上
 * 4. 没有假名也没有注音的汉字行, 与某个日文行同时出现时作为它的翻译
 */

export interface PlainSeg {
    text: string;
    /** 振假名, 只挂在汉字段上 */
    ruby?: string;
}

export interface PlainLine {
    /** 秒 */
    start: number;
    end: number;
    segs: PlainSeg[];
    /** 同时出现的翻译行 */
    translation?: string;
}

export interface PlainLyrics {
    lines: PlainLine[];
    /** 挂上的注音段数; 0 表示这份歌词没有注音 */
    rubyCount: number;
}

type Role = 'main' | 'ruby';

interface StyleInfo { size: number; align: number; marginV: number }

/** 一个字 (或一段文字) 在某个位置连续显示的一段时间 */
interface Inst {
    role: Role;
    /** 样式名: 日文和翻译用不同样式, 不会混进同一行 */
    style: string;
    text: string;
    x: number;
    y: number;
    size: number;
    t0: number;
    t1: number;
}

interface Cluster {
    style: string;
    y: number;
    size: number;
    t0: number;
    t1: number;
    slots: Inst[];
    rubies: Map<Inst, Inst[]>;
    /** 已挂上的全部注音, 去重用 */
    rubyAll: Inst[];
}

const RUBY_STYLE = /(^RB$|^FURI$|furigana|^ruby)/i;
/** 纯特效 / 标题卡 / 制作信息, 不进歌词 */
const SKIP_STYLE = /^(FX|Ptcl|Beat|DECO|TLAT|Staff|Comment|Screen|BackGround)$|TITLE|CARD|^PRO/i;
const KANA = /[\u3040-\u30ff\u31f0-\u31ff]/;
const HAN = /[\u3400-\u9fff\uf900-\ufaff]/;
/** 只由装饰符号组成的文字事件 (粒子, 星星) */
const DECOR_ONLY = /^[\s✦✧★☆✩✪✫✬✭✮✯✰⋆･・·°○●◇◆□■♡♥❤❀✿❁*+.。、~〜-]+$/;

/** 同一字实例的事件之间允许的空档 (秒) */
const JOIN_GAP = 0.3;
/** 归入同一行要求与该行时间重叠至少这么多 (秒) */
const LINE_OVERLAP = 0.1;
/** 短于此的行视为特效残片 */
const MIN_LINE = 0.3;

function parseTime(s: string): number {
    const m = /^(\d+):(\d{1,2}):(\d{1,2}(?:\.\d+)?)$/.exec(s.trim());
    return m ? Number(m[1]) * 3600 + Number(m[2]) * 60 + Number(m[3]) : NaN;
}

/** 字符宽度估算 (字号的倍数): 全角 1, 半角 0.55 */
function textWidth(text: string, size: number): number {
    let w = 0;
    for (const ch of text) w += /[\u0000-\u024f]/.test(ch) ? 0.55 : 1;
    return w * size;
}

/** 无 \pos 的整行事件按对齐方式和边距放一个默认位置 */
function defaultPos(align: number, marginV: number, resX: number, resY: number): [number, number] {
    const row = Math.floor((align - 1) / 3);
    const y = row === 0 ? resY - marginV : row === 1 ? resY / 2 : marginV;
    return [resX / 2, y];
}

/** 解析 ASS 事件, 得到合并后的字实例 */
function collectInstances(ass: string): Inst[] {
    const styles = new Map<string, StyleInfo>();
    let resX = 1920;
    let resY = 1080;
    let section = '';
    let styleFmt: string[] = [];
    let eventFmt: string[] = [];
    const raw: Inst[] = [];

    for (const rawLine of ass.split(/\r?\n/)) {
        const line = rawLine.trimStart();
        if (line.startsWith('[')) { section = line.toLowerCase(); continue; }
        if (section === '[script info]') {
            const m = /^PlayRes([XY]):\s*(\d+)/i.exec(line);
            if (m) { if (m[1].toUpperCase() === 'X') resX = Number(m[2]); else resY = Number(m[2]); }
            continue;
        }
        if (line.startsWith('Format:')) {
            const f = line.slice(7).split(',').map((s) => s.trim().toLowerCase());
            if (section.includes('styles')) styleFmt = f; else if (section === '[events]') eventFmt = f;
            continue;
        }
        if (line.startsWith('Style:')) {
            const p = line.slice(6).split(',').map((s) => s.trim());
            const at = (k: string): string => p[styleFmt.indexOf(k)] ?? '';
            styles.set(at('name'), {
                size: Number(at('fontsize')) || 40,
                align: Number(at('alignment')) || 2,
                marginV: Number(at('marginv')) || 0,
            });
            continue;
        }
        if (!line.startsWith('Dialogue:') || eventFmt.length === 0) continue;

        const parts = line.slice(9).split(',');
        const n = eventFmt.length;
        if (parts.length < n) continue;
        const field = (k: string): string => (parts[eventFmt.indexOf(k)] ?? '').trim();
        const text = parts.slice(n - 1).join(',');
        const style = field('style');
        const name = field('name');
        if (SKIP_STYLE.test(style) || name.startsWith('fx:')) continue;

        const tags = (text.match(/\{[^}]*\}/g) ?? []).join('');
        if (/\\p[1-9]/.test(tags) && !/\\p0/.test(tags)) continue;
        const plain = text.replace(/\{[^}]*\}/g, '').replace(/\\[Nn]/g, ' ').replace(/\\h/g, ' ').trim();
        if (!plain || DECOR_ONLY.test(plain)) continue;

        const t0 = parseTime(field('start'));
        const t1 = parseTime(field('end'));
        if (!(t1 > t0)) continue;

        const st = styles.get(style) ?? { size: 40, align: 2, marginV: 0 };
        const fs = /\\fs(\d+(?:\.\d+)?)/.exec(tags);
        const size = fs ? Number(fs[1]) : st.size;
        let x: number;
        let y: number;
        const pos = /\\pos\(\s*([-\d.]+)\s*,\s*([-\d.]+)/.exec(tags);
        const mv = /\\move\(\s*[-\d.]+\s*,\s*[-\d.]+\s*,\s*([-\d.]+)\s*,\s*([-\d.]+)/.exec(tags);
        if (pos) { x = Number(pos[1]); y = Number(pos[2]); }
        else if (mv) { x = Number(mv[1]); y = Number(mv[2]); }
        else {
            const an = /\\an(\d)/.exec(tags);
            [x, y] = defaultPos(an ? Number(an[1]) : st.align, Number(field('marginv')) || st.marginV, resX, resY);
        }
        raw.push({ role: RUBY_STYLE.test(style) ? 'ruby' : 'main', style, text: plain, x, y, size, t0, t1 });
    }

    // 合并: 同角色同文字, 位置在字号的 0.3 倍内, 时间相接
    raw.sort((a, b) => a.t0 - b.t0);
    const open = new Map<string, Inst[]>();
    const out: Inst[] = [];
    for (const e of raw) {
        const key = `${e.role}\u0000${e.text}`;
        const list = open.get(key) ?? [];
        let hit: Inst | undefined;
        for (let i = list.length - 1; i >= 0; i--) {
            const c = list[i];
            if (c.t1 + JOIN_GAP < e.t0) { list.splice(i, 1); continue; }
            const tol = Math.max(c.size, e.size) * 0.3;
            if (Math.abs(c.x - e.x) <= tol && Math.abs(c.y - e.y) <= tol) { hit = c; break; }
        }
        if (hit) { hit.t1 = Math.max(hit.t1, e.t1); continue; }
        const inst = { ...e };
        list.push(inst);
        open.set(key, list);
        out.push(inst);
    }
    return out.sort((a, b) => a.t0 - b.t0);
}

/** 字实例聚成行 */
function clusterLines(insts: readonly Inst[]): Cluster[] {
    const all: Cluster[] = [];
    let active: Cluster[] = [];
    for (const g of insts) {
        if (g.role !== 'main') continue;
        active = active.filter((c) => c.t1 > g.t0);
        let target: Cluster | undefined;
        // 从最新的行找起: 换行时旧行还在淡出, 新行的字应进新行
        for (let i = active.length - 1; i >= 0; i--) {
            const c = active[i];
            if (c.style !== g.style) continue;
            if (Math.abs(c.y - g.y) > Math.max(c.size, g.size) * 0.55) continue;
            if (Math.min(c.t1, g.t1) - g.t0 < LINE_OVERLAP) continue;
            const tol = Math.max(c.size, g.size) * 0.45;
            if (c.slots.some((s) => Math.abs(s.x - g.x) < tol && s.text !== g.text)) continue;
            target = c;
            break;
        }
        if (!target) {
            target = { style: g.style, y: g.y, size: g.size, t0: g.t0, t1: g.t1, slots: [], rubies: new Map(), rubyAll: [] };
            all.push(target);
            active.push(target);
        }
        target.t1 = Math.max(target.t1, g.t1);
        // 抖动, 残影, 分层描边是同一个字的多份拷贝, 只留一份
        const tol = g.size * 0.45;
        const same = target.slots.find((s) => s.text === g.text && Math.abs(s.x - g.x) < tol);
        if (same) same.t1 = Math.max(same.t1, g.t1);
        else target.slots.push(g);
    }
    for (const c of all) c.slots.sort((a, b) => a.x - b.x);
    return dropShadowLines(all);
}

/** 与另一行同时出现, 字几乎都能在那行原位找到的行, 是那行的残影层 */
function dropShadowLines(lines: Cluster[]): Cluster[] {
    const bySize = [...lines].sort((a, b) => b.slots.length - a.slots.length);
    const dropped = new Set<Cluster>();
    for (let i = 0; i < bySize.length; i++) {
        const big = bySize[i];
        if (dropped.has(big)) continue;
        for (let j = i + 1; j < bySize.length; j++) {
            const small = bySize[j];
            if (dropped.has(small) || small.style !== big.style) continue;
            const overlap = Math.min(big.t1, small.t1) - Math.max(big.t0, small.t0);
            if (overlap < (small.t1 - small.t0) * 0.5 || Math.abs(big.y - small.y) > big.size) continue;
            const tol = big.size * 0.6;
            const covered = small.slots.filter((s) => big.slots.some((b) => b.text === s.text && Math.abs(b.x - s.x) < tol)).length;
            if (covered >= small.slots.length * 0.7) dropped.add(small);
        }
    }
    return lines.filter((c) => !dropped.has(c));
}

/** 注音挂到正下方那行横坐标最近的汉字上 */
function attachRuby(insts: readonly Inst[], lines: readonly Cluster[]): void {
    for (const r of insts) {
        if (r.role !== 'ruby') continue;
        let best: Cluster | undefined;
        let bestOverlap = 0;
        for (const c of lines) {
            if (!c.slots.some((s) => HAN.test(s.text))) continue;
            const overlap = Math.min(c.t1, r.t1) - Math.max(c.t0, r.t0);
            if (overlap <= 0 || r.size >= c.size * 0.8) continue;
            const dy = c.y - r.y;
            if (dy <= 0 || dy > c.size * 1.6) continue;
            if (overlap > bestOverlap) { best = c; bestOverlap = overlap; }
        }
        if (!best) continue;
        // 注音的抖动 / 残影拷贝: 整行范围内同字且相距不到半个字宽的只留一份
        const seen = best.rubyAll;
        if (seen.some((o) => o.text === r.text && Math.abs(o.x - r.x) < r.size * 0.55)) continue;
        seen.push(r);
        const kanji = best.slots.filter((s) => HAN.test(s.text));
        const pool = kanji.length > 0 ? kanji : best.slots;
        let slot = pool[0];
        for (const s of pool) if (Math.abs(s.x - r.x) < Math.abs(slot.x - r.x)) slot = s;
        if (!slot) continue;
        const list = best.rubies.get(slot) ?? [];
        list.push(r);
        best.rubies.set(slot, list);
    }
}

function toSegs(c: Cluster): PlainSeg[] {
    const segs: PlainSeg[] = [];
    let prev: Inst | null = null;
    for (const s of c.slots) {
        if (prev) {
            const gap = s.x - prev.x - (textWidth(s.text, s.size) + textWidth(prev.text, prev.size)) / 2;
            // 汉字上方注音较长时 KFX 会把汉字排开, 日文之间只在明显的空档处断开; 拉丁字母之间按词距
            const cjk = !/[A-Za-z0-9]$/.test(prev.text) || !/^[A-Za-z0-9]/.test(s.text);
            if (gap > c.size * (cjk ? 0.9 : 0.25)) segs.push({ text: ' ' });
        }
        const rubies = c.rubies.get(s);
        const ruby = rubies ? rubies.sort((a, b) => a.x - b.x).map((r) => r.text).join('') : undefined;
        const last = segs[segs.length - 1];
        // 没有注音的相邻段合并, 让 DOM 少一些
        if (!ruby && last && !last.ruby && last.text !== ' ') last.text += s.text;
        else segs.push(ruby ? { text: s.text, ruby } : { text: s.text });
        prev = s;
    }
    return segs;
}

/**
 * ASS 文本 -> 朴素歌词; 纯函数, 同一份歌词调用方自行缓存
 * .agents/notes/implemented/feature/2026-12-12-music-player-page.md
 */
export function parsePlainLyrics(ass: string): PlainLyrics {
    const insts = collectInstances(ass);
    const clusters = clusterLines(insts).filter((c) => c.t1 - c.t0 >= MIN_LINE);
    attachRuby(insts, clusters);

    type Built = PlainLine & { kind: 'jp' | 'tr' | 'other'; text: string; hasRuby: boolean };
    const built: Built[] = clusters.map((c) => {
        const segs = toSegs(c);
        const text = segs.map((s) => s.text).join('').trim();
        const hasRuby = segs.some((s) => s.ruby);
        const kind: Built['kind'] = KANA.test(text) || hasRuby ? 'jp' : HAN.test(text) ? 'tr' : 'other';
        return { start: c.t0, end: c.t1, segs, kind, text, hasRuby };
    }).filter((l) => l.text.length > 0).sort((a, b) => a.start - b.start);

    // 退场后又以新位置重入的同一句: 文字相同且紧接着出现的合成一句
    const merged: Built[] = [];
    for (const l of built) {
        const twin = merged.slice(-6).find((m) => m.kind === l.kind && m.text === l.text && l.start <= m.end + 1);
        if (twin) {
            twin.end = Math.max(twin.end, l.end);
            if (!twin.hasRuby && l.hasRuby) { twin.segs = l.segs; twin.hasRuby = true; }
            continue;
        }
        merged.push(l);
    }

    // 翻译挂到时间重叠最多的日文行上
    const jp = merged.filter((l) => l.kind === 'jp');
    const standalone: Built[] = [];
    for (const l of merged) {
        if (l.kind !== 'tr' || jp.length === 0) { standalone.push(l); continue; }
        let best: Built | undefined;
        let bestOverlap = 0;
        for (const j of jp) {
            const overlap = Math.min(j.end, l.end) - Math.max(j.start, l.start);
            if (overlap > bestOverlap) { best = j; bestOverlap = overlap; }
        }
        if (best && bestOverlap >= (l.end - l.start) * 0.3) {
            best.translation = best.translation ? `${best.translation} ${l.text}` : l.text;
        } else {
            standalone.push(l);
        }
    }

    const lines = standalone
        .sort((a, b) => a.start - b.start)
        .map(({ start, end, segs, translation }) => (translation ? { start, end, segs, translation } : { start, end, segs }));
    const rubyCount = lines.reduce((n, l) => n + l.segs.filter((s) => s.ruby).length, 0);
    return { lines, rubyCount };
}

/** 当前行: 已开始的最后一行 (行按开始时间排序); 还没开始时为 -1 */
export function currentLineIndex(lines: readonly PlainLine[], time: number): number {
    let lo = 0;
    let hi = lines.length - 1;
    let ans = -1;
    while (lo <= hi) {
        const mid = (lo + hi) >> 1;
        if (lines[mid].start <= time) { ans = mid; lo = mid + 1; } else hi = mid - 1;
    }
    return ans;
}
