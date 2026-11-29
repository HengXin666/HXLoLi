#!/usr/bin/env node
/**
 * 同步 GitHub 主页数据到 data/githubProfile.ts, 并给每个公开仓库备一张封面 (static/img/projects/).
 *
 * 数据来源:
 *   1. GitHub REST: 本人名下的公开仓库 (非 fork): 描述 / 星数 / fork / 主语言 / topics / 最近推送 / 主页.
 *      令牌可选 (GITHUB_TOKEN 或 GH_TOKEN), 只用来提高限额.
 *   2. 主页仓库 HengXin666/HengXin666 的 data/ (那边每天北京时间 00:00 由 LoLi-Bot 更新):
 *      github.json (一年贡献 / 连续天数 / 日历 / 近 30 天 / 语言字节), aioa.json + aioa-trend.json (HX-AIOA 按天统计与 14 天走势),
 *      history.json (WakaTime 每日时长). 首页卡片与主页 README 用同一套口径与同一套画法 (src/utils/github/cards/).
 *   3. 封面: 有主视觉 (static/img/projects/art/<仓库>.webp, 按项目特性画的插画) 的仓库用主视觉做封面; 近 30 天提交最多的几个 "在做的" 仓库, 用仓库自己的图标 (App 图标 / favicon / README 头图) 做成与主页头图同款的封面,
 *      带近 30 天每天的提交柱; 其余仓库只用 README 里现成的第一张非徽章图, 没有就不配图.
 *
 * 任何一个来源失败: 保留旧值, 退出码 0 (流水线不因 GitHub 抖动变红). 内容 (除 syncedAt) 没变就不写 data 文件.
 *
 * 用法: node scripts/sync-github-profile.mjs [--check] [--no-covers]
 */
import { existsSync, mkdirSync, readdirSync, readFileSync, unlinkSync, writeFileSync } from 'node:fs';
import { fileURLToPath, pathToFileURL } from 'node:url';
import path from 'node:path';

const LOGIN = 'HengXin666';
const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const OUT = path.join(ROOT, 'data', 'githubProfile.ts');
const COVER_DIR = path.join(ROOT, 'static', 'img', 'projects');
const PROFILE_RAW = `https://raw.githubusercontent.com/${LOGIN}/${LOGIN}/main/data`;
const MARK_BEGIN = '/* @generated-json-begin */';
const MARK_END = '/* @generated-json-end */';
const CHECK = process.argv.includes('--check');
const NO_COVERS = process.argv.includes('--no-covers');
const RECENT_DAYS = 30;

const token = process.env.GITHUB_TOKEN || process.env.GH_TOKEN || '';

async function get (url, { auth = false, accept = 'application/vnd.github+json' } = {}) {
    const headers = { Accept: accept, 'User-Agent': 'hxloli-sync' };
    if (auth && token) headers.Authorization = `Bearer ${token}`;
    return fetch(url, { headers, signal: AbortSignal.timeout(20000), redirect: 'follow' });
}

async function getJson (url, opt) {
    const resp = await get(url, opt);
    if (!resp.ok) throw new Error(`${resp.status} ${resp.statusText} <- ${url}`);
    return resp.json();
}

function readOld () {
    if (!existsSync(OUT)) return null;
    const text = readFileSync(OUT, 'utf8');
    const a = text.indexOf(MARK_BEGIN);
    const b = text.indexOf(MARK_END);
    if (a < 0 || b < 0) return null;
    try { return JSON.parse(text.slice(a + MARK_BEGIN.length, b).trim()); } catch { return null; }
}

const day = (iso) => (typeof iso === 'string' ? iso.slice(0, 10) : '');

/** 有限并发的 map */
async function pool (items, n, fn) {
    const out = new Array(items.length);
    let next = 0;
    await Promise.all(Array.from({ length: Math.min(n, items.length) }, async () => {
        while (next < items.length) {
            const i = next++;
            out[i] = await fn(items[i], i);
        }
    }));
    return out;
}

// ---------------------------------------------------------------- 仓库

async function fetchRepos () {
    const out = [];
    for (let page = 1; page <= 10; page++) {
        const rows = await getJson(`https://api.github.com/users/${LOGIN}/repos?type=owner&sort=pushed&per_page=100&page=${page}`, { auth: true });
        out.push(...rows);
        if (rows.length < 100) break;
    }
    return out
        .filter((r) => !r.fork && !r.private && r.name !== LOGIN)
        .map((r) => ({
            name: r.name,
            description: (r.description ?? '').trim(),
            url: r.html_url,
            homepage: (r.homepage ?? '').trim(),
            stars: r.stargazers_count ?? 0,
            forks: r.forks_count ?? 0,
            language: r.language ?? '',
            topics: Array.isArray(r.topics) ? r.topics : [],
            archived: !!r.archived,
            createdAt: day(r.created_at),
            pushedAt: day(r.pushed_at),
            branch: r.default_branch || 'main',
        }))
        .sort((a, b) => b.pushedAt.localeCompare(a.pushedAt) || a.name.localeCompare(b.name));
}

// ---------------------------------------------------------------- 主页仓库的统计 (与 README 卡片同口径, 见那边 scripts/profile/render.ts)

async function fetchProfile (syncedAt) {
    const gh = await getJson(`${PROFILE_RAW}/github.json`);
    const opt = async (name) => { try { return await getJson(`${PROFILE_RAW}/${name}`); } catch { return null; } };
    const [aioa, trend, history] = await Promise.all([opt('aioa.json'), opt('aioa-trend.json'), opt('history.json')]);

    // WakaTime: 与 README 一样按 system 求和 (编辑器开着的时长)
    const waka = new Map();
    for (const d of history ?? []) {
        const sec = (d.system ?? []).reduce((s, o) => s + Object.values(o).reduce((a, b) => a + b, 0), 0);
        waka.set(d.date, Math.round((sec / 3600) * 100) / 100);
    }
    const fresh = (x) => x && Date.parse(syncedAt) - Date.parse(x.fetchedAt) < 2 * 86_400_000;
    const aDay = new Map(fresh(aioa) ? aioa.days.map((d) => [d.day, d]) : []);
    const recent = (gh.recent ?? []).slice(-RECENT_DAYS).map((d) => {
        const a = aDay.get(d.date);
        const base = a
            ? { date: d.date, commits: a.commits, prs: a.prOpened + a.prMerged + a.prClosed, issues: a.issueOpened + a.issueClosed, reviews: a.reviews }
            : { date: d.date, commits: d.commits ?? 0, prs: d.prs ?? 0, issues: d.issues ?? 0, reviews: d.reviews ?? 0 };
        return { ...base, hours: waka.get(d.date) ?? 0 };
    });
    const points = fresh(trend) ? trend.days?.points ?? [] : [];
    return {
        name: gh.name ?? LOGIN,
        scope: gh.scope ?? 'public',
        statsAt: gh.generatedAt ?? '',
        followers: gh.followers ?? 0,
        stars: gh.stars ?? 0,
        repos: gh.repos ?? 0,
        year: gh.year ?? null,
        streak: gh.streak ?? null,
        calendar: (gh.calendar ?? []).map((c) => [c.date, c.count]),
        recent,
        trend: points.length ? { points, hours: points.map((p) => waka.get(p.label) ?? 0), backfillDone: trend.backfill?.done ?? true } : null,
        languages: (gh.languages ?? []).map((l) => ({ name: l.name, color: l.color ?? '#8b949e', size: l.size ?? 0 })),
    };
}

// ---------------------------------------------------------------- 封面

/** 徽章 / 统计卡 / 访问计数一类的图不当封面 */
const BADGE = /shields\.io|badge|badgen|komarev|hits\.(sh|seeyoufarm)|visitor|github-readme-stats|readme-typing|streak-stats|star-history|contrib\.rocks|codecov|travis-ci|circleci|\/actions\/workflows\/|img\.icons8|forthebadge|sonarcloud|deepwiki|wakatime\.com\/badge|vercel\.com\/button|deploy-button|herokucdn|(^|\/)button\.svg/i;

function readmeImages (md) {
    const found = [];
    const re = /!\[[^\]]*\]\(\s*<?([^)\s>]+)>?(?:\s+"[^"]*")?\s*\)|<img\b[^>]*?\bsrc\s*=\s*["']([^"']+)["'][^>]*>|^\s*\[[^\]]+\]:\s*(\S+\.(?:png|jpe?g|gif|webp|svg))\s*$/gim;
    let m;
    while ((m = re.exec(md))) {
        const src = (m[1] || m[2] || m[3] || '').trim();
        const tag = m[0];
        if (!src || BADGE.test(src)) continue;
        // 宽高写得很小的 (图标 / 徽章) 跳过
        const w = /\bwidth\s*=\s*["']?(\d+)/i.exec(tag);
        if (w && Number(w[1]) < 100) continue;
        found.push(src);
    }
    return found;
}

function resolveImg (src, repo) {
    if (/^data:/i.test(src)) return null;
    let u = src;
    if (/^\/\//.test(u)) u = `https:${u}`;
    if (!/^https?:\/\//i.test(u)) {
        const p = u.replace(/^\.?\//, '').split('#')[0];
        return `https://raw.githubusercontent.com/${LOGIN}/${repo.name}/${repo.branch}/${p}`;
    }
    // github.com/<o>/<r>/blob/<ref>/<path> -> raw
    const blob = /^https?:\/\/github\.com\/([^/]+)\/([^/]+)\/(?:blob|raw)\/(.+)$/i.exec(u);
    if (blob) return `https://raw.githubusercontent.com/${blob[1]}/${blob[2]}/${blob[3].replace(/\?raw=true$/, '')}`;
    return u;
}

async function fetchReadme (repo) {
    for (const f of ['README.md', 'readme.md', 'README.zh-CN.md', 'README_CN.md', 'Readme.md']) {
        const resp = await get(`https://raw.githubusercontent.com/${LOGIN}/${repo.name}/${repo.branch}/${f}`);
        if (resp.ok) return resp.text();
    }
    if (!token) return '';
    const resp = await get(`https://api.github.com/repos/${LOGIN}/${repo.name}/readme`, { auth: true, accept: 'application/vnd.github.raw' });
    return resp.ok ? resp.text() : '';
}

let sharp = null;
async function loadSharp () {
    if (sharp !== null) return sharp;
    try { sharp = (await import('sharp')).default; } catch { sharp = false; }
    return sharp;
}

/** 下载一张 README 图, 合格 (不是小图标) 就写成封面文件, 返回相对 static/ 的路径 */
async function saveReadmeImage (url, repo) {
    const resp = await get(url, { accept: 'image/*,*/*' });
    if (!resp.ok) return null;
    const type = resp.headers.get('content-type') ?? '';
    const buf = Buffer.from(await resp.arrayBuffer());
    if (buf.length < 600 || buf.length > 12 * 1024 * 1024) return null;
    const isSvg = /svg/i.test(type) || /\.svg(\?|$)/i.test(url) || buf.subarray(0, 300).toString('utf8').includes('<svg');
    const base = repo.name.toLowerCase();
    if (isSvg) {
        const text = buf.toString('utf8');
        if (!/<svg[\s>]/i.test(text) || /<script/i.test(text)) return null;
        // 很扁的 SVG 多半是徽章
        const vb = /viewBox\s*=\s*["'][\d.\s-]+?\s([\d.]+)\s+([\d.]+)["']/i.exec(text);
        if (vb && (Number(vb[1]) < 120 || Number(vb[2]) < 40)) return null;
        writeFileSync(path.join(COVER_DIR, `${base}.svg`), text);
        return `img/projects/${base}.svg`;
    }
    if (!/^image\//i.test(type) && !/\.(png|jpe?g|gif|webp)(\?|$)/i.test(url)) return null;
    const s = await loadSharp();
    if (!s) {
        const ext = (/(png|jpe?g|gif|webp)/i.exec(type) ?? /\.(png|jpe?g|gif|webp)/i.exec(url) ?? [, 'png'])[1].replace('jpeg', 'jpg');
        writeFileSync(path.join(COVER_DIR, `${base}.${ext}`), buf);
        return `img/projects/${base}.${ext}`;
    }
    const meta = await s(buf, { animated: false }).metadata();
    if (!meta.width || !meta.height || meta.width < 160 || meta.height < 80) return null;
    const out = await s(buf, { animated: false }).resize({ width: 640, withoutEnlargement: true }).webp({ quality: 80 }).toBuffer();
    writeFileSync(path.join(COVER_DIR, `${base}.webp`), out);
    return `img/projects/${base}.webp`;
}

// ---- 生成封面: 与主页卡片同一套暗色令牌 (#0d1117 / #161b22 / #30363d), 强调色取仓库主语言的 GitHub 颜色

const SANS = "-apple-system,BlinkMacSystemFont,'Segoe UI','Noto Sans',Helvetica,Arial,'PingFang SC','Hiragino Sans','Microsoft YaHei','Noto Sans CJK SC',sans-serif";
const MONO = "ui-monospace,SFMono-Regular,'SF Mono',Menlo,Consolas,'Liberation Mono',monospace";
const esc = (s) => String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;').replace(/"/g, '&quot;');
const tw = (s, size) => [...s].reduce((w, ch) => w + ((ch.codePointAt(0) ?? 0) >= 0x2e80 ? size : size * 0.56), 0);


// ---- 活跃项目: 近 30 天提交数 (只看最近 45 天有推送的仓库), 取前 HOT_LIMIT 个且不少于 HOT_MIN 次的当 "在做的"

const HOT_LIMIT = 10;
const HOT_MIN = 10;

async function fetchActivity (repo, since) {
    const daily = new Array(30).fill(0);
    let total = 0;
    const t0 = Date.parse(since);
    for (let page = 1; page <= 10; page++) {
        const rows = await getJson(`https://api.github.com/repos/${LOGIN}/${repo.name}/commits?since=${since}&per_page=100&page=${page}`, { auth: true });
        for (const c of rows) {
            const t = Date.parse(c.commit?.committer?.date ?? c.commit?.author?.date ?? '');
            if (!Number.isFinite(t)) continue;
            const i = Math.min(29, Math.max(0, Math.floor((t - t0) / 86_400_000)));
            daily[i]++;
            total++;
        }
        if (rows.length < 100) break;
    }
    return { commits30: total, daily };
}

// ---- 活跃项目的图标: 仓库自己的 App 图标 / favicon / README 头图, 都没有就用博客头像 (同一个看板娘)

/** 路径打分: 越像 "这个应用自己的大图标" 分越高; 浏览器扩展 / 测试 / 第三方图标集不算 */
function iconScore (p) {
    const f = p.toLowerCase();
    if (/node_modules|\/test|fixture|vscode-icons|\/ref\/|extension\//.test(f)) return 0;
    const name = f.split('/').pop();
    let s = 0;
    if (/^(icon|logo|app-icon)[-_]?512\./.test(name) || /^favicon[-_]?512\./.test(name)) s = 100;
    else if (/^ic_launcher(_foreground)?\./.test(name) && f.includes('xxxhdpi')) s = 90;
    else if (/^(icon|logo)[-_]?(192|256|384)\./.test(name) || /^favicon[-_]?(192|256)\./.test(name)) s = 80;
    else if (/^apple-touch-icon/.test(name)) s = 70;
    else if (/^(logo|icon|mascot|hero)\.(png|webp|svg|jpg)$/.test(name)) s = 60;
    else if (/^favicon\.(svg|png)$/.test(name)) s = 40;
    else return 0;
    if (/(^|\/)(web|client|app|apps|pages|frontend|docs)\//.test(f)) s += 5;
    return s;
}

async function findIcon (repo, md) {
    try {
        const tree = await getJson(`https://api.github.com/repos/${LOGIN}/${repo.name}/git/trees/${repo.branch}?recursive=1`, { auth: true });
        const best = (tree.tree ?? [])
            .filter((t) => t.type === 'blob' && /\.(png|webp|svg|jpe?g)$/i.test(t.path))
            .map((t) => ({ path: t.path, score: iconScore(t.path) }))
            .filter((x) => x.score > 0)
            .sort((a, b) => b.score - a.score || a.path.length - b.path.length)[0];
        if (best) return `https://raw.githubusercontent.com/${LOGIN}/${repo.name}/${repo.branch}/${best.path}`;
    } catch (e) {
        console.warn(`  tree ${repo.name}: ${e.message}`);
    }
    const first = readmeImages(md)[0];
    return first ? resolveImg(first, repo) : null;
}

/** 下载图标, 转成内嵌用的 data URL (位图缩到 360 宽 png; SVG 原样) */
async function iconDataUrl (url) {
    if (!url) return null;
    let buf;
    let type = '';
    if (url.startsWith('file:')) {
        buf = readFileSync(fileURLToPath(url));
    } else {
        const resp = await get(url, { accept: 'image/*,*/*' });
        if (!resp.ok) return null;
        type = resp.headers.get('content-type') ?? '';
        buf = Buffer.from(await resp.arrayBuffer());
    }
    if (/svg/i.test(type) || /\.svg(\?|$)/i.test(url)) {
        const text = buf.toString('utf8');
        if (/<script/i.test(text)) return null;
        return `data:image/svg+xml;base64,${Buffer.from(text).toString('base64')}`;
    }
    const s = await loadSharp();
    if (!s) return `data:image/png;base64,${buf.toString('base64')}`;
    const png = await s(buf, { animated: false }).resize({ width: 360, height: 360, fit: 'cover', position: 'top', withoutEnlargement: false }).png({ compressionLevel: 9, palette: true }).toBuffer();
    return `data:image/png;base64,${png.toString('base64')}`;
}

/**
 * 活跃项目封面: 与主页头图 (HengXin666/HengXin666 的 hero) 同一种做法 —
 * 左边是项目自己的图标 (渐变虚线光环慢转), 右边渐变大字仓库名 + 简介, 底部近 30 天每天的提交柱 (最新一天呼吸) 和提交总数.
 * 首页条带上缩到 240x120, 所以名字与提交柱要大, 简介只是点缀.
 */
function hotCover (repo, icon, accentIdx) {
    const PAL = [['#ff88ff', '#bc8cff'], ['#58c4ff', '#bc8cff'], ['#bc8cff', '#ff88ff'], ['#3fb950', '#58c4ff'], ['#f0883e', '#ff88ff']];
    const [c1, c2] = PAL[accentIdx % PAL.length];
    const W = 1200;
    const H = 600;
    const a = repo.activity;
    const max = Math.max(1, ...a.daily);
    const bx = 470;
    const bw = 660;
    const by = 520;
    const slot = bw / 30;
    const bars = a.daily.map((v, i) => {
        const h = v === 0 ? 3 : Math.max(6, (v / max) * 96);
        const last = i === 29;
        return `<rect ${last ? 'class="br" ' : ''}x="${(bx + i * slot + 2).toFixed(1)}" y="${(by - h).toFixed(1)}" width="${(slot - 4).toFixed(1)}" height="${h.toFixed(1)}" rx="3" fill="url(#bar)" opacity="${v === 0 ? 0.25 : 0.95}"/>`;
    }).join('');
    const nameSize = Math.max(56, Math.min(96, Math.floor(680 / Math.max(1, tw(repo.name, 1) * 1.05))));
    const desc = repo.description ? [...repo.description] : [];
    let line = '';
    for (const ch of desc) { if (tw(line + ch + '…', 28) > 680) { line += '…'; break; } line += ch; }
    const meta = [`近 30 天 ${a.commits30} 次提交`, repo.language, repo.stars > 0 ? `★ ${repo.stars}` : ''].filter(Boolean).join('  ·  ');
    return `<svg xmlns="http://www.w3.org/2000/svg" width="${W}" height="${H}" viewBox="0 0 ${W} ${H}" role="img" aria-label="${esc(repo.name)}">
<style>
.ring{transform-origin:240px 300px;animation:spin 14s linear infinite}@keyframes spin{to{transform:rotate(360deg)}}
.blob{animation:fl 9s ease-in-out infinite alternate}@keyframes fl{to{transform:translate(-40px,20px)}}
.br{animation:br 2.4s ease-in-out infinite}@keyframes br{50%{opacity:.4}}
@media (prefers-reduced-motion:reduce){*{animation:none!important}}
</style>
<defs>
  <linearGradient id="hg" x1="0" y1="0" x2="1" y2="1"><stop offset="0" stop-color="${c1}"/><stop offset="1" stop-color="${c2}"/></linearGradient>
  <linearGradient id="bar" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="${c1}"/><stop offset="1" stop-color="${c2}" stop-opacity=".55"/></linearGradient>
  <radialGradient id="glow" cx=".5" cy=".5" r=".5"><stop offset="0" stop-color="${c1}" stop-opacity=".30"/><stop offset="1" stop-color="${c1}" stop-opacity="0"/></radialGradient>
  <pattern id="dots" width="30" height="30" patternUnits="userSpaceOnUse"><circle cx="2" cy="2" r="1.6" fill="#30363d"/></pattern>
  <clipPath id="card"><rect width="${W}" height="${H}" rx="40"/></clipPath>
  <clipPath id="av"><circle cx="240" cy="300" r="150"/></clipPath>
</defs>
<g clip-path="url(#card)">
  <rect width="${W}" height="${H}" fill="#0d1117"/>
  <rect width="${W}" height="${H}" fill="url(#dots)" opacity=".7"/>
  <circle class="blob" cx="${W - 160}" cy="60" r="320" fill="url(#glow)"/>
  <circle class="blob" cx="260" cy="330" r="260" fill="url(#glow)" style="animation-duration:12s"/>
</g>
<rect x="1.5" y="1.5" width="${W - 3}" height="${H - 3}" rx="38.5" fill="none" stroke="#30363d" stroke-width="3"/>
<circle class="ring" cx="240" cy="300" r="172" fill="none" stroke="url(#hg)" stroke-width="7" stroke-dasharray="80 30" stroke-linecap="round"/>
<circle cx="240" cy="300" r="150" fill="#161b22"/>
${icon ? `<image href="${icon}" x="90" y="150" width="300" height="300" clip-path="url(#av)" preserveAspectRatio="xMidYMid slice"/>` : ''}
<circle cx="240" cy="300" r="150" fill="none" stroke="#30363d" stroke-width="3"/>
<g font-family="${SANS}">
  <text x="${bx}" y="150" font-size="30" fill="${c1}" font-weight="600">${esc(LOGIN)} / 在做</text>
  <text x="${bx}" y="${150 + nameSize + 8}" font-size="${nameSize}" font-weight="800" fill="url(#hg)">${esc(repo.name)}</text>
  <text x="${bx}" y="${150 + nameSize + 62}" font-size="28" fill="#9198a1">${esc(line)}</text>
  <text x="${bx}" y="${by + 50}" font-size="26" fill="#e6edf3" font-family="${MONO}">${esc(meta)}</text>
</g>
<line x1="${bx}" x2="${bx + bw}" y1="${by + 0.5}" y2="${by + 0.5}" stroke="#30363d" stroke-width="2"/>
${bars}
</svg>
`;
}

const ART_DIR = path.join(COVER_DIR, 'art');

/**
 * 有主视觉的项目 (static/img/projects/art/<仓库名小写>.webp, 按项目特性画的插画, 手工放进仓库) 用这一版:
 * 主视觉铺满, 左侧压暗渐变上放渐变大字仓库名 / 简介 / 近 30 天提交柱 (有活跃度时). 主视觉内嵌成 data URL (<img> 里的 SVG 不能引外部图).
 */
function artCover (repo, art, accentIdx) {
    const PAL = [['#ff88ff', '#bc8cff'], ['#58c4ff', '#bc8cff'], ['#bc8cff', '#ff88ff'], ['#3fb950', '#58c4ff'], ['#f0883e', '#ff88ff']];
    const [c1, c2] = PAL[accentIdx % PAL.length];
    const W = 1200;
    const H = 600;
    const a = repo.activity;
    const bx = 72;
    const bw = 470;
    const by = 500;
    let bars = '';
    if (a) {
        const max = Math.max(1, ...a.daily);
        const slot = bw / 30;
        bars = `<line x1="${bx}" x2="${bx + bw}" y1="${by + 0.5}" y2="${by + 0.5}" stroke="#ffffff" stroke-opacity=".18" stroke-width="2"/>` +
            a.daily.map((v, i) => {
                const h = v === 0 ? 3 : Math.max(6, (v / max) * 84);
                return `<rect ${i === 29 ? 'class="br" ' : ''}x="${(bx + i * slot + 2).toFixed(1)}" y="${(by - h).toFixed(1)}" width="${(slot - 4).toFixed(1)}" height="${h.toFixed(1)}" rx="3" fill="url(#bar)" opacity="${v === 0 ? 0.3 : 0.95}"/>`;
            }).join('');
    }
    const nameSize = Math.max(54, Math.min(92, Math.floor(520 / Math.max(1, tw(repo.name, 1) * 1.05))));
    let line = '';
    for (const ch of repo.description || '') { if (tw(line + ch + '…', 26) > 500) { line += '…'; break; } line += ch; }
    const meta = [a ? `近 30 天 ${a.commits30} 次提交` : '', repo.language, repo.stars > 0 ? `★ ${repo.stars}` : ''].filter(Boolean).join('  ·  ');
    const ny = 150 + nameSize;
    return `<svg xmlns="http://www.w3.org/2000/svg" width="${W}" height="${H}" viewBox="0 0 ${W} ${H}" role="img" aria-label="${esc(repo.name)}">
<style>.br{animation:br 2.4s ease-in-out infinite}@keyframes br{50%{opacity:.4}}
.sw{animation:sw 8s ease-in-out 1s infinite}@keyframes sw{0%{transform:translateX(-200px) skewX(-20deg)}30%,100%{transform:translateX(1400px) skewX(-20deg)}}
@media (prefers-reduced-motion:reduce){*{animation:none!important}}</style>
<defs>
  <linearGradient id="hg" x1="0" y1="0" x2="1" y2="1"><stop offset="0" stop-color="${c1}"/><stop offset="1" stop-color="${c2}"/></linearGradient>
  <linearGradient id="bar" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="${c1}"/><stop offset="1" stop-color="${c2}" stop-opacity=".6"/></linearGradient>
  <linearGradient id="shade" x1="0" x2="1"><stop offset="0" stop-color="#0d1117" stop-opacity=".96"/><stop offset=".38" stop-color="#0d1117" stop-opacity=".82"/><stop offset=".62" stop-color="#0d1117" stop-opacity="0"/></linearGradient>
  <linearGradient id="swg" x1="0" x2="1"><stop offset="0" stop-color="#fff" stop-opacity="0"/><stop offset=".5" stop-color="${c1}" stop-opacity=".18"/><stop offset="1" stop-color="#fff" stop-opacity="0"/></linearGradient>
  <clipPath id="card"><rect width="${W}" height="${H}" rx="40"/></clipPath>
</defs>
<g clip-path="url(#card)">
  <rect width="${W}" height="${H}" fill="#0d1117"/>
  <image href="${art}" x="0" y="0" width="${W}" height="${H}" preserveAspectRatio="xMidYMid slice"/>
  <rect width="${W}" height="${H}" fill="url(#shade)"/>
  <rect class="sw" x="0" y="0" width="140" height="${H}" fill="url(#swg)"/>
</g>
<rect x="1.5" y="1.5" width="${W - 3}" height="${H - 3}" rx="38.5" fill="none" stroke="#30363d" stroke-width="3"/>
<g font-family="${SANS}">
  <text x="${bx}" y="140" font-size="28" fill="${c1}" font-weight="600">${esc(LOGIN)} / ${a ? '在做' : '项目'}</text>
  <text x="${bx}" y="${ny}" font-size="${nameSize}" font-weight="800" fill="url(#hg)">${esc(repo.name)}</text>
  <text x="${bx}" y="${ny + 52}" font-size="26" fill="#c9d1d9">${esc(line)}</text>
  <text x="${bx}" y="${by + 48}" font-size="24" fill="#e6edf3" font-family="${MONO}">${esc(meta)}</text>
</g>
${bars}
</svg>
`;
}

async function syncCovers (repos, old) {
    mkdirSync(COVER_DIR, { recursive: true });
    const oldBy = new Map((old?.repos ?? []).map((r) => [r.name, r]));
    const keep = new Set();

    // 1. 活跃度: 只给近 45 天推送过的仓库算, 其余沿用不算
    const since = new Date(Date.now() - 30 * 86_400_000).toISOString();
    const recentPush = new Date(Date.now() - 45 * 86_400_000).toISOString().slice(0, 10);
    await pool(repos.filter((r) => r.pushedAt >= recentPush), 4, async (repo) => {
        try { repo.activity = await fetchActivity(repo, since); } catch (e) {
            console.warn(`  commits ${repo.name}: ${e.message}`);
            if (oldBy.get(repo.name)?.activity) repo.activity = oldBy.get(repo.name).activity;
        }
    });
    const hot = repos
        .filter((r) => (r.activity?.commits30 ?? 0) >= HOT_MIN)
        .sort((a, b) => b.activity.commits30 - a.activity.commits30)
        .slice(0, HOT_LIMIT);
    hot.forEach((r, i) => { r.hot = i + 1; });
    // 不在前几名的不留活跃度数据, data 文件小一点
    for (const r of repos) if (!r.hot) delete r.activity;

    // 2. 封面: 活跃项目用项目图标做的封面; 其余只用 README 里现成的图, 没有就不配 (不再生成)
    const avatar = pathToFileURL(path.join(ROOT, 'static', 'img', 'ecosystem', 'profile.webp')).href;
    await pool(repos, 6, async (repo) => {
        let md = '';
        try { md = await fetchReadme(repo); } catch { /* 没有 README */ }
        const artFile = path.join(ART_DIR, `${repo.name.toLowerCase()}.webp`);
        if (existsSync(artFile)) {
            const art = `data:image/webp;base64,${readFileSync(artFile).toString('base64')}`;
            const file = `img/projects/${repo.name.toLowerCase()}.svg`;
            writeFileSync(path.join(ROOT, 'static', file), artCover(repo, art, (repo.hot ?? 1) - 1));
            repo.cover = { from: 'art', file };
            keep.add(path.basename(file));
            return;
        }
        if (repo.hot) {
            const src = await findIcon(repo, md);
            const icon = (await iconDataUrl(src).catch(() => null)) ?? (await iconDataUrl(avatar).catch(() => null));
            const file = `img/projects/${repo.name.toLowerCase()}.svg`;
            writeFileSync(path.join(ROOT, 'static', file), hotCover(repo, icon, repo.hot - 1));
            repo.cover = { from: 'activity', file, ...(src ? { src } : {}) };
            keep.add(path.basename(file));
            return;
        }
        for (const raw of readmeImages(md).slice(0, 6)) {
            const url = resolveImg(raw, repo);
            if (!url) continue;
            const prev = oldBy.get(repo.name)?.cover;
            if (prev?.from === 'readme' && prev.src === url && existsSync(path.join(ROOT, 'static', prev.file))) {
                repo.cover = prev;
                break;
            }
            const file = await saveReadmeImage(url, repo).catch(() => null);
            if (file) { repo.cover = { from: 'readme', src: url, file }; break; }
        }
        if (repo.cover) keep.add(path.basename(repo.cover.file));
    });
    // 只清理封面文件; art/ 目录是手工放的主视觉, 不动
    for (const f of readdirSync(COVER_DIR, { withFileTypes: true })) if (f.isFile() && !keep.has(f.name)) unlinkSync(path.join(COVER_DIR, f.name));
    console.log(`活跃项目: ${hot.map((r) => `${r.name}(${r.activity.commits30})`).join(' ')}`);
    console.log(`covers: 主视觉 ${repos.filter((r) => r.cover?.from === 'art').length} 个, 活跃项目 ${hot.length} 个, README 取图 ${repos.filter((r) => r.cover?.from === 'readme').length} 个, 其余不配图`);
}

/**
 * 三个来源各自失败各自兜底 (保留旧值); data 文件内容没变不写, 流水线据此决定要不要提交.
 * .agents/notes/implemented/feature/2026-11-29-github-sync-and-home-stats.md
 */
async function main () {
    const old = readOld();
    const next = { login: LOGIN, syncedAt: new Date().toISOString() };

    try {
        next.profile = await fetchProfile(next.syncedAt);
        console.log(`profile: 贡献 ${next.profile.year?.total ?? '?'}, 日历 ${next.profile.calendar.length} 天, 走势 ${next.profile.trend?.points.length ?? 0} 天`);
    } catch (e) {
        console.warn(`::warning::主页统计拉取失败, 保留旧值: ${e.message}`);
        next.profile = old?.profile ?? null;
    }
    try {
        next.repos = await fetchRepos();
        console.log(`repos: ${next.repos.length} 个公开非 fork 仓库`);
        if (!NO_COVERS && !CHECK) {
            await syncCovers(next.repos, old);
        } else {
            const oldBy = new Map((old?.repos ?? []).map((r) => [r.name, r]));
            for (const r of next.repos) {
                const o = oldBy.get(r.name);
                if (o) Object.assign(r, { cover: o.cover, activity: o.activity, hot: o.hot });
            }
        }
    } catch (e) {
        console.warn(`::warning::仓库列表拉取失败, 保留旧值: ${e.message}`);
        next.repos = old?.repos ?? [];
    }

    const strip = (d) => JSON.stringify({ ...d, syncedAt: undefined });
    if (old && strip(old) === strip(next)) {
        console.log('数据没有变化, 不写文件');
        return;
    }
    if (CHECK) {
        console.log('--check: 有变化, 未写文件');
        return;
    }
    writeFileSync(OUT, [
        '/**',
        ' * 由 scripts/sync-github-profile.mjs 生成, 流水线 .github/workflows/sync-github-data.yaml 每天同步; 手改会被覆盖.',
        ' * 类型在 src/utils/github/types.ts.',
        ' */',
        "import type { GithubProfileData } from '@site/src/utils/github/types';",
        '',
        `export const githubProfile: GithubProfileData = ${MARK_BEGIN}`,
        JSON.stringify(next, null, 1),
        `${MARK_END};`,
        '',
    ].join('\n'));
    console.log(`已写入 ${path.relative(ROOT, OUT)}`);
}

main().catch((e) => {
    console.warn(`::warning::同步失败: ${e.message}`);
});
