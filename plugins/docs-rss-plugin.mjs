/**
 * Docusaurus plugin: generates RSS/Atom feeds for docs (笔记).
 *
 * Mirrors the built-in blog plugin's feed generation, but for the docs
 * plugin which does not natively support RSS.  Integrates into the
 * Docusaurus lifecycle so feeds are generated during every build without
 * an external script.
 */
import fs from 'node:fs';
import path from 'node:path';
import { execFileSync } from 'node:child_process';
import matter from 'gray-matter';
import { Feed } from 'feed';

/** 提交标题里带这些标记的, 视为格式 / 例行维护, 不算内容更新 */
const ROUTINE_SUBJECT = /^\s*\[(style|fmt|format|lint|chore|LoLi-Bot)\]|格式化|排版|标点|错别字|typo|prettier/i;
/** 忽略空白后新增少于这么多行, 不算内容更新 (改个标点 / 错字只有 1 行) */
const MIN_ADDED_LINES = 3;
/** 一个提交改动 (有删除行) 的 md 文件数达到这么多, 视为批量格式化, 不算任何一篇的更新 */
const BULK_EDIT_FILES = 15;

/**
 * 一次 git log 给 dirs 下所有 md/mdx 算出两个日期 (键为仓库相对路径, 值为 ISO 字符串):
 * created = 第一次提交 (跟随改名), updated = 最近一次"内容更新"的提交.
 * 内容更新 = 忽略空白与空行后新增 >= MIN_ADDED_LINES 行, 且提交不是格式类标题, 也不是批量改动 BULK_EDIT_FILES 篇以上.
 * 只调一次 git (旧实现每篇一次 git log -1, 九百多篇), 拿不到 git 历史时返回空表, 由调用方退回文件时间.
 * .agents/notes/implemented/feature/2026-11-29-latest-feed-content-dates.md
 * @param {string[]} dirs 仓库相对目录, 如 ['docs', 'ai-docs']
 * @returns {Map<string, {created: string, updated: string}>}
 */
export function buildGitDateIndex(dirs, cwd = process.cwd()) {
  const spec = dirs.flatMap((d) => [`:(glob)${d}/**/*.md`, `:(glob)${d}/**/*.mdx`]);
  let out;
  try {
    out = execFileSync(
      'git',
      ['log', '-M', '--no-merges', '-z', '--format=%x1e%aI%x1f%s', '--numstat', '-w', '--ignore-blank-lines', '--', ...spec],
      { cwd, encoding: 'utf8', maxBuffer: 1 << 30, stdio: ['ignore', 'pipe', 'ignore'] },
    );
  } catch {
    return new Map();
  }
  /** @type {Map<string, {created: string, updated: string | null}>} */
  const index = new Map();
  /** 从新往旧走, 改名前的旧路径 -> 现在的路径 */
  const alias = new Map();
  for (const rec of out.split('\x1e').slice(1)) {
    const nl = rec.indexOf('\n');
    const [date, subject = ''] = rec.slice(0, nl < 0 ? rec.length : nl).replace(/\0+$/, '').split('\x1f');
    const toks = nl < 0 ? [] : rec.slice(nl + 1).split('\0');
    const entries = [];
    for (let i = 0; i < toks.length; i++) {
      const m = toks[i].match(/^(\d+|-)\t(\d+|-)\t(.*)$/s);
      if (!m) continue;
      const added = m[1] === '-' ? 0 : Number(m[1]);
      const deleted = m[2] === '-' ? 0 : Number(m[2]);
      // -z 下改名是 "增\t删\t\0旧路径\0新路径"
      if (m[3]) entries.push({ path: m[3], added, deleted });
      else { entries.push({ path: toks[i + 2], from: toks[i + 1], added, deleted }); i += 2; }
    }
    const routine = ROUTINE_SUBJECT.test(subject) || entries.filter((e) => e.deleted > 0).length >= BULK_EDIT_FILES;
    for (const e of entries) {
      if (!e.path) continue;
      const key = alias.get(e.path) ?? e.path;
      let item = index.get(key);
      if (!item) index.set(key, (item = { created: date, updated: null }));
      item.created = date; // 越往后越旧, 最后留下的就是首次提交
      if (!item.updated && !routine && e.added >= MIN_ADDED_LINES) item.updated = date;
      if (e.from) alias.set(e.from, key);
    }
  }
  // 从没有过内容更新 (只有创建提交被判成例行, 例如批量导入) 的, 更新日期就是创建日期
  for (const item of index.values()) item.updated ??= item.created;
  return /** @type {Map<string, {created: string, updated: string}>} */ (index);
}

/** 本次进程内只算一次 */
let gitIndexCache = null;
function gitDates() {
  gitIndexCache ??= buildGitDateIndex(['docs', 'ai-docs']);
  return gitIndexCache;
}

/** front matter 日期 (gray-matter 会把 YAML 日期解析成 Date) 转成 ISO 字符串 */
function fmDate(value) {
  if (!value) return null;
  const d = value instanceof Date ? value : new Date(String(value));
  return Number.isNaN(d.getTime()) ? null : d.toISOString();
}

/** @param {string} filePath */
function getFsDate(filePath) {
  try {
    return fs.statSync(filePath).mtime.toISOString();
  } catch {
    return new Date().toISOString();
  }
}

/**
 * @param {string} filePath  absolute path to the doc markdown file
 * @param {string} content   file contents
 * @param {string} docsDir   absolute path to the docs/ directory
 */
/** 模仿 Docusaurus DefaultNumberPrefixParser: 去掉路径段的前缀数字 */
function stripNumberPrefix(segment) {
  return segment.replace(/^\d+\s*[-_.]+\s*/, '');
}

function parseDocMeta(filePath, content, docsDir) {
  const { data: frontmatter } = matter(content);

  let title = frontmatter.sidebar_label || frontmatter.title || null;
  if (!title) {
    const match = content.match(/^#\s+(.+)$/m);
    if (match) title = match[1].trim();
  }
  if (!title) {
    title = path.basename(path.dirname(filePath));
  }

  let description = frontmatter.description || '';
  if (!description) {
    const text = content
      .replace(/^---[\s\S]*?---/, '')
      .replace(/^#\s+.+/gm, '')
      .replace(/\[([^\]]+)\]\([^)]+\)/g, '$1')
      .replace(/[#*>`\-\[\]()|!~{}:]/g, ' ')
      .replace(/\s+/g, ' ')
      .trim();
    description = text.slice(0, 200) + (text.length > 200 ? '...' : '');
  }

  // 日期 = 最近一次内容更新: front matter 显式给的优先, 否则取 git 里最近一次非格式化的提交 (见 buildGitDateIndex),
  // 不再用 git log -1, 批量格式化 / 改标点的提交不会把旧笔记顶到最前
  const git = gitDates().get(path.relative(process.cwd(), filePath).replace(/\\/g, '/'));
  const date =
    fmDate(frontmatter.last_update?.date) || fmDate(frontmatter.updated) || fmDate(frontmatter.date) ||
    git?.updated || getFsDate(filePath);
  const created = fmDate(frontmatter.created_at) || git?.created || date;

  const rel = path.relative(docsDir, filePath).replace(/\\/g, '/');
  // 去掉扩展名和 /index, 然后对每段路径去掉数字前缀, 匹配 Docusaurus 默认 URL
  const slug = rel
    .replace(/(\/index)?\.mdx?$/, '')
    .split('/')
    .map(stripNumberPrefix)
    .join('/');

  let category = '笔记';
  const parts = rel.split('/');
  if (parts.length > 1) {
    const catMatch = parts[0].match(/^\d{3}-(.+)/);
    category = catMatch ? catMatch[1] : parts[0];
  }

  return { title, description, date, created, slug, category };
}

/** @param {string} docsDir */
function collectDocs(docsDir) {
  const results = [];

  /** @param {string} dir */
  function walk(dir) {
    for (const entry of fs.readdirSync(dir, { withFileTypes: true })) {
      const full = path.join(dir, entry.name);
      if (entry.isDirectory()) {
        if (entry.name.startsWith('.') || entry.name.startsWith('_')) continue;
        walk(full);
      } else if (entry.name.endsWith('.md') || entry.name.endsWith('.mdx')) {
        const content = fs.readFileSync(full, 'utf8');
        const { data: fm } = matter(content);
        if (fm.draft || fm.unlisted || fm.hx_protected) continue;
        results.push(parseDocMeta(full, content, docsDir));
      }
    }
  }

  walk(docsDir);
  return results;
}

/** 首页每栏条数 */
const LATEST_COUNT = 6;
/** /latest.json 每类条数 */
const FEED_COUNT = 10;

/** @param {{title:string,slug:string,date:string,created:string,category:string,description:string}} d */
function toLatest(d) {
  return {
    title: d.title,
    to: `/docs/${d.slug}`,
    date: d.date.slice(0, 10),
    category: d.category,
    description: d.description.slice(0, 100),
  };
}

/**
 * /latest.json: 给 GitHub 主页 README 等外部读取的分类最新列表, 三类 blog / ai / docs 各 FEED_COUNT 条, 新的在前.
 * path 是站内路径 (不含 baseUrl), url 是本次构建站点的绝对地址; 读的一方可以用 path 拼自己想要的域名.
 */
function latestJson(lists, siteUrl, baseUrl) {
  const root = siteUrl.replace(/\/$/, '') + baseUrl.replace(/\/$/, '');
  const item = (kind) => (d) => ({
    title: d.title,
    url: encodeURI(root + d.to),
    path: d.to,
    date: d.date,
    ...(d.created ? { created: d.created } : {}),
    category: d.category,
    kind,
  });
  return {
    version: 1,
    generatedAt: new Date().toISOString(),
    site: root,
    blog: lists.blog.map(item('blog')),
    ai: lists.ai.map(item('ai')),
    docs: lists.docs.map(item('docs')),
  };
}

const LATEST_FILE = () => path.resolve(process.cwd(), 'data', 'latestDocs.ts');

/** 读出上一次生成的博客 / ai-docs 两栏, 读不到就是空数组 */
function readPrevious() {
  const pick = (text, name) => {
    const m = text.match(new RegExp(`export const ${name}: LatestDoc\\[\\] = (\\[[\\s\\S]*?\\]);\\n`));
    try { return m ? JSON.parse(m[1]) : []; } catch { return []; }
  };
  try {
    const text = fs.readFileSync(LATEST_FILE(), 'utf8');
    return { blogs: pick(text, 'latestBlogs'), aiDocs: pick(text, 'latestAiDocs') };
  } catch {
    return { blogs: [], aiDocs: [] };
  }
}

/** 写 data/latestDocs.ts: 笔记 (docs/) / 博客 (blog/) / AI 文章 (ai-docs/) 三个数组, 内容不变时不落盘 */
function writeLatest({ docs, blogs, aiDocs }) {
  const text = `// Auto-generated by docs-rss-plugin — do not edit manually.
export interface LatestDoc {
  title: string;
  to: string;
  date: string;
  category: string;
  description: string;
}

/** docs/ 下最近更新的笔记 */
export const latestDocs: LatestDoc[] = ${JSON.stringify(docs, null, 2)};

/** blog/ 下最近的博客 */
export const latestBlogs: LatestDoc[] = ${JSON.stringify(blogs, null, 2)};

/** ai-docs/ (路由 /knowledge-base) 下最近的 AI 文章 */
export const latestAiDocs: LatestDoc[] = ${JSON.stringify(aiDocs, null, 2)};
`;
  const file = LATEST_FILE();
  fs.mkdirSync(path.dirname(file), { recursive: true });
  let before = null;
  try { before = fs.readFileSync(file, 'utf8'); } catch { /* 首次生成 */ }
  if (before !== text) fs.writeFileSync(file, text, 'utf8');
}

/**
 * 生成 docs 的 RSS/Atom, 以及首页"最近更新"三栏的数据 data/latestDocs.ts (笔记 / 博客 / AI 文章).
 * .agents/notes/implemented/feature/2026-10-31-homepage-profile-and-project-index.md
 * @param {object} ctx Docusaurus context
 */
export default function docsRssPlugin(_context, _options) {
  /** allContentLoaded 算好的三类最新列表, postBuild 写成 /latest.json */
  let feedLists = null;
  return {
    name: 'docs-rss-plugin',

    async loadContent() {
      const docsDir = path.resolve(process.cwd(), 'docs');
      const docs = collectDocs(docsDir);
      docs.sort((a, b) => new Date(b.date).getTime() - new Date(a.date).getTime());

      // Write data/latestDocs.ts now so @site/data import resolves at compile time
      const latest = docs.slice(0, LATEST_COUNT).map(toLatest);
      // 先只写 docs 一栏, 博客与 ai-docs 两栏沿用文件里已有的值; allContentLoaded 再整份重写.
      // 这样即使别的插件加载失败, @site/data/latestDocs 也始终导出三个数组, 首页不会编译失败.
      const previous = readPrevious();
      writeLatest({ docs: latest, blogs: previous.blogs, aiDocs: previous.aiDocs });

      return docs;
    },

    /**
     * 首页"最近"拆成笔记 / 博客 / AI 文章三栏: 博客与 ai-docs 的 permalink、日期直接取各自插件加载好的元数据,
     * 不在这里重算 slug, 保证点进去的路径与站点路由一致.
     * 决策记录见文件里 docsRssPlugin 的注释
     */
    async allContentLoaded({ allContent, content: docs }) {
      const baseUrl = _context.baseUrl || '/';
      const local = (permalink) => '/' + permalink.slice(permalink.startsWith(baseUrl) ? baseUrl.length : 1);
      const hidden = (fm = {}, item = {}) => Boolean(fm.draft || fm.unlisted || fm.hx_protected || item.draft || item.unlisted);

      const blogContent = allContent['docusaurus-plugin-content-blog']?.default;
      const blogs = (blogContent?.blogPosts ?? [])
        .map((post) => post.metadata)
        .filter((meta) => !hidden(meta.frontMatter, meta))
        .map((meta) => ({
          title: meta.title,
          to: local(meta.permalink),
          date: new Date(meta.date).toISOString(),
          category: meta.tags?.[0]?.label ?? '博客',
          description: (meta.description ?? '').slice(0, 100),
        }))
        .sort((a, b) => b.date.localeCompare(a.date))
        .slice(0, FEED_COUNT)
        .map((item) => ({ ...item, date: item.date.slice(0, 10) }));

      const aiContent = allContent['docusaurus-plugin-content-docs']?.['ai-docs'];
      const aiDocs = (aiContent?.loadedVersions?.[0]?.docs ?? [])
        .filter((doc) => !hidden(doc.frontMatter, doc))
        .map((doc) => {
          // ai-docs 的日期以 front matter 的 created_at 为准, 没有再退回 git 首次提交 (跟随改名);
          // 不用 lastUpdatedAt, 那是 git 最后一次提交, 批量改格式 / 挪目录都会刷新它
          const git = gitDates().get(String(doc.source ?? '').replace(/^@site\//, ''));
          const created = fmDate(doc.frontMatter?.created_at) || git?.created
            || (doc.lastUpdatedAt ? new Date(doc.lastUpdatedAt).toISOString() : '');
          const date = created.slice(0, 10);
          const top = (doc.sourceDirName ?? '').split('/')[0];
          return {
            title: doc.title,
            to: local(doc.permalink),
            date,
            category: stripNumberPrefix(top) || 'AI 文章',
            description: (doc.description ?? '').slice(0, 100),
          };
        })
        .sort((a, b) => b.date.localeCompare(a.date) || b.to.localeCompare(a.to))
        .slice(0, FEED_COUNT);

      const docsTop = (docs ?? []).slice(0, FEED_COUNT);
      feedLists = { blog: blogs, ai: aiDocs, docs: docsTop.map((d) => ({ ...toLatest(d), created: d.created.slice(0, 10) })) };
      const top = (list) => list.slice(0, LATEST_COUNT);
      writeLatest({ docs: top(docsTop).map(toLatest), blogs: top(blogs), aiDocs: top(aiDocs) });
    },

    async postBuild({ siteConfig, outDir, content: docs }) {
      const { url: siteUrl, baseUrl } = siteConfig;
      const docsBase = `${siteUrl}${baseUrl}docs`;

      // Sort by date desc
      docs.sort((a, b) => new Date(b.date).getTime() - new Date(a.date).getTime());

      const feed = new Feed({
        id: docsBase,
        title: 'HXLoLi 笔记',
        updated: docs.length > 0 ? new Date(docs[0].date) : new Date(),
        language: 'zh-Hans',
        link: docsBase,
        description: 'HXLoLi 最新笔记更新',
        favicon: `${siteUrl}${baseUrl}img/favicon.ico`,
        copyright: `© ${new Date().getFullYear()} HXLoLi`,
      });

      for (const doc of docs.slice(0, 20)) {
        feed.addItem({
          title: doc.title,
          id: `${docsBase}/${doc.slug}`,
          link: `${docsBase}/${doc.slug}`,
          date: new Date(doc.date),
          description: doc.description,
          category: [{ name: doc.category }],
        });
      }

      fs.writeFileSync(path.join(outDir, 'docs-rss.xml'), feed.rss2(), 'utf8');
      fs.writeFileSync(path.join(outDir, 'docs-atom.xml'), feed.atom1(), 'utf8');

      // Also copy to static so they're usable during dev
      const staticDir = path.resolve(process.cwd(), 'static');
      fs.mkdirSync(staticDir, { recursive: true });
      fs.writeFileSync(path.join(staticDir, 'docs-rss.xml'), feed.rss2(), 'utf8');
      fs.writeFileSync(path.join(staticDir, 'docs-atom.xml'), feed.atom1(), 'utf8');

      if (feedLists) {
        fs.writeFileSync(path.join(outDir, 'latest.json'), JSON.stringify(latestJson(feedLists, siteUrl, baseUrl), null, 2), 'utf8');
      }

      console.log(`[docs-rss] Generated feeds (${docs.length} entries)`);
    },
  };
}
