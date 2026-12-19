// 单篇预览的范围: 一篇笔记落在哪个内容区, 每个内容插件只收哪几篇, 侧边栏剪成哪条路径
import fs from 'node:fs';
import path from 'node:path';

import matter from 'gray-matter';
import { loadFreshModule } from '@docusaurus/utils';
import { DefaultNumberPrefixParser, stripPathNumberPrefixes } from '@docusaurus/plugin-content-docs/lib/numberPrefix.js';

export const SECTIONS = [
  { dir: 'ai-docs', kind: 'docs', pluginId: 'ai-docs', sidebarFile: 'sidebarsAiDocs.ts' },
  { dir: 'docs', kind: 'docs', pluginId: 'default', sidebarFile: 'sidebars.ts' },
  { dir: 'blog', kind: 'blog', pluginId: 'default' },
];

const MARKDOWN_RE = /\.mdx?$/i;

const toPosix = (p) => p.split(path.sep).join('/');
// include 是 glob, 目录名里的 ( ) [ ] + 之类要转义成字面量
const escapeGlob = (p) => p.replace(/[*?[\]{}()!+@\\]/g, '\\$&');

// 目录取 index.md(x), 文件原样; 返回仓库相对路径
export function resolveNoteFile(siteDir, input) {
  const abs = path.resolve(siteDir, input);
  if (fs.existsSync(abs) && fs.statSync(abs).isDirectory()) {
    for (const name of ['index.mdx', 'index.md']) {
      if (fs.existsSync(path.join(abs, name))) return toPosix(path.relative(siteDir, path.join(abs, name)));
    }
    throw new Error(`${input} 下没有 index.md 或 index.mdx`);
  }
  if (!fs.existsSync(abs) || !MARKDOWN_RE.test(abs)) throw new Error(`${input} 不是 md / mdx 文件或笔记目录`);
  return toPosix(path.relative(siteDir, abs));
}

// 与 plugin-content-docs 的 docs.js 同一算法: 目录逐级去数字前缀, 文件名取 frontmatter id 或去前缀的名字
function docIdOf(contentDir, relFile) {
  const { data } = matter(fs.readFileSync(path.join(contentDir, relFile), 'utf8'));
  const base = path.posix.basename(relFile, path.posix.extname(relFile));
  const parse = data.parse_number_prefixes !== false;
  const baseId = data.id ?? (parse ? DefaultNumberPrefixParser(base).filename : base);
  const dir = path.posix.dirname(relFile);
  const prefix = dir === '.' ? undefined : parse ? stripPathNumberPrefixes(dir, DefaultNumberPrefixParser) : dir;
  return [prefix, baseId].filter(Boolean).join('/');
}

// 侧边栏里第一篇 doc 的 id 反查成文件: 逐级找去掉数字前缀后同名的目录或文件
function fileOfDocId(contentDir, id) {
  const segments = id.split('/');
  let dir = '';
  for (const [i, segment] of segments.entries()) {
    const last = i === segments.length - 1;
    const names = fs.readdirSync(path.join(contentDir, dir)).sort();
    const hit = names.find((name) => {
      const stem = last ? name.replace(MARKDOWN_RE, '') : name;
      if (last && !MARKDOWN_RE.test(name)) return false;
      return DefaultNumberPrefixParser(stem).filename === segment;
    });
    if (!hit) return null;
    dir = dir ? `${dir}/${hit}` : hit;
  }
  return dir;
}

function itemDocIds(item) {
  if (typeof item === 'string') return [item];
  if (item.type === 'doc' || item.type === 'ref') return [item.id];
  if (item.type === 'category') {
    const own = item.link?.type === 'doc' ? [item.link.id] : [];
    return [...own, ...(item.items ?? []).flatMap(itemDocIds)];
  }
  return [];
}

// 只留通向 keep 里那几篇的分类, 分类标签与图标保持原样, 面包屑因此与全站一致
function prune(items, keep) {
  const out = [];
  for (const item of items) {
    if (typeof item === 'string' || item.type === 'doc' || item.type === 'ref') {
      if (keep.has(typeof item === 'string' ? item : item.id)) out.push(item);
    } else if (item.type === 'category') {
      const children = prune(item.items ?? [], keep);
      const linkKept = item.link?.type === 'doc' && keep.has(item.link.id);
      if (children.length === 0 && !linkKept) continue;
      const { link, ...rest } = item;
      out.push({ ...rest, ...(linkKept ? { link } : {}), items: children, collapsed: false });
    }
  }
  return out;
}

async function prunedSidebars(siteDir, section, keep) {
  const sidebars = await loadFreshModule(path.join(siteDir, section.sidebarFile));
  const result = {};
  for (const [name, items] of Object.entries(sidebars)) {
    const pruned = prune(items, keep);
    const found = new Set(pruned.flatMap(itemDocIds));
    const missing = [...keep].filter((id) => !found.has(id));
    // 还没进侧边栏的新笔记挂在最外层, 与全站重建侧边栏后的样子不同, 但页面能渲染
    if (name === Object.keys(sidebars)[0]) pruned.push(...missing.map((id) => ({ type: 'doc', id })));
    if (pruned.length > 0) result[name] = pruned;
  }
  return result;
}

/**
 * 每个内容插件的 include 和剪过的侧边栏. 非目标的文档插件留侧边栏第一篇, 因为文档插件没有一篇时直接报错
 * 返回 { noteFile, section, plugins: { [dir]: { include, sidebar? } } }
 */
export async function previewScope(siteDir, noteInput) {
  const noteFile = resolveNoteFile(siteDir, noteInput);
  const section = SECTIONS.find((s) => noteFile.startsWith(`${s.dir}/`));
  if (!section) throw new Error(`${noteFile} 不在 ${SECTIONS.map((s) => s.dir).join(' / ')} 下`);

  const plugins = {};
  for (const s of SECTIONS) {
    const contentDir = path.join(siteDir, s.dir);
    if (s.kind === 'blog') {
      plugins[s.dir] = { include: s === section ? [escapeGlob(noteFile.slice(s.dir.length + 1))] : [] };
      continue;
    }
    let relFile;
    if (s === section) {
      relFile = noteFile.slice(s.dir.length + 1);
    } else {
      const all = Object.values(await loadFreshModule(path.join(siteDir, s.sidebarFile)));
      const firstId = all.flat().flatMap(itemDocIds)[0];
      relFile = firstId && fileOfDocId(contentDir, firstId);
      if (!relFile) throw new Error(`${s.sidebarFile} 的第一篇 ${firstId} 找不到对应文件`);
    }
    const keep = new Set([docIdOf(contentDir, relFile)]);
    plugins[s.dir] = { include: [escapeGlob(relFile)], sidebar: await prunedSidebars(siteDir, s, keep) };
  }
  return { noteFile, section, plugins };
}
