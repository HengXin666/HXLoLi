// 单篇预览用的 Docusaurus 配置: 拿全站配置原样改窄, 主题, 组件, remark/rehype, CSS 都不另写
import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import type { Config, PluginConfig } from '@docusaurus/types';

import baseConfig from '../../docusaurus.config';
import { previewScope } from './scope.mjs';
import { installPreviewWatch } from './watch.mjs';

const SITE_DIR = path.resolve(__dirname, '../..');
// 只产全站数据或番剧页的插件: 留着会扫全站, 还会用残缺的数据覆盖全站 dev server 正在读的文件
const DROPPED_PLUGINS = new Set(['docsGraphPlugin', 'docsRssPlugin', 'animeOverlayPlugin', 'kyaraGalleryPlugin']);
const NOTHING = ['__hx_preview_nothing__'];

// 别篇的 permalink 借上次全站启动落盘的载荷: 先找本检出, worktree 里没有就找主检出
function seedPayloadFile(): string | undefined {
  const candidates = [SITE_DIR];
  try {
    const common = execFileSync('git', ['rev-parse', '--path-format=absolute', '--git-common-dir'], { cwd: SITE_DIR, encoding: 'utf8' });
    candidates.push(path.dirname(common.trim()));
  } catch {
    // 不在 git 里就只看本检出
  }
  return candidates.map((dir) => path.join(dir, 'data', 'noteReferences.json')).find((file) => fs.existsSync(file));
}

function pluginName(plugin: PluginConfig): string {
  const entry = Array.isArray(plugin) ? plugin[0] : plugin;
  if (typeof entry === 'string') return entry;
  if (typeof entry === 'function') return entry.name;
  return (entry as { default?: { name?: string } })?.default?.name ?? '';
}

export default async function createPreviewConfig(): Promise<Config> {
  const note = process.env.HX_PREVIEW_NOTE;
  if (!note) throw new Error('HX_PREVIEW_NOTE 未设置, 请用 pnpm preview <笔记目录> 启动');
  const scope = await previewScope(SITE_DIR, note);
  // 全站内容区的递归监听会把 inotify 用完 (EMFILE 直接杀掉 dev server); 只监听这一篇, 用完了就轮询
  installPreviewWatch(SITE_DIR, scope.noteFile);
  const generatedDir = path.join(SITE_DIR, process.env.DOCUSAURUS_GENERATED_FILES_DIR_NAME ?? '.docusaurus-preview');
  const payloadFile = path.join(generatedDir, 'hx-preview', 'noteReferences.json');
  fs.mkdirSync(path.dirname(payloadFile), { recursive: true });

  const sidebarFile = (dir: string): string => {
    const file = path.join(generatedDir, 'hx-preview', `sidebars-${dir}.json`);
    fs.writeFileSync(file, JSON.stringify(scope.plugins[dir].sidebar, null, 2));
    return file;
  };
  const withReferences = (remarkPlugins: unknown[] = []): unknown[] =>
    remarkPlugins.map((p) =>
      typeof p === 'function' && p.name === 'noteReferencesRemark' ? [p, { payloadFile }] : p,
    );

  const plugins = (baseConfig.plugins ?? [])
    .filter((p) => !DROPPED_PLUGINS.has(pluginName(p)))
    .map((p): PluginConfig => {
      if (!Array.isArray(p)) return p;
      const [entry, options] = p as [unknown, Record<string, any>];
      if (pluginName(p) === 'noteReferencesPlugin') {
        return [entry, { ...options, sections: [path.dirname(scope.noteFile)], payloadFile, seedPayloadFile: seedPayloadFile() }] as PluginConfig;
      }
      if (entry === '@docusaurus/plugin-content-docs' && options.path === 'ai-docs') {
        return [entry, { ...options, include: scope.plugins['ai-docs'].include, sidebarPath: sidebarFile('ai-docs'), remarkPlugins: withReferences(options.remarkPlugins) }] as PluginConfig;
      }
      return p;
    });

  // 与全站 dev server 分开一份 webpack 缓存, 两边同时开着也不会互相踢掉
  plugins.push(() => ({
    name: 'hx-preview-cache',
    configureWebpack(config: { cache?: false | { name?: string } }) {
      return config.cache ? { cache: { ...config.cache, name: `hx-preview-${config.cache.name}` } } : {};
    },
  }));

  const presets = (baseConfig.presets ?? []).map((preset) => {
    if (!Array.isArray(preset) || preset[0] !== '@docusaurus/preset-classic') return preset;
    const options = preset[1] as Record<string, any>;
    return [
      preset[0],
      {
        ...options,
        docs: { ...options.docs, include: scope.plugins.docs.include, sidebarPath: sidebarFile('docs'), remarkPlugins: withReferences(options.docs.remarkPlugins) },
        blog: { ...options.blog, include: scope.plugins.blog.include.length ? scope.plugins.blog.include : NOTHING, remarkPlugins: withReferences(options.blog.remarkPlugins) },
        pages: { ...options.pages, include: NOTHING },
      },
    ];
  }) as Config['presets'];

  return { ...baseConfig, plugins, presets };
}
