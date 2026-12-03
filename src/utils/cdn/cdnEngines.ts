/** hx-cdn-forge 引擎与节点表: 主站, 主站按 commit, 番剧, 音乐, 测速各一个引擎 */
import { ANIME_CDN_TAG } from '@site/data/animeCdnVersion';
import { LATEST_COMMIT_ID } from '@site/data/gitVersion';
import { MUSIC_CDN_TAG } from '@site/data/musicCdnVersion';
import { GITHUB_CONFIG } from '@site/src/config/github';

// SSR 安全: hx-cdn-forge 只在浏览器端加载
let ForgeEngine: any = null;
let createForgeConfig: any = null;
let DEFAULT_GITHUB_CDN_NODES: any[] = [];

if (typeof window !== 'undefined') {
  try {
    const mod = require('hx-cdn-forge');
    ForgeEngine = mod.ForgeEngine;
    createForgeConfig = mod.createForgeConfig;
    DEFAULT_GITHUB_CDN_NODES = mod.DEFAULT_GITHUB_CDN_NODES || [];
  } catch {}
}

export const CDN_STORAGE_KEY = 'hxloli-cdn-node';
/** 节点来源: 'auto' | 'manual'; 缺省视为 auto */
export const CDN_SOURCE_KEY = 'hxloli-cdn-node-source';
/**
 * 默认节点: hx-cdn-forge 预设里的 jsdelivr-main (https://cdn.jsdelivr.net/gh),
 * 与 SSR fallback directUrl() 同域. 原默认的国内镜像节点域名已失效 (HTTP 421), 见 buildNodes 过滤.
 */
export const DEFAULT_NODE = 'jsdelivr-main';

export type CdnNodeSource = 'auto' | 'manual';

/**
 * 已失效的 CDN 域名: 预设节点 baseUrl 命中则在 buildNodes 里剔除 (HTTP 421, TLS 证书不匹配/停用).
 * 剔除而非改写 baseUrl: 预设节点的 buildUrl 是闭包, 写死了原域名, 只改 baseUrl 仍会请求坏域名.
 */
const BAD_CDN_HOSTS = ['cdn.jsdmirror.com'];

function isBadCdnNode(n: any): boolean {
  return typeof n?.baseUrl === 'string' && BAD_CDN_HOSTS.some((h) => n.baseUrl.includes(h));
}

/** 被剔除节点的 id: localStorage 里存着这些旧 id 时视为未保存, 免得引擎当前节点指向不存在的节点 */
const BAD_NODE_IDS = new Set<string>(DEFAULT_GITHUB_CDN_NODES.filter(isBadCdnNode).map((n: any) => n.id));

/** 检查 localStorage 是否已有保存的节点 */
function getSavedNodeId(): string | null {
  if (typeof window === 'undefined') return null;
  try {
    const id = localStorage.getItem(CDN_STORAGE_KEY);
    return id && !BAD_NODE_IDS.has(id) ? id : null;
  } catch {
    return null;
  }
}

export const savedNodeId = getSavedNodeId();

export function getSavedSource(): CdnNodeSource {
  if (typeof window === 'undefined') return 'auto';
  try {
    return localStorage.getItem(CDN_SOURCE_KEY) === 'manual' ? 'manual' : 'auto';
  } catch {
    return 'auto';
  }
}

/**
 * CF 直连节点 — 文件由 Workers 静态资源提供, 仅用于子仓库 (主站已部署在 km.woa.qzz.io):
 * - HXLoLi-ANiMe → hxloli-anime.woa.qzz.io
 * - HXLoLi-Music → hxloli-music.woa.qzz.io
 */
const cfWorkerDomainMap: Record<string, string> = {
  'HXLoLi-ANiMe': 'hxloli-anime.woa.qzz.io',
  'HXLoLi-Music': 'hxloli-music.woa.qzz.io',
};

export const MUSIC_CF_ORIGIN = `https://${cfWorkerDomainMap['HXLoLi-Music']}`;

/**
 * CF 不看查询串, 静态文件按 Cache-Control 长期缓存; 带上 tag, 换 tag 后浏览器缓存自然失效.
 * jsDelivr 的 URL 自带 @tag, 不需要这一段.
 */
const cfWorkerQueryMap: Record<string, string> = {
  'HXLoLi-Music': `?v=${encodeURIComponent(MUSIC_CDN_TAG)}`,
};

export const MUSIC_CF_QUERY = cfWorkerQueryMap['HXLoLi-Music'];

function buildCfWorkerNode(repo: string) {
  const domain = cfWorkerDomainMap[repo];
  if (!domain) return null; // 主站不需要 CF Worker 节点
  const query = cfWorkerQueryMap[repo] ?? '';
  return {
    id: 'cf-worker',
    name: 'CF Worker',
    baseUrl: `https://${domain}`,
    region: 'china' as const,
    buildUrl: (_ctx: any, filePath: string) => {
      const path = filePath.startsWith('/') ? filePath : `/${filePath}`;
      return `https://${domain}${path}${query}`;
    },
    maxFileSize: 25 * 1024 * 1024, // Workers 静态资源单文件上限, 更大的文件有切片
    supportsRange: false, // 静态资源忽略 Range, 总是 200 整文件
    description: `Cloudflare Workers 静态资源 (${domain})`,
  };
}

/** 构建引擎的 CDN 节点列表: CF Worker 直连 (仅子仓库) + jsDelivr 节点 (剔除域名已失效的预设节点) */
function buildNodes(repo: string) {
  const cfNode = buildCfWorkerNode(repo);
  const jsDelivrNodes = DEFAULT_GITHUB_CDN_NODES.filter((n: any) => n.id !== 'cf-worker' && !isBadCdnNode(n));
  return cfNode ? [cfNode, ...jsDelivrNodes] : jsDelivrNodes;
}

function createEngine(github: any, options?: any) {
  if (!ForgeEngine || !createForgeConfig) return null;
  return new ForgeEngine(
    createForgeConfig(github, {
      defaultNodeId: savedNodeId || DEFAULT_NODE,
      autoTest: false, // 所有 engine 禁用内置测速, 由 ensureInit 统一探测
      nodes: buildNodes(github.repo),
      ...options,
    }),
  );
}

export const mainEngine = createEngine({
  user: GITHUB_CONFIG.USER,
  repo: GITHUB_CONFIG.REPO,
  ref: GITHUB_CONFIG.BRANCH,
});

export const mainCommitEngine = createEngine({
  user: GITHUB_CONFIG.USER,
  repo: GITHUB_CONFIG.REPO,
  ref: LATEST_COMMIT_ID,
});

export const animeEngine = createEngine({
  user: GITHUB_CONFIG.USER,
  repo: 'HXLoLi-ANiMe',
  ref: ANIME_CDN_TAG,
});

/**
 * 音乐只走 CF: jsDelivr 对 HXLoLi-Music 整个包超过 50MB 上限, 随机一部分文件回 403.
 * 节点表只有 CF 一个, 面板选什么节点都不影响音乐; 预压缩由 lyricLoader 自己处理, 这里不开.
 */
export const musicEngine = createEngine(
  { user: GITHUB_CONFIG.USER, repo: 'HXLoLi-Music', ref: MUSIC_CDN_TAG },
  {
    defaultNodeId: 'cf-worker',
    nodes: [buildCfWorkerNode('HXLoLi-Music')],
    splitStoragePath: 'static/cdn/all', // 切片 (info.yaml)
    mappingPrefix: 'static',
  },
);

/**
 * 测速与面板展示用的引擎: 节点表是全集 (CF + 全部 jsDelivr), 只测速不下载.
 * 选中的节点经 _selectOnEngines 同步给 main 和 anime 引擎.
 */
export const probeEngine: any =
  createEngine({ user: GITHUB_CONFIG.USER, repo: 'HXLoLi-Music', ref: MUSIC_CDN_TAG }) || mainEngine;

/** 所有引擎列表 (方便同步操作) */
export const allEngines = [mainEngine, mainCommitEngine, animeEngine, musicEngine, probeEngine].filter(
  (e, i, list) => e && list.indexOf(e) === i,
);

/** jsDelivr 直连 URL 构建 (SSR fallback) */
export function directUrl(user: string, repo: string, ref: string, path: string): string {
  const p = path.startsWith('/') ? path : `/${path}`;
  return `https://cdn.jsdelivr.net/gh/${user}/${repo}@${ref}${p}`;
}
