/** HXLoLi CDN 加速层 (hx-cdn-forge) 的入口: 主站, 番剧, 音乐三个仓库的 URL 与下载 */
import { ANIME_CDN_TAG } from '@site/data/animeCdnVersion';
import { LATEST_COMMIT_ID } from '@site/data/gitVersion';
import { GITHUB_CONFIG } from '@site/src/config/github';
import { animeEngine, directUrl, mainCommitEngine, mainEngine } from './cdnEngines';
import { ensureInit } from './cdnNodeStore';

/**
 * 主站静态资源按分支取.
 * .agents/notes/implemented/process/2026-10-08-repository-agent-notes-v2-adoption.md
 */
export function toJsDelivrUrl(relativePath: string): string {
  if (!relativePath) return '';
  if (mainEngine) return mainEngine.buildUrl(relativePath);
  return directUrl(GITHUB_CONFIG.USER, GITHUB_CONFIG.REPO, GITHUB_CONFIG.BRANCH, relativePath);
}

export function toJsDelivrLatestCommitUrl(relativePath: string): string {
  if (!relativePath) return '';
  if (mainCommitEngine) return mainCommitEngine.buildUrl(relativePath);
  return directUrl(GITHUB_CONFIG.USER, GITHUB_CONFIG.REPO, LATEST_COMMIT_ID, relativePath);
}

export function toAnimeCdnUrl(relativePath: string): string {
  if (!relativePath) return '';
  if (animeEngine) return animeEngine.buildUrl(relativePath);
  return directUrl(GITHUB_CONFIG.USER, 'HXLoLi-ANiMe', ANIME_CDN_TAG, relativePath);
}

export async function reqAnimeByCDN(path: string, onProgress?: (p: import('hx-cdn-forge').DownloadProgress) => void) {
  await ensureInit();
  if (!animeEngine) throw new Error('animeEngine not available');
  return animeEngine.reqByCDN(path, onProgress);
}

export type { DownloadProgress, DownloadResult } from 'hx-cdn-forge';
export { allEngines, animeEngine, type CdnNodeSource, mainEngine, musicEngine } from './cdnEngines';
export {
  type CdnNodeView,
  type CdnPhase,
  type CdnSnapshot,
  ensureInit,
  getCdnServerSnapshot,
  getCdnSnapshot,
  onCdnReady,
  retestAllNodes,
  selectNodeAll,
} from './cdnNodeStore';
export {
  fetchMusic,
  isLocalDev,
  LOCAL_MUSIC_SERVER,
  reqMusicByCDN,
  reqMusicRace,
  toMusicCdnUrl,
  toMusicLocalUrl,
} from './musicCdn';
