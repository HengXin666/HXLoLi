#!/usr/bin/env node

/**
 * 友链 PR 验证脚本
 *
 * 验证内容:
 * 1. PR 只修改了 data/friendLinks.ts
 * 2. 只允许新增记录 / 修改自己曾经提交的记录
 * 3. github 字段链接与 PR 提交人一致
 * 4. 数据格式合法 (所有必填字段存在且为非空字符串)
 * 5. 编译通过 (TypeScript 类型检查)
 * 6. 所有链接 HTTP 200 可达
 *
 * friendLinks.ts 只当数据解析, 不执行; 数组以外的内容必须与基准版本一致
 */

import { execFileSync } from 'node:child_process';
import { mkdtempSync, readFileSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseFriendLinksSource } from './friend-links-parse.mjs';

const __dirname = dirname(fileURLToPath(import.meta.url));
const ROOT = resolve(__dirname, '..');

/* ========== 工具函数 ========== */

/** 彩色输出 */
const log = {
  info: (msg) => console.log(`\x1b[36mℹ ${msg}\x1b[0m`),
  ok: (msg) => console.log(`\x1b[32m✔ ${msg}\x1b[0m`),
  warn: (msg) => console.log(`\x1b[33m⚠ ${msg}\x1b[0m`),
  fail: (msg) => console.error(`\x1b[31m✖ ${msg}\x1b[0m`),
};

const errors = [];
function fail(msg) {
  log.fail(msg);
  errors.push(msg);
}

/* ========== 环境变量 ========== */
// PR 提交人的 GitHub 用户名 (由 CI 传入)
const prAuthor = (process.env.PR_AUTHOR || '').toLowerCase();
// 基准分支 (用于 diff)
const baseSha = process.env.BASE_SHA || 'origin/main';
// PR 的提交 (CI 只 fetch 不检出); 未设置时读工作区
const headRef = process.env.HEAD_REF || '';

// 引用会作为 git 参数, 不允许以 - 开头被当成选项
if ([baseSha, headRef].some((ref) => ref.startsWith('-'))) {
  log.fail(`非法的 git 引用: BASE_SHA=${baseSha} HEAD_REF=${headRef}`);
  process.exit(1);
}

/** git 只用参数数组调用, 不经过 shell */
const git = (...args) => execFileSync('git', args, { cwd: ROOT, encoding: 'utf-8' });

/* ========== 1. 检查 PR 只修改了 data/friendLinks.ts ========== */
log.info('检查 PR 修改的文件范围...');

const head = headRef || 'HEAD';
let changedFiles;
try {
  changedFiles = git('diff', '--name-only', `${baseSha}...${head}`)
    .trim()
    .split('\n')
    .filter(Boolean);
} catch {
  // 如果 merge-base 比较失败, 尝试直接 diff
  changedFiles = git('diff', '--name-only', baseSha, head).trim().split('\n').filter(Boolean);
}

const ALLOWED_FILE = 'data/friendLinks.ts';
const disallowed = changedFiles.filter((f) => f !== ALLOWED_FILE);

if (disallowed.length > 0) {
  fail(`PR 只允许修改 ${ALLOWED_FILE}, 但还修改了: ${disallowed.join(', ')}`);
}

if (!changedFiles.includes(ALLOWED_FILE)) {
  fail(`PR 没有修改 ${ALLOWED_FILE}, 无需验证友链`);
}

/* ========== 2. 解析新旧友链数据 ========== */
log.info('解析友链数据...');

/** 解析失败记一条错误并返回 null */
function parseFriendLinks(source) {
  try {
    return parseFriendLinksSource(source);
  } catch (e) {
    fail(`友链数据解析失败: ${e.message}`);
    return null;
  }
}

// 读取当前版本
const currentSource = headRef
  ? git('show', `${headRef}:${ALLOWED_FILE}`)
  : readFileSync(resolve(ROOT, ALLOWED_FILE), 'utf-8');
const current = parseFriendLinks(currentSource);
const currentLinks = current?.links ?? [];

// 读取基准版本
let baseLinks = [];
let base = null;
try {
  base = parseFriendLinks(git('show', `${baseSha}:${ALLOWED_FILE}`));
  baseLinks = base?.links ?? [];
} catch {
  log.warn('无法获取基准版本的友链数据, 跳过增量检查 (可能是首次添加)');
}

// 只允许改数组里的条目, 数组以外 (注释, 类型, 其他代码) 必须与基准版本一致
if (current && base && (current.prefix !== base.prefix || current.suffix !== base.suffix)) {
  fail('只允许修改 friendLinks 数组里的条目, 数组以外的内容必须与主分支一致');
}

log.ok(`基准版本: ${baseLinks.length} 条友链, 当前版本: ${currentLinks.length} 条友链`);

/* ========== 3. 格式合法性检查 ========== */
log.info('检查数据格式...');

const REQUIRED_FIELDS = ['name', 'owner', 'url', 'github', 'avatar', 'description'];
const URL_FIELDS = ['url', 'github', 'avatar'];
const MAX_DESC_LEN = 50;

for (let i = 0; i < currentLinks.length; i++) {
  const link = currentLinks[i];
  const prefix = `friendLinks[${i}] (${link.name || '未知'})`;

  // 必填字段
  for (const field of REQUIRED_FIELDS) {
    if (!link[field] || typeof link[field] !== 'string' || !link[field].trim()) {
      fail(`${prefix}: 缺少必填字段 "${field}" 或值为空`);
    }
  }

  // URL 格式
  for (const field of URL_FIELDS) {
    if (link[field] && !/^https?:\/\/.+/.test(link[field])) {
      fail(`${prefix}: "${field}" 不是合法的 URL -> ${link[field]}`);
    }
  }

  // GitHub 链接格式
  if (link.github && !/^https:\/\/github\.com\/[\w-]+\/?$/.test(link.github)) {
    fail(`${prefix}: "github" 格式不正确, 应为 https://github.com/用户名`);
  }

  // 描述长度
  if (link.description && link.description.length > MAX_DESC_LEN) {
    fail(`${prefix}: "description" 超过 ${MAX_DESC_LEN} 字 (当前 ${link.description.length} 字)`);
  }
}

// 检查 github 字段是否有重复 (不允许多条友链使用相同的 github 链接)
log.info('检查 github 字段唯一性...');
const githubCounts = new Map();
for (const link of currentLinks) {
  const key = link.github?.toLowerCase().replace(/\/$/, '');
  if (key) {
    const count = githubCounts.get(key) || 0;
    githubCounts.set(key, count + 1);
  }
}
for (const [github, count] of githubCounts) {
  if (count > 1) {
    fail(`github 字段 "${github}" 出现了 ${count} 次, 每个 GitHub 用户只允许添加一条友链`);
  }
}

/* ========== 4. 增量检查: 只能新增 / 修改自己的记录 ========== */
log.info('检查新增 / 修改权限...');

if (baseLinks.length > 0) {
  // 构建基准 map: github 链接 (小写) -> 记录
  const baseMap = new Map();
  for (const link of baseLinks) {
    if (link.github) {
      baseMap.set(link.github.toLowerCase().replace(/\/$/, ''), link);
    }
  }

  // 检查是否有删除
  for (const oldLink of baseLinks) {
    const key = oldLink.github?.toLowerCase().replace(/\/$/, '');
    const stillExists = currentLinks.some(
      (l) => l.github?.toLowerCase().replace(/\/$/, '') === key
    );
    if (!stillExists) {
      fail(`不允许删除已有友链: ${oldLink.name} (@${oldLink.owner})`);
    }
  }

  // 检查修改权限
  for (const newLink of currentLinks) {
    const key = newLink.github?.toLowerCase().replace(/\/$/, '');
    const oldLink = baseMap.get(key);

    if (oldLink) {
      // 已有记录 — 检查是否有修改
      const changed = REQUIRED_FIELDS.some((f) => oldLink[f] !== newLink[f]);
      if (changed && prAuthor) {
        // 从 github 链接提取用户名
        const linkOwner = key?.split('/').pop() || '';
        if (linkOwner !== prAuthor) {
          fail(
            `不允许修改他人的友链: ${oldLink.name} (链接所有者: ${linkOwner}, PR 提交人: ${prAuthor})`
          );
        }
      }
    }
    // 新增记录 — 下一步检查 github 与 PR 提交人一致性
  }
}

/* ========== 5. GitHub 链接与 PR 提交人一致性 ========== */
log.info('检查 GitHub 链接与提交人一致性...');
log.info(`PR 提交人 (PR_AUTHOR): "${prAuthor || '(未设置)'}"`);

if (prAuthor) {
  /**
   * 通过逐条索引比对来识别新增记录
   * 不再仅依赖 github 字段作为唯一标识, 避免出现:
   * 用户复制已有记录的 github 字段, 导致被误判为 "已有记录" 而跳过检查
   */
  const newLinks = [];
  for (let i = 0; i < currentLinks.length; i++) {
    // 如果索引超出基准版本范围, 说明是新增的
    if (i >= baseLinks.length) {
      newLinks.push(currentLinks[i]);
      continue;
    }
    // 如果同一索引位置的记录内容不同, 也视为新增/被篡改
    const base = baseLinks[i];
    const curr = currentLinks[i];
    const changed = REQUIRED_FIELDS.some((f) => base[f] !== curr[f]);
    if (changed) {
      newLinks.push(curr);
    }
  }

  if (newLinks.length === 0) {
    log.info('未发现新增/变更的友链记录');
  }

  for (const link of newLinks) {
    const key = link.github?.toLowerCase().replace(/\/$/, '');
    const linkOwner = key?.split('/').pop() || '';
    log.info(`新增/变更友链 "${link.name}": github 用户 = "${linkOwner}", PR 提交人 = "${prAuthor}"`);
    if (linkOwner !== prAuthor) {
      fail(
        `新增/变更友链的 github 字段必须与 PR 提交人一致: github 用户 "${linkOwner}" ≠ PR 提交人 "${prAuthor}"`
      );
    } else {
      log.ok(`新增/变更友链 "${link.name}" 的 github 字段与 PR 提交人一致 ✓`);
    }
  }
} else {
  log.warn('未设置 PR_AUTHOR 环境变量, 跳过提交人一致性检查 (本地测试模式)');
}

/* ========== 6. TypeScript 编译检查 (仅检查友链数据文件) ========== */
log.info('运行 TypeScript 类型检查 (仅 data/friendLinks.ts)...');

try {
  // 仅对友链数据文件进行编译检查 (只编译不运行), 避免项目其他无关的 TS 错误导致误判
  const tsFile = join(mkdtempSync(join(tmpdir(), 'friend-links-')), 'friendLinks.ts');
  writeFileSync(tsFile, currentSource);
  // prettier-ignore
  const tscArgs = ['--noEmit', '--strict', '--esModuleInterop', '--resolveJsonModule', '--skipLibCheck',
    '--moduleResolution', 'node', '--target', 'ES2020', '--module', 'ES2020'];
  execFileSync('pnpm', ['exec', 'tsc', ...tscArgs, tsFile], { cwd: ROOT, encoding: 'utf-8', stdio: 'pipe' });
  log.ok('TypeScript 编译通过');
} catch (e) {
  const output = (e.stdout || '') + (e.stderr || '');
  // 只报告与友链文件相关的错误
  const relevantErrors = output
    .split('\n')
    .filter((line) => line.includes('friendLinks.ts') || line.includes('error TS'))
    .join('\n');
  if (relevantErrors.trim()) {
    fail(`TypeScript 编译失败:\n${relevantErrors}`);
  } else {
    log.ok('TypeScript 编译通过 (忽略无关文件错误)');
  }
}

/* ========== 7. 链接可达性检查 (HTTP 200) ========== */
log.info('检查所有链接的可达性 (HTTP 200)...');

/**
 * 检测 URL 是否可达
 * 带重试机制, 最多重试 2 次
 */
async function checkUrl(url, retries = 2) {
  for (let attempt = 0; attempt <= retries; attempt++) {
    try {
      const controller = new AbortController();
      const timeout = setTimeout(() => controller.abort(), 15000);

      const resp = await fetch(url, {
        method: 'HEAD',
        signal: controller.signal,
        redirect: 'follow',
        headers: {
          'User-Agent': 'Mozilla/5.0 (FriendLink-Bot/1.0)',
        },
      });
      clearTimeout(timeout);

      if (resp.ok) return { url, ok: true };

      // 某些站点不支持 HEAD, 用 GET 再试
      if (resp.status === 405 || resp.status === 403) {
        const controller2 = new AbortController();
        const timeout2 = setTimeout(() => controller2.abort(), 15000);
        const resp2 = await fetch(url, {
          method: 'GET',
          signal: controller2.signal,
          redirect: 'follow',
          headers: {
            'User-Agent': 'Mozilla/5.0 (FriendLink-Bot/1.0)',
          },
        });
        clearTimeout(timeout2);
        if (resp2.ok) return { url, ok: true };
        return { url, ok: false, status: resp2.status };
      }

      return { url, ok: false, status: resp.status };
    } catch (e) {
      if (attempt === retries) {
        return { url, ok: false, error: e.message };
      }
      // 等一下再重试
      await new Promise((r) => setTimeout(r, 2000));
    }
  }
}

// 只检查新增 / 修改的记录中的链接
const baseGithubSet = new Set(
  baseLinks.map((l) => l.github?.toLowerCase().replace(/\/$/, ''))
);

const urlsToCheck = [];
for (const link of currentLinks) {
  const key = link.github?.toLowerCase().replace(/\/$/, '');
  const oldLink = baseLinks.find(
    (l) => l.github?.toLowerCase().replace(/\/$/, '') === key
  );

  // 新增记录: 检查所有链接
  if (!oldLink) {
    for (const field of URL_FIELDS) {
      if (link[field]) urlsToCheck.push({ url: link[field], name: link.name, field });
    }
    continue;
  }

  // 已有记录但有修改: 只检查变更的 URL 字段
  for (const field of URL_FIELDS) {
    if (link[field] && link[field] !== oldLink[field]) {
      urlsToCheck.push({ url: link[field], name: link.name, field });
    }
  }
}

if (urlsToCheck.length > 0) {
  // 去重
  const unique = [...new Map(urlsToCheck.map((u) => [u.url, u])).values()];
  log.info(`需要检查 ${unique.length} 个链接...`);

  const results = await Promise.all(unique.map((u) => checkUrl(u.url)));

  for (const r of results) {
    const info = unique.find((u) => u.url === r.url);
    if (r.ok) {
      log.ok(`${info.name}.${info.field}: ${r.url}`);
    } else {
      fail(
        `${info.name}.${info.field} 链接不可达: ${r.url} (${r.status ? `HTTP ${r.status}` : r.error})`
      );
    }
  }
} else {
  log.ok('无新增/变更链接需要检查');
}

/* ========== 输出结果 ========== */
console.log('\n' + '='.repeat(60));
if (errors.length > 0) {
  log.fail(`验证失败! 共 ${errors.length} 个错误:\n`);
  errors.forEach((e, i) => console.error(`  ${i + 1}. ${e}`));
  console.log('');
  process.exit(1);
} else {
  log.ok('所有验证通过! ✨');
  process.exit(0);
}
