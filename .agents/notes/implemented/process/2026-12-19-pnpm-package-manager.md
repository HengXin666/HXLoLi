# Agent Note: 包管理器换成 pnpm

Status: implemented

Decision-ID: pnpm-package-manager

## Code

- `scripts/quality-gate.mjs`
- `docusaurus.config.ts`

## Problem

仓库用 npm, 但 `package-lock.json` 一直在 .gitignore 里, CI 的 `npm ci` 没有锁文件可用, 每台机器解析出的依赖树都可能不同; 用户本机已经用 pnpm 11. 代码里还直接用到十几个没在 package.json 声明, 靠 npm 扁平提升才找得到的包 (copy-webpack-plugin, postcss-import, @docusaurus/theme-common, react-router-dom 等); image-size 的补丁靠 postinstall 脚本改 node_modules 里的文件

## Decision

- `packageManager: pnpm@11.28.13`, 提交 `pnpm-lock.yaml`. 用 pnpm 默认的隔离布局, 不开 shamefully-hoist, 把代码里直接 import / require 的间接依赖全部声明进 dependencies, 版本取 npm 树里正在用的那一版
- 设置写在 `pnpm-workspace.yaml`: image-size 的 SVG 判定补丁改成 `patchedDependencies` 加 `patches/image-size@1.2.1.patch`, 删掉 postinstall 和 `scripts/patch-image-size-svg.cjs`; core-js, core-js-pure, sharp 的安装脚本只打印提示或做可选检查, 在 allowBuilds 里显式关掉
- 不需要 `.npmrc`
- CI: 用 pnpm/action-setup 读 packageManager, setup-node 换 22 (pnpm 11 要求 Node >= 22.13) 并用 `cache: pnpm`, 安装是 `pnpm install --frozen-lockfile`; 去掉对 node_modules 目录的整包缓存; Docusaurus 构建缓存的 key 改按 pnpm-lock.yaml 算. `npm run deploy -- --skip-build` 写成 `pnpm run deploy --skip-build`, 因为 `pnpm deploy` 是 pnpm 自带命令
- 脚本: run.sh, push.sh, quality-gate, validate-friend-links 等改成 pnpm; `npx ts-node` 改 `pnpm dlx ts-node`, `npx tsc` 改 `pnpm exec tsc`

## Alternatives considered

- 什么都不做, 留在 npm: 最强理由是不用动 CI 和用户习惯. 否决: 没有锁文件的 `npm ci` 本身是坏的, 用户本机已经在用 pnpm
- pnpm 加 `nodeLinker: hoisted` 或 `publicHoistPattern: ['*']`: 最强理由是和 npm 一样扁平, 最不可能漏包. 否决: 漏声明的依赖会继续藏着, 下次换版本时才炸; 扫一遍 import 补齐声明只有 16 个包
- 保留 postinstall 补丁脚本: 最强理由是已有代码. 否决: pnpm 的包是从全局 store 硬链接进来的, 原地改文件会改到 store 里同版本的所有项目

## Consequences

`patches/image-size@1.2.1.patch` 绑定 1.2.1; image-size 升版本时 pnpm 会报补丁没用上, 要重做补丁. `.agents/skills/hx-archify` 是自带 package-lock.json 的 vendored 技能, 仍用 npm. 没有改 `scripts/generate-deck-registry.mjs` 生成的注释 (`npm run decks` 在 pnpm 仓库里照样能跑), 改它要连带重生成 `src/hxdeck/decks.generated.ts`
