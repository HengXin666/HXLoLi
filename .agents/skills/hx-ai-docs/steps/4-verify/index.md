# 4 verify: 门禁和亲眼看

只做一件事: 证明笔记能编译, 能渲染, 而且一节一节读下来讲得清楚. 渲染用单篇预览 `pnpm preview`, 不起全站 dev server, 也不用用户开着的 `localhost:3000`

## 门禁

```bash
node scripts/check-kb-note.mjs '<笔记目录>'
uv run .agents/skills/hx-make-skill/scripts/prose_rules.py --check '<笔记目录>/index.md'
uv run scripts/notes/voice/hx_voice.py lint '<笔记目录>/index.md' --profile article
grep -A3 '^id = "<model 去掉推理强度后缀>"$' .agents/skills/hx-ai-docs/references/models.toml
python3 scripts/notes/identity/hx_docs_id.py check
python3 scripts/notes/identity/hx_docs_id.py links
python3 scripts/notes/taxonomy/hxloli_tags.py check '<笔记目录>/index.md'
node scripts/generateAiDocsSidebar.js
```

本机 CPU 紧, 门禁和渲染都用 `nice -n 19 ionice -c3` 前缀, 一次只跑一个后台任务; 全站 build 交给 PR 的 CI

- check-kb-note 退出码必须是 0
- prose_rules 只允许两种误报, 别的都要改: 多行 JSX 组件属性里的 P4, 和 `> [!NOTE]` 这类提示块标记上的 P2
- voice lint 的 E 和 `writing_rules.py` 打印的 [lint] 几条同源, 只允许 JSX 组件那一行上的 long-para-hard (多行属性, 图表数据), 别的 E 都要改, 包括 `redup`
- voice lint 的 `restate` 警告逐处看: 是复述就删或换角度写; 引用同一个名字或数字的可以留, 交付时说留了哪几处
- grep 有输出, 且这一块里没有 `legacy = true`. 没输出就是表外取值, 按第 2 步的 model 规则改
- hxid check 退出码 0, links 必须报 `[OK]`
- tags check 通过: tag 从 `ai-docs/.hx-tags.toml` 里选, 没有合适的先 `suggest "<新词>"`, 确实要新 tag 就在注册表 curated 区加一条带 `desc` 的
- 侧边栏重建过, `sidebarsAiDocs.ts` 里能搜到这篇的目录名

## 渲染

`pnpm preview '<笔记目录>'` 只编译这一篇: 配置是全站 `docusaurus.config.ts` 收窄 include 得来的, 主题, 全局组件 (KBNote, Explainer), remark / rehype, CSS 和 drawio 不内联都与全站同源; 侧边栏剪成通向这篇的那条路径, 面包屑与全站一致. 端口自选, 生成文件和 webpack 缓存与全站 dev server 分开, 用户开着全站服务时也能跑. 在哪个 worktree 跑就渲染哪个 worktree 里的笔记, 第一次先 `pnpm install`

`--` 后面写命令时, 预览就绪后带着 `HX_PREVIEW_URL` 环境变量跑它, 跑完关服务 (先写完缓存), 以命令的退出码退出. 不带命令时打印 `HX_PREVIEW_URL=<url>` 后一直开着, Ctrl-C 结束

脚本要 Linux 和 Node ≥22.18 (直接跑 .ts). 前缀按笔记分开, 用 `/dev/shm/hx-ai-docs/<目录名>`. 跑三遍: 1440 宽亮色, 1440 宽暗色, 390 宽 (手机, 亮色), 一次预览里跑完

```bash
D='<笔记目录>'
P=/dev/shm/hx-ai-docs/<目录名>
nice -n 19 ionice -c3 node scripts/preview/cli.mjs "$D" -- sh -c '
  R=.agents/skills/hx-ai-docs/scripts/render_check.ts
  node $R "$HX_PREVIEW_URL" "$1" light "$2/index.md" &&
  node $R "$HX_PREVIEW_URL" "$1" dark "$2/index.md" &&
  WIDTH=390 node $R "$HX_PREVIEW_URL" "$1" light "$2/index.md"' sh "$P" "$D"
```

块级组件: KBNote 里除 Red, Gold 以外的组件带 `hxkb` 类; Explainer 的 Hook, Takeaway, AnalogyCard, Fold, Recall, DiagramSlot, Stepper, CompareMatrix, LayerPicker, Video, HtmlDemo 带 `hxe` 类, 图表带 `hxc` 类. `expected` 只数 index.md 里顶格写的开标签, 所以图表要缩进放进 DiagramSlot. Takeaway 和 AnalogyCard 里只给读屏的标签 (一句话, 结论, 它像什么) 不算截断

脚本输出一行 JSON: `url`, `h1`, 实际生效的 `theme`, `panels` (页面上的块级组件数), `expected`, `width`, `shots`, `sections`, `kinds`, `skipped`, `errors`, `ignored`. 每个块级组件存成 `<前缀>-<主题>-<宽>-<n>.png`, 每个 `##` 节存成 `<前缀>-<主题>-<宽>-s<n>.png`, 三遍不会互相覆盖. 找不到 Chrome 时设 `CHROME=<chrome 路径>`

以下情况脚本记进 `errors` 并以 1 退出: 404 页, 没有正文 h1, 错误边界, mermaid 报错, 主题没生效, 有面板太小没截, `panels` 不等于 `expected`, 组件里有字被截断 (`clipped labels`), 控制台报错, 本站资源加载失败. 打不开页面或起不来 Chrome 以 2 退出, 超过 90 s 以 3 退出

- 三次退出码都是 0, `errors` 为空, `shots` 等于 `panels`
- `ignored` 里只能有 Markdown 图片的那对嵌套警告, 判定写在脚本注释里. 块级组件夹在一行文字中间引起的嵌套警告会进 `errors`, 按报错改
- 每张 PNG 都打开看过: 字没压线, 没出框, 标签没被截断 (drawio 图里的字脚本查不到, 只能看), 亮暗和 390 宽都看得清
- 逐张看节截图 (`-s<n>.png`), 看的是教学效果不只是渲染: 只看结论和类比两块能不能说出这节讲什么; 每张图写得出 "读者知道了 ___"; 有没有该删的图; 有没有 "一眼 AI" 的样子 (徽章堆叠, 套卡, 处处灰边, 渐变, 粉色用在了非当前项上). 有一条不过就回第 2 或第 3 步改

## 预览

worktree 里写的笔记就在那个 worktree 里跑上面的命令, 不用请用户起服务. 单篇预览里点到别的笔记是 404, 文末没有上一篇 / 下一篇, 侧边栏只有这条路径, 这几处不算渲染问题. 引用关系方框里指向别篇的链接借上次全站启动落盘的 `data/noteReferences.json` (本检出没有就用主检出的), 两边都没有时方框只有站外来源

## 交付

1. 从最新 `origin/main` 开 worktree 和分支写, 不在主检出里改. 跨会话的需求先开 issue
2. 新建分类目录 (`NNN-分类`) 时加 `tag.json`, 写 `{"icon": "<图标>.svg"}`, 图标从 `static/icons/` 里已有的 `ai-*.svg` 挑
3. 提交: 笔记目录 (index.md, 图, html, 分类的 tag.json), 侧边栏 `sidebarsAiDocs.ts`, 改过的 `ai-docs/.hx-tags.toml`. `data/aiDocTags.ts` 和 `data/latestDocs.ts` 是构建产物, 永远不提交; `ai-docs/.hx-staging/` 不进 git
4. 提交标题和 PR 标题: `[ai-docs]: 新增 <主题> 笔记`, 不超过 72 字; PR 正文写 `## Why` 和 `Closes #N`, 中文, 英文标点
5. 合入后线上地址: 路径去掉 `ai-docs/` 和每级的 `NNN-` 前缀 (frontmatter 有 `slug` 以它为准), 接在 `https://hengxin666.github.io/HXLoLi/knowledge-base/` 或 `https://km.woa.qzz.io/knowledge-base/` 后面. 部署跑完后打开确认是 200
6. 给用户: 渲染过的 url (本地或线上), 逐条对提纲里的验收, 每条说怎么验过的; 说清这次删了什么, 改了什么, 哪里标了 [不确定], 留了哪几处 restate 警告
7. 问用户 `ai-docs/.hx-staging/<主题>/` 留着还是删
